#include "watch_rtc.h"
#include "app_clock.h"
#include "app_weather.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint32_t rtc_seconds;
static RTC_DateTypeDef calendar = {.Year = 0, .Month = 1, .Date = 1};
RTC_TypeDef host_rtc;
Host_Cycle_Type host_cycles;
uint32_t SystemCoreClock = 84000000;
uint32_t host_rtc_source;
static uint8_t init_registers, fresh_init, mismatch_ssr;
static uint32_t saved_prer, saved_date, saved_time;
#define backup host_rtc.BKP0R
static uint32_t rtc_subsecond, prescaler_changes;
static uint32_t tick, lse_ready, tick_reads;
static uint32_t wakeup_calls, wakeup_counter, nop_calls, async_flag, async_after;
static uint8_t wakeup_irq_enabled, wakeup_exti_enabled, wakeup_exti_pending, wakeup_irq_pending, cycles_frozen;
static uint8_t runtime_set_active, rtc_write_protected = 1, set_init_stuck, set_sync_stuck;
static uint32_t set_phase_nops, set_elapsed_nops, set_drop_lse_after;
static HAL_StatusTypeDef wakeup_status = HAL_OK;
uint32_t HAL_GetTick(void)
{
    ++tick_reads;
    return tick;
}
void host_nop(void)
{
    ++nop_calls;
    if (cycles_frozen == 0)
    {
        DWT->CYCCNT += 160;
    }
    if (runtime_set_active != 0)
    {
        ++set_elapsed_nops;
        if (set_drop_lse_after != 0 && set_elapsed_nops >= set_drop_lse_after)
        {
            lse_ready = 0;
        }
        if ((RTC->ISR & RTC_ISR_INIT) != 0)
        {
            if (lse_ready != 0 && set_init_stuck == 0 && ++set_phase_nops >= 2)
            {
                RTC->ISR |= RTC_ISR_INITF;
                set_phase_nops = 0;
            }
        }
        else
        {
            RTC->ISR &= ~RTC_ISR_INITF;
            if (lse_ready != 0 && set_sync_stuck == 0 && ++set_phase_nops >= 3)
            {
                RTC->ISR |= RTC_ISR_RSF;
            }
        }
        return;
    }
    if (async_after != 0 && nop_calls >= async_after)
    {
        RTC->ISR |= async_flag;
    }
}
void host_wakeup_exti_disable(void)
{
    wakeup_exti_enabled = 0;
}
void host_wakeup_exti_clear(void)
{
    wakeup_exti_pending = 0;
}
void HAL_NVIC_SetPriority(int irq, uint32_t priority, uint32_t subpriority)
{
    assert(irq == RTC_WKUP_IRQn && priority == 15 && subpriority == 0);
}
void HAL_NVIC_EnableIRQ(int irq)
{
    assert(irq == RTC_WKUP_IRQn);
    wakeup_irq_enabled = 1;
}
void HAL_NVIC_ClearPendingIRQ(int irq)
{
    assert(irq == RTC_WKUP_IRQn);
    wakeup_irq_pending = 0;
}
HAL_StatusTypeDef HAL_RTCEx_SetWakeUpTimer_IT(RTC_HandleTypeDef *rtc, uint32_t count, uint32_t clock)
{
    assert(rtc->Instance == RTC && clock == RTC_WAKEUPCLOCK_RTCCLK_DIV16);
    assert((RTC->CR & RTC_CR_WUTE) == 0 && (RTC->ISR & RTC_ISR_WUTWF) != 0);
    assert(wakeup_irq_enabled && wakeup_irq_pending == 0 && wakeup_exti_pending == 0);
    ++wakeup_calls;
    wakeup_counter = count;
    RTC->CR |= RTC_CR_WUTE | RTC_CR_WUTIE;
    wakeup_exti_enabled = 1;
    return wakeup_status;
}
void mock_lse_config(uint32_t value)
{
    assert(value == RCC_LSE_ON);
}
uint32_t mock_lse_flag(uint32_t flag)
{
    assert(flag == RCC_FLAG_LSERDY);
    return lse_ready;
}
static uint8_t power_enabled, backup_enabled, rtc_enabled, shadow_locked;
static uint32_t set_calls, date_calls, get_time_calls;
static uint32_t hal_set_calls;
static uint8_t drop_lse_on_read;
static HAL_StatusTypeDef get_status = HAL_OK;

void host_write_protection(RTC_HandleTypeDef *rtc, uint8_t enabled)
{
    assert(rtc->Instance == RTC && enabled != rtc_write_protected);
    rtc_write_protected = enabled;
    if (enabled == 0)
    {
        runtime_set_active = rtc->State == HAL_RTC_STATE_BUSY;
        set_phase_nops = set_elapsed_nops = 0;
        saved_prer = RTC->PRER;
        saved_date = RTC->DR;
        saved_time = RTC->TR;
        fresh_init = backup != 0x52544330U && backup != 0x52544331U;
    }
    else if (runtime_set_active != 0)
    {
        assert((RTC->ISR & RTC_ISR_INIT) == 0);
        RTC->ISR &= ~RTC_ISR_INITF;
        if (init_registers != 0)
        {
            if (saved_prer != RTC->PRER && !fresh_init)
            {
                ++prescaler_changes;
            }
            if (fresh_init && RTC->DR == ((6U << 13) | (1U << 8) | 1U))
            {
                rtc_seconds = rtc_subsecond = 0;
                calendar = (RTC_DateTypeDef){.Month = 1, .Date = 1, .WeekDay = 6};
                ++set_calls;
                ++date_calls;
            }
            init_registers = 0;
        }
        /* RSF超时只影响影子寄存器，已写入TR的时间仍生效。 */
        else if (rtc->State == HAL_RTC_STATE_READY || RTC->TR != saved_time)
        {
            uint32_t hours = ((RTC->TR >> 20) & 3) * 10 + ((RTC->TR >> 16) & 15);
            uint32_t minutes = ((RTC->TR >> 12) & 7) * 10 + ((RTC->TR >> 8) & 15);
            uint32_t seconds = ((RTC->TR >> 4) & 7) * 10 + (RTC->TR & 15);

            assert(hours < 24 && minutes < 60 && seconds < 60);
            rtc_seconds = hours * 3600 + minutes * 60 + seconds;
            rtc_subsecond = 0;
            if (RTC->DR != saved_date)
            {
                calendar.Year = ((RTC->DR >> 20) & 15) * 10 + ((RTC->DR >> 16) & 15);
                calendar.WeekDay = (RTC->DR >> 13) & 7;
                calendar.Month = ((RTC->DR >> 12) & 1) * 10 + ((RTC->DR >> 8) & 15);
                calendar.Date = ((RTC->DR >> 4) & 3) * 10 + (RTC->DR & 15);
            }
            ++set_calls;
        }
        runtime_set_active = 0;
    }
}

void mock_power_enable(void)
{
    power_enabled = 1;
}
void HAL_PWR_EnableBkUpAccess(void)
{
    assert(power_enabled);
    backup_enabled = 1;
}
void mock_rtc_enable(void)
{
    rtc_enabled = 1;
    init_registers = 1;
}
void host_reset_backup(void)
{
    host_rtc_source = 0;
    lse_ready = 0;
    memset(&host_rtc, 0, sizeof(host_rtc));
}
HAL_StatusTypeDef HAL_RTC_GetTime(RTC_HandleTypeDef *rtc, RTC_TimeTypeDef *time, uint32_t format)
{
    assert(rtc->Instance == RTC && format == RTC_FORMAT_BIN && !shadow_locked);
    ++get_time_calls;
    if (get_status != HAL_OK)
    {
        return get_status;
    }
    shadow_locked = (RTC->CR & RTC_CR_BYPSHAD) == 0;
    time->Hours = rtc_seconds / 3600;
    time->Minutes = rtc_seconds / 60 % 60;
    time->Seconds = rtc_seconds % 60;
    time->SubSeconds = 32767U - rtc_subsecond;
    RTC->SSR = time->SubSeconds;
    if (drop_lse_on_read != 0)
    {
        lse_ready = 0;
    }
    return HAL_OK;
}
HAL_StatusTypeDef HAL_RTC_GetDate(RTC_HandleTypeDef *rtc, RTC_DateTypeDef *date, uint32_t format)
{
    assert(rtc->Instance == RTC && format == RTC_FORMAT_BIN && (shadow_locked || (RTC->CR & RTC_CR_BYPSHAD) != 0));
    shadow_locked = 0;
    *date = calendar;
    if (mismatch_ssr != 0)
    {
        --mismatch_ssr;
        RTC->SSR ^= 1U;
    }
    return HAL_OK;
}
uint32_t HAL_RTCEx_BKUPRead(RTC_HandleTypeDef *rtc, uint32_t reg)
{
    assert(rtc->Instance == RTC && reg == RTC_BKP_DR0 && backup_enabled && rtc_enabled);
    return backup;
}
void HAL_RTCEx_BKUPWrite(RTC_HandleTypeDef *rtc, uint32_t reg, uint32_t value)
{
    assert(rtc->Instance == RTC && reg == RTC_BKP_DR0 && backup_enabled);
    backup = value;
}
static void feed(const char *text, uint32_t ms)
{
    app_clock_receive((const uint8_t *)text, (uint16_t)strlen(text), ms);
}

static void bounded_set_time_tests(void)
{
    watch_time_struct time;
    watch_rtc_status_struct status;
    uint32_t tick_reads_before, hal_calls_before, time_before, calls_before;
    uint32_t date_before = 0x0026A328;

    watch_rtc_init_begin();
    assert(watch_rtc_set_time(12, 34, 56) == 1);
    assert(watch_rtc_init_service() == HAL_OK);
    RTC->DR = date_before;
    RTC->ISR = RTC_ISR_WUTWF | RTC_FLAG_WUTF;
    RTC->CR = RTC_CR_WUTIE | RTC_CR_BKP;
    tick_reads_before = tick_reads;
    hal_calls_before = hal_set_calls;

    assert(watch_rtc_set_time(23, 59, 58) == 0);
    assert(RTC->TR == 0x00235958 && RTC->DR == date_before);
    assert(RTC->CR == RTC_CR_WUTIE && (RTC->ISR & RTC_FLAG_WUTF) != 0);
    assert(rtc_write_protected && set_elapsed_nops == 5);
    assert(watch_rtc_get_time(&time) == HAL_OK && time.hours == 23 && time.minutes == 59 && time.seconds == 58);

    backup = 0x52544330;
    time_before = RTC->TR;
    calls_before = set_calls;
    lse_ready = 0;
    nop_calls = 0;
    assert(watch_rtc_set_time(9, 8, 7) == 1);
    assert(nop_calls == 0 && RTC->TR == time_before && backup == 0x52544330 && set_calls == calls_before);
    assert(rtc_write_protected && (RTC->ISR & RTC_ISR_INIT) == 0);
    lse_ready = 1;
    assert(watch_rtc_set_time(9, 8, 7) == 0 && RTC->TR == 0x00090807 && backup == 0x52544331);

    backup = 0x52544330;
    time_before = RTC->TR;
    set_init_stuck = 1;
    nop_calls = 0;
    DWT->CYCCNT = UINT32_MAX - 160;
    assert(watch_rtc_set_time(12, 34, 56) == 1 && nop_calls <= SystemCoreClock / 1000 / 160 + 1);
    assert(RTC->TR == time_before && backup == 0x52544330 && rtc_write_protected);
    assert((RTC->ISR & RTC_ISR_INIT) == 0 && watch_rtc_get_time(&time) == HAL_ERROR);
    cycles_frozen = 1;
    nop_calls = 0;
    assert(watch_rtc_set_time(12, 34, 56) == 1 && nop_calls == SystemCoreClock / 1000);
    assert(RTC->TR == time_before && (RTC->ISR & RTC_ISR_INIT) == 0 && rtc_write_protected);
    cycles_frozen = 0;
    set_init_stuck = 0;
    assert(watch_rtc_set_time(12, 34, 56) == 0 && RTC->TR == 0x00123456);

    backup = 0x52544330;
    set_sync_stuck = 1;
    nop_calls = 0;
    assert(watch_rtc_set_time(13, 24, 35) == 1 && nop_calls <= SystemCoreClock / 1000 / 160 + 3);
    assert(RTC->TR == 0x00132435 && RTC->DR == date_before && backup == 0x52544330);
    assert((RTC->ISR & RTC_ISR_INIT) == 0 && rtc_write_protected);
    watch_rtc_get_status(&status);
    assert(status.ready == 0 && status.read_status == HAL_ERROR);
    set_sync_stuck = 0;
    assert(watch_rtc_set_time(13, 24, 35) == 0 && watch_rtc_is_synced());
    assert(watch_rtc_get_time(&time) == HAL_OK && time.hours == 13 && time.minutes == 24 && time.seconds == 35);

    for (uint32_t drop_after = 1; drop_after <= 3; drop_after += 2)
    {
        backup = 0x52544330;
        set_drop_lse_after = drop_after;
        nop_calls = 0;
        assert(watch_rtc_set_time(14, 25, 36) == 1 && nop_calls == drop_after);
        assert((RTC->ISR & RTC_ISR_INIT) == 0 && rtc_write_protected && backup == 0x52544330);
        assert(watch_rtc_get_time(&time) == HAL_ERROR);
        set_drop_lse_after = 0;
        lse_ready = 1;
        assert(watch_rtc_set_time(14, 25, 36) == 0);
        assert(watch_rtc_get_time(&time) == HAL_OK && time.hours == 14 && time.minutes == 25 && time.seconds == 36);
    }

    async_after = 0;
    assert(watch_rtc_sync_after_stop() == 1 && watch_rtc_get_time(&time) == HAL_ERROR);
    assert(watch_rtc_set_time(1, 2, 3) == 0 && RTC->TR == 0x00010203);
    assert(watch_rtc_get_time(&time) == HAL_OK && time.hours == 1 && time.minutes == 2 && time.seconds == 3);
    RTC->CR |= RTC_CR_BYPSHAD;
    nop_calls = 0;
    assert(watch_rtc_set_time(4, 5, 6) == 0 && nop_calls == 2 && RTC->TR == 0x00040506);
    assert((RTC->CR & RTC_CR_BYPSHAD) != 0 && RTC->DR == date_before && rtc_write_protected);
    RTC->CR &= ~RTC_CR_BYPSHAD;
    assert(tick_reads == tick_reads_before && hal_set_calls == hal_calls_before);
    puts("PASS: runtime time writes use bounded INITF/RSF waits without HAL setters/ticks; BCD/date/flags/protection, LSE loss, "
         "timeout/cycle wrap and frozen counter recover on the next sync, including after STOP sync failure.");
}

int main(int argc, char **argv)
{
    watch_time_struct time;
    watch_rtc_status_struct status;
    uint32_t calls, seconds, read_calls;
    static const uint8_t nul_frame[] = {'1', '2', ':', '3', '0', 0, '\n'};
    assert(!watch_rtc_is_synced());
    assert(watch_rtc_set_time(12, 34, 56) == 1 && hal_set_calls == 0 && set_calls == 0);
    assert(watch_rtc_get_time(&time) == HAL_ERROR);
    assert(watch_rtc_get_subsecond() == UINT32_MAX);
    assert(watch_rtc_start_wakeup(3276) == 1 && wakeup_calls == 0);
    backup = 0x12345678;
    watch_rtc_get_status(&status);
    assert(status.ready == 0 && status.lse_ready == 0 && status.synced == 0 && status.read_status == HAL_ERROR);
    assert(status.marker == backup && status.time.hours == 0 && set_calls == 0 && date_calls == 0);
    watch_rtc_init_begin();
    lse_ready = 1;
    assert(watch_rtc_init_service() == HAL_OK && !watch_rtc_is_synced());
    assert(set_calls == 1 && date_calls == 1);
    {
        uint32_t tick_reads_before = tick_reads;

        RTC->ISR = RTC_ISR_WUTWF | RTC_FLAG_WUTF;
        wakeup_irq_pending = wakeup_exti_pending = 1;
        assert(watch_rtc_start_wakeup(3276) == 0 && wakeup_counter == 202);
        assert(wakeup_exti_enabled && (RTC->CR & (RTC_CR_WUTE | RTC_CR_WUTIE)) == (RTC_CR_WUTE | RTC_CR_WUTIE));
        assert((RTC->ISR & RTC_FLAG_WUTF) == 0);
        RTC->ISR |= RTC_FLAG_WUTF;
        wakeup_irq_pending = wakeup_exti_pending = 1;
        watch_rtc_stop_wakeup();
        assert((RTC->CR & (RTC_CR_WUTE | RTC_CR_WUTIE)) == 0 && (RTC->ISR & RTC_FLAG_WUTF) == 0);
        assert(!wakeup_exti_enabled && !wakeup_exti_pending && !wakeup_irq_pending);

        RTC->ISR = 0;
        nop_calls = 0;
        async_after = 4;
        async_flag = RTC_ISR_WUTWF;
        assert(watch_rtc_start_wakeup(164) == 0 && wakeup_counter == 8 && nop_calls == 4);
        watch_rtc_stop_wakeup();
        async_after = 0;
        wakeup_status = HAL_ERROR;
        assert(watch_rtc_start_wakeup(164) == 1);
        assert((RTC->CR & (RTC_CR_WUTE | RTC_CR_WUTIE)) == 0 && !wakeup_exti_enabled);
        wakeup_status = HAL_OK;

        calls = wakeup_calls;
        RTC->ISR = 0;
        nop_calls = 0;
        assert(watch_rtc_start_wakeup(164) == 1 && wakeup_calls == calls && nop_calls <= SystemCoreClock / 1000 / 160 + 1);
        cycles_frozen = 1;
        nop_calls = 0;
        assert(watch_rtc_start_wakeup(164) == 1 && wakeup_calls == calls && nop_calls == SystemCoreClock / 1000);
        cycles_frozen = 0;
        assert(watch_rtc_start_wakeup(31) == 1 && watch_rtc_start_wakeup(1048592) == 1 && wakeup_calls == calls);
        lse_ready = 0;
        assert(watch_rtc_start_wakeup(164) == 1 && wakeup_calls == calls);
        lse_ready = 1;

        RTC->ISR = RTC_ISR_RSF;
        nop_calls = 0;
        async_after = 3;
        async_flag = RTC_ISR_RSF;
        DWT->CYCCNT = UINT32_MAX - 160;
        assert(watch_rtc_sync_after_stop() == 0 && nop_calls == 3);
        async_after = 0;
        nop_calls = 0;
        assert(watch_rtc_sync_after_stop() == 1 && nop_calls <= SystemCoreClock / 1000 / 160 + 1);
        assert(watch_rtc_get_subsecond() == UINT32_MAX);
        assert(watch_rtc_init() == HAL_OK);
        assert(tick_reads == tick_reads_before && set_calls == 1 && date_calls == 1);
        puts("PASS: RTC WUT arms early, clears stale/pending wakeups, rejects unavailable clocks, bounds flag waits and resynchronizes shadows without HAL ticks.");
    }
    calls = set_calls;
    feed("14:", 100);
    app_clock_service(250);
    assert(set_calls == calls);
    feed("35", 260);
    app_clock_service(459);
    assert(set_calls == calls);
    app_clock_service(460);
    assert(app_clock_get_result() == APP_CLOCK_SYNCED && watch_rtc_is_synced());
    assert(watch_rtc_get_time(&time) == HAL_OK && time.hours == 14 && time.minutes == 35 && time.seconds == 0);
    rtc_seconds += 61;
    assert(watch_rtc_get_time(&time) == HAL_OK && time.minutes == 36 && time.seconds == 1);
    assert(watch_rtc_get_time(&time) == HAL_OK); /* 连续读取验证GetDate已释放影子锁存 */
    {
        uint16_t day = 0;
        assert(watch_rtc_get_day_key(&day) == 0 && day == 1);
        calendar.Month = 2;
        calendar.Date = 29;
        assert(watch_rtc_get_day_key(&day) == 0 && day == 60);
        calendar.Month = 3;
        calendar.Date = 1;
        assert(watch_rtc_get_day_key(&day) == 0 && day == 61);
        calendar.Year = 1;
        calendar.Month = 1;
        assert(watch_rtc_get_day_key(&day) == 0 && day == 367);
        calendar.Month = 2;
        calendar.Date = 29;
        assert(watch_rtc_get_day_key(&day) == 1 && day == 367);
        calendar.Year = 99;
        calendar.Month = 12;
        calendar.Date = 31;
        assert(watch_rtc_get_day_key(&day) == 0 && day == 36525);
        lse_ready = 0;
        assert(watch_rtc_get_day_key(&day) == 1);
        lse_ready = 1;
        calendar.Year = 0;
        calendar.Month = calendar.Date = 1;
        puts("PASS: day keys use a coherent RTC date/time, include leap days and reject invalid dates or lost LSE.");
    }
    calls = set_calls;
    seconds = rtc_seconds;
    host_rtc.PRER = (127U << 16) | 255U; /* 模拟旧固件已经初始化过的备份域。 */
    assert(watch_rtc_init() == HAL_OK && rtc_seconds == seconds && set_calls == calls && date_calls == 1);
    assert(prescaler_changes == 1U && host_rtc.PRER == 32767U);
    lse_ready = 1;
    watch_rtc_get_status(&status);
    assert(status.ready && status.lse_ready && status.synced && status.read_status == HAL_OK);
    assert(status.marker == 0x52544331 && status.time.hours == 14 && status.time.minutes == 36 && status.time.seconds == 1);
    assert(set_calls == calls && date_calls == 1 && !shadow_locked);
    backup = 0x52544330;
    watch_rtc_get_status(&status);
    assert(status.synced == 0 && status.read_status == HAL_OK && backup == 0x52544330);
    assert(rtc_seconds == seconds && set_calls == calls && date_calls == 1);
    backup = 0x52544331;
    get_status = HAL_ERROR;
    watch_rtc_get_status(&status);
    assert(status.synced && status.read_status == HAL_ERROR && status.time.hours == 0);
    assert(set_calls == calls && backup == 0x52544331 && !shadow_locked);
    get_status = HAL_OK;
    puts("PASS: read-only RTC status exposes raw marker, LSE, readiness and read errors without changing time or backup.");
    /* 日历秒读失败时，tickless仍应能直接取得SSR相位。 */
    read_calls = get_time_calls;
    get_status = HAL_ERROR;
    RTC->SSR = 32767 - 12345;
    assert(watch_rtc_get_subsecond() == 12345 && !shadow_locked);
    RTC->SSR = 0;
    assert(watch_rtc_get_subsecond() == 32767 && !shadow_locked);
    RTC->SSR = 32767;
    assert(watch_rtc_get_subsecond() == 0 && !shadow_locked);
    RTC->SSR = 32768;
    assert(watch_rtc_get_subsecond() == UINT32_MAX);
    assert(get_time_calls == read_calls);
    get_status = HAL_OK;
    rtc_subsecond = 0;
    puts("PASS: reading SSR phase requires no HAL calendar read and rejects out-of-range SSR.");

    /* 真实的一分钟内递增计数：由同一次时间/日期快照的"秒×32768 + 本秒已过亚秒"合成；
     * 跨秒、跨分和午夜都按 WATCH_RTC_COUNTER_MOD 取模，差值仍恰为一整秒。 */
    {
        uint32_t seconds_saved = rtc_seconds;
        uint32_t fraction_saved = rtc_subsecond;
        uint32_t reads_saved = get_time_calls;
        uint32_t counter_before;
        uint32_t counter_after;
        uint32_t delta;
        uint32_t reads_before;

        rtc_seconds = 5;
        rtc_subsecond = 100;
        mismatch_ssr = 1;
        assert(watch_rtc_get_counter() == 5U * WATCH_RTC_SUBSECOND_HZ + 100U && !shadow_locked);
        mismatch_ssr = 3;
        assert(watch_rtc_get_counter() == UINT32_MAX && !shadow_locked);
        RTC->SSR = 32767 - 100;
        assert(watch_rtc_get_subsecond() == 100U);
        rtc_subsecond = 32767U;
        assert(watch_rtc_get_counter() == 5U * WATCH_RTC_SUBSECOND_HZ + 32767U);
        assert(watch_rtc_get_subsecond() == 32767U);

        /* 第59秒末到下一分钟第0秒：计数从接近模数处回到小值，模差仍为一整秒。 */
        rtc_seconds = 59;
        rtc_subsecond = 100;
        counter_before = watch_rtc_get_counter();
        assert(counter_before == 59U * WATCH_RTC_SUBSECOND_HZ + 100U);
        rtc_seconds = 60;
        counter_after = watch_rtc_get_counter();
        assert(counter_after == 100U && !shadow_locked);
        delta = (counter_after + WATCH_RTC_COUNTER_MOD - counter_before) % WATCH_RTC_COUNTER_MOD;
        assert(delta == WATCH_RTC_SUBSECOND_HZ);
        assert(watch_rtc_get_subsecond() == 100U);

        /* 午夜23:59:59到00:00:00：小时与日期归零同样不改变模差，get_subsecond只返回相位。 */
        rtc_seconds = 86399;
        counter_before = watch_rtc_get_counter();
        assert(counter_before == 59U * WATCH_RTC_SUBSECOND_HZ + 100U);
        rtc_seconds = 0;
        counter_after = watch_rtc_get_counter();
        delta = (counter_after + WATCH_RTC_COUNTER_MOD - counter_before) % WATCH_RTC_COUNTER_MOD;
        assert(counter_after == 100U && delta == WATCH_RTC_SUBSECOND_HZ);
        assert(watch_rtc_get_subsecond() == 100U);

        /* LSE停振时递增计数无效：不触发HAL读取，也不残留影子锁存。 */
        reads_before = get_time_calls;
        lse_ready = 0;
        assert(watch_rtc_get_counter() == UINT32_MAX);
        assert(watch_rtc_get_subsecond() == UINT32_MAX);
        assert(get_time_calls == reads_before && !shadow_locked);
        lse_ready = 1;

        /* 恢复夹具状态，后续老用例仍看到原来的时间与相位。 */
        rtc_seconds = seconds_saved;
        rtc_subsecond = fraction_saved;
        assert(watch_rtc_get_counter() == (seconds_saved % 60U) * WATCH_RTC_SUBSECOND_HZ + fraction_saved);
        assert(watch_rtc_get_subsecond() == fraction_saved);
        assert(rtc_seconds == seconds_saved && get_time_calls > reads_saved);
    }
    puts("PASS: watch_rtc_get_counter composes seconds and fraction from one snapshot; modulo deltas stay one full "
         "second across second, minute and midnight boundaries, and read as invalid without HAL access when LSE is lost.");
    lse_ready = 0;
    assert(watch_rtc_get_subsecond() == UINT32_MAX);
    assert(watch_rtc_is_synced());
    read_calls = get_time_calls;
    time.hours = 1;
    time.minutes = 2;
    time.seconds = 3;
    assert(watch_rtc_get_time(&time) == HAL_ERROR);
    assert(time.hours == 1 && time.minutes == 2 && time.seconds == 3);
    watch_rtc_get_status(&status);
    assert(status.ready && !status.lse_ready && status.synced && status.read_status == HAL_ERROR);
    assert(status.time.hours == 0 && status.time.minutes == 0 && status.time.seconds == 0);
    assert(status.marker == 0x52544331 && backup == 0x52544331);
    assert(get_time_calls == read_calls && set_calls == calls && date_calls == 1 && rtc_seconds == seconds && !shadow_locked);
    lse_ready = 1;
    assert(watch_rtc_get_time(&time) == HAL_OK && time.hours == 14 && time.minutes == 36 && time.seconds == 1);
    drop_lse_on_read = 1;
    time.hours = 1;
    time.minutes = 2;
    time.seconds = 3;
    assert(watch_rtc_get_time(&time) == HAL_ERROR && !shadow_locked);
    assert(time.hours == 1 && time.minutes == 2 && time.seconds == 3);
    drop_lse_on_read = 0;
    lse_ready = 1;
    watch_rtc_get_status(&status);
    assert(status.ready && status.lse_ready && status.synced && status.read_status == HAL_OK);
    assert(status.time.hours == 14 && status.time.minutes == 36 && status.time.seconds == 1);
    assert(status.marker == 0x52544331 && backup == 0x52544331);
    assert(set_calls == calls && date_calls == 1 && rtc_seconds == seconds && !shadow_locked);
    feed("status: ready\n", 490);
    assert(app_clock_get_result() == APP_CLOCK_SYNCED && set_calls == calls);
    puts("PASS: runtime LSE loss reports read error without HAL reads or output changes; loss during read unlocks shadows; "
         "recovery retains time and marker.");
    feed("24:00\n", 500);
    assert(app_clock_get_result() == APP_CLOCK_INVALID && rtc_seconds == seconds);
    feed("12:60\r\n", 600);
    assert(app_clock_get_result() == APP_CLOCK_INVALID && set_calls == calls);
    feed("12:34garbage\n", 700);
    assert(app_clock_get_result() == APP_CLOCK_INVALID && set_calls == calls);
    feed("1::2\n", 800);
    assert(app_clock_get_result() == APP_CLOCK_INVALID && set_calls == calls);
    app_clock_receive(nul_frame, sizeof(nul_frame), 900);
    assert(app_clock_get_result() == APP_CLOCK_INVALID && set_calls == calls);
    feed("hello from phone\n", 1000);
    assert(set_calls == calls);
    feed("9:5\r\n", 1100);
    assert(rtc_seconds == 9U * 3600 + 5U * 60);
    feed("23:59\n", 1200);
    rtc_seconds = (rtc_seconds + 60) % 86400;
    assert(watch_rtc_get_time(&time) == HAL_OK && time.hours == 0 && time.minutes == 0);
    feed("00:00\n12:30\n", 1300);
    assert(rtc_seconds == 12U * 3600 + 30U * 60);
    calls = set_calls;
    seconds = rtc_seconds;
    set_init_stuck = 1;
    feed("18:20\n", 1400);
    assert(app_clock_get_result() == APP_CLOCK_RTC_ERROR && set_calls == calls && rtc_seconds == seconds);
    set_init_stuck = 0;
    /* 含秒消息在每个UART分包位置均能完整解析，不在消息结束前写RTC。 */
    for (uint16_t split = 0; split <= 8; ++split)
    {
        static const uint8_t frame[] = "14:35:47\n";
        calls = set_calls;
        app_clock_receive(frame, split, 2000);
        assert(set_calls == calls);
        app_clock_receive(frame + split, sizeof(frame) - 1 - split, 2010);
        assert(set_calls == calls + 1 && rtc_seconds == 14U * 3600U + 35U * 60U + 47U);
    }
    calls = set_calls;
    seconds = rtc_seconds;
    {
        static const char *invalid[] = {"12:34:60\n", "24:00:00\n", "12:34:\n", "12::34\n",
                                        "12:34:56:7\n", "12:34:005\n", "123:1:2\n"};
        for (uint8_t i = 0; i < sizeof(invalid) / sizeof(invalid[0]); ++i)
        {
            feed(invalid[i], 2100);
            assert(app_clock_get_result() == APP_CLOCK_INVALID && set_calls == calls && rtc_seconds == seconds);
        }
    }
    assert(watch_rtc_set_time(12, 34, 60) == 1 && set_calls == calls);
    set_init_stuck = 1;
    feed("18:20:59\n", 2200);
    assert(app_clock_get_result() == APP_CLOCK_RTC_ERROR && set_calls == calls && rtc_seconds == seconds);
    set_init_stuck = 0;
    feed("9:5:7\r\n", 2300);
    assert(rtc_seconds == 9U * 3600U + 5U * 60U + 7U);
    feed("23:59:59\n", 2400);
    rtc_seconds = (rtc_seconds + 1) % 86400;
    assert(watch_rtc_get_time(&time) == HAL_OK && time.hours == 0 && time.minutes == 0 && time.seconds == 0);
    feed("01:02:03", UINT32_MAX - 100U);
    app_clock_service(99U);
    assert(app_clock_get_result() == APP_CLOCK_SYNCED && rtc_seconds == 3723);
    lse_ready = 0;
    assert(watch_rtc_init() == HAL_TIMEOUT && watch_rtc_get_time(&time) == HAL_ERROR);
    assert(!watch_rtc_is_synced());
    lse_ready = 1;
    assert(watch_rtc_init() == HAL_OK && watch_rtc_is_synced() && rtc_seconds == 3723);
    puts("PASS: LSE/RTC configuration, backup retention, shadow unlock, fragmented HH:MM:SS and legacy HH:MM, no-newline idle, ranges/noise/failures, midnight "
         "and tick wrap.");
    calls = set_calls;
    tick = UINT32_MAX - 1000U;
    lse_ready = 0;
    watch_rtc_init_begin();
    assert(watch_rtc_init_is_pending());
    tick += 4999U;
    assert(watch_rtc_init_service() == HAL_BUSY && watch_rtc_init_is_pending());
    ++tick;
    assert(watch_rtc_init_service() == HAL_TIMEOUT && !watch_rtc_init_is_pending());
    tick += 60000;
    assert(watch_rtc_init_service() == HAL_TIMEOUT && !watch_rtc_init_is_pending());
    assert(set_calls == calls && watch_rtc_get_time(&time) == HAL_ERROR);
    lse_ready = 1;
    assert(watch_rtc_init_service() == HAL_OK && !watch_rtc_init_is_pending());
    assert(watch_rtc_get_time(&time) == HAL_OK && time.hours == 1 && time.minutes == 2 && time.seconds == 3);
    assert(watch_rtc_is_synced() && rtc_seconds == 3723 && set_calls == calls);
    assert(watch_rtc_set_time(3, 2, 1) == 0 && rtc_seconds == 10921);
    calls = set_calls;
    set_sync_stuck = 1;
    watch_rtc_init_begin();
    assert(watch_rtc_init_service() == HAL_TIMEOUT && !watch_rtc_init_is_pending());
    assert(watch_rtc_init_service() == HAL_TIMEOUT && watch_rtc_get_time(&time) == HAL_ERROR);
    set_sync_stuck = 0;
    assert(watch_rtc_init_service() == HAL_OK && !watch_rtc_init_is_pending());
    assert(watch_rtc_is_synced() && rtc_seconds == 10921 && set_calls == calls);
    puts("PASS: staged LSE wait, late startup after timeout/tick wrap, automatic retry after shadow sync timeout and retained time.");
    set_init_stuck = 1;
    assert(watch_rtc_set_time(13, 24, 35) == 1);
    assert(watch_rtc_get_counter() == UINT32_MAX);
    set_init_stuck = 0;
    set_sync_stuck = 1;
    assert(watch_rtc_init_service() == HAL_TIMEOUT && !watch_rtc_init_is_pending());
    assert(watch_rtc_get_time(&time) == HAL_ERROR);
    set_sync_stuck = 0;
    assert(watch_rtc_init_service() == HAL_OK && watch_rtc_is_synced());
    assert(watch_rtc_get_time(&time) == HAL_OK && time.hours == 3 && time.minutes == 2 && time.seconds == 1);
    assert(watch_rtc_get_counter() != UINT32_MAX && rtc_write_protected);

    set_sync_stuck = 1;
    assert(watch_rtc_set_time(13, 24, 35) == 1 && watch_rtc_get_counter() == UINT32_MAX);
    set_sync_stuck = 0;
    assert(watch_rtc_init_service() == HAL_OK && watch_rtc_is_synced());
    assert(watch_rtc_get_time(&time) == HAL_OK && time.hours == 13 && time.minutes == 24 && time.seconds == 35);
    assert(watch_rtc_get_counter() != UINT32_MAX && rtc_write_protected);
    puts("PASS: runtime calibration timeouts recover calendar and tickless reads through the normal RTC service.");
    bounded_set_time_tests();
    {
        uint16_t day;
        calendar = (RTC_DateTypeDef){.Year = 24, .Month = 2, .Date = 28, .WeekDay = 3};
        rtc_seconds = 23 * 3600 + 59 * 60;
        assert(watch_rtc_get_day_key(&day) == 0 && day == 8825);
        feed("00:01:00\n", 3000);
        assert(app_clock_get_result() == APP_CLOCK_SYNCED && rtc_seconds == 60);
        assert(watch_rtc_get_day_key(&day) == 0 && day == 8826);
        assert(calendar.Date == 29 && calendar.WeekDay == 4 && (RTC->CR & RTC_CR_BYPSHAD) == 0);
        feed("23:59:50\n", 3100);
        assert(watch_rtc_get_day_key(&day) == 0 && day == 8825);
        assert(calendar.Date == 28 && calendar.WeekDay == 3);
        feed("00:00:01\n", 3200);
        assert(watch_rtc_get_day_key(&day) == 0 && day == 8826);

        calendar = (RTC_DateTypeDef){.Year = 24, .Month = 12, .Date = 31, .WeekDay = 2};
        rtc_seconds = 23 * 3600 + 59 * 60;
        feed("00:02\n", 3300);
        assert(calendar.Year == 25 && calendar.Month == 1 && calendar.Date == 1 && calendar.WeekDay == 3);
        feed("23:59\n", 3400);
        assert(calendar.Year == 24 && calendar.Month == 12 && calendar.Date == 31 && calendar.WeekDay == 2);
        feed("00:05\n", 3500);
        assert(calendar.Year == 24 && calendar.Month == 12 && calendar.Date == 31 && calendar.WeekDay == 2);
        puts("PASS: phone time frames correct both midnight directions, including leap day and year rollover.");
    }
    if (argc > 1)
    {
        char frames[128];
        app_weather_struct weather;
        FILE *file = fopen(argv[1], "rb");
        size_t length;
        assert(file != NULL);
        length = fread(frames, 1, sizeof(frames), file);
        fclose(file);
        app_clock_receive((const uint8_t *)frames, (uint16_t)length, 1000);
        app_weather_receive((const uint8_t *)frames, (uint16_t)length, 1000);
        app_weather_get_snapshot(&weather);
        assert(rtc_seconds == 14U * 3600U + 35U * 60U + 47U && app_clock_get_result() == APP_CLOCK_SYNCED);
        assert(weather.valid && weather.code == 3 && weather.temperature_x10 == -53 && weather.humidity_rh == 81);
        puts("PASS: real Java-generated phone frames -> C clock/weather parsers -> RTC and weather snapshot.");
    }
    return 0;
}
