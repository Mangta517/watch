#include "watch_rtc.h"
#include <stddef.h>

#define WATCH_RTC_INITIALIZED 0x52544330
#define WATCH_RTC_SYNCED      0x52544331
#define WATCH_RTC_MIDNIGHT_WINDOW_MIN 5

static const uint16_t rtc_days_before_month[] = {0, 31, 59, 90, 120, 151, 181, 212, 243, 273, 304, 334, 365};

static RTC_HandleTypeDef watch_rtc;
static uint8_t rtc_ready;
static uint8_t rtc_configured;
static uint32_t rtc_start_ms;
static uint8_t rtc_init_active;
static HAL_StatusTypeDef rtc_start_status = HAL_ERROR;

/* RTC异步标志按DWT限1ms并用次数兜底；IDLE屏蔽中断时不依赖HAL tick。 */
static uint8_t watch_rtc_wait_flag(uint32_t flag)
{
    /* started 记录开始等待时的 DWT 周期计数；remaining 为兜底循环次数 */
    uint32_t started, remaining = SystemCoreClock / 1000;

    /* 使能 DWT 跟踪单元，否则 CYCCNT 不会计数 */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    /* 启动周期计数器，用它在屏蔽中断时也能计量约 1ms 的等待上限 */
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    /* 记下起点周期数，后面用差值判断是否已过 1ms */
    started = DWT->CYCCNT;
    /* 轮询等待 RTC 的指定标志置位 */
    while ((RTC->ISR & flag) == 0)
    {
        /* LSE 停振、已等满约 1ms 周期或兜底次数耗尽，都立即返回失败 */
        if (__HAL_RCC_GET_FLAG(RCC_FLAG_LSERDY) == 0 ||
            (uint32_t)(DWT->CYCCNT - started) >= SystemCoreClock / 1000 || remaining == 0)
        {
            /* 返回 1 表示标志未在限时内等到 */
            return 1;
        }
        /* 递减兜底计数，防止 DWT 异常时死等 */
        --remaining;
        /* 空操作占一个周期，避免循环过紧 */
        __NOP();
    }
    /* 标志已置位；若 LSE 已停振仍返回失败，否则返回 0 表示成功 */
    return __HAL_RCC_GET_FLAG(RCC_FLAG_LSERDY) == 0;
}

void watch_rtc_init_begin(void)
{
    /* 清除就绪标志，初始化完成前不对外提供时间 */
    rtc_ready = 0;
    /* 清除已配置标志，等待 watch_rtc_init 成功后重新置位 */
    rtc_configured = 0;
    /* 打开 PWR 时钟，备份域访问需要它 */
    __HAL_RCC_PWR_CLK_ENABLE();
    /* 解除备份域写保护，才能配置 RTC 和备份寄存器 */
    HAL_PWR_EnableBkUpAccess();
    /* 只有旧镜像使用其他时钟源时才复位备份域，同源升级保留日历。 */
    uint32_t source = __HAL_RCC_GET_RTC_SOURCE();
    if (source != 0 && source != RCC_RTCCLKSOURCE_LSE)
    {
        __HAL_RCC_BACKUPRESET_FORCE();
        __HAL_RCC_BACKUPRESET_RELEASE();
    }
    __HAL_RCC_LSE_CONFIG(RCC_LSE_ON);
    __HAL_RCC_RTC_CONFIG(RCC_RTCCLKSOURCE_LSE);
    /* 记录启动时刻，供 watch_rtc_init_service 计算 5s 超时 */
    rtc_start_ms = HAL_GetTick();
    /* 标记启动流程尚未完成，后续由 service 逐拍推进 */
    rtc_init_active = 1;
    /* 初始状态设为 BUSY，表示正在等待 LSE 起振 */
    rtc_start_status = HAL_BUSY;
}

HAL_StatusTypeDef watch_rtc_init_service(void)
{
    if (rtc_init_active == 0)
    {
        if (rtc_configured == 0 || rtc_ready != 0)
        {
            return rtc_start_status;
        }
        /* 运行期同步超时后，沿用有界初始化重试，保留日历和备份标记。 */
        rtc_init_active = 1;
        rtc_start_status = HAL_TIMEOUT;
    }
    /* LSE就绪后尝试配置；INITF或RSF超时后由LVGL按正常节拍重试。 */
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_LSERDY) != 0)
    {
        rtc_start_status = watch_rtc_init();
        rtc_init_active = rtc_start_status == HAL_TIMEOUT;
    }
    /* LSE 尚未就绪，检查是否已超过 5s 启动超时 */
    else if (rtc_start_status == HAL_BUSY && (uint32_t)(HAL_GetTick() - rtc_start_ms) >= LSE_STARTUP_TIMEOUT)
    {
        /* 启动阶段结束，保持LSE开启，后续发现起振时仍配置RTC。 */
        rtc_start_status = HAL_TIMEOUT;
    }
    /* 返回当前启动状态：BUSY 表示仍在等 LSE */
    return rtc_start_status;
}

uint8_t watch_rtc_init_is_pending(void)
{
    /* 只有首次起振等待计入启动阶段，各类超时后恢复正常任务节拍。 */
    return rtc_init_active != 0 && rtc_start_status == HAL_BUSY;
}

HAL_StatusTypeDef watch_rtc_init(void)
{
    uint32_t marker;
    uint8_t fresh, failed = 0;

    rtc_ready = 0;
    rtc_configured = 0;
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_LSERDY) == 0)
    {
        return HAL_TIMEOUT;
    }
    if (__HAL_RCC_GET_RTC_SOURCE() != RCC_RTCCLKSOURCE_LSE)
    {
        return HAL_ERROR;
    }
    __HAL_RCC_RTC_ENABLE();
    watch_rtc.Instance = RTC;
    watch_rtc.State = HAL_RTC_STATE_BUSY;
    marker = HAL_RTCEx_BKUPRead(&watch_rtc, RTC_BKP_DR0);
    fresh = marker != WATCH_RTC_INITIALIZED && marker != WATCH_RTC_SYNCED;
    __HAL_RTC_WRITEPROTECTION_DISABLE(&watch_rtc);
    if (fresh != 0 || RTC->PRER != WATCH_RTC_SUBSECOND_HZ - 1 ||
        (RTC->CR & (RTC_CR_FMT | RTC_CR_BYPSHAD | RTC_CR_OSEL)) != 0)
    {
        RTC->ISR |= RTC_ISR_INIT;
        failed = watch_rtc_wait_flag(RTC_ISR_INITF);
        if (failed == 0)
        {
            RTC->CR &= ~(RTC_CR_FMT | RTC_CR_BYPSHAD | RTC_CR_OSEL);
            /* RM0383要求先写同步分频，再单独写异步分频。 */
            RTC->PRER = (RTC->PRER & RTC_PRER_PREDIV_A) | (WATCH_RTC_SUBSECOND_HZ - 1);
            RTC->PRER &= ~RTC_PRER_PREDIV_A;
            if (fresh != 0)
            {
                RTC->TR = 0;
                RTC->DR = (RTC_WEEKDAY_SATURDAY << RTC_DR_WDU_Pos) | (1U << RTC_DR_MU_Pos) | 1U;
                RTC->CR &= ~RTC_CR_BKP;
            }
        }
        RTC->ISR &= ~RTC_ISR_INIT;
    }
    if (failed == 0)
    {
        RTC->ISR = RTC_RSF_MASK & RTC_ISR_RESERVED_MASK;
        failed = watch_rtc_wait_flag(RTC_ISR_RSF);
    }
    __HAL_RTC_WRITEPROTECTION_ENABLE(&watch_rtc);
    if (failed != 0)
    {
        watch_rtc.State = HAL_RTC_STATE_ERROR;
        return HAL_TIMEOUT;
    }
    if (fresh != 0)
    {
        HAL_RTCEx_BKUPWrite(&watch_rtc, RTC_BKP_DR0, WATCH_RTC_INITIALIZED);
    }
    watch_rtc.State = HAL_RTC_STATE_READY;
    rtc_configured = 1;
    rtc_ready = 1;
    return HAL_OK;
}

/* ES0287：SSR/TR/DR可能未被正确锁存，重读SSR验证并再读DR释放锁存。 */
static HAL_StatusTypeDef watch_rtc_read_calendar(RTC_TimeTypeDef *time, RTC_DateTypeDef *date)
{
    for (uint8_t attempt = 0; attempt < 3; ++attempt)
    {
        HAL_StatusTypeDef status = HAL_RTC_GetTime(&watch_rtc, time, RTC_FORMAT_BIN);
        if (status != HAL_OK)
        {
            return status;
        }
        status = HAL_RTC_GetDate(&watch_rtc, date, RTC_FORMAT_BIN);
        if (status != HAL_OK)
        {
            return status;
        }
        uint32_t second_ssr = RTC->SSR;
        (void)RTC->DR;
        if (time->SubSeconds == second_ssr && __HAL_RCC_GET_FLAG(RCC_FLAG_LSERDY) != 0)
        {
            return HAL_OK;
        }
    }
    return HAL_ERROR;
}

static uint8_t watch_rtc_month_length(uint8_t year, uint8_t month)
{
    /* RTC覆盖2000..2099，2000年为闰年。 */
    return rtc_days_before_month[month] - rtc_days_before_month[month - 1] + (month == 2 && year % 4 == 0);
}

static uint8_t watch_rtc_valid_date(const RTC_DateTypeDef *date)
{
    return date->Year <= 99 && date->Month >= 1 && date->Month <= 12 &&
           date->Date >= 1 && date->Date <= watch_rtc_month_length(date->Year, date->Month);
}

/* 旧手机只发时分秒。只在午夜两侧的短窗口内推断一天的偏移。 */
static void watch_rtc_correct_midnight(uint8_t hours, uint8_t minutes)
{
    RTC_TimeTypeDef previous;
    RTC_DateTypeDef date;
    uint32_t control;
    uint8_t new_day = hours == 0 && minutes < WATCH_RTC_MIDNIGHT_WINDOW_MIN;
    uint8_t old_day = hours == 23 && minutes >= 60 - WATCH_RTC_MIDNIGHT_WINDOW_MIN;

    if ((!new_day && !old_day) || HAL_RTCEx_BKUPRead(&watch_rtc, RTC_BKP_DR0) != WATCH_RTC_SYNCED)
    {
        return;
    }
    /* INITF已停止日历计数，直读当前值，避免使用午夜前的影子快照。 */
    control = RTC->CR;
    RTC->CR = control | RTC_CR_BYPSHAD;
    HAL_StatusTypeDef status = HAL_RTC_GetTime(&watch_rtc, &previous, RTC_FORMAT_BIN);
    HAL_StatusTypeDef date_status = HAL_RTC_GetDate(&watch_rtc, &date, RTC_FORMAT_BIN);
    RTC->CR = control;
    if (status != HAL_OK || date_status != HAL_OK || !watch_rtc_valid_date(&date) || date.WeekDay < 1 || date.WeekDay > 7)
    {
        return;
    }
    if (new_day && previous.Hours == 23 && previous.Minutes >= 60 - WATCH_RTC_MIDNIGHT_WINDOW_MIN)
    {
        if (++date.Date > watch_rtc_month_length(date.Year, date.Month))
        {
            date.Date = 1;
            if (++date.Month > 12)
            {
                date.Month = 1;
                date.Year = (date.Year + 1) % 100;
            }
        }
        date.WeekDay = date.WeekDay % 7 + 1;
    }
    else if (old_day && previous.Hours == 0 && previous.Minutes < WATCH_RTC_MIDNIGHT_WINDOW_MIN)
    {
        if (date.Year == 0 && date.Month == 1 && date.Date == 1)
        {
            return; /* 冷启动日历没有前一天。 */
        }
        if (--date.Date == 0)
        {
            if (--date.Month == 0)
            {
                date.Month = 12;
                --date.Year;
            }
            date.Date = watch_rtc_month_length(date.Year, date.Month);
        }
        date.WeekDay = (date.WeekDay + 5) % 7 + 1;
    }
    else
    {
        return;
    }
    RTC->DR = ((uint32_t)(date.Year / 10) << 20) | ((uint32_t)(date.Year % 10) << 16) |
              ((uint32_t)date.WeekDay << RTC_DR_WDU_Pos) | ((uint32_t)(date.Month / 10) << 12) |
              ((uint32_t)(date.Month % 10) << RTC_DR_MU_Pos) | ((uint32_t)(date.Date / 10) << 4) | (date.Date % 10);
}

uint8_t watch_rtc_set_time(uint8_t hours, uint8_t minutes, uint8_t seconds)
{
    /* time_bcd 按 RTC_TR 的 BCD 字段排布拼出的 32bit 时间寄存器值 */
    uint32_t time_bcd;
    /* result 记录各等待步骤的结果：0=成功，1=超时或失败 */
    uint8_t result;
    /* RTC 未配置、LSE 停振或任一时间字段越界时，拒绝校时并返回 1 */
    if (rtc_configured == 0 || __HAL_RCC_GET_FLAG(RCC_FLAG_LSERDY) == 0 || hours > 23 || minutes > 59 || seconds > 59)
    {
        return 1;
    }
    /* 十位放到对应 BCD 字段高位，个位放到低位：小时<<20、分<<12、秒<<4 */
    time_bcd = ((uint32_t)(hours / 10) << 20) | ((uint32_t)(hours % 10) << 16) |
               ((uint32_t)(minutes / 10) << 12) | ((uint32_t)(minutes % 10) << 8) |
               ((uint32_t)(seconds / 10) << 4) | (uint32_t)(seconds % 10);
    /* 将HAL句柄状态记为BUSY；校时由LVGL任务独占。 */
    watch_rtc.State = HAL_RTC_STATE_BUSY;
    /* 撤销就绪标志，校时完成前不对外提供时间 */
    rtc_ready = 0;
    /* 改 RTC 寄存器前关闭写保护 */
    __HAL_RTC_WRITEPROTECTION_DISABLE(&watch_rtc);
    /* 校时由LVGL独占；避免HAL的1s INITF/RSF等待跨过外部看门狗期限。 */
    RTC->ISR |= RTC_ISR_INIT;
    /* 等待 INITF：置位表示已进入初始化模式，日历计数暂停 */
    result = watch_rtc_wait_flag(RTC_ISR_INITF);
    /* 进入初始化模式成功才写入新的时间值 */
    if (result == 0)
    {
        watch_rtc_correct_midnight(hours, minutes);
        /* 直接写 TR 寄存器，time_bcd 已按 BCD 字段排好 */
        RTC->TR = time_bcd;
        /* 清 BKP 位，与 HAL 的 StoreOperation=RESET 语义一致 */
        RTC->CR &= ~RTC_CR_BKP;
    }
    /* 无论写入是否成功都退出初始化模式，让日历恢复计数 */
    RTC->ISR &= ~RTC_ISR_INIT;
    /* 非旁路影子模式时，需清 RSF 再等其置位，确保读到新时间 */
    if (result == 0 && (RTC->CR & RTC_CR_BYPSHAD) == 0)
    {
        /* 先清 RSF，触发一次影子寄存器重新装载 */
        RTC->ISR = RTC_RSF_MASK & RTC_ISR_RESERVED_MASK;
        /* 等待 RSF 重新置位，表示日历已同步到影子寄存器 */
        result = watch_rtc_wait_flag(RTC_ISR_RSF);
    }
    /* 写入和同步都成功且 LSE 仍在振荡，才恢复就绪状态 */
    if (result == 0 && __HAL_RCC_GET_FLAG(RCC_FLAG_LSERDY) != 0)
    {
        /* HAL 句柄恢复 READY，允许后续 HAL RTC 调用 */
        watch_rtc.State = HAL_RTC_STATE_READY;
        /* 重新发布就绪标志，上层可以读取时间 */
        rtc_ready = 1;
        /* 记录“已校时”标记，重启后据此判断时间是否可信 */
        HAL_RTCEx_BKUPWrite(&watch_rtc, RTC_BKP_DR0, WATCH_RTC_SYNCED);
    }
    else
    {
        /* 任一步失败或 LSE 停振：句柄置错误态，返回 1 表示校时失败 */
        watch_rtc.State = HAL_RTC_STATE_ERROR;
        /* 统一返回 1，调用方无需区分具体失败原因 */
        result = 1;
    }
    /* 校时流程结束，恢复 RTC 寄存器写保护 */
    __HAL_RTC_WRITEPROTECTION_ENABLE(&watch_rtc);
    /* 返回 0 表示校时成功，1 表示失败 */
    return result;
}

HAL_StatusTypeDef watch_rtc_get_time(watch_time_struct *time)
{
    /* rtc_time 接收 HAL 读出的时/分/秒及亚秒字段 */
    RTC_TimeTypeDef rtc_time = {0};
    /* date 接收日期，读取它才能释放影子寄存器锁存 */
    RTC_DateTypeDef date = {0};
    /* status 接收 HAL 调用的返回状态 */
    HAL_StatusTypeDef status;
    /* HAL读取寄存器不会检查LSE，停振时不得把冻结的时间当作有效值。 */
    if (!rtc_ready || time == NULL || __HAL_RCC_GET_FLAG(RCC_FLAG_LSERDY) == 0)
    {
        return HAL_ERROR;
    }
    status = watch_rtc_read_calendar(&rtc_time, &date);
    if (status != HAL_OK)
    {
        return status;
    }
    /* 把 HAL 转好的小时值（二进制，0~23）复制到调用方结构体 */
    time->hours = rtc_time.Hours;
    /* 复制分钟字段 */
    time->minutes = rtc_time.Minutes;
    /* 复制秒字段 */
    time->seconds = rtc_time.Seconds;
    /* 返回 HAL_OK 表示本次时间快照有效 */
    return HAL_OK;
}

uint8_t watch_rtc_is_synced(void)
{
    /* RTC 就绪且备份标记为“已校时”才返回 1，否则返回 0 */
    return rtc_ready && HAL_RTCEx_BKUPRead(&watch_rtc, RTC_BKP_DR0) == WATCH_RTC_SYNCED;
}

uint8_t watch_rtc_get_day_key(uint16_t *day_key)
{
    RTC_TimeTypeDef time = {0};
    RTC_DateTypeDef date = {0};
    uint16_t days;
    if (day_key == NULL || watch_rtc_is_synced() == 0 || __HAL_RCC_GET_FLAG(RCC_FLAG_LSERDY) == 0)
    {
        return 1;
    }
    if (watch_rtc_read_calendar(&time, &date) != HAL_OK)
    {
        return 1;
    }
    if (!watch_rtc_valid_date(&date) || time.Hours > 23 || time.Minutes > 59 || time.Seconds > 59)
    {
        return 1;
    }
    days = date.Year * 365 + (date.Year + 3) / 4 + rtc_days_before_month[date.Month - 1] + date.Date;
    if (date.Month > 2 && date.Year % 4 == 0)
    {
        ++days;
    }
    *day_key = days;
    return 0;
}

void watch_rtc_get_status(watch_rtc_status_struct *status)
{
    /* 时间字段先清零，读取失败时保持 0 而不是残留随机值 */
    status->time.hours = 0;
    /* 分钟同样先清零 */
    status->time.minutes = 0;
    /* 秒同样先清零 */
    status->time.seconds = 0;
    /* 直接读备份寄存器 DR0，得到当前初始化/校时标记 */
    status->marker = RTC->BKP0R;
    /* 复制软件就绪标志，供上层判断能否取时间 */
    status->ready = rtc_ready;
    /* 查询 LSE 就绪位，1 表示 32768Hz 时钟在振荡 */
    status->lse_ready = __HAL_RCC_GET_FLAG(RCC_FLAG_LSERDY) != 0;
    /* 就绪且标记为“已校时”才算时间可信 */
    status->synced = rtc_ready && status->marker == WATCH_RTC_SYNCED;
    /* 最后尝试读一次时间，结果状态一并写入，失败时 time 字段保持 0 */
    status->read_status = watch_rtc_get_time(&status->time);
}

/* 由一致的日历快照合成一分钟内的递增32768Hz计数。 */
static uint32_t watch_rtc_read_counter(void)
{
    /* time 接收 HAL 读出的时间与亚秒计数 */
    RTC_TimeTypeDef time = {0};
    /* date 接收日期，仅用于释放影子寄存器锁存 */
    RTC_DateTypeDef date = {0};
    /* 返回一分钟内的递增计数；SubSeconds 是递减值，需换算成本秒已过计数。 */
    uint32_t counter;
    /* RTC 未就绪或 LSE 停振时无法给出有效计数，返回 UINT32_MAX */
    if (rtc_ready == 0 || __HAL_RCC_GET_FLAG(RCC_FLAG_LSERDY) == 0)
    {
        return UINT32_MAX;
    }
    if (watch_rtc_read_calendar(&time, &date) != HAL_OK || time.SubSeconds >= WATCH_RTC_SUBSECOND_HZ)
    {
        return UINT32_MAX;
    }
    /* 秒字段超出日历范围说明快照不可信，不能参与跨秒/跨分差值。 */
    if (time.Seconds >= 60)
    {
        return UINT32_MAX;
    }
    /* 秒×32768 得到整秒计数，再加本秒已经过的亚秒计数，得到0~一分钟模数内的递增相位。 */
    counter = (uint32_t)time.Seconds * WATCH_RTC_SUBSECOND_HZ + (WATCH_RTC_SUBSECOND_HZ - 1 - time.SubSeconds);
    /* 返回值始终小于WATCH_RTC_COUNTER_MOD。 */
    return counter;
}

uint32_t watch_rtc_get_counter(void)
{
    /* 一分钟内递增计数：跨秒、跨分和午夜由调用方按WATCH_RTC_COUNTER_MOD取模。 */
    return watch_rtc_read_counter();
}

uint32_t watch_rtc_get_subsecond(void)
{
    if (rtc_ready == 0 || __HAL_RCC_GET_FLAG(RCC_FLAG_LSERDY) == 0)
    {
        return UINT32_MAX;
    }

    /* 只用SSR补时，避免跨秒时日历秒与亚秒影子不同步。 */
    for (uint8_t attempt = 0; attempt < 3; ++attempt)
    {
        uint32_t first = RTC->SSR;
        (void)RTC->DR; /* 释放SSR读取后的日历锁存。 */
        uint32_t second = RTC->SSR;
        (void)RTC->DR;
        if (first == second && second < WATCH_RTC_SUBSECOND_HZ && __HAL_RCC_GET_FLAG(RCC_FLAG_LSERDY) != 0)
        {
            return WATCH_RTC_SUBSECOND_HZ - 1 - second;
        }
    }
    return UINT32_MAX;
}

uint8_t watch_rtc_start_wakeup(uint32_t subsecond_counts)
{
    /* WUT 计数以 16 个 RTC 时钟为一档，先把亚秒计数换算成档数 */
    uint32_t wakeup_cycles = subsecond_counts / 16;

    /* RTC 未就绪、LSE 停振或档数不在本函数允许的 2~65536 范围时返回 1 */
    if (rtc_ready == 0 || __HAL_RCC_GET_FLAG(RCC_FLAG_LSERDY) == 0 || wakeup_cycles < 2 || wakeup_cycles > 65536)
    {
        return 1;
    }
    /* 先停掉可能仍在运行的唤醒定时器并清标志，避免旧配置干扰 */
    watch_rtc_stop_wakeup();
    /* 等 WUTWF 置位，表示唤醒定时器寄存器可写 */
    if (watch_rtc_wait_flag(RTC_ISR_WUTWF) != 0)
    {
        return 1;
    }
    /* 设置 RTC 唤醒中断优先级为最低（15），不抢占其他中断 */
    HAL_NVIC_SetPriority(RTC_WKUP_IRQn, 15, 0);
    /* 使能 RTC 唤醒中断，允许定时器到期后进入 ISR */
    HAL_NVIC_EnableIRQ(RTC_WKUP_IRQn);
    /* WUT周期为(WUTR+1)*16/LSE；再提前一档，留出同步和唤醒开销。 */
    if (HAL_RTCEx_SetWakeUpTimer_IT(&watch_rtc, wakeup_cycles - 2, RTC_WAKEUPCLOCK_RTCCLK_DIV16) != HAL_OK)
    {
        /* 启动失败时撤销刚配置的定时器和中断，避免留下半配置状态 */
        watch_rtc_stop_wakeup();
        /* 返回 1 表示唤醒定时器未启动成功 */
        return 1;
    }
    /* 返回 0 表示唤醒定时器已按目标时间启动 */
    return 0;
}

void watch_rtc_stop_wakeup(void)
{
    /* 修改 CR 前关闭 RTC 寄存器写保护 */
    __HAL_RTC_WRITEPROTECTION_DISABLE(&watch_rtc);
    /* 同时关掉唤醒定时器使能位和中断使能位：停止计数且不再产生 WUT 中断 */
    RTC->CR &= ~(RTC_CR_WUTE | RTC_CR_WUTIE);
    /* 清唤醒定时器标志，防止旧的到期标志残留 */
    __HAL_RTC_WAKEUPTIMER_CLEAR_FLAG(&watch_rtc, RTC_FLAG_WUTF);
    /* 恢复 RTC 寄存器写保护 */
    __HAL_RTC_WRITEPROTECTION_ENABLE(&watch_rtc);
    /* 关闭 RTC 唤醒的 EXTI 中断线，避免从 EXTI 侧再次触发 */
    __HAL_RTC_WAKEUPTIMER_EXTI_DISABLE_IT();
    /* 清 EXTI 挂起标志 */
    __HAL_RTC_WAKEUPTIMER_EXTI_CLEAR_FLAG();
    /* 清 NVIC 中可能已挂起的 RTC 唤醒中断 */
    HAL_NVIC_ClearPendingIRQ(RTC_WKUP_IRQn);
}

uint8_t watch_rtc_sync_after_stop(void)
{
    /* result 保存等待影子寄存器同步的结果：0=成功，1=超时 */
    uint8_t result;

    /* 清 RSF 前需要能写 RTC 寄存器，先关写保护 */
    __HAL_RTC_WRITEPROTECTION_DISABLE(&watch_rtc);
    /* STOP期间影子寄存器冻结，醒后必须重新同步才能用于补时。 */
    RTC->ISR = RTC_RSF_MASK & RTC_ISR_RESERVED_MASK;
    /* 等待 RSF 重新置位，表示日历已重新装载到影子寄存器 */
    result = watch_rtc_wait_flag(RTC_ISR_RSF);
    /* 同步操作结束，恢复写保护 */
    __HAL_RTC_WRITEPROTECTION_ENABLE(&watch_rtc);
    /* 同步失败说明时间快照不可信，撤销就绪标志 */
    if (result != 0)
    {
        rtc_ready = 0;
    }
    /* 返回 0 表示同步成功，1 表示超时或 LSE 异常 */
    return result;
}
