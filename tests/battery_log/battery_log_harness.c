#include "app_battery_log.h"
#include "app_battery_log_ble.h"
#include "app_reset_ble.h"
#include "app_clock.h"
#include "app_weather.h"
#include "app_heart.h"
#include "watch_rtc.h"
#include "app_battery.h"
#include "int_battery_log.h"
#include "semphr.h"
#include "kt6368a.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <setjmp.h>
#include <windows.h>

Host_PVD_TypeDef host_pvd;

FLASH_TypeDef host_flash;
Host_Erase_Type host_erase_cycles, host_erase_gpio;
uint32_t SystemCoreClock = 84000000;
USART_TypeDef host_log_uart;
static unsigned flash_poll_count, polled_bytes;
static uint8_t receive_during_flash;
static uint8_t mutex_locked, allocation_failed, flash_locked = 1, irq_mask;
static uint8_t tps_enabled, erase_failed, unlock_failed, corrupt_write;
static int program_remaining = -1;
static unsigned programs, erases, cache_resets;
static unsigned watchdog_feeds, reset_prepares;
static app_battery_struct battery = {3900, 0, HAL_OK, 1, 70};
static jmp_buf reset_target;
static uint8_t reset_expected;
static uint8_t tx_active, tx_done, tx_busy;
static HAL_StatusTypeDef tx_start = HAL_OK, tx_result = HAL_OK;
static const uint8_t *tx_buffer;
static uint16_t tx_size;
static char tx_copy[128], output[32768];
static uint32_t tick;
static unsigned tx_count;
static app_reset_info_struct reset_info;
static uint8_t erase_reported;

void app_reset_capture_stop(uint32_t kind, uint32_t pc, uint32_t task_tag)
{
    assert(kind == APP_RESET_ERROR_HANDLER && pc == 0 && task_tag == 0x53415245);
    erase_reported = 1;
}

void app_reset_get_info(app_reset_info_struct *info)
{
    *info = reset_info;
}
void watch_rtc_get_status(watch_rtc_status_struct *value)
{
    memset(value, 0, sizeof(*value));
}
void app_weather_get_snapshot(app_weather_struct *value)
{
    memset(value, 0, sizeof(*value));
}
void app_heart_get_snapshot(app_heart_struct *heart)
{
    *heart = (app_heart_struct){0};
}
app_clock_result app_clock_get_result(void)
{
    return APP_CLOCK_NONE;
}
uint32_t app_clock_get_received_count(void)
{
    return 0;
}

SemaphoreHandle_t xSemaphoreCreateMutex(void)
{
    if (allocation_failed != 0)
    {
        return NULL;
    }
    return &mutex_locked;
}
int xSemaphoreTake(SemaphoreHandle_t mutex, TickType_t wait)
{
    (void)wait;
    assert(mutex == &mutex_locked);
    if (mutex_locked != 0)
    {
        return 0;
    }
    mutex_locked = 1;
    return 1;
}
int xSemaphoreGive(SemaphoreHandle_t mutex)
{
    assert(mutex == &mutex_locked && mutex_locked != 0);
    mutex_locked = 0;
    return 1;
}
void app_battery_get_snapshot(app_battery_struct *snapshot)
{
    *snapshot = battery;
}
uint32_t __get_PRIMASK(void)
{
    return irq_mask;
}
void __disable_irq(void)
{
    irq_mask = 1;
}
void __set_PRIMASK(uint32_t mask)
{
    irq_mask = (uint8_t)mask;
}
void host_cache_reset(void)
{
    assert((FLASH->ACR & FLASH_ACR_DCEN) == 0);
    ++cache_resets;
}
void app_task_prepare_reset(void)
{
    assert(mutex_locked && !irq_mask && erases == 0);
    ++reset_prepares;
}
void tps3823_enable(void)
{
    tps_enabled = 1;
}
void tps3823_feed(void)
{
    assert(tps_enabled && irq_mask);
    ++watchdog_feeds;
}
void NVIC_SystemReset(void)
{
    assert(reset_expected && tps_enabled && irq_mask);
    assert(flash_locked || erase_failed >= 2);
    longjmp(reset_target, 1);
}
HAL_StatusTypeDef HAL_FLASH_Unlock(void)
{
    if (unlock_failed != 0)
    {
        return HAL_ERROR;
    }
    flash_locked = 0;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_FLASH_Lock(void)
{
    flash_locked = 1;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_FLASH_Program(uint32_t type, uint32_t address, uint64_t value)
{
    uint16_t *dest = (uint16_t *)(uintptr_t)address;
    assert(irq_mask && mutex_locked && !flash_locked && type == FLASH_TYPEPROGRAM_HALFWORD);
    assert(address >= BATTERY_LOG_START_ADDR && address + 2U <= BATTERY_LOG_END_ADDR && (address & 1U) == 0);
    if (program_remaining == 0)
    {
        return HAL_ERROR;
    }
    if (program_remaining > 0)
    {
        --program_remaining;
    }
    assert((*dest & value) == value);
    *dest = (uint16_t)value;
    if (corrupt_write != 0)
    {
        *dest ^= 1U;
    }
    ++programs;
    return HAL_OK;
}
uint8_t kt6368a_rx_is_enabled(void)
{
    assert(irq_mask != 0 && (FLASH->SR & FLASH_SR_BSY) == 0);
    return receive_during_flash;
}
void kt6368a_receive_polled(uint8_t byte, uint8_t errors)
{
    assert(irq_mask != 0 && errors == 0 && (FLASH->SR & FLASH_SR_BSY) == 0);
    assert(byte == (uint8_t)(polled_bytes % 3));
    ++polled_bytes;
}
void host_log_program(uint32_t address, uint16_t value)
{
    assert((FLASH->CR & (FLASH_CR_PSIZE | FLASH_CR_PG)) == (FLASH_PSIZE_HALF_WORD | FLASH_CR_PG));
    flash_poll_count = 0;
    if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, address, value) != HAL_OK)
    {
        FLASH->SR |= FLASH_FLAG_PGSERR;
    }
    FLASH->SR |= FLASH_SR_BSY;
}
uint32_t host_log_poll(void)
{
    assert(irq_mask != 0);
    if ((FLASH->CR & FLASH_CR_SER) != 0)
    {
        ++flash_poll_count;
        if (erase_failed != 3)
        {
            DWT->CYCCNT += SystemCoreClock / 10;
        }
        else if (flash_poll_count >= 10)
        {
            /* DWT故障时SRAM不再喂狗，模型模拟外部TPS3823到期。 */
            NVIC_SystemReset();
        }
        if (flash_poll_count > 1 && erase_failed != 3)
        {
            assert(WDI_GPIO_Port->BSRR == (uint32_t)WDI_Pin << 16);
        }
        if (erase_failed < 2 && flash_poll_count >= 4)
        {
            FLASH->SR &= ~FLASH_SR_BSY;
            if (erase_failed != 0)
            {
                FLASH->SR |= FLASH_FLAG_OPERR;
            }
            else
            {
                memset((void *)(uintptr_t)BATTERY_LOG_START_ADDR, 0xFF, BATTERY_LOG_END_ADDR - BATTERY_LOG_START_ADDR);
            }
        }
        return FLASH->SR;
    }
    host_log_uart.SR = 0;
    if (receive_during_flash != 0 && flash_poll_count < 3)
    {
        host_log_uart.SR = USART_SR_RXNE;
        host_log_uart.DR = flash_poll_count;
    }
    if (++flash_poll_count >= 4)
    {
        FLASH->SR &= ~FLASH_SR_BSY;
    }
    return FLASH->SR;
}

void host_log_erase_begin(void)
{
    assert(tps_enabled && irq_mask && !flash_locked);
    assert(watchdog_feeds != 0);
    assert((FLASH->CR & (FLASH_CR_SNB | FLASH_CR_PSIZE | FLASH_CR_SER | FLASH_CR_PG)) ==
           ((7 << FLASH_CR_SNB_Pos) | FLASH_PSIZE_WORD | FLASH_CR_SER));
    assert((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) != 0);
    ++erases;
    flash_poll_count = 0;
    FLASH->SR |= FLASH_SR_BSY;
}
uint8_t kt6368a_tx_is_busy(void)
{
    return tx_busy || tx_active;
}
HAL_StatusTypeDef kt6368a_write_async(const uint8_t *data, uint16_t size, uint32_t timeout_ms)
{
    assert(!tx_active && size < sizeof(tx_copy) && timeout_ms == 100);
    if (tx_start != HAL_OK)
    {
        return tx_start;
    }
    tx_buffer = data;
    tx_size = size;
    memcpy(tx_copy, data, size);
    tx_copy[size] = '\0';
    tx_active = 1;
    tx_done = 0;
    ++tx_count;
    return HAL_OK;
}
uint8_t kt6368a_take_tx_result(HAL_StatusTypeDef *result)
{
    assert(tx_active);
    assert(memcmp(tx_copy, tx_buffer, tx_size) == 0);
    if (tx_done == 0)
    {
        return 0;
    }
    *result = tx_result;
    tx_active = tx_done = 0;
    if (tx_result == HAL_OK)
    {
        assert(strlen(output) + tx_size < sizeof(output));
        strcat(output, tx_copy);
    }
    return 1;
}

static app_battery_log_status_struct status(void)
{
    app_battery_log_status_struct value;
    assert(app_battery_log_get_status(&value) == 0);
    return value;
}
static void command(const char *text)
{
    app_battery_log_ble_receive((const uint8_t *)text, (uint16_t)strlen(text), tick);
}
static void pump(unsigned steps)
{
    for (unsigned i = 0; i < steps; ++i)
    {
        tick += 100;
        if (tx_active != 0)
        {
            tx_done = 1;
        }
        app_battery_log_ble_service(1, tick);
    }
}
static void record_tests(void)
{
    app_battery_log_record_struct record;
    app_battery_log_init();
    assert(status().state == APP_BATTERY_LOG_READY && programs == 0 && erases == 0);
    app_battery_log_service(59);
    assert(programs == 0);
    battery.valid = 0;
    app_battery_log_service(60);
    assert(programs == 0);
    battery.valid = 1;
    app_battery_log_service(61);
    assert(status().samples == 1 && status().slots == 2 && programs == 8);
    assert(app_battery_log_read(0, 0, &record) == 0 && record.seconds == 1 && record.voltage_mv == UINT16_MAX);
    assert(app_battery_log_read(1, 1, &record) == 0 && record.seconds == 61 && record.voltage_mv == 3900);
    assert(app_battery_log_read(1, 2, &record) == 1);
    app_battery_log_service(119);
    assert(status().samples == 1);
    battery.voltage_mv = 3850;
    app_battery_log_service(240);
    assert(status().samples == 2 && status().slots == 3); /* 不补造缺失分钟。 */
    app_battery_log_init();
    assert(status().samples == 2 && programs == 12);
    app_battery_log_service(60);
    assert(app_battery_log_read(3, 0, &record) == 0 && record.seconds == 2 && record.voltage_mv == UINT16_MAX);
    assert(app_battery_log_read(4, 2, &record) == 0 && record.seconds == 60);
    assert(status().samples == 3 && erases == 0 && irq_mask == 0 && flash_locked);
    assert((FLASH->ACR & FLASH_ACR_DCEN) != 0 && cache_resets == 5);
    mutex_locked = 1;
    assert(app_battery_log_read(1, 1, &record) == 2);
    app_battery_log_service(120);
    mutex_locked = 0;
    assert(status().samples == 3);
    puts("PASS: minute cadence, filtered mV, invalid samples, no catch-up, reboot sessions, CRC context, mutex and cache.");
}
static void fault_tests(void)
{
    app_battery_log_record_struct record;
    app_battery_log_init();
    app_battery_log_service(60);
    for (int halfwords = 0; halfwords < 4; ++halfwords)
    {
        program_remaining = halfwords;
        app_battery_log_service(120 + (uint32_t)halfwords * 60);
        assert(status().state == APP_BATTERY_LOG_ERROR && flash_locked && !irq_mask);
        program_remaining = -1;
        app_battery_log_init();
        app_battery_log_service(60);
        assert(status().state == APP_BATTERY_LOG_READY);
    }
    *(uint8_t *)(uintptr_t)(BATTERY_LOG_START_ADDR + 8U + 4U) ^= 1U;
    app_battery_log_init();
    assert(app_battery_log_read(1, 1, &record) == 1);
    app_battery_log_service(60);
    assert(status().samples >= 1 && erases == 0);
    unlock_failed = 1;
    app_battery_log_service(120);
    assert(status().state == APP_BATTERY_LOG_ERROR && flash_locked && !irq_mask);
    unlock_failed = 0;
    app_battery_log_init();
    corrupt_write = 1;
    app_battery_log_service(60);
    assert(status().state == APP_BATTERY_LOG_ERROR && flash_locked);
    puts("PASS: torn writes at every halfword, CRC rejection, no overwrite, unlock/readback errors and reboot recovery.");
}
static void full_tests(void)
{
    app_battery_log_init();
    for (uint32_t minute = 1; minute < BATTERY_LOG_CAPACITY; ++minute)
    {
        app_battery_log_service(minute * 60);
    }
    assert(status().slots == BATTERY_LOG_CAPACITY && status().samples == BATTERY_LOG_CAPACITY - 1);
    assert(status().state == APP_BATTERY_LOG_FULL && erases == 0);
    unsigned before = programs;
    app_battery_log_service(BATTERY_LOG_CAPACITY * 60);
    app_battery_log_init();
    app_battery_log_service(60);
    assert(programs == before && status().state == APP_BATTERY_LOG_FULL);
    uint8_t data[8] = {0};
    assert(int_battery_log_write(BATTERY_LOG_LEGACY_CAPACITY, data) == 1);
    assert(int_battery_log_write(0, data) == 1);
    puts("PASS: 120 KiB battery capacity, stop without erase, reboot stays full, boundary and occupied-slot rejection.");
}
static void ble_tests(void)
{
    app_battery_log_init();
    app_battery_log_service(60);
    app_battery_log_service(120);
    command("BATLOG,RE");
    pump(1);
    assert(tx_count == 0);
    command("AD\r\n");
    tx_busy = 1;
    pump(2);
    assert(tx_count == 0);
    tx_busy = 0;
    pump(1);
    assert(tx_active);
    command("BATLOG,STATUS\n"); /* 在途缓冲保持不变；下一行优先处理状态。 */
    pump(4);
    assert(strstr(output, "BATLOG,STATUS,2,3,15360,1\r\n"));
    command("BATLOG,STEPS\n");
    pump(3);
    assert(strstr(output, "BATLOG,STEPS,0,1023\r\n"));
    output[0] = '\0';
    command("BATLOG,READ\n");
    pump(1);
    app_battery_log_service(180); /* BEGIN后的新点留给下一次READ。 */
    tx_done = 1;
    mutex_locked = 1;
    app_battery_log_ble_service(1, tick + 100);
    mutex_locked = 0;
    assert(!strstr(output, "BATLOG,DATA"));
    pump(15);
    assert(strstr(output, "BATLOG,BEGIN,2,3\r\n"));
    assert(strstr(output, "BATLOG,DATA,1,1,60,3900\r\n"));
    assert(strstr(output, "BATLOG,DATA,2,1,120,3900\r\n"));
    assert(strstr(output, "BATLOG,END,2\r\n"));
    assert(!strstr(output, "BATLOG,DATA,3,"));
    output[0] = '\0';
    command("BATLOG,READ\n");
    pump(1);
    app_battery_log_ble_reset();
    tx_done = 1;
    assert(app_battery_log_ble_service(0, tick + 100) == 0);
    assert(!tx_active);
    unsigned before = tx_count;
    command("BATLOG,CLE");
    tick += 1001;
    command("AR\n");
    command("XXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXBATLOG,CLEAR\n");
    const uint8_t binary[] = "BATLOG,CLEAR\0junk\n";
    app_battery_log_ble_receive(binary, sizeof(binary) - 1, tick);
    pump(3);
    assert(tx_count == before && erases == 0);
    tx_start = HAL_BUSY;
    command("BATLOG,STATUS\n");
    pump(2);
    assert(tx_count == before);
    tx_start = HAL_OK;
    pump(1);
    tx_result = HAL_TIMEOUT;
    pump(3);
    assert(!tx_active && tx_count == before + 1);
    tx_result = HAL_OK;
    command("BATLOG,STOP\n");
    pump(3);
    assert(strstr(output, "BATLOG,STOPPED\r\n"));
    puts("PASS: fragmented commands, framing/overflow/binary rejection, BUSY/timeout, stable async buffers, lock contention and complete export.");
}
static void clear_tests(void)
{
    app_battery_log_init();
    app_battery_log_service(60);
    command("BATLOG,CLEAR\n");
    pump(1);
    assert(tx_active && erases == 0 && !tps_enabled && reset_prepares == 0);
    tx_done = 1;
    tick += 100;
    app_battery_log_ble_service(1, tick);
    assert(strstr(output, "BATLOG,CLEARING_REBOOT") && erases == 0);
    app_battery_log_ble_reset();
    assert(app_battery_log_ble_service(0, tick + 299) != 0 && erases == 0);
    mutex_locked = 1;
    pump(4);
    assert(erases == 0);
    mutex_locked = 0;
    reset_expected = 1;
    if (setjmp(reset_target) == 0)
    {
        pump(1);
        assert(0);
    }
    assert(erases == 1 && reset_prepares == 1);
    assert(erase_reported == (erase_failed == 1));
    for (uint32_t address = 0x08000000; address < BATTERY_LOG_START_ADDR; ++address)
    {
        assert(*(const uint8_t *)(uintptr_t)address == 0x5A);
    }
    mutex_locked = irq_mask = 0;
    flash_locked = 1;
    FLASH->SR &= ~FLASH_SR_BSY;
    app_battery_log_init();
    if (erase_failed != 0)
    {
        assert(status().samples == 1);
    }
    else
    {
        assert(status().samples == 0 && status().slots == 0);
    }
    puts("PASS: clear preserves TPS3823, feeds from RAM with frozen HAL ticks, erases only sector 7 and resets on failure/permanent BSY.");
}
static void history_command(const char *text)
{
    app_reset_ble_receive((const uint8_t *)text, (uint16_t)strlen(text), tick);
}

static void history_pump(void)
{
    unsigned budget = 1024;
    while (budget != 0)
    {
        --budget;
        tick += 100;
        if (tx_active != 0)
        {
            tx_done = 1;
        }
        if (app_reset_ble_service(1, tick) == 0)
        {
            break;
        }
    }
    assert(budget != 0 && !tx_active);
}

static void set_reset_info(void)
{
    reset_info.reset_flags = 0x0E000000;
    reset_info.valid = 1;
    reset_info.kind = APP_RESET_HARDFAULT;
    reset_info.pc = 0x08012345;
    reset_info.lr = 0x08022223;
    reset_info.sp = 0x2001FFE0;
    reset_info.uptime_ms = 1234567;
    reset_info.last_feed_ms = 1234500;
    reset_info.max_feed_gap_ms = 221;
    reset_info.cfsr = 0x8200;
    reset_info.hfsr = 0x40000000;
}

static void reset_tests(void)
{
    app_reset_info_struct saved;
    app_battery_log_record_struct record;
    uint8_t original[16];
    uint8_t complete;
    app_battery_log_init();
    app_battery_log_service(60); /* 模拟旧版本留下的正常电压格式。 */
    memcpy(original, (const void *)(uintptr_t)BATTERY_LOG_START_ADDR, sizeof(original));
    set_reset_info();
    app_battery_log_init();
    app_battery_log_service(9);
    assert(status().slots == 2);
    battery.valid = 0;
    app_battery_log_service(10);
    assert(status().slots == 2);
    battery.valid = 1;
    battery.result = HAL_ERROR;
    app_battery_log_service(11);
    assert(status().slots == 2);
    battery.result = HAL_OK;
    mutex_locked = 1;
    app_battery_log_service(12);
    mutex_locked = 0;
    app_battery_log_service(13);
    assert(status().slots == 20 && status().samples == 1 && status().resets == 1);
    assert(memcmp(original, (const void *)(uintptr_t)BATTERY_LOG_START_ADDR, sizeof(original)) == 0);
    assert(app_battery_log_read_reset(3, 2, &saved, &complete) == 0 && complete && memcmp(&saved, &reset_info, sizeof(saved)) == 0);
    assert(app_battery_log_read_reset(3, 1, &saved, &complete) == 0 && !complete);
    assert(app_battery_log_read_reset(UINT32_MAX, 2, &saved, &complete) == 0 && !complete);
    mutex_locked = 1;
    assert(app_battery_log_read_reset(3, 2, &saved, &complete) == 1);
    mutex_locked = 0;
    unsigned before = programs;
    app_battery_log_service(14);
    assert(programs == before); /* 本次开机不重复保存。 */
    for (uint32_t i = 0; i < APP_BATTERY_LOG_RESET_SLOTS; ++i)
    {
        uint8_t *byte = (uint8_t *)(uintptr_t)(BATTERY_LOG_START_ADDR + (3 + i) * 8);
        *byte ^= 1;
        assert(app_battery_log_read_reset(3, 2, &saved, &complete) == 0 && !complete);
        *byte ^= 1;
    }
    app_battery_log_service(60);
    assert(status().samples == 2 && status().slots == 21);
    assert(app_battery_log_read(20, 2, &record) == 0 && record.voltage_mv == 3900);
    memset(&reset_info, 0, sizeof(reset_info)); /* 模拟备份域完全丢失。 */
    reset_info.reset_flags = 0x08000000;
    app_battery_log_init();
    assert(status().resets == 1 && status().samples == 2);
    app_battery_log_service(10);
    assert(status().resets == 2 && status().slots == 39);
    assert(app_battery_log_read_reset(22, 3, &saved, &complete) == 0 && complete && saved.valid == 0 && saved.reset_flags == 0x08000000);
    assert(app_battery_log_read_reset(3, 2, &saved, &complete) == 0 && complete && saved.pc == 0x08012345);

    command("BATLOG,READ\n");
    pump(10);
    assert(strstr(output, "BATLOG,BEGIN,2,39\r\n") && strstr(output, "BATLOG,END,2\r\n"));
    assert(strstr(output, "65280") == NULL);
    output[0] = '\0';
    history_command("RESET,HIS");
    assert(app_reset_ble_service(1, tick) == 0);
    history_command("TORY\r\n");
    mutex_locked = 1;
    assert(app_reset_ble_service(1, tick) == 1 && !tx_active);
    mutex_locked = 0;
    tx_start = HAL_BUSY;
    assert(app_reset_ble_service(1, tick) == 1 && !tx_active);
    tx_start = HAL_OK;
    history_pump();
    assert(strstr(output, "RESET,HISTORY,BEGIN,2,39,1\r\n"));
    assert(strstr(output, "RESET,HISTORY,ENTRY,SLOT,3,BOOT,2\r\n"));
    assert(strstr(output, "RESET,HISTORY,ENTRY,SLOT,22,BOOT,3\r\n"));
    assert(strstr(output, "PC,0x08012345") && strstr(output, "VALID,0,FLAGS,0x08000000,KIND,0"));
    assert(strstr(output, "RESET,HISTORY,END,2\r\n"));
    assert(erases == 0 && flash_locked && !irq_mask);
    puts("PASS: reset history preserves old voltage data, waits for valid startup voltage, saves once, survives backup loss, checks all CRCs and exports full scenes over BLE.");
}

static void reset_torn_tests(void)
{
    for (int halfwords = 0; halfwords < 72; ++halfwords)
    {
        memset((void *)(uintptr_t)BATTERY_LOG_START_ADDR, 0xFF, 0x20000);
        memset(&reset_info, 0, sizeof(reset_info));
        app_battery_log_init();
        app_battery_log_service(60);
        uint8_t original[16];
        memcpy(original, (const void *)(uintptr_t)BATTERY_LOG_START_ADDR, sizeof(original));
        set_reset_info();
        app_battery_log_init();
        program_remaining = halfwords;
        app_battery_log_service(10);
        assert(status().state == APP_BATTERY_LOG_ERROR && status().resets == 0);
        assert(memcmp(original, (const void *)(uintptr_t)BATTERY_LOG_START_ADDR, sizeof(original)) == 0);
        program_remaining = -1;
        app_battery_log_init();
        assert(status().resets == 0 && status().samples == 1);
        app_battery_log_service(10);
        assert(status().resets == 1 && status().state == APP_BATTERY_LOG_READY);
        app_battery_log_init();
        assert(status().resets == 1 && status().samples == 1 && erases == 0);
    }
    puts("PASS: power interruption at all 72 halfword boundaries rejects partial reset entries, preserves old data and resumes after reboot without erasing.");
}

static void reset_full_tests(void)
{
    app_battery_log_init();
    for (uint32_t minute = 1; minute < BATTERY_LOG_CAPACITY - 17; ++minute)
    {
        app_battery_log_service(minute * 60);
    }
    assert(status().slots == BATTERY_LOG_CAPACITY - 17);
    set_reset_info();
    app_battery_log_init();
    unsigned before = programs;
    app_battery_log_service(10);
    assert(status().state == APP_BATTERY_LOG_FULL && status().resets == 0 && programs == before && erases == 0);
    puts("PASS: insufficient space for a complete reset entry stops before programming and never erases existing records.");
}

static void reset_history_tests(void)
{
    app_battery_log_init();
    history_command("RESET,HISTORY\n");
    history_pump();
    assert(strcmp(output, "RESET,HISTORY,BEGIN,0,0,1\r\nRESET,HISTORY,END,0\r\n") == 0);
    for (uint32_t minute = 1; minute <= 70; ++minute)
    {
        app_battery_log_service(minute * 60);
    }
    output[0] = '\0';
    history_command("RESET,HISTORY,EXTRA\n");
    assert(app_reset_ble_service(1, tick) == 0);
    history_command("RESET,HISTORY\n");
    tick += 100;
    assert(app_reset_ble_service(1, tick) == 1 && tx_active);
    tx_done = 1;
    tick += 100;
    mutex_locked = 1;
    assert(app_reset_ble_service(1, tick) == 1 && !tx_active);
    mutex_locked = 0;
    app_battery_log_service(71 * 60); /* BEGIN后的新槽留到下一次请求。 */
    assert(app_reset_ble_service(1, tick) == 1 && !tx_active);
    assert(app_reset_ble_service(1, tick) == 1 && !tx_active);
    history_pump();
    assert(strcmp(output, "RESET,HISTORY,BEGIN,0,71,1\r\nRESET,HISTORY,END,0\r\n") == 0);

    set_reset_info();
    app_battery_log_init();
    app_battery_log_service(10);
    for (unsigned mode = 0; mode < 3; ++mode)
    {
        history_command("RESET,HISTORY\n");
        tick += 100;
        assert(app_reset_ble_service(1, tick) == 1 && tx_active);
        if (mode == 0)
        {
            app_reset_ble_reset();
            assert(app_reset_ble_service(0, tick) == 1);
        }
        tx_result = HAL_OK;
        if (mode == 1)
        {
            tx_result = HAL_ERROR;
        }
        tx_done = 1;
        tick += 100;
        if (mode < 2)
        {
            assert(app_reset_ble_service(1, tick) == 0);
            unsigned before = tx_count;
            assert(app_reset_ble_service(1, tick + 10000) == 0 && tx_count == before);
        }
        else
        {
            assert(app_reset_ble_service(1, tick) == 1 && !tx_active);
            unsigned budget = 4;
            while (tx_active == 0 && budget != 0)
            {
                --budget;
                tick += 100;
                assert(app_reset_ble_service(1, tick) == 1);
            }
            assert(tx_active);
            tx_done = 1;
            tick += 100;
            assert(app_reset_ble_service(1, tick) == 1 && !tx_active);
            tick += 99;
            assert(app_reset_ble_service(1, tick) == 1 && !tx_active);
            tick += 1;
            assert(app_reset_ble_service(1, tick) == 1 && tx_active);
            history_pump();
        }
    }
    tx_result = HAL_OK;
    memset((void *)(uintptr_t)BATTERY_LOG_START_ADDR, 0x12, 8);
    app_battery_log_init();
    output[0] = '\0';
    history_command("RESET,HISTORY\n");
    history_pump();
    assert(strcmp(output, "RESET,HISTORY,ERROR,3\r\n") == 0);
    puts("PASS: history handles empty/unknown logs, bounded scans, snapshot limits, lock contention, malformed commands, 100ms pacing, UART errors and power abort without retries.");
}

static void steps_tests(void)
{
    uint16_t day;
    uint32_t steps, before;
    app_battery_log_init();
    app_battery_log_steps_update(0, 99, 300000);
    assert(programs == 0);
    app_battery_log_steps_update(1, 100, 300000);
    assert(programs == 8 && erases == 0);
    app_battery_log_init();
    app_battery_log_steps_load(&day, &steps);
    assert(day == 1 && steps == 100 && status().slots == 0);
    before = programs;
    app_battery_log_steps_update(1, 199, 600000);
    assert(programs == before);
    app_battery_log_steps_update(1, 200, 600000);
    assert(programs == before + 4);
    app_battery_log_steps_update(2, 0, 600001);
    app_battery_log_init();
    app_battery_log_steps_load(&day, &steps);
    assert(day == 2 && steps == 0);
    app_battery_log_steps_update(2, 42, 600010);
    reset_expected = 1;
    if (setjmp(reset_target) == 0)
    {
        app_battery_log_clear_and_reset();
        assert(0);
    }
    mutex_locked = irq_mask = 0;
    app_battery_log_init();
    app_battery_log_steps_load(&day, &steps);
    assert(day == 2 && steps == 42 && status().slots == 0 && erases == 1);
    puts("PASS: steps throttle, reboot restore, immediate midnight zero and BATLOG,CLEAR retains current unsaved steps.");
}

static void steps_torn_tests(void)
{
    uint16_t day;
    uint32_t steps, i, before;
    app_battery_log_init();
    app_battery_log_steps_update(1, 100, 300000);
    for (i = 0; i < 4; ++i)
    {
        program_remaining = (int)i;
        app_battery_log_steps_update(2, 0, 600000);
        before = programs;
        app_battery_log_steps_update(2, 0, 600001);
        assert(programs == before);
        program_remaining = -1;
        app_battery_log_init();
        app_battery_log_steps_load(&day, &steps);
        assert(day == 1 && steps == 100);
    }
    app_battery_log_steps_update(2, 0, 900000);
    app_battery_log_init();
    app_battery_log_steps_load(&day, &steps);
    assert(day == 2 && steps == 0 && erases == 0);
    puts("PASS: torn step records at every halfword fall back, consume bad slots and bound retry frequency.");
}

static void steps_header_torn_tests(uint8_t reboot)
{
    uint16_t day;
    uint32_t steps;
    unsigned failure;
    for (failure = 0; failure < 4; ++failure)
    {
        memset((void *)(uintptr_t)BATTERY_LOG_START_ADDR, 0xFF, BATTERY_LOG_END_ADDR - BATTERY_LOG_START_ADDR);
        app_battery_log_init();
        program_remaining = (int)failure;
        app_battery_log_steps_update(1, 100, 300000);
        program_remaining = -1;
        if (reboot != 0)
        {
            app_battery_log_init();
        }
        app_battery_log_steps_update(1, 100, 600000);
        app_battery_log_init();
        app_battery_log_steps_load(&day, &steps);
        assert(day == 1 && steps == 100 && status().capacity == BATTERY_LOG_CAPACITY && erases == 0);
    }
    puts("PASS: torn layout header resumes identical halfwords with and without reboot, preserving partition boundaries.");
}

static void steps_full_tests(void)
{
    uint32_t i, before;
    app_battery_log_init();
    for (i = 1; i <= STEP_LOG_CAPACITY; ++i)
    {
        app_battery_log_steps_update(1, i * 100, i * 300000);
    }
    before = programs;
    app_battery_log_steps_update(1, (i + 1) * 100, (i + 1) * 300000);
    assert(programs == before && erases == 0);
    app_battery_log_service(60);
    assert(status().samples == 1 && status().capacity == BATTERY_LOG_CAPACITY);
    puts("PASS: full step journal stops writing while battery log continues without sector erase.");
}

static void steps_legacy_tests(void)
{
    uint8_t old[8] = {1, 2, 3, 4, 5, 6, 7, 8};
    uint16_t day;
    uint32_t steps, before;
    app_battery_log_init();
    app_battery_log_service(60);
    mutex_locked = 1;
    assert(int_battery_log_write(STEP_LOG_FIRST_SLOT, old) == 0);
    mutex_locked = 0;
    app_battery_log_init();
    before = programs;
    app_battery_log_steps_update(1, 100, 300000);
    assert(status().capacity == BATTERY_LOG_LEGACY_CAPACITY && status().samples == 1 && programs == before && erases == 0);
    assert(memcmp((const void *)(uintptr_t)STEP_LOG_START_ADDR, old, sizeof(old)) == 0);
    reset_expected = 1;
    if (setjmp(reset_target) == 0)
    {
        app_battery_log_clear_and_reset();
        assert(0);
    }
    mutex_locked = irq_mask = 0;
    app_battery_log_init();
    app_battery_log_steps_load(&day, &steps);
    assert(day == 1 && steps == 100 && status().capacity == BATTERY_LOG_CAPACITY);
    puts("PASS: legacy tail remains exportable and unmodified, explicit clear activates new layout and preserves current steps.");
}

int main(int argc, char **argv)
{
    /* 已保存的开机标记1和第60秒3900mV电压槽。 */
    const uint8_t saved_sample[] = {0x01, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0x75, 0x12,
                                    0x3C, 0x00, 0x00, 0x00, 0x3C, 0x0F, 0xF3, 0x75};
    receive_during_flash = 1;
    assert(argc == 2);
    void *mapped = VirtualAlloc((void *)(uintptr_t)0x08000000, 0x80000,
                               MEM_RESERVE | MEM_COMMIT, PAGE_READWRITE);
    assert(mapped == (void *)(uintptr_t)0x08000000);
    memset(mapped, 0x5A, 0x60000);
    memset((void *)(uintptr_t)BATTERY_LOG_START_ADDR, 0xFF, 0x20000);
    FLASH->ACR = FLASH_ACR_DCEN;
    if (strcmp(argv[1], "steps_header") == 0 || strcmp(argv[1], "steps_header_reboot") == 0)
    {
        steps_header_torn_tests(strcmp(argv[1], "steps_header_reboot") == 0);
    }
    else if (strcmp(argv[1], "steps") == 0)
    {
        steps_tests();
    }
    else if (strcmp(argv[1], "steps_torn") == 0)
    {
        steps_torn_tests();
    }
    else if (strcmp(argv[1], "steps_full") == 0)
    {
        steps_full_tests();
    }
    else if (strcmp(argv[1], "steps_legacy") == 0)
    {
        steps_legacy_tests();
    }
    else if (strcmp(argv[1], "low_voltage") == 0)
    {
        uint8_t record[BATTERY_LOG_RECORD_BYTES] = {0};
        mutex_locked = 1;
        host_pvd.CSR = PWR_CSR_PVDO;
        assert(int_battery_log_write(0, record) == 1 && programs == 0 && flash_locked && irq_mask == 0);
        assert(int_battery_log_erase() == 1 && erases == 0 && flash_locked);
        assert(*(const uint8_t *)(uintptr_t)BATTERY_LOG_START_ADDR == 0xFF);
        host_pvd.CSR = 0;
        assert(int_battery_log_write(0, record) == 0 && programs == 4 && flash_locked);
        mutex_locked = 0;
        puts("PASS: PVD blocks log programming and erase without touching Flash; recovered supply permits the next write.");
    }
    else if (strcmp(argv[1], "reset_history") == 0)
    {
        reset_history_tests();
    }
    else if (strcmp(argv[1], "reset") == 0)
    {
        reset_tests();
    }
    else if (strcmp(argv[1], "reset_torn") == 0)
    {
        reset_torn_tests();
    }
    else if (strcmp(argv[1], "reset_full") == 0)
    {
        reset_full_tests();
    }
    else if (strcmp(argv[1], "unbound") == 0)
    {
        app_battery_log_init();
        int_battery_log_set_rx_callbacks(NULL, NULL);
        app_battery_log_service(60);
        assert(status().samples == 1 && polled_bytes == 0);
        int_battery_log_set_rx_callbacks(kt6368a_rx_is_enabled, NULL);
        app_battery_log_service(120);
        assert(status().samples == 2 && polled_bytes == 0);
        int_battery_log_set_rx_callbacks(NULL, kt6368a_receive_polled);
        app_battery_log_service(180);
        assert(status().samples == 3 && polled_bytes == 0);
        int_battery_log_set_rx_callbacks(kt6368a_rx_is_enabled, kt6368a_receive_polled);
        app_battery_log_service(240);
        assert(status().samples == 4 && polled_bytes == 12 && irq_mask == 0);
        puts("PASS: optional RX hooks require a complete pair; rebinding resumes UART draining after Flash BSY clears.");
    }
    else if (strcmp(argv[1], "uart_off") == 0)
    {
        receive_during_flash = 0;
        record_tests();
        assert(polled_bytes == 0);
        puts("PASS: Flash writes also complete without reading a powered-off UART.");
    }
    else if (strcmp(argv[1], "record") == 0)
    {
        record_tests();
        assert(polled_bytes != 0 && irq_mask == 0 && (FLASH->CR & FLASH_CR_PG) == 0);
        puts("PASS: the real RAM wait loop preserves three UART arrivals per programmed halfword and restores IRQ/PG state.");
    }
    else if (strcmp(argv[1], "full") == 0)
    {
        full_tests();
    }
    else if (strcmp(argv[1], "faults") == 0)
    {
        fault_tests();
    }
    else if (strcmp(argv[1], "unknown") == 0)
    {
        memset((void *)(uintptr_t)BATTERY_LOG_START_ADDR, 0x12, 8);
        app_battery_log_init();
        app_battery_log_service(600);
        assert(status().state == APP_BATTERY_LOG_NEED_CLEAR && programs == 0 && erases == 0);
        command("BATLOG,READ\n");
        pump(4);
        assert(strstr(output, "BATLOG,ERROR,NEED_CLEAR"));
        puts("PASS: unknown occupied region requires explicit clear and is never auto-erased.");
    }
    else if (strcmp(argv[1], "allocation") == 0)
    {
        memcpy((void *)(uintptr_t)BATTERY_LOG_START_ADDR, saved_sample, sizeof(saved_sample));
        allocation_failed = 1;
        app_battery_log_init();
        app_battery_log_service(60);
        assert(status().state == APP_BATTERY_LOG_ERROR && programs == 0);
        command("BATLOG,STATUS\n");
        pump(3);
        assert(strstr(output, "BATLOG,STATUS,0,0,15360,4"));
        output[0] = '\0';
        command("BATLOG,READ\n");
        pump(5);
        assert(strcmp(output, "BATLOG,ERROR,UNAVAILABLE\r\n") == 0);
        output[0] = '\0';
        command("BATLOG,CLEAR\n");
        pump(310);
        assert(strcmp(output, "BATLOG,ERROR,UNAVAILABLE\r\n") == 0);
        assert(erases == 0 && reset_prepares == 0);
        command("BATLOG,STATUS\n");
        pump(3);
        assert(tx_count == 4 && app_battery_log_ble_service(1, tick) == 0);
        allocation_failed = 0;
        app_battery_log_init();
        output[0] = '\0';
        command("BATLOG,READ\n");
        pump(12);
        assert(strcmp(output, "BATLOG,BEGIN,1,2\r\nBATLOG,DATA,1,1,60,3900\r\nBATLOG,END,1\r\n") == 0);
        puts("PASS: unavailable logger rejects READ and CLEAR, then exports the original sample once available.");
    }
    else if (strcmp(argv[1], "ble") == 0)
    {
        ble_tests();
    }
    else if (strcmp(argv[1], "ble_starting") == 0)
    {
        memcpy((void *)(uintptr_t)BATTERY_LOG_START_ADDR, saved_sample, sizeof(saved_sample));
        assert(status().state == APP_BATTERY_LOG_STARTING);
        command("BATLOG,READ\n");
        pump(4);
        assert(tx_count == 0);
        app_battery_log_init();
        pump(12);
        assert(strcmp(output, "BATLOG,BEGIN,1,2\r\nBATLOG,DATA,1,1,60,3900\r\nBATLOG,END,1\r\n") == 0);
        puts("PASS: READ issued before the Flash scan exports the stored sample once the scan completes.");
    }
    else
    {
        if (strcmp(argv[1], "erase_error") == 0)
        {
            erase_failed = 1;
        }
        else if (strcmp(argv[1], "erase_stuck") == 0)
        {
            erase_failed = 2;
        }
        else if (strcmp(argv[1], "erase_dwt_stuck") == 0)
        {
            erase_failed = 3;
        }
        clear_tests();
    }
    VirtualFree(mapped, 0, MEM_RELEASE);
    return 0;
}

