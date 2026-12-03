/* 执行真实任务入口，模拟等待期间sensor获得调度，验证首帧和采集不等RTC/蓝牙。 */
#include <stdint.h>
#include <assert.h>
#define app_diag_boot_set startup_boot_set
#define app_diag_take_imu_calibration startup_take_imu_calibration
#include "../../application/app_task.c"
#include "bl24c02.h"
#include "app_imu_store.h"
#include "spl006.h"
#include "mpu6050.h"
#include "lsm303dlhc.h"
#include "em7028.h"
#include "app_weather.h"

static uint8_t activity_cadence_test, activity_event_pending, activity_rx_pending;
static unsigned activity_samples, activity_events;
static uint32_t activity_last_sample, activity_last_notify, activity_sequence;
static uint8_t sample_retry_test;
static uint32_t sample_retry_ms[4];
static unsigned sample_retry_calls;
static unsigned sample_ready_after = 4;
static uint8_t mpu_cooldown_test, mpu_cooldown_result;
static unsigned mpu_cooldown_waits, mpu_resumed_samples;
static uint8_t mpu_cooldown_storage;
static unsigned mpu_cooldown_storage_waits, mpu_cooldown_window_waits;
static uint32_t mpu_cooldown_start_ms = 2005;
static unsigned battery_log_calls;
static uint8_t heart_store_test, heart_store_phase, heart_store_pending;
static unsigned heart_store_writes;
uint8_t app_ota_storage_service(uint8_t storage_available)
{
    if (mpu_cooldown_test != 0)
    {
        return mpu_cooldown_storage;
    }
    if (heart_store_phase != 0)
    {
        assert(storage_available == 0);
    }
    return 0;
}
void app_battery_log_init(void)
{
    battery_log_calls = 0;
}
void app_battery_log_service(uint32_t seconds)
{
    (void)seconds;
    ++battery_log_calls;
}
#include <setjmp.h>
#include <stdio.h>
#include <string.h>

static uint32_t reset_feed_events;
void NVIC_SystemReset(void)
{
    assert(0 && "normal startup must not reset");
}
void app_reset_watchdog_feed(uint32_t now_ms)
{
    assert(now_ms == HAL_GetTick());
    ++reset_feed_events;
}

void app_reset_capture_stop(uint32_t kind, uint32_t pc, uint32_t task_tag)
{
    (void)kind;
    (void)pc;
    (void)task_tag;
    assert(0 && "normal startup must not enter a fault recorder");
}

static TaskFunction_t entries[3];
static jmp_buf touch_stop;
static unsigned int touch_inits, touch_samples;
static uint32_t touch_work_ms;
static uint8_t touch_sleep_test;
static unsigned int touch_notifications, touch_blocks;
static uint8_t lvgl_wait_test, wake_key_active;
static unsigned lvgl_notifications, lvgl_waits, wake_polls, irq_notifications, irq_yields;
enum
{
    MOT_TEST_IRQ = 1,
    MOT_TEST_SCREEN,
    MOT_TEST_SPORT,
    MOT_TEST_HEART,
    MOT_TEST_HEART_FAST,
    MOT_TEST_HEALTH,
    MOT_TEST_BARO,
    MOT_TEST_POLL,
    MOT_TEST_COMPASS_OFFLINE
};
static uint8_t mot_test, mot_armed, mot_woken, mot_exit_reference;
static unsigned mot_waits, mot_notifications, mot_samples, mot_samples_at_entry, mot_health_checks;
static unsigned mot_polls, mot_compass_calls;
static uint32_t mot_enter_ms, mot_exit_ms, mot_heart_cycle_ms;
static uint32_t sleep_heart_interval_ms = 600000;
static void (*mot_irq_callback)(void);
static uint8_t background_test, background_sleeping;
static uint32_t mock_imu_period = 10;
static unsigned background_samples, motion_samples, background_wakes, background_sleeps;
static uint32_t background_wake_ms, background_last_sample_ms, background_start_ms;
static uint32_t background_baro_ms, background_battery_ms;
static unsigned background_recovery_steps, mag_recovery_steps, baro_recovery_steps;
static unsigned int task_count, fail_task;
static uint8_t fail_devices, displayed, frame, rtc_done, ble_done, sensor_ran;
static uint8_t late_lse, calendar_recovered;
static uint8_t rtc_runtime_recovery, rtc_runtime_phase, battery_deadline_test;
static uint32_t rtc_boot_expected_ms;
static uint32_t battery_attempt_ms, battery_first_low_ms;
static unsigned int hardware_count, service_count, battery_samples;
static unsigned int cal_begins, restores, saves, sensor_rounds, recovery_steps;
static unsigned int baro_calls;
static uint32_t sensor_elapsed_ms;
static uint8_t low_rate_mask;
static uint8_t baro_cadence;
static uint8_t baro_boundary_test;
static uint8_t power_profile, heart_enabled;
static uint8_t battery_sleep_mode;
static uint32_t aht_period_ms;
static uint8_t environment_test, environment_stage;
static uint32_t environment_mode_ms, environment_last_aht_ms = UINT32_MAX;
static uint32_t environment_aht_window_ms, environment_baro_window_ms;
static unsigned environment_reads, environment_history, environment_aht_windows, environment_mode_windows;
static uint8_t environment_sleep_retry_test;
static unsigned environment_standby_writes, environment_retry_writes;
static uint32_t mot_baro_first_nack_ms, mot_baro_last_nack_ms;
static unsigned mot_baro_nacks;
static uint8_t reference_recovery_test, reference_enabled;
static unsigned reference_samples, reference_full_samples, reference_recovery_steps;
static uint32_t reference_ready_ms, reference_first_full_ms;
static struct
{
    uint32_t start_ms, loop_ms, ppg_ms, battery_ms, baro_ms;
    unsigned ppg_reads, short_waits, normal_waits;
    uint8_t mode, started;
} sensor_timing;
static uint8_t bluetooth_resume_test, bluetooth_resume_phase;
static uint8_t sport_test, sport_active, sport_baro_sleeping;
static uint32_t sport_cycle_ms;
static unsigned sport_aht_after, sport_compass_standby;
static unsigned sport_samples, sport_save_calls, sport_save_steps;
static uint32_t sport_first_ms = UINT32_MAX;
static uint8_t sleep_test, sleep_imu, sleep_baro, heart_screen_test;
static uint32_t sleep_cycle_ms, sleep_window_ms, sleep_environment_ms, sleep_first_ms;
static uint32_t sleep_imu_sample_ms, sleep_heart_advance_ms;
static uint32_t sleep_heart_duration_ms = 5000;
static unsigned int sleep_heart_starts, sleep_history;
static unsigned sleep_idle_waits;
static uint8_t sleep_first_seen;
static uint8_t sleep_pose_seen;
static unsigned int sleep_pose_samples;
static uint32_t sleep_pose_ms;
static uint8_t sleep_recovery_test, sleep_recovery_sample;
static uint32_t sleep_recovery_last_ms;
static unsigned sleep_recovery_steps;
static uint8_t sleep_stationary_test, stationary_seen_idle, stationary_transition_seen;
static unsigned stationary_idle_waits, stationary_short_motion_samples;
static uint8_t stationary_report, stationary_sample_seen, stationary_recovery_active;
static uint32_t stationary_last_sample;
static uint8_t environment_early_close;
static unsigned environment_aht_rounds;
static uint8_t restored_mode, load_error, save_error, manual_request, complete_cal, fail_cal;
static mpu6050_cal_state mock_cal_state;
static const mpu6050_offset_struct stored_offset = {{20, -10, 30}, {66, -33, 99}};
static uint8_t uptime_eeprom[256], uptime_io_active, uptime_eeprom_ready;
static unsigned uptime_writes, weather_writes;
static uint8_t weather_task_test, weather_task_updated;
static uint16_t storage_address;
static unsigned critical_depth;

void vPortEnterCritical(void)
{
    ++critical_depth;
}

void vPortExitCritical(void)
{
    assert(critical_depth != 0);
    --critical_depth;
}

uint8_t bl24c02_read(uint16_t address, uint8_t *data, uint16_t length)
{
    assert(critical_depth == 0 && uptime_io_active == 0);
    assert(address >= 0xA0U && address + length <= sizeof(uptime_eeprom));
    if (uptime_eeprom_ready == 0)
    {
        memset(uptime_eeprom, 0xFF, sizeof(uptime_eeprom));
        uptime_eeprom_ready = 1;
    }
    memcpy(data, uptime_eeprom + address, length);
    return 0;
}

void bl24c02_transfer_begin(bl24c02_transfer_struct *io, uint16_t address, uint8_t *data, uint16_t length, uint8_t write)
{
    assert(critical_depth == 0);
    assert(uptime_io_active == 0 && address >= 0xA0U && address + length <= sizeof(uptime_eeprom));
    uptime_io_active = 1;
    io->address = address;
    storage_address = address;
    io->data = data;
    io->remaining = length;
    io->write = write;
    io->phase = 0;
}

uint8_t bl24c02_transfer_step(bl24c02_transfer_struct *io)
{
    assert(critical_depth == 0);
    assert(uptime_io_active != 0);
    if (io->phase++ == 0)
    {
        return 2;
    }
    if (io->write != 0)
    {
        memcpy(uptime_eeprom + io->address, io->data, io->remaining);
        if (io->address < 0xC0)
        {
            ++uptime_writes;
        }
        else if (io->address < 0xF0)
        {
            ++weather_writes;
        }
        else
        {
            ++heart_store_writes;
        }
    }
    else
    {
        memcpy(io->data, uptime_eeprom + io->address, io->remaining);
    }
    uptime_io_active = 0;
    return 0;
}

uint8_t startup_take_imu_calibration(void)
{
    uint8_t request = manual_request;
    manual_request = 0;
    return request;
}
app_imu_store_result app_imu_store_load(mpu6050_offset_struct *offset)
{
    if (load_error != 0)
    {
        return APP_IMU_STORE_ERROR;
    }
    if (restored_mode != 0)
    {
        *offset = stored_offset;
        return APP_IMU_STORE_OK;
    }
    return APP_IMU_STORE_EMPTY;
}
app_imu_store_result app_imu_store_save_begin(const mpu6050_offset_struct *offset)
{
    assert(uptime_io_active == 0 && heart_store_phase == 0);
    assert(sport_active == 0);
    assert(memcmp(offset, &stored_offset, sizeof(*offset)) == 0);
    ++saves;
    return APP_IMU_STORE_BUSY;
}
app_imu_store_result app_imu_store_save_step(void)
{
    if (sport_test == 2U && ++sport_save_steps < 4U)
    {
        return APP_IMU_STORE_BUSY;
    }
    if (save_error != 0)
    {
        return APP_IMU_STORE_ERROR;
    }
    return APP_IMU_STORE_OK;
}
uint8_t App_IMU_SaveService(void)
{
    assert(uptime_io_active == 0 && heart_store_phase == 0);
    if (sport_test != 0)
    {
        ++sport_save_calls;
    }
    return 0;
}
void my_mpu6050_restore_offset(const mpu6050_offset_struct *offset)
{
    assert(memcmp(offset, &stored_offset, sizeof(*offset)) == 0);
    ++restores;
    mock_cal_state = MPU6050_CAL_RESTORED;
}
void my_mpu6050_get_offset(mpu6050_offset_struct *offset)
{
    *offset = stored_offset;
}
static uint32_t milestones[APP_BOOT_FIELD_COUNT];
static TickType_t tick;
static TickType_t rtc_begin_tick, ble_begin_tick, ble_power_tick, ble_at_tick;
static uint8_t ble_powered, ble_at_started;
static unsigned planned_reset_step;
GPIO_TypeDef host_gpio_b;

void platform_delay_min_ms(uint32_t ms)
{
    assert(!displayed && task_count == 1 && ms == KT6368A_DISCHARGE_MS);
    tick += ms + 1;
}

void lv_port_disp_set_brightness(uint8_t brightness)
{
    assert(planned_reset_step++ == 0 && brightness == 0);
}

void kt6368a_set_enabled(uint8_t enabled)
{
    assert(planned_reset_step++ == 1 && enabled == 0);
}

void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state)
{
    assert(planned_reset_step++ == 2 && port == HEART_LED_GPIO_Port && pin == HEART_LED_Pin && state == GPIO_PIN_RESET);
}

void HAL_Delay(uint32_t ms)
{
    assert(planned_reset_step++ == 3 && ms == 20);
}

static void assert_ble_boot_time(void)
{
    uint32_t at_ready_ms = milestones[APP_BOOT_BT_BEGIN_MS] + KT6368A_DISCHARGE_MS + 1 + KT6368A_BOOT_DELAY_MS;
    if (at_ready_ms < milestones[APP_BOOT_FIRST_FRAME_MS])
    {
        at_ready_ms = milestones[APP_BOOT_FIRST_FRAME_MS];
    }
    assert(milestones[APP_BOOT_BT_END_MS] >= at_ready_ms + 500);
    assert(milestones[APP_BOOT_BT_END_MS] < at_ready_ms + 510);
}
static jmp_buf stop, sensor_stop;
static unsigned int watchdog_inits, watchdog_enables, watchdog_feeds;
static uint32_t watchdog_enable_delay;
static uint8_t first_frame_stall;
static uint8_t first_frame_slow, first_frame_deadline;
static uint32_t first_frame_chunk_ms = 150U;
static unsigned int first_frame_chunks = 10U;
static void (*display_progress_callback)(void);
static uint32_t watchdog_last_falling_ms;
static uint8_t runtime_render, runtime_sensor_stalled;
static uint32_t runtime_chunk_ms = 150U;
static unsigned int runtime_chunks = 10U, render_yields;

void tps3823_init(void)
{
    ++watchdog_inits;
}
void tps3823_enable(void)
{
    assert(displayed && !frame && app_sensor_watchdog_progress == 0);
    ++watchdog_enables;
    tick += watchdog_enable_delay;
    watchdog_last_falling_ms = tick;
}
void tps3823_feed(void)
{
    assert(watchdog_enables == 1);
    if (runtime_render != 0)
    {
        /* 在喂狗前检查，不能让一个迟到的脉冲掩盖已经跨过的硬件超时。 */
        assert((uint32_t)(tick - watchdog_last_falling_ms) < 900U);
    }
    ++watchdog_feeds;
    watchdog_last_falling_ms = tick;
}

static void test_watchdog_progress(uint8_t wrap)
{
    displayed = 1;
    watchdog_enable_delay = 302;
    tick = 1000;
    if (wrap != 0)
    {
        tick = UINT32_MAX - 350U;
    }
    app_watchdog_begin();
    assert(watchdog_enables == 1 && watchdog_feeds == 0);
    assert(reset_feed_events == 1U);
    tick += 100;
    app_watchdog_service();
    assert(watchdog_feeds == 1);
    ++app_sensor_watchdog_progress;
    app_watchdog_service();
    assert(watchdog_feeds == 1);
    tick += 99;
    ++app_sensor_watchdog_progress;
    app_watchdog_service();
    assert(watchdog_feeds == 1);
    ++tick;
    app_watchdog_service();
    assert(watchdog_feeds == 2);
    /* sensor 卡住时，即使 LVGL 继续执行，也不再喂狗。 */
    tick += 2000;
    app_watchdog_service();
    assert(watchdog_feeds == 2);
    ++app_sensor_watchdog_progress;
    app_watchdog_service();
    assert(watchdog_feeds == 3);
    /* LVGL 卡住时，sensor 的计数更新本身不会触发喂狗。 */
    tick += 2000;
    ++app_sensor_watchdog_progress;
    assert(watchdog_feeds == 3);
    app_sensor_watchdog_progress = UINT32_MAX;
    app_watchdog_service();
    ++app_sensor_watchdog_progress;
    tick += 100;
    app_watchdog_service();
    assert(watchdog_feeds == 5 && app_watchdog.sensor_started != 0);
    tick += 100;
    app_watchdog_service();
    assert(watchdog_feeds == 5);
    assert(reset_feed_events == watchdog_feeds + 1U);
    puts("Watchdog: protection before first frame, 100ms cadence, task stalls and tick/progress wrap: PASS");
}

static void test_watchdog_startup(uint8_t wrap)
{
    unsigned int i;
    displayed = 1;
    tick = 1000;
    if (wrap != 0)
    {
        tick = UINT32_MAX - 350U;
    }
    app_watchdog_begin();
    for (i = 0; i < 49U; ++i)
    {
        tick += 100U;
        app_watchdog_service();
    }
    assert(watchdog_enables == 1 && watchdog_feeds == 49U);
    for (i = 0; i < 51U; ++i)
    {
        tick += 100U;
        app_watchdog_service();
    }
    assert(watchdog_feeds == 49U && app_watchdog.sensor_started == 0);
    puts("Watchdog: sensor startup may progress for 5s, then missing first round stops feeding, including tick wrap: PASS");
}

static void test_watchdog_sleep_stall(uint8_t wrap)
{
    uint32_t feed_mark;
    unsigned int i;
    displayed = 1;
    tick = 1000;
    if (wrap != 0)
    {
        tick = UINT32_MAX - 350;
    }
    app_watchdog_begin();
    for (i = 0; i < 10; ++i)
    {
        tick += 200;
        ++app_sensor_watchdog_progress;
        app_watchdog_service();
        assert(watchdog_feeds == i + 1);
    }
    feed_mark = watchdog_last_falling_ms;
    /* 静止后台停滞后，LVGL继续运行和查询等待周期都不能续喂。 */
    for (i = 0; i < 5; ++i)
    {
        tick += 200;
        assert(app_task_sleep_poll_ms() == 200);
        app_watchdog_service();
        assert(watchdog_feeds == 10 && watchdog_last_falling_ms == feed_mark);
    }
    assert((uint32_t)(tick - feed_mark) == 1000);
    puts("PASS: 200ms background progress feeds normally; stalled sensor cannot renew watchdog through idle polling, including tick wrap.");
}

void startup_boot_set(uint8_t field, uint32_t value)
{
    milestones[field] = value;
}
uint32_t HAL_GetTick(void)
{
    return tick;
}

void __DMB(void)
{
}
BaseType_t xTaskCreate(TaskFunction_t entry, const char *name, uint16_t stack, void *arg, UBaseType_t priority, TaskHandle_t *handle)
{
    assert(arg == NULL && task_count < 3);
    if (task_count == 0)
    {
        assert(handle == &s_lvgl_task_handle);
    }
    else if (task_count == 1)
    {
        assert(handle == &s_sensor_task_handle);
    }
    else
    {
        assert(handle == &s_touch_task_handle);
    }
    if (task_count == 0)
    {
        assert(strcmp(name, "lvgl") == 0 && stack == 1024 && priority == 3);
        assert(!displayed && hardware_count == 0);
    }
    else if (task_count == 1)
    {
        assert(strcmp(name, "sensor") == 0 && stack == 512 && priority == 2);
        assert(frame && !rtc_done && !ble_done && hardware_count == 0);
    }
    else
    {
        assert(strcmp(name, "touch") == 0 && stack == 256 && priority == 1);
        assert(frame && !rtc_done && !ble_done && hardware_count == 0);
    }
    if (fail_task == task_count + 1)
    {
        return 0;
    }
    entries[task_count++] = entry;
    if (handle != NULL)
    {
        if (task_count == 1)
        {
            *handle = &lvgl_notifications;
        }
        else if (task_count == 2)
        {
            *handle = &mot_notifications;
        }
        else
        {
            *handle = &touch_inits;
        }
    }
    return pdPASS;
}

BaseType_t xTaskNotifyGive(TaskHandle_t task)
{
    if (task == &mot_notifications)
    {
        ++mot_notifications;
        return pdPASS;
    }
    if (task == &lvgl_notifications)
    {
        assert(app_task_is_screen_off() != 0);
        if (activity_cadence_test != 0)
        {
            if (activity_event_pending != 0 || activity_rx_pending != 0)
            {
                assert(tick == activity_last_sample);
                activity_event_pending = activity_rx_pending = 0;
                ++activity_events;
            }
            else
            {
                assert((uint32_t)(tick - activity_last_notify) >= 200);
            }
            activity_last_notify = tick;
        }
        ++lvgl_notifications;
        if (mot_test != 0 && s_sensor_mot_sleeping != 0)
        {
            assert((uint32_t)(tick - watchdog_last_falling_ms) < 900);
            app_watchdog_service();
        }
        return pdPASS;
    }
    assert(task == &touch_inits);
    ++touch_notifications;
    return pdPASS;
}

void vTaskNotifyGiveFromISR(TaskHandle_t task, BaseType_t *woken)
{
    assert(woken != NULL && *woken == pdFALSE);
    if (task == &mot_notifications)
    {
        ++mot_notifications;
        *woken = pdTRUE;
        return;
    }
    assert(task == &lvgl_notifications);
    ++irq_notifications;
    ++lvgl_notifications;
    *woken = pdTRUE;
}

void startup_yield_from_isr(BaseType_t woken)
{
    assert(woken == pdTRUE);
    ++irq_yields;
}

uint8_t App_UI_IsWakeKeyActive(void)
{
    return wake_key_active;
}

uint32_t ulTaskNotifyTake(BaseType_t clear, TickType_t wait)
{
    if (mot_test != 0)
    {
        uint32_t run_ms = wait;
        assert(clear == pdTRUE && wait > 0 && wait <= 400 && app_task_sleep_poll_ms() == 400);
        assert(mot_armed && mot_samples == mot_samples_at_entry && sleep_heart_starts == 0 && sleep_cycle_ms == mot_heart_cycle_ms);
        ++mot_waits;
        assert(lvgl_notifications >= mot_waits);
        if (mot_test == MOT_TEST_POLL && (mot_waits == 3 || mot_waits == 4))
        {
            assert(wait == 200);
        }
        else if (mot_waits <= 3 || mot_test == MOT_TEST_COMPASS_OFFLINE)
        {
            assert(wait == 400);
        }
        if (mot_test == MOT_TEST_BARO && sensor_elapsed_ms >= 300000 && sensor_elapsed_ms < 301600)
        {
            assert(wait <= 100 && baro_calls == 1);
        }
        if (mot_test == MOT_TEST_BARO && mot_baro_nacks != 0)
        {
            assert(wait <= 400 && wait > 25);
        }
        if ((mot_waits == 3 && mot_test <= MOT_TEST_SPORT) || (mot_test == MOT_TEST_BARO && mot_baro_nacks == 4))
        {
            run_ms = 37;
            if (mot_test == MOT_TEST_IRQ || mot_test == MOT_TEST_BARO)
            {
                mot_armed = 0;
                mot_woken = 1;
                mot_irq_callback();
                assert(irq_yields == 1);
            }
            else if (mot_test == MOT_TEST_SCREEN)
            {
                app_task_set_power_state(0, 0, 0, 0);
            }
            else
            {
                app_task_set_power_state(1, 0, 1, 1);
            }
            assert(mot_notifications == 1);
        }
        tick += run_ms;
        sensor_elapsed_ms += run_ms;
        if (mot_notifications != 0)
        {
            mot_notifications = 0;
            return 1;
        }
        return 0;
    }
    if (sleep_stationary_test != 0)
    {
        assert(clear == pdTRUE && wait == 200 && app_task_sleep_poll_ms() == 200);
        return 1;
    }
    if (lvgl_wait_test != 0)
    {
        uint32_t before = tick;
        assert(clear == pdTRUE && wait == 200 && rtc_done != 0 && ble_done != 0 && wake_key_active == 0);
        ++lvgl_waits;
        if (lvgl_waits == 1)
        {
            assert(lvgl_notifications == 1);
            lvgl_notifications = 0;
            assert(tick == before);
            return 1;
        }
        assert(lvgl_notifications == 0);
        if (lvgl_waits == 2)
        {
            tick += 37;
            app_task_wake_from_isr();
            assert(lvgl_notifications == 1);
            lvgl_notifications = 0;
            ++app_sensor_watchdog_progress;
            return 1;
        }
        assert(lvgl_waits == 3 && wake_polls == 3);
        tick += wait;
        ++app_sensor_watchdog_progress;
        app_watchdog_service();
        assert((uint32_t)(tick - watchdog_last_falling_ms) < 900);
        longjmp(stop, 5);
    }
    assert(touch_sleep_test != 0 && clear == pdTRUE && wait == portMAX_DELAY);
    assert(touch_samples == 1U && touch_inits == 1U);
    ++touch_blocks;
    if (touch_notifications == 0)
    {
        tick += 5000U; /* 整段熄屏不运行触摸轮询，直到PA4通知。 */
        app_task_set_power_state(0, 0, 0, 0);
    }
    assert(touch_notifications == 1U);
    touch_notifications = 0;
    return 1;
}
void Error_Handler(void)
{
    assert(fail_task != 0);
    longjmp(stop, 2);
}
void __disable_irq(void)
{
    assert(0);
}
void vTaskStartScheduler(void)
{
    assert(task_count == 1);
    entries[0](NULL);
    assert(0);
}
TickType_t xTaskGetTickCount(void)
{
    return tick;
}
static void sensor_timing_wait(TickType_t wait)
{
    uint32_t work = tick - sensor_timing.loop_ms;
    assert(wait >= 1 && wait <= 10);
    assert(++sensor_rounds == app_sensor_watchdog_progress);
    if (work >= 10)
    {
        assert(wait == 1); /* 超期后必须让出CPU，但不能额外等待完整10ms。 */
        ++sensor_timing.short_waits;
    }
    else
    {
        assert(wait == 10 - work);
        if (sensor_timing.mode == 2 || sensor_timing.mode == 4)
        {
            assert((uint32_t)(tick - sensor_timing.start_ms) < 100); /* 加速度参考初次启用先完成100ms稳定等待。 */
        }
        ++sensor_timing.normal_waits;
    }
    tick += wait;
    sensor_elapsed_ms = tick - sensor_timing.start_ms;
    low_rate_mask = 0;
    app_watchdog_service();
    if (sensor_elapsed_ms >= 3000)
    {
        assert(watchdog_feeds > 20 && battery_samples >= 3);
        if (sensor_timing.mode == 1 || sensor_timing.mode == 3)
        {
            assert(sensor_rounds == 300 && sensor_timing.short_waits == 0);
            assert(sensor_timing.normal_waits != 0 && sensor_timing.ppg_reads >= 90);
            printf("PASS: 5ms MPU + alternate 3ms MAG/PPG model: %u loops / %lums, %u PPG reads; no normal read overlap.\n",
                   sensor_rounds, (unsigned long)sensor_elapsed_ms, sensor_timing.ppg_reads);
        }
        else
        {
            assert(sensor_timing.short_waits + sensor_timing.normal_waits == sensor_rounds);
            assert(sensor_timing.normal_waits <= 10);
            puts("PASS: sustained/exact-budget work and a long stall retain a one-tick yield without catch-up bursts.");
        }
        longjmp(sensor_stop, 1);
    }
}
void vTaskDelay(TickType_t ticks)
{
    unsigned int feeds = watchdog_feeds;
    if (sensor_timing.mode != 0)
    {
        assert(ticks == 1);
        sensor_timing_wait(ticks);
        return;
    }
    assert((ticks == 10 || ticks == 1 || ((power_profile != 0 || lvgl_wait_test != 0) && (s_power_state & APP_POWER_IDLE) != 0 && ticks == 20U)) && task_count == 3);
    /* Tickless由独立硬件/内核模型验证；任务阻塞不能替代进度喂狗。 */
    assert(watchdog_feeds == feeds);
    tick += ticks;
    if (lvgl_wait_test != 0 && sensor_ran != 0)
    {
        ++app_sensor_watchdog_progress;
    }
    if (ticks == 1)
    {
        ++render_yields;
    }
    if (sensor_ran == 0)
    {
        assert(!rtc_done && !ble_done && service_count == 1);
        sensor_ran = 1;
        if (setjmp(sensor_stop) == 0)
        {
            entries[1](NULL);
            assert(0);
        }
        if (baro_cadence != 0)
        {
            longjmp(stop, 5);
        }
        if (setjmp(touch_stop) == 0)
        {
            entries[2](NULL);
            assert(0);
        }
    }
    else if (runtime_render != 0 && runtime_sensor_stalled == 0)
    {
        ++app_sensor_watchdog_progress;
    }
    if (rtc_done && ble_done)
    {
        if (rtc_runtime_recovery != 0 && rtc_runtime_phase < 2)
        {
            assert(milestones[APP_BOOT_RTC_END_MS] == rtc_boot_expected_ms);
            assert(milestones[APP_BOOT_RTC_RESULT] == HAL_OK);
            ++rtc_runtime_phase;
            return;
        }
        if (late_lse != 0 && (uint32_t)(tick - rtc_begin_tick) < 6010)
        {
            assert(milestones[APP_BOOT_RTC_RESULT] == HAL_TIMEOUT);
            return;
        }
        if (lvgl_wait_test != 0)
        {
            assert(wake_key_active != 0 && ticks == 20);
            if (++wake_polls == 3)
            {
                wake_key_active = 0;
            }
            ++app_sensor_watchdog_progress;
            return;
        }
        if (bluetooth_resume_test != 0 && bluetooth_resume_phase == 0)
        {
            bluetooth_resume_phase = 1;
            ble_done = 0;
            kt6368a_init_begin(); /* 首次启动已完成后，模拟PA4亮屏重新启动。 */
            return;
        }
        longjmp(stop, 1);
    }
    if (bluetooth_resume_phase != 0)
    {
        assert((uint32_t)(tick - ble_begin_tick) < 2000U);
    }
}
void vTaskDelayUntil(TickType_t *last, TickType_t ticks)
{
    if (heart_screen_test != 0)
    {
        assert(ticks > 0 && ticks <= 25);
        if (sensor_elapsed_ms >= 123 && sensor_elapsed_ms < 5123)
        {
            assert(sleep_heart_starts == 1 && heart_enabled != 0);
            assert(reference_enabled != 0 && mock_imu_period == 10 && ticks == 10);
        }
        if (sensor_elapsed_ms >= 550 && sensor_elapsed_ms < 1450)
        {
            app_task_set_power_state(1, 0, 1, 0);
        }
        else
        {
            app_task_set_power_state(0, 0, 0, 0);
        }
        if (sensor_elapsed_ms >= 5148)
        {
            assert(sleep_heart_starts == 1 && heart_enabled == 0 && reference_enabled == 0 && mock_imu_period == 25);
            assert(tick - sleep_window_ms >= 5025 && tick - sleep_window_ms <= 5050);
            assert(app_heart_sleep_wait_ms() == 60000 - (tick - sleep_window_ms));
            longjmp(sensor_stop, 1);
        }
        low_rate_mask = 0;
        *last += ticks;
        tick = *last;
        sensor_elapsed_ms += ticks;
        return;
    }
    if (battery_deadline_test != 0)
    {
        assert(!s_sensor_mot_sleeping && battery_sleep_mode != 0 && ticks > 0 && ticks <= 25);
        assert(sensor_elapsed_ms < 3100);
        if (battery_samples == 4)
        {
            assert(battery_attempt_ms - battery_first_low_ms == 2000);
            longjmp(sensor_stop, 1);
        }
        sensor_elapsed_ms += ticks;
        *last += ticks;
        tick = *last;
        return;
    }
    if (mot_test != 0)
    {
        assert(!s_sensor_mot_sleeping && (uint32_t)(tick - watchdog_last_falling_ms) < 900);
        app_watchdog_service();
        if (mot_waits != 0 && mot_samples > mot_samples_at_entry)
        {
            if (mot_test == MOT_TEST_HEART || mot_test == MOT_TEST_HEART_FAST)
            {
                assert(sleep_heart_starts == 1 && sleep_cycle_ms == mot_heart_cycle_ms + sleep_heart_interval_ms);
                if (heart_enabled == 0 && mock_imu_period == 25)
                {
                    longjmp(sensor_stop, 1);
                }
            }
            else
            {
                if (mot_test == MOT_TEST_SPORT)
                {
                    assert(mock_imu_period == 10);
                }
                else
                {
                    assert(mock_imu_period == 25);
                }
                assert(sleep_heart_starts == 0);
                longjmp(sensor_stop, 1);
            }
        }
        assert(sensor_elapsed_ms < 310000);
        *last += ticks;
        tick += ticks;
        sensor_elapsed_ms += ticks;
        return;
    }
    if (mpu_cooldown_test != 0)
    {
        assert(++sensor_rounds == app_sensor_watchdog_progress);
        if (mpu_cooldown_result == 1)
        {
            if (mpu_cooldown_storage != 0)
            {
                assert(ticks == 25);
                ++mpu_cooldown_storage_waits;
            }
            else if (sensor_elapsed_ms < 1600)
            {
                assert(ticks == 100);
                ++mpu_cooldown_window_waits;
            }
            else
            {
                assert(ticks == 200);
                ++mpu_cooldown_waits;
            }
        }
        else
        {
            assert(ticks == 25 || (sensor_elapsed_ms == mpu_cooldown_start_ms - 5 && ticks == 5));
        }
        app_watchdog_service();
        if (sensor_elapsed_ms >= mpu_cooldown_start_ms + 2000)
        {
            assert(mpu_cooldown_waits != 0 && mpu_cooldown_storage_waits != 0 && mpu_resumed_samples >= 10);
            assert(watchdog_feeds >= 15);
            if (mpu_cooldown_start_ms < 1600)
            {
                assert(mpu_cooldown_window_waits != 0);
            }
            longjmp(sensor_stop, 1);
        }
        low_rate_mask = 0;
        sensor_elapsed_ms += ticks;
        tick += ticks;
        *last = tick;
        return;
    }
    if (activity_cadence_test != 0)
    {
        assert(ticks == 25 && ++sensor_rounds == app_sensor_watchdog_progress);
        assert(activity_samples == sensor_rounds - 1);
        assert(activity_event_pending == 0 && activity_rx_pending == 0);
        if (sensor_rounds == 120)
        {
            assert(activity_events == 2 && lvgl_notifications >= 10 && lvgl_notifications <= 16);
            longjmp(sensor_stop, 1);
        }
        *last += ticks;
        /* 实际唤醒延迟交替0/1ms，HAL帧间隔交替26/24ms。 */
        tick = *last + (sensor_rounds & 1);
        sensor_elapsed_ms += ticks;
        if (sensor_rounds >= 40 && sensor_rounds < 80)
        {
            app_task_set_power_state(0, 0, sensor_rounds & 1, 0);
        }
        else
        {
            app_task_set_power_state(1, 0, 1, 0);
        }
        return;
    }
    if (sample_retry_test != 0)
    {
        assert(++sensor_rounds == app_sensor_watchdog_progress);
        if (sample_retry_calls == 4)
        {
            assert(sample_retry_ms[1] - sample_retry_ms[0] == 5);
            if (sample_ready_after == 4)
            {
                assert(sample_retry_ms[2] - sample_retry_ms[1] == 5);
            }
            else
            {
                assert(sample_retry_ms[2] - sample_retry_ms[1] == 25);
            }
            assert(sample_retry_ms[3] - sample_retry_ms[2] == 25);
            longjmp(sensor_stop, 1);
        }
        assert(sensor_elapsed_ms < 2000);
        low_rate_mask = 0;
        sensor_elapsed_ms += ticks;
        tick += ticks;
        *last = tick;
        return;
    }
    if (baro_boundary_test != 0)
    {
        assert(ticks == APP_SENSOR_IDLE_PERIOD_MS);
        assert(++sensor_rounds == app_sensor_watchdog_progress);
        low_rate_mask = 0;
        sensor_elapsed_ms += ticks;
        tick += ticks;
        *last = tick;
        if (sensor_elapsed_ms >= 603000)
        {
            assert(baro_calls == 3);
            longjmp(sensor_stop, 1);
        }
        return;
    }
    if (reference_recovery_test != 0)
    {
        assert(ticks == 10 || ticks == 25);
        assert(++sensor_rounds == app_sensor_watchdog_progress);
        low_rate_mask = 0;
        app_watchdog_service();
        if (sensor_elapsed_ms >= 300 && reference_recovery_test == 1)
        {
            assert(reference_samples >= 10 && reference_enabled != 0);
            reference_recovery_test = 2;
            heart_enabled = 0;
            app_task_set_power_state(0, 1, 0, 0);
        }
        if (sensor_elapsed_ms >= 900)
        {
            assert(reference_enabled == 0 && reference_recovery_steps == 5 && reference_ready_ms != 0);
            assert(reference_full_samples >= 1 && reference_first_full_ms - reference_ready_ms >= 25);
            assert(reference_first_full_ms - reference_ready_ms < 50);
            longjmp(sensor_stop, 1);
        }
        sensor_elapsed_ms += ticks;
        tick += ticks;
        *last = tick;
        return;
    }
    if (environment_test != 0)
    {
        assert(++sensor_rounds == app_sensor_watchdog_progress);
        if (environment_sleep_retry_test != 0 && environment_retry_writes != 0 && environment_retry_writes < 3)
        {
            assert(sport_baro_sleeping == 0);
        }
        if (app_task_is_screen_off() != 0)
        {
            assert(ticks == 25 && aht_period_ms == 600000 && battery_sleep_mode != 0);
        }
        else
        {
            assert(ticks == 25 && aht_period_ms == 1000 && battery_sleep_mode == 0);
        }
        low_rate_mask = 0;
        app_watchdog_service();
        if (sensor_elapsed_ms >= 10000 && environment_stage == 0)
        {
            environment_stage = 1;
            app_task_set_power_state(1, 0, 1, 0);
        }
        else if (sensor_elapsed_ms >= 625000 && environment_stage == 1)
        {
            assert(environment_aht_windows == 1);
            environment_stage = 2;
            app_task_set_power_state(0, 0, 0, 0);
        }
        else if (sensor_elapsed_ms >= 635000 && environment_stage == 2)
        {
            environment_stage = 3;
            app_task_set_power_state(1, 0, 1, 0);
        }
        if (sensor_elapsed_ms >= 1860000)
        {
            assert(environment_reads == 7 && environment_history == 7 && environment_aht_windows == 3);
            if (environment_early_close != 0)
            {
                assert(environment_aht_rounds == 2);
            }
            if (environment_sleep_retry_test != 0)
            {
                assert(environment_retry_writes == 3 && environment_standby_writes == 9);
            }
            longjmp(sensor_stop, 1);
        }
        sensor_elapsed_ms += ticks;
        tick += ticks;
        *last = tick;
        return;
    }
    if (sensor_timing.mode != 0)
    {
        TickType_t wait = (TickType_t)(*last + ticks - tick);
        assert(ticks == 10);
        *last += ticks;
        sensor_timing_wait(wait);
        return;
    }
    if (background_test != 0)
    {
        assert(ticks == 25);
        assert(++sensor_rounds == app_sensor_watchdog_progress);
        app_watchdog_service();
        if (sensor_elapsed_ms >= 6000 && sensor_elapsed_ms < 8000)
        {
            if (background_test == 1)
            {
                app_task_set_power_state(0, 1, 0, 0);
            }
            else if (cal_begins == 0)
            {
                manual_request = 1;
            }
        }
        if (sensor_elapsed_ms >= 8000)
        {
            app_task_set_power_state(0, 0, 0, 0);
        }
        if (sensor_elapsed_ms >= 14500)
        {
            assert(background_samples >= 570 && background_samples <= 581);
            assert(motion_samples == 0);
            assert(cal_begins == 0 && saves == 0);
            assert(background_wakes == 0 && background_sleeps == 1 && background_sleeping != 0);
            assert((uint32_t)(tick - background_start_ms) == sensor_elapsed_ms);
            assert(watchdog_feeds > 100 && battery_samples >= 14);
            longjmp(sensor_stop, 1);
        }
        low_rate_mask = 0;
        sensor_elapsed_ms += ticks;
        tick += ticks;
        *last = tick;
        return;
    }
    if (touch_sleep_test != 0)
    {
        assert(touch_blocks == 1U && touch_samples == 2U && ticks == APP_TOUCH_PERIOD_MS);
        assert(*last == tick);
        longjmp(touch_stop, 1);
    }
    if (sport_test != 0)
    {
        uint32_t finish_ms = 16000;
        if (heart_store_test != 0 && uptime_io_active != 0 && storage_address < 0xC0)
        {
            heart_store_pending = 1;
        }
        if (weather_task_test != 0 && weather_task_updated == 0 && uptime_io_active != 0 && storage_address < 0xC0)
        {
            static const char update[] = "WEATHER,61,-53,81\n";
            app_weather_receive((const uint8_t *)update, sizeof(update) - 1, tick);
            app_weather_store_sync();
            weather_task_updated = 1;
        }
        if (sport_test == 3U)
        {
            finish_ms = 1202000U;
        }
        assert(ticks == 10U || ticks == 25U);
        assert(++sensor_rounds == app_sensor_watchdog_progress);
        if (sport_active != 0)
        {
            assert(ticks == 10 && mock_imu_period == 10 && reference_enabled != 0);
            assert(sport_baro_sleeping != 0 && baro_calls == 0 && sport_compass_standby == 1);
            assert(heart_enabled == ((uint32_t)(tick - sport_cycle_ms) % 10000 < 5000));
            if (sport_first_ms == UINT32_MAX)
            {
                sport_first_ms = sensor_elapsed_ms;
            }
        }
        if (sensor_elapsed_ms >= 600U && sensor_elapsed_ms < finish_ms)
        {
            app_task_set_power_state(1, 0, 1, 1); /* 熄屏仍保持运动频率。 */
        }
        if (sensor_elapsed_ms >= finish_ms)
        {
            app_task_set_power_state(0, 0, 0, 0);
        }
        if (sensor_elapsed_ms >= finish_ms + 6000)
        {
            uint32_t seconds;
            assert(sport_active == 0 && sport_baro_sleeping != 0);
            if (sport_test == 3)
            {
                assert(baro_calls != 0);
            }
            else
            {
                assert(baro_calls == 0);
            }
            assert(sport_samples >= 1590 && sport_save_calls != 0 && sport_aht_after != 0);
            if (sport_test == 3U)
            {
                assert(uptime_writes == 2U && app_uptime_get_saved(&seconds) && seconds == 1200U);
                if (weather_task_test != 0)
                {
                    assert(weather_task_updated != 0 && weather_writes == 2 && critical_depth == 0);
                    assert(memcmp(uptime_eeprom + 0xD0, "WTH1", 4) == 0);
                    assert(memcmp(uptime_eeprom + 0xE0, "WTH1", 4) == 0);
                    assert(saves == 0);
                }
                if (heart_store_test != 0)
                {
                    assert(heart_store_writes == 3 && heart_store_phase == 0 && uptime_io_active == 0);
                }
            }
            if (sport_test == 2U)
            {
                assert(saves == 0 && sport_save_steps == 0 && sport_first_ms == 0);
            }
            longjmp(sensor_stop, 1);
        }
        app_watchdog_service();
        sensor_elapsed_ms += ticks;
        tick += ticks;
        *last = tick;
        return;
    }
    if (sleep_test != 0)
    {
        assert(ticks > 0 && ticks <= 25);
        if (ticks == 25)
        {
            ++sleep_idle_waits;
            assert(lvgl_notifications <= sensor_elapsed_ms / 200);
        }
        if (heart_enabled != 0 && (uint32_t)(tick - sleep_window_ms) >= 100U)
        {
            assert(ticks == 10U);
        }
        assert(++sensor_rounds == app_sensor_watchdog_progress);
        /* 空闲等待不额外喂狗，双任务真实进度必须使下降沿间隔小于芯片最短900ms超时。 */
        assert((uint32_t)(tick - watchdog_last_falling_ms) < 900);
        app_watchdog_service();
        if (sleep_stationary_test != 0)
        {
            assert(app_task_sleep_poll_ms() == 200);
            if (ticks == 25 && sensor_elapsed_ms >= 10000 && app_task_is_screen_off() != 0)
            {
                app_lvgl_wait(APP_IDLE_POLL_MS, 1);
                ++stationary_idle_waits;
                stationary_seen_idle = 1;
            }
            /* 连续静止后仍保持40Hz；400ms短动作必须被读取，亮屏/心率/恢复沿用原节拍。 */
            if (stationary_seen_idle != 0 && sensor_elapsed_ms >= 12000)
            {
                stationary_transition_seen = 1;
                assert(stationary_idle_waits >= 9 && stationary_short_motion_samples >= 2);
                if (sleep_stationary_test == 4)
                {
                    assert(ticks == 25 && app_task_is_screen_off() == 0);
                }
                else if (sleep_stationary_test == 5)
                {
                    assert(ticks == 10 && heart_enabled != 0 && reference_enabled != 0);
                }
                else
                {
                    assert(ticks == 25);
                    assert(stationary_report == 0 || stationary_recovery_active != 0);
                }
                longjmp(sensor_stop, 1);
            }
        }
        if (sleep_recovery_test != 0 && sensor_elapsed_ms >= 14500U)
        {
            assert(sleep_recovery_steps == 16U && sleep_recovery_sample != 0);
            assert(sleep_imu != 0 && sleep_pose_samples >= 50);
            assert(watchdog_feeds > 60 && battery_samples >= 14);
            longjmp(sensor_stop, 1);
        }
        if (sensor_elapsed_ms >= 1212000U)
        {
            app_task_set_power_state(0, 0, 0, 0);
        }
        if (sensor_elapsed_ms >= 1214000U)
        {
            uint32_t seconds;
            assert(uptime_writes >= 2U && app_uptime_get_saved(&seconds) && seconds >= 1200U);
            assert(sleep_heart_starts == 2 && sleep_history == 5);
            assert(sleep_pose_samples >= 47000 && sleep_pose_samples <= 49000);
            assert(sleep_imu != 0 && sleep_baro != 0);
            assert(watchdog_feeds > 5900 && battery_samples > 1200);
            /* 温湿度10分钟窗口减少短周期服务；稳态等待总时长不能超过本轮模拟时间。 */
            assert(sleep_idle_waits > 5700 && sleep_idle_waits <= sensor_elapsed_ms / 25);
            assert(battery_sleep_mode == 0);
            longjmp(sensor_stop, 1);
        }
        sensor_elapsed_ms += ticks;
        tick += ticks;
        if (sleep_stationary_test == 4 && sensor_elapsed_ms >= 12000)
        {
            app_task_set_power_state(0, 0, 0, 0);
        }
        if (sleep_stationary_test == 5 && sensor_elapsed_ms >= 12000)
        {
            heart_enabled = 1;
            sleep_window_ms = tick;
        }
        *last = tick;
        return;
    }
    if (touch_inits != 0)
    {
        uint32_t expected = APP_TOUCH_PERIOD_MS;
        if ((s_power_state & APP_POWER_IDLE) != 0)
        {
            expected = APP_IDLE_POLL_MS;
        }
        assert(ticks == expected);
        assert(last != NULL && touch_inits == 1 && touch_samples == 1);
        if (touch_work_ms >= APP_TOUCH_PERIOD_MS)
        {
            assert(*last == tick); /* 读取超期后不补跑。 */
        }
        else
        {
            assert(*last == tick - touch_work_ms);
        }
        longjmp(touch_stop, 1);
    }
    assert(last != NULL && (ticks == 10U || ticks == APP_SENSOR_TASK_PERIOD || ticks == APP_SENSOR_IDLE_PERIOD_MS || ticks == APP_SENSOR_SLEEP_POLL_MS || ticks == APP_SENSOR_ENVIRONMENT_POLL_MS));
    if (heart_enabled != 0)
    {
        assert(ticks == 10U);
    }
    assert(hardware_count == 5 && battery_samples <= 1 + sensor_elapsed_ms / 1000);
    assert(battery_samples >= sensor_elapsed_ms / 1000);
    if (lvgl_wait_test == 0)
    {
        assert(low_rate_mask == 1U || low_rate_mask == 2U || low_rate_mask == 4U);
    }
    low_rate_mask = 0;
    assert(!rtc_done && !ble_done);
    ++sensor_rounds;
    sensor_elapsed_ms += ticks;
    assert(recovery_steps == baro_recovery_steps + background_recovery_steps + mag_recovery_steps);
    assert(app_sensor_watchdog_progress == sensor_rounds);
    if (power_profile != 0 && heart_enabled != 0 && sensor_rounds == 1U)
    {
        heart_enabled = 0; /* 下一轮必须恢复原姿态/校准采样档位。 */
    }
    if (sensor_rounds < 2 || (baro_cadence != 0 && sensor_rounds < 150 * baro_cadence))
    {
        tick += ticks;
        *last = tick;
        return;
    }
    longjmp(sensor_stop, 1);
}
void App_Display_Init(void)
{
    assert(task_count == 1 && hardware_count == 0);
    assert(ble_powered && !ble_at_started && watchdog_enables == 0);
    assert(ble_power_tick - ble_begin_tick >= KT6368A_DISCHARGE_MS);
    tick += 650;
    displayed = 1;
}
void lv_refr_now(void *display)
{
    unsigned int i, feeds;
    assert(display == NULL && displayed && !rtc_done && !ble_done);
    assert(watchdog_enables == 1 && app_sensor_watchdog_progress == 0);
    assert(display_progress_callback != NULL);
    if (first_frame_stall != 0)
    {
        tick += 5000U;
        assert(watchdog_feeds == 0 && task_count == 1);
        longjmp(stop, 3);
    }
    if (first_frame_slow != 0 || first_frame_deadline != 0)
    {
        for (i = 0; i < first_frame_chunks; ++i)
        {
            tick += first_frame_chunk_ms; /* 模拟长首帧，按最短900ms检查有效下降沿间隔。 */
            assert((uint32_t)(tick - watchdog_last_falling_ms) < 900U);
            display_progress_callback();
        }
        if (first_frame_deadline != 0)
        {
            tick += 3500U;
            feeds = watchdog_feeds;
            display_progress_callback();
            tick += 100U;
            display_progress_callback();
            assert(watchdog_feeds == feeds && !frame);
            longjmp(stop, 4);
        }
    }
    frame = 1;
}
void lv_port_disp_set_progress_callback(void (*callback)(void))
{
    display_progress_callback = callback;
}
void App_Display_Service(void)
{
    unsigned int i, feeds, yields_before;
    TickType_t callback_tick;
    assert(frame);
    ++service_count;
    if (lvgl_wait_test != 0 && rtc_done != 0 && ble_done != 0)
    {
        if (lvgl_waits == 0)
        {
            app_task_wake_from_isr();
        }
        else if (lvgl_waits == 1 && wake_polls == 0)
        {
            wake_key_active = 1;
        }
    }
    if (runtime_render != 0)
    {
        if (service_count == 2U && runtime_render == 2U)
        {
            runtime_sensor_stalled = 1;
        }
        if (service_count == 2U && runtime_render == 3U)
        {
            runtime_chunks = 40U;
        }
        feeds = watchdog_feeds;
        for (i = 0; i < runtime_chunks; ++i)
        {
            tick += runtime_chunk_ms; /* DMA已完成，模拟CPU持续渲染，不走DMA等待。 */
            yields_before = render_yields;
            callback_tick = tick;
            if (display_progress_callback != NULL)
            {
                display_progress_callback();
            }
            /* 有效分块必须让出一次CPU；超过5s预算后不延时也不再喂狗。 */
            if ((uint32_t)(callback_tick - app_watchdog.render_started_ms) < APP_WATCHDOG_RENDER_TIMEOUT_MS)
            {
                assert(render_yields == yields_before + 1U);
            }
            else
            {
                assert(render_yields == yields_before);
            }
            if (service_count == 1U || runtime_render == 1U)
            {
                assert((uint32_t)(tick - watchdog_last_falling_ms) < 900U);
            }
        }
        if (service_count == 2U)
        {
            assert(sensor_ran && render_yields != 0 && app_watchdog.sensor_started != 0);
            if (runtime_render == 1U)
            {
                assert(watchdog_feeds > feeds);
            }
            else
            {
                assert((uint32_t)(tick - watchdog_last_falling_ms) >= 900U);
            }
            longjmp(stop, 5);
        }
    }
}
void watch_rtc_init_begin(void)
{
    assert(frame && task_count == 3);
    rtc_begin_tick = tick;
}
uint8_t watch_rtc_init_is_pending(void)
{
    return rtc_done == 0;
}
HAL_StatusTypeDef watch_rtc_init_service(void)
{
    uint32_t ready_ms = 5000;
    if (rtc_runtime_recovery != 0)
    {
        ready_ms = 120;
    }
    if ((uint32_t)(tick - rtc_begin_tick) < ready_ms)
    {
        return HAL_BUSY;
    }
    if (rtc_runtime_recovery != 0 && rtc_done == 0)
    {
        rtc_boot_expected_ms = tick;
    }
    rtc_done = 1;
    if (fail_devices || rtc_runtime_phase == 1 || (late_lse != 0 && (uint32_t)(tick - rtc_begin_tick) < 6000))
    {
        return HAL_TIMEOUT;
    }
    return HAL_OK;
}
void kt6368a_init_begin(void)
{
    assert((!displayed && !frame && task_count == 1) || (frame && task_count == 3));
    ble_begin_tick = tick;
    ble_powered = 0;
    ble_at_started = 0;
}
void kt6368a_set_rx_callback(void (*callback)(void))
{
    assert(callback != NULL);
}
uint8_t kt6368a_rx_pending(void)
{
    return activity_rx_pending;
}
uint8_t kt6368a_init_is_pending(void)
{
    if (sleep_stationary_test != 0 && hardware_count == 5)
    {
        return 0;
    }
    return ble_done == 0;
}
HAL_StatusTypeDef kt6368a_init_service(void)
{
    if (ble_powered == 0)
    {
        if ((uint32_t)(tick - ble_begin_tick) >= KT6368A_DISCHARGE_MS)
        {
            ble_powered = 1;
            ble_power_tick = tick;
        }
        return HAL_BUSY;
    }
    if ((uint32_t)(tick - ble_power_tick) < KT6368A_BOOT_DELAY_MS)
    {
        return HAL_BUSY;
    }
    if (ble_at_started == 0)
    {
        ble_at_started = 1;
        ble_at_tick = tick;
    }
    if ((uint32_t)(tick - ble_at_tick) < 500)
    {
        return HAL_BUSY;
    }
    ble_done = 1;
    if (fail_devices)
    {
        return HAL_TIMEOUT;
    }
    return HAL_OK;
}
void my_i2c_init(my_i2c_bus_t bus)
{
    assert(bus == MY_I2C_BUS_SENSOR && frame && !ble_done && !rtc_done);
    assert(hardware_count++ == 0);
}
uint8_t my_mpu6050_init(void)
{
    assert(hardware_count++ == 1);
    return fail_devices;
}
uint8_t spl006_init(void)
{
    assert(hardware_count++ == 2);
    return fail_devices;
}
uint8_t lsm303dlhc_mag_init_mode(uint8_t sleeping)
{
    assert(sleeping == 1);
    assert(hardware_count++ == 3);
    return fail_devices;
}
em7028_result em7028_init(void)
{
    assert(hardware_count++ == 4);
    if (fail_devices)
    {
        return EM7028_ERROR;
    }
    return EM7028_OK;
}
uint8_t watch_rtc_is_synced(void)
{
    if (late_lse != 0)
    {
        return (uint32_t)(tick - rtc_begin_tick) >= 6000;
    }
    if (rtc_runtime_phase == 1)
    {
        return 0;
    }
    return rtc_done;
}
uint8_t watch_rtc_get_day_key(uint16_t *day)
{
    if (late_lse != 0 && watch_rtc_is_synced() == 0)
    {
        return 1;
    }
    *day = 1;
    return 0;
}
void app_imu_set_day(uint16_t day, uint8_t restored)
{
    assert(day == 1 && restored <= 1);
    calendar_recovered = restored;
}
void app_imu_activity_service(void)
{
}
void lsm303dlhc_accel_recover_begin(void)
{
}
app_compass_service_state app_imu_compass_service(uint8_t active, uint8_t read_sensors)
{
    assert(active <= 1 && read_sensors <= 1);
    if (mot_test != 0)
    {
        assert(!active);
    }
    if (sport_active != 0 && sport_test != 0)
    {
        assert(active == 0 && sport_compass_standby == 0);
        ++sport_compass_standby;
    }
    if (mot_test == MOT_TEST_COMPASS_OFFLINE)
    {
        ++mot_compass_calls;
        if (mot_waits == 1)
        {
            return APP_COMPASS_SERVICE_BUSY;
        }
        return APP_COMPASS_SERVICE_RETRY;
    }
    return APP_COMPASS_SERVICE_IDLE;
}

void app_imu_cancel_mag_calibration(void)
{
    assert(app_task_is_screen_off() || (s_power_state & APP_POWER_SPORT) != 0);
}

uint8_t app_imu_mag_cal_active(void)
{
    return app_imu_is_calibrating();
}

uint8_t app_imu_can_enter_mot(uint32_t now_ms)
{
    assert(now_ms == tick);
    return mot_test != 0 && mot_waits == 0 && sensor_elapsed_ms >= 6000;
}

uint8_t app_imu_enter_mot(void)
{
    assert(mot_test != 0 && !mot_armed && mock_imu_period == 25 && !heart_enabled);
    mot_armed = 1;
    mot_enter_ms = tick;
    mot_samples_at_entry = mot_samples;
    mot_heart_cycle_ms = sleep_cycle_ms;
    return 0;
}

void app_imu_exit_mot(uint8_t accel_reference)
{
    assert(mot_waits >= 3 && mot_test != 0 && !s_sensor_mot_sleeping);
    mot_exit_reference = accel_reference;
    mot_exit_ms = tick;
    mot_armed = mot_woken = 0;
    if (mot_test == MOT_TEST_HEART || mot_test == MOT_TEST_HEART_FAST || mot_test == MOT_TEST_SPORT)
    {
        assert(accel_reference == 1);
    }
    else
    {
        assert(accel_reference == 0);
    }
}

uint8_t app_imu_mot_health_check(void)
{
    assert(mot_test == MOT_TEST_HEALTH || mot_test == MOT_TEST_BARO);
    ++mot_health_checks;
    assert((uint32_t)(tick - mot_enter_ms) == 60000 * mot_health_checks);
    return mot_test == MOT_TEST_HEALTH;
}

uint8_t app_imu_mot_poll(void)
{
    assert(mot_test != 0 && mot_armed && !mot_woken);
    ++mot_polls;
    assert((uint32_t)(tick - mot_enter_ms) == 400 * mot_polls);
    return (mot_test == MOT_TEST_POLL && mot_polls == 3) ||
           (mot_test == MOT_TEST_COMPASS_OFFLINE && mot_polls == 16);
}

uint8_t my_mpu6050_mot_armed(void)
{
    return mot_armed;
}

uint8_t my_mpu6050_mot_woken(void)
{
    return mot_woken;
}

void my_mpu6050_set_mot_callback(void (*callback)(void))
{
    mot_irq_callback = callback;
}
void App_IMU_Init(void)
{
    assert(hardware_count == 5);
}
uint8_t app_baro_calibration_pending(void)
{
    return (baro_cadence == 2 && baro_calls == 1 && sensor_elapsed_ms >= 2000) ||
           (baro_boundary_test != 0 && baro_calls == 1 && sensor_elapsed_ms >= 299000);
}
void App_Baro_Init(void)
{
    assert(hardware_count == 5);
}
void app_heart_init(void)
{
    assert(hardware_count == 5);
    heart_store_pending = heart_store_test;
    sleep_cycle_ms = tick - sleep_heart_advance_ms;
}
uint8_t app_heart_store_service(uint8_t allow_start)
{
    static bl24c02_transfer_struct io;
    static uint8_t record[8] = {'H', 'R', 1, 1, 0, 0, 0, 0};
    uint8_t result;
    if (heart_store_test == 0)
    {
        return 0;
    }
    if (heart_store_phase == 0)
    {
        if (allow_start == 0 || heart_store_pending == 0)
        {
            return 0;
        }
        assert(mock_cal_state == MPU6050_CAL_IDLE);
        heart_store_pending = 0;
        bl24c02_transfer_begin(&io, 0xF0, record, sizeof(record), 1);
        heart_store_phase = 1;
        return 1;
    }
    result = bl24c02_transfer_step(&io);
    if (result == 2)
    {
        return 1;
    }
    assert(result == 0);
    if (heart_store_phase == 1)
    {
        bl24c02_transfer_begin(&io, 0xF0, record, sizeof(record), 0);
        heart_store_phase = 2;
        return 1;
    }
    heart_store_phase = 0;
    return 0;
}
void app_heart_set_sport_mode(uint8_t enabled)
{
    sport_active = enabled;
    if (enabled != 0)
    {
        sport_cycle_ms = tick;
    }
    heart_enabled = enabled;
}
uint8_t app_heart_sleep_pending(void)
{
    return app_heart_sleep_wait_ms() == 0;
}
uint32_t app_heart_sleep_wait_ms(void)
{
    uint32_t elapsed_ms = tick - sleep_cycle_ms;
    if (heart_enabled != 0 || ((sleep_test != 0 || heart_screen_test != 0) && elapsed_ms >= sleep_heart_interval_ms))
    {
        return 0;
    }
    if (sleep_test == 0 && heart_screen_test == 0)
    {
        return UINT32_MAX;
    }
    return sleep_heart_interval_ms - elapsed_ms;
}
uint8_t app_imu_is_calibrating(void)
{
    return 0;
}
uint8_t spl006_set_sleep(uint8_t sleeping)
{
    assert(sleeping <= 1U);
    if (mot_test == MOT_TEST_BARO && s_sensor_mot_sleeping != 0 && sleeping != 0)
    {
        if (mot_baro_nacks == 0)
        {
            mot_baro_first_nack_ms = tick;
        }
        else
        {
            assert((uint32_t)(tick - mot_baro_last_nack_ms) >= 400);
        }
        ++mot_baro_nacks;
        mot_baro_last_nack_ms = tick;
        return 1;
    }
    if (environment_test != 0)
    {
        if (sleeping != 0)
        {
            ++environment_standby_writes;
            if (environment_sleep_retry_test != 0 && environment_reads == 2)
            {
                ++environment_retry_writes;
                assert(environment_retry_writes <= 3);
                if (environment_retry_writes < 3)
                {
                    return 1; /* 第二个气压窗口结束时模拟两次NACK，器件仍保持转换状态。 */
                }
            }
        }
    }
    sport_baro_sleeping = sleeping;
    if (environment_test != 0 && sleeping == 0)
    {
        environment_baro_window_ms = sensor_elapsed_ms;
    }
    if (sleep_test != 0)
    {
        sleep_baro = sleeping;
        if (sleeping == 0 && app_task_is_screen_off() != 0)
        {
            sleep_environment_ms = sensor_elapsed_ms;
        }
    }
    return 0;
}
void app_aht21_set_period(uint32_t period_ms)
{
    assert(period_ms == 1000 || period_ms == 600000);
    aht_period_ms = period_ms;
    if (environment_test != 0)
    {
        environment_mode_ms = sensor_elapsed_ms;
        environment_mode_windows = 0;
        environment_last_aht_ms = UINT32_MAX;
    }
}
void app_baro_record_history(void)
{
    if (environment_test != 0)
    {
        ++environment_history;
    }
    if (sleep_test != 0 && app_task_is_screen_off() != 0)
    {
        assert(sleep_baro == 0);
        ++sleep_history;
    }
}
void app_battery_init(void)
{
    assert(hardware_count == 5);
}
void app_battery_set_sleep_mode(uint8_t sleeping)
{
    assert(sleeping <= 1);
    battery_sleep_mode = sleeping;
}
uint32_t app_battery_low_wait_ms(uint32_t now_ms)
{
    if (mot_test == MOT_TEST_POLL && s_sensor_mot_sleeping != 0 && now_ms - mot_enter_ms < 1000)
    {
        return 1000 - (now_ms - mot_enter_ms);
    }
    if (battery_deadline_test != 0 && battery_samples >= 2)
    {
        return app_battery_wait_ms(now_ms);
    }
    return UINT32_MAX;
}
uint32_t app_battery_wait_ms(uint32_t now_ms)
{
    uint32_t elapsed_ms = now_ms - battery_attempt_ms;
    if (elapsed_ms >= APP_BATTERY_PERIOD_MS)
    {
        return 0;
    }
    return APP_BATTERY_PERIOD_MS - elapsed_ms;
}
void app_battery_service(void)
{
    battery_attempt_ms = tick;
    if (battery_deadline_test != 0)
    {
        if (battery_samples == 1)
        {
            /* 模拟首个低压转换在外层节拍之后2ms才发起。 */
            tick += 2;
            battery_attempt_ms = battery_first_low_ms = tick;
        }
        else if (battery_samples >= 2)
        {
            assert(battery_attempt_ms - battery_first_low_ms == (battery_samples - 1) * 1000);
        }
        ++battery_samples;
        return;
    }
    if (mot_test != 0)
    {
        ++battery_samples;
        return;
    }
    if (environment_test != 0)
    {
        ++battery_samples;
        return;
    }
    if (sensor_timing.mode != 0)
    {
        if (battery_samples != 0)
        {
            uint32_t now = tick - sensor_timing.start_ms;
            assert(now - sensor_timing.battery_ms >= 1000 && now - sensor_timing.battery_ms <= 1200);
            sensor_timing.battery_ms = now;
        }
        ++battery_samples;
        return;
    }
    if (background_test != 0)
    {
        if (battery_samples != 0)
        {
            assert(sensor_elapsed_ms - background_battery_ms >= 1000);
            assert(sensor_elapsed_ms - background_battery_ms <= 1040);
            background_battery_ms = sensor_elapsed_ms;
        }
        ++battery_samples;
        return;
    }
    if (sleep_test != 0 || sport_test != 0)
    {
        ++battery_samples;
        return;
    }
    if (battery_samples != 0)
    {
        assert(low_rate_mask == 0);
        low_rate_mask |= 1U;
        assert(sensor_elapsed_ms >= battery_samples * 1000);
        assert(sensor_elapsed_ms < battery_samples * 1000 + 40);
    }
    ++battery_samples;
}
void my_mpu6050_zero_offset_begin(uint32_t now)
{
    assert(now == tick);
    if (background_test != 0)
    {
        assert(background_sleeping != 0 && battery_samples >= 6);
    }
    else
    {
        assert(battery_samples == 1);
    }
    ++cal_begins;
    mock_cal_state = MPU6050_CAL_WAIT_STILL;
}
mpu6050_cal_state my_mpu6050_zero_offset_state(void)
{
    return mock_cal_state;
}
void my_mpu6050_zero_offset_progress(uint16_t *stable, uint16_t *average)
{
    *stable = 0;
    *average = 0;
}
void app_aht21_init(void)
{
    assert(battery_samples == 1);
    aht_period_ms = APP_AHT21_PERIOD_MS;
}
uint8_t App_IMU_Service(uint8_t read_mag)
{
    assert(hardware_count == 5 && !rtc_done && !ble_done);
    (void)read_mag;
    if (mot_test != 0)
    {
        assert(!s_sensor_mot_sleeping);
        ++mot_samples;
        sleep_imu_sample_ms = tick;
        if (mot_samples == mot_samples_at_entry + 1 && mot_waits != 0)
        {
            assert((uint32_t)(tick - mot_exit_ms) >= (mot_exit_reference != 0 ? 10U : 25U));
        }
        return 0;
    }
    if (mpu_cooldown_test != 0)
    {
        assert(mpu_cooldown_result == 0 && mock_imu_period == 25);
        if (sensor_elapsed_ms == mpu_cooldown_start_ms - 5)
        {
            return MPU6050_DATA_NOT_READY;
        }
        if (sensor_elapsed_ms >= mpu_cooldown_start_ms + 1300)
        {
            ++mpu_resumed_samples;
        }
        return 0;
    }
    if (activity_cadence_test != 0)
    {
        assert(mock_imu_period == 25);
        if (activity_samples != 0)
        {
            assert((uint32_t)(tick - activity_last_sample) >= 24 && (uint32_t)(tick - activity_last_sample) <= 26);
        }
        activity_last_sample = tick;
        ++activity_samples;
        if (activity_samples == 10)
        {
            ++activity_sequence;
            activity_event_pending = 1;
        }
        if (activity_samples == 14)
        {
            activity_rx_pending = 1;
        }
        return 0;
    }
    if (sample_retry_test != 0)
    {
        assert(mock_imu_period == 25 && sample_retry_calls < 4);
        sample_retry_ms[sample_retry_calls++] = tick;
        if (sample_retry_calls < sample_ready_after)
        {
            return MPU6050_DATA_NOT_READY;
        }
        return 0;
    }
    if (reference_recovery_test != 0)
    {
        if (reference_enabled != 0)
        {
            assert(mock_imu_period == 10);
            ++reference_samples;
        }
        else
        {
            assert(mock_imu_period == 25 && reference_ready_ms != 0);
            assert((uint32_t)(tick - reference_ready_ms) >= 25);
            if (reference_full_samples == 0)
            {
                reference_first_full_ms = tick;
            }
            ++reference_full_samples;
        }
    }
    if (sensor_timing.mode != 0)
    {
        if (sensor_timing.started == 0)
        {
            sensor_timing.start_ms = sensor_timing.ppg_ms = tick;
            sensor_timing.started = 1;
        }
        if (sensor_timing.mode == 2)
        {
            tick += 15;
            if (sensor_rounds == 30)
            {
                tick += 120; /* 模拟一次长显示抢占。 */
            }
        }
        else if (sensor_timing.mode == 4)
        {
            tick += 10; /* 恰好到期也必须让出至少一拍。 */
        }
        else
        {
            tick += 5;
            if (read_mag != 0)
            {
                tick += 3;
            }
        }
    }
    if (background_test != 0)
    {
        assert(background_sleeping == (mock_imu_period == 25));
        if (mock_imu_period != 25)
        {
            assert((uint32_t)(tick - background_wake_ms) >= 100);
            if (motion_samples != 0)
            {
                assert((uint32_t)(tick - background_last_sample_ms) == 20);
            }
            ++motion_samples;
        }
        else
        {
            assert(mock_imu_period == 25);
            if (background_samples != 0 && (uint32_t)(tick - background_last_sample_ms) < 600)
            {
                assert((uint32_t)(tick - background_last_sample_ms) == 25);
            }
            ++background_samples;
        }
        background_last_sample_ms = tick;
    }
    if (sport_active != 0)
    {
        ++sport_samples;
    }
    if (sleep_test != 0)
    {
        assert(sleep_imu == (mock_imu_period == 25));
        if (sleep_stationary_test != 0 && mock_imu_period == 25)
        {
            if (stationary_sample_seen != 0)
            {
                assert((uint32_t)(tick - stationary_last_sample) <= 25);
            }
            stationary_sample_seen = 1;
            stationary_last_sample = tick;
            stationary_report = sensor_elapsed_ms >= 10000;
            if (sensor_elapsed_ms >= 11400 && sensor_elapsed_ms < 11800)
            {
                ++stationary_short_motion_samples;
                stationary_report = 0;
            }
            if (sleep_stationary_test <= 2 && sensor_elapsed_ms >= 12000)
            {
                stationary_report = 0; /* 持续运动时也保持25ms采样。 */
            }
        }
        sleep_imu_sample_ms = tick;
        if (sleep_recovery_steps != 0 && sleep_recovery_sample == 0)
        {
            assert(sleep_recovery_steps == 16U && (uint32_t)(tick - sleep_recovery_last_ms) >= 25U);
            sleep_recovery_sample = 1;
        }
        if (app_task_is_screen_off() != 0 && mock_imu_period == 25)
        {
            if (sleep_pose_seen != 0 && sleep_recovery_test == 0 && battery_deadline_test == 0)
            {
                assert(sensor_elapsed_ms - sleep_pose_ms >= 25);
                if (sleep_stationary_test != 0)
                {
                    assert(sensor_elapsed_ms - sleep_pose_ms <= 25);
                }
                else
                {
                    assert(sensor_elapsed_ms - sleep_pose_ms <= 50);
                }
            }
            sleep_pose_ms = sensor_elapsed_ms;
            sleep_pose_seen = 1;
            ++sleep_pose_samples;
        }
        else
        {
            sleep_pose_seen = 0;
        }
    }
    if (complete_cal != 0 && mock_cal_state == MPU6050_CAL_WAIT_STILL)
    {
        mock_cal_state = MPU6050_CAL_DONE;
    }
    else if (fail_cal != 0)
    {
        mock_cal_state = MPU6050_CAL_FAILED;
    }
    return 0;
}
uint32_t app_imu_set_sample_period(uint32_t period_ms)
{
    assert(period_ms == 10 || period_ms == 25);
    if (mock_imu_period != period_ms)
    {
        if (background_test != 0 && (mock_imu_period == 25 || period_ms == 25))
        {
            background_sleeping = period_ms == 25;
            if (background_sleeping != 0)
            {
                ++background_sleeps;
            }
            else
            {
                ++background_wakes;
                background_wake_ms = tick;
            }
        }
        if (sleep_test != 0)
        {
            sleep_imu = period_ms == 25;
            if (sleep_imu != 0 && sleep_first_seen == 0)
            {
                sleep_first_seen = 1;
                sleep_first_ms = sensor_elapsed_ms;
            }
        }
        mock_imu_period = period_ms;
    }
    if (power_profile != 0)
    {
        uint32_t expected = 25;
        if (heart_enabled != 0)
        {
            expected = 10;
        }
        assert(period_ms == expected);
    }
    return period_ms;
}
uint32_t app_imu_wrist_sequence(void)
{
    return activity_sequence;
}
void app_imu_set_accel_reference(uint8_t enabled)
{
    assert(enabled <= 1);
    reference_enabled = enabled;
}
void app_heart_get_snapshot(app_heart_struct *heart)
{
    memset(heart, 0, sizeof(*heart));
    heart->enabled = heart_enabled;
}
void App_Baro_Service(void)
{
    assert(hardware_count == 5);
    if (baro_boundary_test != 0)
    {
        static const uint32_t expected_ms[] = {1600, 300600, 601600};
        assert(baro_calls < sizeof(expected_ms) / sizeof(expected_ms[0]));
        assert(sensor_elapsed_ms >= expected_ms[baro_calls]);
        assert(sensor_elapsed_ms < expected_ms[baro_calls] + APP_SENSOR_IDLE_PERIOD_MS);
        ++baro_calls;
        return;
    }
    if (environment_test != 0)
    {
        assert(sensor_elapsed_ms - environment_baro_window_ms >= 1600);
        assert(sensor_elapsed_ms - environment_baro_window_ms < 1700);
        assert(sensor_elapsed_ms >= environment_reads * 300000 + 1600);
        assert(sensor_elapsed_ms < environment_reads * 300000 + 1900);
        ++environment_reads;
        return;
    }
    if (sensor_timing.mode != 0)
    {
        uint32_t now = tick - sensor_timing.start_ms;
        uint32_t minimum = 300000;
        if (baro_calls == 0)
        {
            minimum = 1600;
        }
        assert(now - sensor_timing.baro_ms >= minimum && now - sensor_timing.baro_ms <= minimum + 200);
        sensor_timing.baro_ms = now;
        ++baro_calls;
        return;
    }
    if (background_test != 0)
    {
        if (baro_calls == 0)
        {
            assert(sensor_elapsed_ms >= 1600 && sensor_elapsed_ms < 1640);
        }
        else
        {
            assert(sensor_elapsed_ms - background_baro_ms >= 300000);
            assert(sensor_elapsed_ms - background_baro_ms <= 300040);
        }
        background_baro_ms = sensor_elapsed_ms;
        ++baro_calls;
        return;
    }
    if (sport_test != 0)
    {
        assert(sport_active == 0 && sport_baro_sleeping == 0);
        ++baro_calls;
        return;
    }
    if (sleep_test != 0)
    {
        assert(sleep_baro == 0);
        if (app_task_is_screen_off() != 0)
        {
            assert(sensor_elapsed_ms - sleep_environment_ms >= 1600U);
            assert(sensor_elapsed_ms - sleep_environment_ms < 1700);
            assert(sensor_elapsed_ms >= baro_calls * 300000 + 1600);
            assert(sensor_elapsed_ms < baro_calls * 300000 + 1900);
        }
        ++baro_calls;
        return;
    }
    assert(low_rate_mask == 0);
    low_rate_mask |= 2U;
    ++baro_calls;
    if (baro_cadence == 2 && baro_calls == 2)
    {
        assert(sensor_elapsed_ms >= 3600 && sensor_elapsed_ms < 3640);
    }
    else
    {
        assert(sensor_elapsed_ms >= 1600 + (baro_calls - 1) * 300000);
        assert(sensor_elapsed_ms < 1640 + (baro_calls - 1) * 300000);
    }
}
uint8_t app_heart_service(void)
{
    uint8_t bus_used = 0;
    if (sensor_timing.mode != 0)
    {
        sensor_timing.loop_ms = tick;
        if (sensor_timing.started == 0)
        {
            sensor_timing.start_ms = sensor_timing.ppg_ms = tick;
            sensor_timing.started = 1;
        }
    }
    assert(hardware_count == 5 && !rtc_done && !ble_done);
    if (mot_test != 0)
    {
        assert(!s_sensor_mot_sleeping);
    }
    if (sensor_timing.mode != 0 && (uint32_t)(tick - sensor_timing.ppg_ms) >= 30)
    {
        sensor_timing.ppg_ms = tick;
        tick += 3;
        bus_used = 1;
        ++sensor_timing.ppg_reads;
    }
    if (sport_active != 0)
    {
        heart_enabled = (uint32_t)(tick - sport_cycle_ms) % 10000 < 5000;
        return bus_used;
    }
    if (sleep_test != 0 || heart_screen_test != 0)
    {
        if (sleep_test != 0 && heart_enabled != 0 && (uint32_t)(tick - sleep_window_ms) > 100U)
        {
            /* 100ms预热边界先读PPG，紧接着产生首个MPU参考；后续各拍保持新鲜。 */
            assert(sleep_imu == 0 && (uint32_t)(tick - sleep_imu_sample_ms) <= 50U);
        }
        if (heart_enabled == 0 && (uint32_t)(tick - sleep_cycle_ms) >= sleep_heart_interval_ms)
        {
            sleep_cycle_ms += (uint32_t)(tick - sleep_cycle_ms) / sleep_heart_interval_ms * sleep_heart_interval_ms;
            sleep_window_ms = tick;
            heart_enabled = 1;
            ++sleep_heart_starts;
        }
        if (heart_enabled != 0 && (uint32_t)(tick - sleep_window_ms) >= sleep_heart_duration_ms)
        {
            heart_enabled = 0;
        }
    }
    return bus_used;
}
void app_aht21_service(void)
{
    assert(hardware_count == 5 && !rtc_done && !ble_done);
    if (environment_test != 0)
    {
        if (app_task_is_screen_off() != 0)
        {
            assert(aht_period_ms == 600000);
            if (environment_last_aht_ms == UINT32_MAX || sensor_elapsed_ms - environment_last_aht_ms > 1000)
            {
                ++environment_mode_windows;
                ++environment_aht_windows;
                assert(sensor_elapsed_ms - environment_mode_ms >= environment_mode_windows * 600000);
                assert(sensor_elapsed_ms - environment_mode_ms < environment_mode_windows * 600000 + 200);
                environment_aht_window_ms = sensor_elapsed_ms;
                environment_aht_rounds = 1;
            }
            else
            {
                assert(sensor_elapsed_ms - environment_last_aht_ms <= 200);
                ++environment_aht_rounds;
            }
            assert(sensor_elapsed_ms - environment_aht_window_ms <= 1600);
        }
        else
        {
            assert(aht_period_ms == 1000);
        }
        environment_last_aht_ms = sensor_elapsed_ms;
        return;
    }
    if (sport_test != 0)
    {
        assert(sport_active == 0);
        ++sport_aht_after;
        return;
    }
    if (sleep_test != 0 || heart_screen_test != 0)
    {
        return;
    }
    assert(low_rate_mask == 0);
    low_rate_mask |= 4U;
}
uint8_t app_aht21_is_busy(void)
{
    /* 默认视为始终有在途工作，保留其它场景固定1.6s窗口与旧断言。
     * 提前收尾模式：首轮触发算忙，第二轮读回后无在途即结束，模拟一次快速采样的收尾。 */
    if (environment_early_close != 0)
    {
        return environment_aht_rounds < 2;
    }
    return 1;
}
void app_touch_init(void)
{
    assert(frame && sensor_ran && hardware_count == 5);
    ++touch_inits;
}
void app_touch_service(void)
{
    assert(touch_inits == 1);
    ++touch_samples;
    tick += touch_work_ms;
}
uint8_t app_touch_is_sleeping(void)
{
    uint8_t sleeping = touch_sleep_test != 0 && (s_power_state & APP_POWER_SCREEN_OFF) != 0;
    if (sleeping != 0 && touch_sleep_test == 2U)
    {
        /* PA4通知先于ulTaskNotifyTake到达，也不能丢失。 */
        app_task_set_power_state(0, 0, 0, 0);
    }
    return sleeping;
}
uint32_t app_touch_sleep_retry_ms(void)
{
    /* 触摸休眠退避由app_touch自身测试覆盖；本harness聚焦sensor/LVGL，默认非退避返回0走正常节拍。 */
    return 0;
}
int main(int argc, char **argv)
{
    if (argc > 1 && strncmp(argv[1], "mot_", 4) == 0)
    {
        const char *const modes[] = {
            "mot_irq", "mot_screen", "mot_sport", "mot_heart", "mot_heart_fast", "mot_health", "mot_baro", "mot_poll",
            "mot_compass_offline"
        };
        unsigned i;
        for (i = 0; i < sizeof(modes) / sizeof(modes[0]); ++i)
        {
            if (strcmp(argv[1], modes[i]) == 0)
            {
                mot_test = i + 1;
                break;
            }
        }
        assert(mot_test != 0);
        sleep_test = displayed = 1;
        s_sensor_task_handle = &mot_notifications;
        s_lvgl_task_handle = &lvgl_notifications;
        tick = UINT32_MAX - 3000;
        if (mot_test == MOT_TEST_HEART_FAST)
        {
            sleep_heart_interval_ms = 60000;
        }
        if (mot_test == MOT_TEST_HEART || mot_test == MOT_TEST_HEART_FAST)
        {
            sleep_heart_advance_ms = sleep_heart_interval_ms - 8223; /* 到期落在两次400ms心跳之间。 */
            sleep_heart_duration_ms = 600;
        }
        app_watchdog_begin();
        frame = 1;
        app_task_set_power_state(1, 0, 1, 0);
        if (setjmp(sensor_stop) == 0)
        {
            app_sensor_task(NULL);
        }
        assert(!mot_armed && app_task_sleep_poll_ms() == 200 && mot_waits >= 3);
        if (mot_test == MOT_TEST_BARO)
        {
            assert(baro_calls == 2 && mot_health_checks == 4);
            assert((uint32_t)(mot_baro_last_nack_ms - mot_baro_first_nack_ms) >= 1200);
            puts("PASS: continuous barometer standby NACKs use 400ms spacing in MOT.");
        }
        else
        {
            assert(mot_health_checks == (unsigned)(mot_test == MOT_TEST_HEALTH));
        }
        if (mot_test == MOT_TEST_POLL)
        {
            assert(mot_polls == 3 && (uint32_t)(mot_exit_ms - mot_enter_ms) == 1200 && irq_yields == 0);
        }
        if (mot_test == MOT_TEST_COMPASS_OFFLINE)
        {
            assert(mot_polls == 16 && (uint32_t)(mot_exit_ms - mot_enter_ms) == 6400 && mot_compass_calls > mot_polls);
        }
        assert(watchdog_feeds > 2);
        printf("PASS: %s preserves MPU/PPG/compass isolation and watchdog progress, then resumes with fresh samples.\n", argv[1]);
        return 0;
    }
    int result;
    if (argc > 1 && strcmp(argv[1], "battery_sleep_deadline") == 0)
    {
        battery_deadline_test = sleep_test = displayed = 1;
        tick = UINT32_MAX - 1500;
        app_watchdog_begin();
        frame = 1;
        app_task_set_power_state(1, 0, 1, 0);
        if (setjmp(sensor_stop) == 0)
        {
            app_sensor_task(NULL);
        }
        puts("PASS: non-MOT screen-off battery confirmations use both 1000ms ADC deadlines after a 2ms offset and tick wrap.");
        return 0;
    }
    if (argc > 1 && strncmp(argv[1], "mpu_cooldown", 12) == 0)
    {
        mpu_cooldown_test = sleep_test = displayed = 1;
        tick = 1000;
        if (strstr(argv[1], "wrap") != NULL)
        {
            tick = UINT32_MAX - 2500;
        }
        if (strstr(argv[1], "window") != NULL)
        {
            mpu_cooldown_start_ms = 505;
        }
        app_watchdog_begin();
        frame = 1;
        app_task_set_power_state(1, 0, 1, 0);
        if (setjmp(sensor_stop) == 0)
        {
            app_sensor_task(NULL);
        }
        puts("PASS: MPU cooldown clears 5ms retries, uses 200ms idle/100ms environment/25ms storage, preserves watchdog progress and resumes 25ms sampling across tick wrap.");
        return 0;
    }
    if (argc > 1 && strncmp(argv[1], "activity_cadence", 16) == 0)
    {
        activity_cadence_test = sleep_test = displayed = frame = 1;
        tick = 1000;
        if (strcmp(argv[1], "activity_cadence_wrap") == 0)
        {
            tick = UINT32_MAX - 1000;
        }
        activity_last_notify = tick;
        s_lvgl_task_handle = &lvgl_notifications;
        app_task_set_power_state(1, 0, 1, 0);
        if (setjmp(sensor_stop) == 0)
        {
            app_sensor_task(NULL);
        }
        puts("PASS: 24/26ms jitter and 40 screen transitions retain every background frame; LVGL is divided to 200ms with immediate wrist/UART notifications, including tick wrap.");
        return 0;
    }
    if (argc > 1 && strncmp(argv[1], "sample_retry", 12) == 0)
    {
        sample_retry_test = displayed = 1;
        tick = 1000;
        if (strstr(argv[1], "success") != NULL)
        {
            sample_ready_after = 2;
        }
        if (strstr(argv[1], "wrap") != NULL)
        {
            tick = UINT32_MAX - 250;
        }
        app_watchdog_begin();
        frame = 1;
        if (strstr(argv[1], "sleep") != NULL)
        {
            app_task_set_power_state(1, 0, 1, 0);
        }
        if (setjmp(sensor_stop) == 0)
        {
            app_sensor_task(NULL);
        }
        puts("PASS: 40Hz NOT_READY keeps pending frame, retries twice at 5ms and bounds a missing conversion before the next 25ms cycle.");
        return 0;
    }
    if (argc > 1 && strncmp(argv[1], "baro_calibration_boundary", 25) == 0)
    {
        baro_boundary_test = restored_mode = displayed = 1;
        tick = 1000;
        if (strcmp(argv[1], "baro_calibration_boundary_wrap") == 0)
        {
            tick = UINT32_MAX - 299500;
        }
        app_watchdog_begin();
        frame = 1;
        app_task_set_power_state(0, 0, 0, 0);
        if (setjmp(sensor_stop) == 0)
        {
            app_sensor_task(NULL);
        }
        puts("PASS: calibration spanning the five-minute deadline consumes that deadline and preserves the next periodic window, including tick wrap.");
        return 0;
    }
    if (argc > 1 && strcmp(argv[1], "reference_recovery") == 0)
    {
        reference_recovery_test = restored_mode = heart_enabled = displayed = 1;
        tick = 1000;
        app_watchdog_begin();
        frame = 1;
        if (setjmp(sensor_stop) == 0)
        {
            app_sensor_task(NULL);
        }
        puts("PASS: 100Hz heart acceleration reference returns to 40Hz after MPU recovery and a new 25ms conversion.");
        return 0;
    }
    if (argc > 1 && strncmp(argv[1], "environment_policy", 18) == 0)
    {
        environment_test = restored_mode = displayed = 1;
        tick = 1000;
        if (strcmp(argv[1], "environment_policy_wrap") == 0)
        {
            tick = UINT32_MAX - 10000;
        }
        environment_sleep_retry_test = strcmp(argv[1], "environment_policy_sleep_retry") == 0;
        environment_early_close = strcmp(argv[1], "environment_policy_early") == 0;
        app_watchdog_begin();
        frame = 1;
        if (setjmp(sensor_stop) == 0)
        {
            app_sensor_task(NULL);
        }
        puts("PASS: independent 5min barometer and screen-off 10min/screen-on 1s AHT periods survive two screen transitions and tick wrap.");
        if (environment_sleep_retry_test != 0)
        {
            puts("PASS: two barometer standby NACKs retain the bus, retry only standby, stop on ACK and preserve reads/history/5min deadlines.");
        }
        return 0;
    }
    if (argc > 1 && strncmp(argv[1], "sensor_timing", 13) == 0)
    {
        sensor_timing.mode = 1;
        if (strcmp(argv[1], "sensor_timing_overload") == 0)
        {
            sensor_timing.mode = 2;
        }
        else if (strcmp(argv[1], "sensor_timing_wrap") == 0)
        {
            sensor_timing.mode = 3;
            tick = UINT32_MAX - 1000;
        }
        else if (strcmp(argv[1], "sensor_timing_exact") == 0)
        {
            sensor_timing.mode = 4;
        }
        restored_mode = heart_enabled = displayed = 1;
        app_task_set_power_state(0, 0, 0, 0);
        app_watchdog_begin();
        frame = 1;
        if (setjmp(sensor_stop) == 0)
        {
            app_sensor_task(NULL);
        }
        return 0;
    }
    if (argc > 1 && strncmp(argv[1], "background_", 11) == 0)
    {
        background_test = 1;
        restored_mode = 1;
        tick = 1000;
        if (strcmp(argv[1], "background_wrap") == 0)
        {
            tick = UINT32_MAX - 6000;
        }
        if (strcmp(argv[1], "background_calibration") == 0)
        {
            background_test = 2;
            complete_cal = 1;
        }
        background_start_ms = tick;
        displayed = 1;
        app_watchdog_begin();
        frame = 1;
        app_task_set_power_state(0, 0, 0, 0);
        if (setjmp(sensor_stop) == 0)
        {
            app_sensor_task(NULL);
        }
        puts("PASS: MPU stays at 40Hz across compass-page and legacy calibration requests, preserving watchdog progress across tick wrap.");
        return 0;
    }
    if (argc > 1 && strcmp(argv[1], "lvgl_wake") == 0)
    {
        app_task_wake_from_isr();
        assert(irq_notifications == 0 && irq_yields == 0);
        lvgl_wait_test = 1;
        app_task_set_power_state(1, 0, 1, 0);
        if (setjmp(stop) == 0)
        {
            App_Task_Create();
            App_Task_Start();
            assert(0);
        }
        assert(lvgl_waits == 3 && irq_notifications == 2 && irq_yields == 2 && lvgl_notifications == 0);
        assert(wake_polls == 3 && wake_key_active == 0 && watchdog_feeds > 30);
        puts("PASS: PA4 IRQ ignores a missing task, preserves an early notification, interrupts a 200ms sleep, and keeps 20ms debounce polls and watchdog progress.");
        return 0;
    }
    if (argc > 1 && strncmp(argv[1], "touch_sleep", 11) == 0)
    {
        touch_sleep_test = 1;
        if (strcmp(argv[1], "touch_sleep_early") == 0)
        {
            touch_sleep_test = 2;
        }
        frame = sensor_ran = 1;
        hardware_count = 5;
        s_touch_task_handle = &touch_inits;
        app_task_set_power_state(1, 0, 1, 0);
        if (setjmp(touch_stop) == 0)
        {
            app_touch_task(NULL);
        }
        assert(touch_blocks == 1U && touch_samples == 2U && touch_notifications == 0);
        puts("PASS: touch task blocks indefinitely after chip sleep; PA4 or a pre-arriving notification resumes normal polling without a catch-up loop.");
        return 0;
    }
    if (argc > 1 && strncmp(argv[1], "sport_", 6) == 0)
    {
        sport_test = 1;
        restored_mode = 1;
        if (strcmp(argv[1], "sport_save") == 0)
        {
            sport_test = 2;
            restored_mode = 0;
            complete_cal = 1;
        }
        if (strcmp(argv[1], "sport_uptime") == 0)
        {
            sport_test = 3;
        }
        if (strcmp(argv[1], "sport_weather") == 0 || strcmp(argv[1], "sport_heart") == 0)
        {
            static const char initial[] = "WEATHER,3,263,80\n";
            sport_test = 3;
            weather_task_test = 1;
            restored_mode = 0;
            complete_cal = 1;
            heart_store_test = strcmp(argv[1], "sport_heart") == 0;
            app_weather_receive((const uint8_t *)initial, sizeof(initial) - 1, tick);
            app_weather_store_sync();
        }
        displayed = 1;
        app_watchdog_begin();
        frame = 1;
        app_task_set_power_state(0, 1, 0, 1);
        if (setjmp(sensor_stop) == 0)
        {
            app_sensor_task(NULL);
        }
        assert(battery_log_calls > 100U);
        puts("PASS: SPORT maintains 100Hz through 5s HR gaps and screen transitions, suspends AHT/barometer/compass sampling, then resumes normal service.");
        return 0;
    }
    if (argc > 1 && strcmp(argv[1], "heart_screen") == 0)
    {
        heart_screen_test = 1;
        restored_mode = displayed = 1;
        frame = 1;
        sleep_heart_interval_ms = 60000;
        sleep_heart_advance_ms = 60000 - 123;
        if (setjmp(sensor_stop) == 0)
        {
            app_sensor_task(NULL);
        }
        puts("PASS: daily HR starts on-screen at its deadline, survives screen-off and wake, then restores 40Hz.");
        return 0;
    }
    if (argc > 1 && strncmp(argv[1], "sleep_", 6) == 0)
    {
        sleep_test = 1;
        s_lvgl_task_handle = &lvgl_notifications;
        restored_mode = 1;
        tick = 1000U;
        if (strncmp(argv[1], "sleep_stationary", 16) == 0)
        {
            sleep_stationary_test = 1;
            if (strcmp(argv[1], "sleep_stationary_wrap") == 0)
            {
                sleep_stationary_test = 2;
                tick = UINT32_MAX - 11000;
            }
            else if (strcmp(argv[1], "sleep_stationary_recovery") == 0)
            {
                sleep_stationary_test = 3;
            }
            else if (strcmp(argv[1], "sleep_stationary_wake") == 0)
            {
                sleep_stationary_test = 4;
            }
            else if (strcmp(argv[1], "sleep_stationary_heart") == 0)
            {
                sleep_stationary_test = 5;
            }
        }
        if (strncmp(argv[1], "sleep_recovery", 14) == 0)
        {
            sleep_recovery_test = 1;
            if (strcmp(argv[1], "sleep_recovery_wrap") == 0)
            {
                tick = UINT32_MAX - 5500U;
            }
        }
        if (strcmp(argv[1], "sleep_wrap") == 0)
        {
            tick = UINT32_MAX - 1000U;
        }
        if (strcmp(argv[1], "sleep_calibration") == 0)
        {
            restored_mode = 0;
            complete_cal = 1;
        }
        if (strcmp(argv[1], "sleep_heart_offset") == 0)
        {
            sleep_heart_advance_ms = 2000U;
        }
        displayed = 1;
        app_watchdog_begin();
        frame = 1;
        app_task_set_power_state(1, 0, 1, 0);
        if (setjmp(sensor_stop) == 0)
        {
            app_sensor_task(NULL);
        }
        if (sleep_stationary_test != 0)
        {
            assert(stationary_transition_seen != 0);
            puts("PASS: stationary sleep keeps 25ms IMU and 200ms LVGL cadence, captures a 400ms motion and preserves recovery/wake/PPG transitions.");
            return 0;
        }
        assert(sleep_first_seen != 0);
        assert(battery_log_calls == sensor_rounds && battery_log_calls > 60);
        if (complete_cal != 0)
        {
            assert(cal_begins == 0 && saves == 0 && sleep_first_ms == 0);
        }
        if (sleep_recovery_test != 0)
        {
            puts("PASS: sleep resumes IMU sampling after recovery and warmup; sampling, battery and watchdog continue across tick wrap.");
        }
        else
        {
            puts("PASS: 20-minute sleep timeline, 40Hz accelerometer, 5min barometer, 10min heart/uptime, one-time sensor bus setup, battery/watchdog, calibration and wake restore.");
        }
        return 0;
    }
    if (argc > 1 && strcmp(argv[1], "planned_reset") == 0)
    {
        app_task_prepare_reset();
        assert(planned_reset_step == 4);
        puts("PASS: planned reset unloads LCD backlight, BLE and heart LED before the settling delay.");
        return 0;
    }
    if (argc > 1 && (strcmp(argv[1], "watchdog_progress") == 0 || strcmp(argv[1], "watchdog_wrap") == 0))
    {
        test_watchdog_progress((uint8_t)(strcmp(argv[1], "watchdog_wrap") == 0));
        return 0;
    }
    if (argc > 1 && (strcmp(argv[1], "watchdog_startup") == 0 || strcmp(argv[1], "watchdog_startup_wrap") == 0))
    {
        test_watchdog_startup((uint8_t)(strcmp(argv[1], "watchdog_startup_wrap") == 0));
        return 0;
    }
    if (argc > 1 && (strcmp(argv[1], "watchdog_sleep_stall") == 0 || strcmp(argv[1], "watchdog_sleep_stall_wrap") == 0))
    {
        test_watchdog_sleep_stall((uint8_t)(strcmp(argv[1], "watchdog_sleep_stall_wrap") == 0));
        return 0;
    }
    if (argc > 1)
    {
        bluetooth_resume_test = strcmp(argv[1], "bluetooth_resume") == 0;
        baro_cadence = strcmp(argv[1], "baro_cadence") == 0;
        if (strcmp(argv[1], "baro_calibration") == 0)
        {
            baro_cadence = 2;
        }
        if (baro_cadence != 0)
        {
            app_task_set_power_state(0, 0, 0, 0);
        }
        if (strcmp(argv[1], "touch_overrun") == 0)
        {
            touch_work_ms = 12U;
        }
        if (strcmp(argv[1], "runtime_slow") == 0 || strcmp(argv[1], "runtime_sparse") == 0)
        {
            runtime_render = 1;
        }
        else if (strcmp(argv[1], "runtime_sensor_stalled") == 0)
        {
            runtime_render = 2;
        }
        else if (strcmp(argv[1], "runtime_deadline") == 0)
        {
            runtime_render = 3;
        }
        if (strcmp(argv[1], "runtime_sparse") == 0)
        {
            runtime_chunk_ms = 500U;
            runtime_chunks = 6U;
        }
        first_frame_stall = strcmp(argv[1], "first_frame_stall") == 0;
        first_frame_slow = strcmp(argv[1], "first_frame_slow") == 0 || strcmp(argv[1], "first_frame_sparse") == 0;
        if (strcmp(argv[1], "first_frame_sparse") == 0)
        {
            first_frame_chunk_ms = 500U;
            first_frame_chunks = 6U;
        }
        first_frame_deadline = strcmp(argv[1], "first_frame_deadline") == 0;
        fail_devices = strcmp(argv[1], "devices_failed") == 0;
        late_lse = strcmp(argv[1], "late_lse") == 0;
        rtc_runtime_recovery = strcmp(argv[1], "rtc_runtime_recovery") == 0;
        power_profile = strncmp(argv[1], "power_", 6) == 0;
        heart_enabled = strcmp(argv[1], "power_heart") == 0 || strcmp(argv[1], "power_heart_calibration") == 0;
        restored_mode = strcmp(argv[1], "restored") == 0 || strcmp(argv[1], "manual_cal") == 0 ||
                        (power_profile != 0 && strcmp(argv[1], "power_calibration") != 0 && strcmp(argv[1], "power_heart_calibration") != 0);
        if (power_profile != 0)
        {
            app_task_set_power_state(strcmp(argv[1], "power_idle") == 0, strcmp(argv[1], "power_motion") == 0, 0, 0);
        }
        load_error = strcmp(argv[1], "load_error") == 0;
        save_error = strcmp(argv[1], "save_error") == 0;
        manual_request = strcmp(argv[1], "manual_cal") == 0;
        complete_cal = strcmp(argv[1], "cal_success") == 0 || save_error != 0 || manual_request != 0;
        fail_cal = strcmp(argv[1], "cal_failed") == 0;
        if (strcmp(argv[1], "display_alloc_failed") == 0)
        {
            fail_task = 1;
        }
        else if (strcmp(argv[1], "sensor_alloc_failed") == 0)
        {
            fail_task = 2;
        }
        else if (strcmp(argv[1], "touch_alloc_failed") == 0)
        {
            fail_task = 3;
        }
    }
    result = setjmp(stop);
    if (result == 0)
    {
        App_Task_Create();
        App_Task_Start();
        assert(0);
    }
    if (baro_cadence != 0)
    {
        if (baro_cadence == 2)
        {
            assert(result == 5 && sensor_rounds == 300 && baro_calls == 2);
            puts("PASS: an altitude calibration request opens a fresh barometer window before the regular five-minute deadline.");
            return 0;
        }
        assert(result == 5 && sensor_rounds == 150 && baro_calls == 1);
        assert(background_recovery_steps == 150 && mag_recovery_steps == 0 && baro_recovery_steps == 65 && app_sensor_watchdog_progress == 150);
        puts("Sensor cadence: initial 1.6s barometer window reads once, then sleeps without recovery polling while sensor/watchdog continue: PASS");
        return 0;
    }
    if (bluetooth_resume_test != 0)
    {
        assert(result == 1 && bluetooth_resume_phase == 1 && ble_done != 0);
        assert_ble_boot_time();
        puts("PASS: LVGL continues a second Bluetooth startup after the initial boot completed, without rewriting boot milestones.");
        return 0;
    }
    if (fail_task != 0)
    {
        assert(watchdog_inits == 1 && watchdog_enables == (fail_task >= 2) && watchdog_feeds == 0);
        assert(result == 2);
        assert(frame == (fail_task >= 2));
        puts("Startup allocation failure: PASS");
        return 0;
    }
    if (touch_work_ms != 0)
    {
        assert(result == 1 && touch_inits == 1 && touch_samples == 1);
        puts("Touch task: priority 1, 1KB stack, post-first-frame startup, 10ms cadence and no catch-up after a slow read: PASS");
        return 0;
    }
    if (runtime_render != 0)
    {
        assert(result == 5 && frame && watchdog_enables == 1);
        puts("Watchdog: render chunks yield once for lower-priority sensor progress; feeds stay below 900ms; stalls and render deadline stop feeding: PASS");
        return 0;
    }
    if (first_frame_stall != 0)
    {
        assert(result == 3 && watchdog_enables == 1 && watchdog_feeds == 0 && !frame);
        puts("Startup: stalled first-frame refresh leaves watchdog enabled and never feeds: PASS");
        return 0;
    }
    if (first_frame_deadline != 0)
    {
        assert(result == 4 && watchdog_enables == 1 && !frame);
        puts("Startup: first-frame chunk progress cannot extend the 5s deadline indefinitely: PASS");
        return 0;
    }
    if (power_profile != 0)
    {
        assert(result == 1 && frame && sensor_rounds == 2U && touch_samples == 1U);
        assert(service_count > 200U && watchdog_enables == 1U);
        assert(milestones[APP_BOOT_RTC_END_MS] >= milestones[APP_BOOT_FIRST_FRAME_MS] + 5000U);
        assert(milestones[APP_BOOT_RTC_END_MS] <= milestones[APP_BOOT_FIRST_FRAME_MS] + 5020U);
        printf("Power policy %s: dynamic sensor period, idle touch/display period and continuing RTC startup: PASS\n", argv[1]);
        return 0;
    }
    if (rtc_runtime_recovery != 0)
    {
        assert(result == 1 && frame && rtc_runtime_phase == 2);
        assert(milestones[APP_BOOT_RTC_END_MS] == rtc_boot_expected_ms);
        assert(milestones[APP_BOOT_RTC_RESULT] == HAL_OK);
        puts("PASS: RTC runtime recovery preserves the first successful boot diagnosis.");
        return 0;
    }
    assert(result == 1 && frame && service_count > 450);
    assert(watchdog_inits == 1 && watchdog_enables == 1);
    assert(hardware_count == 5 && battery_samples == 1 && sensor_ran);
    assert(touch_inits == 1 && touch_samples == 1 && task_count == 3);
    if (first_frame_slow != 0)
    {
        assert(watchdog_feeds == first_frame_chunks + 1U);
        assert(milestones[APP_BOOT_FIRST_FRAME_MS] == KT6368A_DISCHARGE_MS + 1 + 650 + first_frame_chunks * first_frame_chunk_ms);
        assert(milestones[APP_BOOT_SAMPLING_BEGIN_MS] == milestones[APP_BOOT_FIRST_FRAME_MS] + 10);
        assert(app_watchdog.started_ms == milestones[APP_BOOT_FIRST_FRAME_MS] && display_progress_callback != NULL);
        puts("Startup: 1.5s/3s first frames maintain falling-edge intervals below 900ms; startup phases have separate deadlines: PASS");
    }
    else
    {
        assert(watchdog_feeds == 1);
        assert(milestones[APP_BOOT_FIRST_FRAME_MS] == KT6368A_DISCHARGE_MS + 1 + 650);
        assert(milestones[APP_BOOT_SAMPLING_BEGIN_MS] == milestones[APP_BOOT_FIRST_FRAME_MS] + 10);
    }
    if (late_lse != 0)
    {
        assert(milestones[APP_BOOT_RTC_RESULT] == HAL_OK && calendar_recovered != 0);
        assert(milestones[APP_BOOT_RTC_END_MS] >= rtc_begin_tick + 6000);
        assert(milestones[APP_BOOT_RTC_END_MS] < rtc_begin_tick + 6010);
        puts("PASS: LVGL continues RTC service after startup timeout and restores the calendar when LSE starts.");
    }
    else
    {
        assert(milestones[APP_BOOT_RTC_END_MS] >= milestones[APP_BOOT_FIRST_FRAME_MS] + 5000U);
        assert(milestones[APP_BOOT_RTC_END_MS] < milestones[APP_BOOT_FIRST_FRAME_MS] + 5010U);
    }
    assert_ble_boot_time();
    assert(milestones[APP_BOOT_CAL_STATE] == MPU6050_CAL_IDLE && restores == 0 && cal_begins == 0 && saves == 0);
    if (fail_devices)
    {
        assert(milestones[APP_BOOT_RTC_RESULT] == HAL_TIMEOUT && milestones[APP_BOOT_BT_RESULT] == HAL_TIMEOUT);
    }
    puts("Startup: first frame, sensor sampling and UI service proceed during RTC/Bluetooth waits: PASS");
    return 0;
}

uint8_t my_mpu6050_recover_step(uint32_t now_ms)
{
    assert(now_ms == tick);
    ++recovery_steps;
    ++background_recovery_steps;
    if (mpu_cooldown_test != 0)
    {
        mpu_cooldown_result = 0;
        mpu_cooldown_storage = sensor_elapsed_ms >= mpu_cooldown_start_ms + 400 &&
                               sensor_elapsed_ms < mpu_cooldown_start_ms + 600;
        if (sensor_elapsed_ms >= mpu_cooldown_start_ms && sensor_elapsed_ms < mpu_cooldown_start_ms + 1200)
        {
            mpu_cooldown_result = 1;
        }
        else if (sensor_elapsed_ms >= mpu_cooldown_start_ms + 1200 && sensor_elapsed_ms < mpu_cooldown_start_ms + 1300)
        {
            mpu_cooldown_result = 2;
        }
        return mpu_cooldown_result;
    }
    if (sleep_stationary_test == 3 && sensor_elapsed_ms >= 12000)
    {
        stationary_recovery_active = 1;
        return 2;
    }
    if (reference_recovery_test == 2)
    {
        if (reference_recovery_steps < 5)
        {
            ++reference_recovery_steps;
            ++tick;
            return 2;
        }
        if (reference_ready_ms == 0)
        {
            reference_ready_ms = now_ms;
        }
    }
    if (sleep_recovery_test != 0 && sensor_elapsed_ms >= 5000U && sleep_recovery_steps < 16U)
    {
        ++sleep_recovery_steps;
        sleep_recovery_last_ms = now_ms;
        ++tick; /* I2C事务可能跨过tick，任务不能用较早的now_ms减去事务后的时间戳。 */
        return 2;
    }
    if (fail_devices != 0)
    {
        return 2; /* Recovering devices must not stop sensor progress. */
    }
    return 0;
}
uint8_t spl006_recover_step(uint32_t now_ms)
{
    assert(sport_active == 0);
    if (sleep_test != 0)
    {
        assert(sleep_baro == 0);
    }
    assert(now_ms == tick);
    ++baro_recovery_steps;
    ++recovery_steps;
    if (fail_devices != 0)
    {
        return 2; /* Recovering devices must not stop sensor progress. */
    }
    return 0;
}
uint8_t lsm303dlhc_mag_recover_step(uint32_t now_ms)
{
    ++mag_recovery_steps;
    assert(now_ms == tick);
    ++recovery_steps;
    if (fail_devices != 0)
    {
        return 2; /* Recovering devices must not stop sensor progress. */
    }
    return 0;
}

/* 从当前应用源码提取真实生命周期入口；器件事务仍由上面的桩模拟。 */
#include "sensor_lifecycle.inc"
