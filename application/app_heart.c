/**
 * @file app_heart.c
 * @brief 去背景、三轴运动参考滤波、局部波峰确认、多门限及RR方差选优；有效范围40～200BPM。
 */
#include "app_heart.h"
#include "app_diag.h"
#include "bl24c02.h"
#include "em7028.h"
#include "imu_types.h"
#include "main.h"
#include "FreeRTOS.h"
#include "semphr.h"
#include <math.h>
#include <string.h>

#define APP_HEART_POLL_MS          30 /* 测量时sensor每10ms服务，普通/运动模式均约30ms读取。 */
#define APP_HEART_STOP_RETRY_MS    1000
#define APP_HEART_WARMUP_MS        1000
#define APP_HEART_MAX_GAP_MS       120 /* 长时间缺采样后重新建立滤波与周期 */
#define APP_HEART_STALE_MS         250
#define APP_HEART_FAULT_TIMEOUT_MS 500 /* 无有效原始帧的停测门限，独立于UI新鲜度。 */
#define APP_HEART_AUTO_WINDOW_MS   5000
#define APP_HEART_SPORT_PERIOD_MS  10000
#define APP_HEART_MIN_BEAT_MS      300  /* 200 BPM */
#define APP_HEART_MAX_BEAT_MS      1500 /* 40 BPM */
#define APP_HEART_BEAT_TIMEOUT     2500
#define APP_HEART_MIN_SIGNAL       8.0f /* 峰谷反向变化的最小幅度；单位 ADC 计数 */
#define APP_HEART_ADC_MARGIN       128   /* 16位光强在两端各保留的计数余量。 */
#define APP_HEART_MIN_SWING        20.0f /* 完整心搏的最小滤波峰谷差，ADC计数。 */
#define APP_HEART_MIN_SWING_RATIO  0.0015f /* 峰谷差还需达到背景光强的0.15%。 */
#define APP_HEART_MIN_CORRELATION  0.30f /* 去背景原始波形的短时自相关，相对于交流功率。 */
#define APP_HEART_ACQUIRE_RR_CV    0.12f /* 建立新心率时，三个RR间隔的相对标准差上限。 */
#define APP_HEART_STABLE_BEATS     3
#define APP_HEART_RR_TOLERANCE     0.35f /* 单路原始峰间隔容差；最终平滑周期仍检查25%连续性 */
#define APP_HEART_MIN_BPM          40
#define APP_HEART_MAX_BPM          200
#define APP_HEART_GATE_COUNT       5
#define APP_HEART_PEAK_WINDOW      7
#define APP_HEART_SAMPLE_COUNT     32
#define APP_HEART_JUMP_COUNTS      1024 /* 突变门限下限；还须超过上一原始值25%，实板诊断参数 */
#define APP_HEART_MOTION_TAPS      4
#define APP_HEART_MOTION_AGE_MS    50
#define APP_HEART_MOTION_SETTLE_MS 1500

/* HeartPy fit_peaks 的多门限/RR方差选优思路，独立实现为固定内存的C实时版本。 */
static const float heart_gate_factors[APP_HEART_GATE_COUNT] = {0.1f, 0.2f, 0.3f, 0.4f, 0.5f};

typedef struct
{
    float cycle_peak;
    float trough;
    float swing;
    float interval_ms;
    float rr[APP_HEART_STABLE_BEATS];
    uint32_t beat_tick;
    uint32_t candidate_tick;
    uint32_t peak_tick;
    uint16_t last_interval_ms;
    uint8_t armed;
    uint8_t peak_confirmed;
    uint8_t have_beat;
    uint8_t stable_beats;
    uint8_t rr_next;
} heart_peak_struct;

typedef struct
{
    float history[3][APP_HEART_MOTION_TAPS];
    float weights[3][APP_HEART_MOTION_TAPS];
    float power;
    float optical_power;
    float residual_power;
    uint32_t started_ms;
    uint8_t active;
} heart_motion_struct;

typedef struct
{
    float dc;
    float optical;
    float filtered;
    float amplitude;
    float ac_history[3], ac_correlation[3], ac_power;
    uint32_t warmup_tick;
    uint32_t output_beat_tick;
    float output_interval_ms;
    uint16_t previous_raw;
    uint8_t seeded;
    float window[APP_HEART_PEAK_WINDOW];
    uint32_t window_ticks[APP_HEART_PEAK_WINDOW];
    uint8_t window_next;
    uint8_t window_count;
    heart_peak_struct peaks[APP_HEART_GATE_COUNT];
    heart_motion_struct motion;
} heart_detector_struct;

/* 与IMU/heart服务同属sensor任务；只保留最新有效帧，不增加总线事务。 */
static struct
{
    float baseline[3];
    float filtered[3];
    uint32_t sample_ms;
    uint8_t seeded;
} motion_input;

static SemaphoreHandle_t heart_mutex;
static app_heart_struct heart_data;
static heart_detector_struct detector;
static uint8_t requested; /* UI最近一次手动启动/停止请求，1为要求测量。 */
static uint8_t running; /* sensor置位后启动器件，停止后清零。 */
static volatile uint8_t s_stop_idle; /* 持快照锁更新，Tickless只读取此字节。 */
static uint8_t s_stop_pending; /* 停测写失败，等待重试待机。 */
static uint32_t s_stop_retry_ms; /* 上次失败的停测时刻(ms)。 */
#define APP_HEART_STORE_BASE       0xF0
#define APP_HEART_STORE_BYTES      8
#define APP_HEART_STORE_RETRY_MS   1000
static const uint32_t heart_auto_periods_ms[2] = {600000, 60000};
static uint8_t s_auto_active; /* 日常和SPORT共用的自动测量窗口。 */
static uint8_t s_sport_mode, s_sport_failed; /* 运动模式及其停测故障锁存。 */
static app_heart_auto_interval s_auto_interval = APP_HEART_AUTO_INTERVAL_10MIN;
static uint8_t s_store_dirty; /* 与周期请求一起由heart_mutex保护。 */
static struct
{
    bl24c02_transfer_struct io;
    app_heart_auto_interval saved_interval, writing_interval;
    uint32_t retry_ms;
    uint8_t record[APP_HEART_STORE_BYTES], verify[2 * APP_HEART_STORE_BYTES];
    uint8_t loaded, valid, sequence, target, retry_pending;
    enum
    {
        HEART_STORE_IDLE,
        HEART_STORE_LOAD,
        HEART_STORE_WRITE,
        HEART_STORE_VERIFY
    } phase;
} s_store; /* 仅sensor任务推进EEPROM事务；两个8字节槽共享末页。 */
static uint32_t s_auto_cycle_ms, s_auto_started_ms; /* 周期相位与本轮测量起点，单位ms。 */
static uint32_t poll_tick; /* 上一次进入PPG读取的tick，用于30ms节流。 */
static uint32_t good_tick; /* 最近一次成功读到原始值的tick。 */
static app_heart_sample_struct heart_samples[APP_HEART_SAMPLE_COUNT]; /* 待导出原始波形环形队列。 */
static uint16_t sample_head; /* 环形队列队头下标。 */
static uint16_t sample_count; /* 队列中有效样本条数。 */
static uint16_t sample_sequence; /* 样本序号，随每次成功读数递增。 */
static uint32_t sample_start_tick; /* 本轮测量起点，用于样本相对时间。 */

/* 调用方持有heart_mutex；待机写失败期间仍禁止STOP。 */
static void heart_update_stop_idle(void)
{
    s_stop_idle = running == 0 && s_stop_pending == 0 && s_auto_active == 0 && requested == 0 && s_sport_mode == 0;
}

/* 写快照锁；last_bpm是本次开机最近有效值，无新有效BPM时沿用旧值，供熄屏桌面显示。 */
static void heart_publish(const app_heart_struct *data)
{
    uint16_t last_bpm; /* 本次要写入快照的最近有效心率，先在此暂存。 */
    /* 取快照锁，独占heart_data的读改写。 */
    xSemaphoreTake(heart_mutex, portMAX_DELAY);
    /* 先取旧快照里的最近有效值作为默认沿用值。 */
    last_bpm = heart_data.last_bpm;
    if (data->last_bpm != 0)
    {
        /* 调用方已带非0的最近有效值(如窗口收尾)，用它覆盖默认值。 */
        last_bpm = data->last_bpm;
    }
    /* 用本次结果整体覆盖共享快照。 */
    heart_data = *data;
    if (data->state == APP_HEART_VALID)
    {
        /* 本帧状态有效时，用当前bpm刷新最近有效值。 */
        last_bpm = data->bpm;
    }
    /* 把选定的最近有效值写回快照，供熄屏桌面沿用。 */
    heart_data.last_bpm = last_bpm;
    /* 释放快照锁。 */
    xSemaphoreGive(heart_mutex);
}

static em7028_result heart_stop(void)
{
    em7028_result result = em7028_stop(); /* 当拍关闭照明并尝试让EM7028进入待机。 */
    xSemaphoreTake(heart_mutex, portMAX_DELAY);
    running = 0;
    if (result != EM7028_OK)
    {
        s_stop_retry_ms = HAL_GetTick();
    }
    s_stop_pending = result != EM7028_OK;
    heart_update_stop_idle();
    xSemaphoreGive(heart_mutex);
    return result;
}

static void heart_fail(app_heart_struct *data)
{
    /* 先把当前读/启动失败的故障快照拷入结果结构。 */
    em7028_get_fault(&data->fault); /* 先保留读/启动失败，不能被 stop 的结果覆盖 */
    /* 把故障种类、寄存器、值上报诊断模块。 */
    app_diag_heart_fault((uint8_t)data->fault.kind, data->fault.reg, data->fault.value);
    (void)heart_stop();
    /* 清空对外BPM，并把状态置为错误。 */
    data->bpm = 0;
    data->state = APP_HEART_ERROR;
    /* 取快照锁后同步内部状态。 */
    xSemaphoreTake(heart_mutex, portMAX_DELAY);
    if (s_sport_mode == 0)
    {
        /* 日常模式故障停测后，允许重新提交手动START。 */
        requested = 0;
    }
    s_auto_active = 0;
    s_sport_failed = s_sport_mode; /* 运动期间故障停测，重新切换模式后才重试。 */
    /* 丢弃尚未导出的原始样本队列。 */
    sample_head = sample_count = 0;
    /* 用带错误状态的本次结果覆盖共享快照。 */
    heart_data = *data;
    heart_update_stop_idle();
    /* 释放快照锁。 */
    xSemaphoreGive(heart_mutex);
}

static void heart_reset_peaks(uint32_t now)
{
    unsigned i;
    detector.output_interval_ms = 0.0f;
    /* 把五组门限的峰谷/周期状态全部清零。 */
    memset(detector.peaks, 0, sizeof(detector.peaks));
    for (i = 0; i < APP_HEART_GATE_COUNT; ++i)
    {
        /* 每组以当前滤波值作为新的谷与周期峰起点，避免首拍出现虚假大摆幅。 */
        detector.peaks[i].trough = detector.peaks[i].cycle_peak = detector.filtered;
        /* 峰值时刻对齐到本次采样时刻。 */
        detector.peaks[i].peak_tick = now;
    }
}

/* 在低通前比较相隔1～3帧的交流光强，避免把随机光噪声经低通形成的圆滑峰误认作心搏。 */
static uint8_t heart_signal_coherent(float ac, float gain)
{
    float limit;
    unsigned i;
    uint8_t coherent = 0;

    detector.ac_power += gain * (ac * ac - detector.ac_power);
    limit = detector.ac_power * APP_HEART_MIN_CORRELATION;
    for (i = 0; i < 3; ++i)
    {
        detector.ac_correlation[i] += gain * (ac * detector.ac_history[i] - detector.ac_correlation[i]);
        if (detector.ac_correlation[i] > limit)
        {
            coherent = 1;
        }
    }
    detector.ac_history[2] = detector.ac_history[1];
    detector.ac_history[1] = detector.ac_history[0];
    detector.ac_history[0] = ac;
    return coherent;
}

/* 仅sensor任务在取得新MPU帧后调用；加速度换算成g后维护基线与高通/低通，
 * 供PPG运动参考。超过50ms未更新或首次输入时重建基线，不读I2C、不跨任务访问。 */
void app_heart_motion_update(int16_t accel_x, int16_t accel_y, int16_t accel_z, uint32_t sample_ms)
{
    const int16_t accel[3] = {accel_x, accel_y, accel_z}; /* 三轴原始加速度打包，便于按轴循环。 */
    uint32_t elapsed = sample_ms - motion_input.sample_ms; /* 距上一帧的毫秒间隔，用于滤波系数换算。 */
    uint8_t axis;
    float value;

    if (motion_input.seeded != 0 && elapsed == 0)
    {
        /* 同一时间戳重复调用：没有新的时间信息，直接丢弃本次输入。 */
        return;
    }
    for (axis = 0; axis < 3; ++axis)
    {
        /* 原始LSB按每g的LSB数换算成g。 */
        value = (float)accel[axis] / MPU6050_ACCEL_LSB_PER_G;
        if (motion_input.seeded == 0 || elapsed > APP_HEART_MOTION_AGE_MS)
        {
            /* 首次输入或断档超过50ms：以当前值重建基线，滤波输出清零。 */
            motion_input.baseline[axis] = value;
            motion_input.filtered[axis] = 0.0f;
        }
        else
        {
            /* 基线按约1.5秒时间常数缓慢跟踪重力方向与姿态。 */
            motion_input.baseline[axis] += (float)elapsed / (1500.0f + (float)elapsed) * (value - motion_input.baseline[axis]);
            /* 高通后的运动分量再按约70ms时间常数低通，作为NLMS参考输入。 */
            motion_input.filtered[axis] += (float)elapsed / (70.0f + (float)elapsed) *
                                           (value - motion_input.baseline[axis] - motion_input.filtered[axis]);
        }
    }
    /* 记录本帧时间戳，供下次计算间隔与新鲜度判断。 */
    motion_input.sample_ms = sample_ms;
    /* 标记已有可用基线。 */
    motion_input.seeded = 1;
}

/* 三轴四抽头NLMS：用运动参考拟合PPG中的相关成分，残差仍交给原五门限选峰。
 * 系数/门限为本工程适配值；与步频重合且不可分离时不输出猜测BPM。 */
static uint8_t heart_remove_motion(uint32_t now, uint32_t elapsed)
{
    heart_motion_struct *motion = &detector.motion; /* 本检测器的运动消除状态。 */
    float energy = 0.0f, prediction = 0.0f, residual, step;
    /* 按采样间隔换算功率跟踪的一阶平滑系数。 */
    float smoothing = (float)elapsed / (300.0f + (float)elapsed);
    uint8_t axis, tap;

    if (motion_input.seeded == 0 || (uint32_t)(now - motion_input.sample_ms) > APP_HEART_MOTION_AGE_MS)
    {
        /* 没有IMU参考或参考已过期：清空运动状态，滤波值退回原始PPG。 */
        memset(motion, 0, sizeof(*motion));
        detector.filtered = detector.optical;
        return 0;
    }
    for (axis = 0; axis < 3; ++axis)
    {
        /* 每轴历史抽头整体后移一格，空出最新位置。 */
        for (tap = APP_HEART_MOTION_TAPS - 1; tap > 0; --tap)
        {
            motion->history[axis][tap] = motion->history[axis][tap - 1];
        }
        /* 最新抽头填入当前运动参考值。 */
        motion->history[axis][0] = motion_input.filtered[axis];
        /* 累加三轴当前功率，用于判断是否存在足够运动。 */
        energy += motion_input.filtered[axis] * motion_input.filtered[axis];
    }
    /* 平滑更新运动功率估计。 */
    motion->power += smoothing * (energy - motion->power);
    /* 约0.03g以下保留原信号，避免把静止时的加速度噪声作为消除参考。 */
    if (motion->power < 0.0009f)
    {
        /* 运动不足：清空拟合系数并停用自适应。 */
        memset(motion->weights, 0, sizeof(motion->weights));
        motion->active = 0;
        detector.filtered = detector.optical;
        return 0;
    }
    if (motion->active == 0)
    {
        /* 首次进入有效运动段：记录起点并清零功率统计。 */
        motion->started_ms = now;
        motion->optical_power = motion->residual_power = 0.0f;
        motion->active = 1;
    }
    energy = 0.001f; /* 归一化分母下限，单位g平方。 */
    for (axis = 0; axis < 3; ++axis)
    {
        for (tap = 0; tap < APP_HEART_MOTION_TAPS; ++tap)
        {
            /* 用当前权重对历史参考做线性预测，作为PPG中的运动分量。 */
            prediction += motion->weights[axis][tap] * motion->history[axis][tap];
            /* 累加参考能量，作为NLMS步长归一化分母。 */
            energy += motion->history[axis][tap] * motion->history[axis][tap];
        }
    }
    /* 残差是原始PPG减去运动预测后的部分。 */
    residual = detector.optical - prediction;
    /* NLMS步长：固定0.08增益按残差与能量归一化。 */
    step = 0.08f * residual / energy;
    for (axis = 0; axis < 3; ++axis)
    {
        for (tap = 0; tap < APP_HEART_MOTION_TAPS; ++tap)
        {
            /* 沿参考方向更新权重，使下一拍预测更接近运动分量。 */
            motion->weights[axis][tap] += step * motion->history[axis][tap];
        }
    }
    /* 输出残差作为后续选峰的滤波信号。 */
    detector.filtered = residual;
    /* 平滑统计原始光量与残差功率。 */
    motion->optical_power += smoothing * (detector.optical * detector.optical - motion->optical_power);
    motion->residual_power += smoothing * (residual * residual - motion->residual_power);
    if ((uint32_t)(now - motion->started_ms) < APP_HEART_MOTION_SETTLE_MS ||
        motion->residual_power < motion->optical_power * 0.01f)
    {
        return 1; /* 尚未收敛或几乎全为运动相关波形，不能宣称测得有效脉搏。 */
    }
    return 0;
}

/* 环形窗口按时间顺序比较；右侧严格降低，平台峰取最后一个等高点。 */
static uint8_t heart_find_local_peak(uint32_t now, uint32_t *peak_tick)
{
    unsigned i, center, index, start;
    unsigned window = APP_HEART_PEAK_WINDOW; /* 比较窗口长度，默认用全部7点。 */
    float value;
    /* 把当前滤波值和时间戳写入环形窗口的下一空位。 */
    detector.window[detector.window_next] = detector.filtered;
    detector.window_ticks[detector.window_next] = now;
    /* 写指针前进一格并回绕。 */
    detector.window_next = (uint8_t)((detector.window_next + 1) % APP_HEART_PEAK_WINDOW);
    if (detector.window_count < APP_HEART_PEAK_WINDOW)
    {
        /* 未填满时累加有效点计数。 */
        ++detector.window_count;
    }
    if (detector.window_count < APP_HEART_PEAK_WINDOW)
    {
        /* 窗口未满，无法判定局部峰。 */
        return 0;
    }
    /* 最近六个间隔平均至少39ms时用五点，保持约160ms跨度；单帧抖动不切换窗口。 */
    if ((uint32_t)(now - detector.window_ticks[detector.window_next]) >= 39 * (APP_HEART_PEAK_WINDOW - 1))
    {
        /* 采样偏慢时缩短为5点，仍覆盖约160ms。 */
        window = 5;
    }
    /* 计算窗口起点：从最旧位置回退window个点。 */
    start = (detector.window_next + APP_HEART_PEAK_WINDOW - window) % APP_HEART_PEAK_WINDOW;
    /* 窗口正中点作为候选峰。 */
    center = (start + window / 2) % APP_HEART_PEAK_WINDOW;
    /* 取候选峰幅值。 */
    value = detector.window[center];
    for (i = 0; i < window; ++i)
    {
        /* 按时间顺序遍历窗口内各点。 */
        index = (start + i) % APP_HEART_PEAK_WINDOW;
        if ((i < window / 2 && detector.window[index] > value) ||
            (i > window / 2 && detector.window[index] >= value))
        {
            /* 左侧出现更高点或右侧出现等高/更高点，说明候选峰不是平台末端的局部极大。 */
            return 0;
        }
    }
    /* 通过检查，输出中心点的时间戳。 */
    *peak_tick = detector.window_ticks[center];
    return 1;
}

/* 每个门限独立记录峰谷和周期；波峰还须通过局部极大值检查。 */
static void heart_track_peak(heart_peak_struct *peak, float factor, uint32_t now, uint8_t local_peak, uint32_t local_peak_tick, uint8_t coherent)
{
    float threshold = peak->swing * factor; /* 本门限的判定幅度：近期摆幅乘该路门限系数。 */
    float swing;
    uint32_t interval;
    uint32_t candidate_interval;
    if (peak->have_beat != 0 && (uint32_t)(now - peak->beat_tick) > APP_HEART_BEAT_TIMEOUT)
    {
        /* 超过2.5秒没有下一拍：整组状态清零，重建谷与周期起点。 */
        memset(peak, 0, sizeof(*peak));
        peak->trough = peak->cycle_peak = detector.filtered;
        peak->peak_tick = now;
        return;
    }
    /* 超过预计周期仍未确认下一拍时，逐步降低旧幅度门限，避免较小波峰一直无法更新门限。 */
    if (peak->stable_beats != 0 && (float)(uint32_t)(now - peak->beat_tick) > peak->interval_ms)
    {
        /* 按“预计周期/实际等待时长”比例衰减门限。 */
        threshold *= peak->interval_ms / (float)(uint32_t)(now - peak->beat_tick);
    }
    if (threshold < APP_HEART_MIN_SIGNAL)
    {
        /* 门限不低于8个ADC计数的最小信号幅度。 */
        threshold = APP_HEART_MIN_SIGNAL;
    }
    if (peak->armed == 0)
    {
        /* 未武装阶段只跟踪谷值。 */
        if (detector.filtered < peak->trough)
        {
            /* 刷新本组最低点。 */
            peak->trough = detector.filtered;
        }
        if (detector.filtered - peak->trough >= threshold)
        {
            /* 从谷底回升达到门限：武装并记下本周期峰起点。 */
            peak->armed = 1;
            peak->cycle_peak = detector.filtered;
            peak->peak_tick = now;
            /* 新峰尚未被局部极大值检查确认。 */
            peak->peak_confirmed = 0;
        }
        return;
    }
    if (detector.filtered >= peak->cycle_peak)
    {
        /* 武装后刷新周期内最高点及其时刻。 */
        peak->cycle_peak = detector.filtered;
        peak->peak_tick = now;
        /* 峰抬高后需重新等待局部峰确认。 */
        peak->peak_confirmed = 0;
    }
    if (local_peak != 0 && local_peak_tick == peak->peak_tick)
    {
        /* 环形窗口确认该时刻确为局部极大，标记本峰已确认。 */
        peak->peak_confirmed = 1;
    }
    if (peak->peak_confirmed == 0)
    {
        /* 候选峰已错过局部窗口，解锁以便跟踪下一次谷值。 */
        if ((uint32_t)(now - peak->peak_tick) > 150)
        {
            peak->armed = 0;
            peak->trough = detector.filtered;
        }
        return;
    }
    if (peak->cycle_peak - detector.filtered < threshold)
    {
        return;
    }
    /* 记录本周期峰谷摆幅。 */
    swing = peak->cycle_peak - peak->trough;
    /* 结束本周期武装，下一谷从当前值重新开始。 */
    peak->armed = 0;
    peak->trough = detector.filtered;
    if (coherent == 0 || swing < APP_HEART_MIN_SWING || swing < detector.dc * APP_HEART_MIN_SWING_RATIO)
    {
        /* 只用波形相关且摆幅足够的完整峰谷累计间隔；峰间较平的片段仍可跟踪下一拍的谷底。 */
        peak->have_beat = 0;
        peak->stable_beats = 0;
        peak->swing = 0.0f;
        return;
    }
    if (peak->swing == 0.0f)
    {
        /* 首个有效摆幅直接作为基准。 */
        peak->swing = swing;
    }
    else
    {
        /* 后续按0.75旧值+0.25新值平滑门限基准幅度。 */
        peak->swing = peak->swing * 0.75f + swing * 0.25f;
    }
    /* 本拍与上一确认拍的间隔，单位ms。 */
    interval = (uint32_t)(peak->peak_tick - peak->beat_tick);
    /* 本拍与上一候选拍的间隔，用于剔除过密次峰。 */
    candidate_interval = (uint32_t)(peak->peak_tick - peak->candidate_tick);
    /* 候选时刻推进到本拍。 */
    peak->candidate_tick = peak->peak_tick;
    if (peak->have_beat == 0)
    {
        /* 首拍只建立基准，不计算心率。 */
        peak->beat_tick = peak->peak_tick;
        peak->have_beat = 1;
        return;
    }
    /* 短次峰保留有效心跳；检查相邻候选间隔，避免把持续高频峰隔拍拼成心率。 */
    if (candidate_interval + APP_HEART_POLL_MS < APP_HEART_MIN_BEAT_MS)
    {
        /* 相邻候选间隔加上30ms采样容差后仍不足300ms：本拍不计为心跳；尚未建立连续序列时顺带更新诊断周期。 */
        if (peak->stable_beats == 0)
        {
            peak->last_interval_ms = (uint16_t)candidate_interval;
        }
        return;
    }
    /* 确认本拍为新的心跳基准时刻。 */
    peak->beat_tick = peak->peak_tick;
    if (interval > UINT16_MAX)
    {
        /* 超长间隔饱和到uint16上限，避免截断。 */
        peak->last_interval_ms = UINT16_MAX;
    }
    else
    {
        /* 常规间隔直接保存为诊断周期。 */
        peak->last_interval_ms = (uint16_t)interval;
    }
    /* 允许一帧采样量化误差，最终输出仍必须在40～200BPM内。 */
    if (interval + APP_HEART_POLL_MS < APP_HEART_MIN_BEAT_MS || interval > APP_HEART_MAX_BEAT_MS + APP_HEART_POLL_MS)
    {
        /* 考虑30ms采样容差后仍超出允许间隔范围：连续拍计数清零，等待重新建立节律。 */
        peak->stable_beats = 0;
        return;
    }
    if (peak->stable_beats == 0 || fabsf((float)interval - peak->interval_ms) > peak->interval_ms * APP_HEART_RR_TOLERANCE)
    {
        /* 首拍或间隔跳变超过35%：以本拍重新起算连续序列。 */
        peak->interval_ms = (float)interval;
        peak->rr[0] = (float)interval;
        peak->stable_beats = 1;
        peak->rr_next = 1;
        return;
    }
    /* 间隔连续：平滑更新周期，并把本拍间隔存入RR环形缓冲。 */
    peak->interval_ms = peak->interval_ms * 0.75f + (float)interval * 0.25f;
    peak->rr[peak->rr_next] = (float)interval;
    /* RR写指针前进一格并回绕。 */
    peak->rr_next = (uint8_t)((peak->rr_next + 1) % APP_HEART_STABLE_BEATS);
    if (peak->stable_beats < APP_HEART_STABLE_BEATS)
    {
        /* 连续拍计数累加，满3拍后可供选优。 */
        ++peak->stable_beats;
    }
}

/* 在合法且与近期有效周期连续的候选中按RR方差选优。
 * 五组共享滤波，三个连续相近间隔后才输出；旧周期超过2.5秒未更新时允许重新选定。 */
static void heart_process(uint16_t raw, uint32_t now, uint32_t elapsed, app_heart_struct *data)
{
    heart_peak_struct *best = NULL; /* 当前RR方差最小的候选门限。 */
    float best_variance = 0.0f; /* 对应候选的RR方差。 */
    float mean, variance, difference, rr_limit; /* RR均值、方差、单点偏差和允许的标准差。 */
    float gain, ac;
    uint16_t jump_limit, raw_difference; /* 本帧突变门限与相邻原始值绝对差，单位ADC计数。 */
    uint16_t bpm; /* 候选门限换算出的心率。 */
    unsigned i, j; /* i遍历五组门限，j遍历RR缓冲。 */
    uint8_t active = 0; /* 任一门限已有心跳时为1。 */
    uint8_t local_peak; /* 本帧是否确认为局部峰。 */
    uint8_t coherent, tracking;
    uint32_t local_peak_tick = 0; /* 局部峰对应时刻，单位ms。 */
    /* 先把本帧原始值与采样时刻写入对外结果。 */
    data->raw = raw;
    data->sample_ms = now;
    if (raw < APP_HEART_ADC_MARGIN || raw > UINT16_MAX - APP_HEART_ADC_MARGIN)
    {
        /* 光强贴近量程端点时立即撤销本次读数；回到可用量程后从首帧重新预热。 */
        if (detector.seeded != 0)
        {
            memset(&detector, 0, sizeof(detector));
        }
        detector.dc = (float)raw;
        data->signal_x10 = 0;
        data->interval_ms = 0;
        data->bpm = 0;
        data->state = APP_HEART_NO_SIGNAL;
        return;
    }
    if (raw > detector.previous_raw)
    {
        /* 原始值上升：差值取新减旧。 */
        raw_difference = raw - detector.previous_raw;
    }
    else
    {
        /* 原始值下降或持平：差值取旧减新，得到绝对变化量。 */
        raw_difference = detector.previous_raw - raw;
    }
    /* 突变门限取上一原始值的四分之一。 */
    jump_limit = detector.previous_raw / 4;
    if (jump_limit < APP_HEART_JUMP_COUNTS)
    {
        /* 门限下限固定为1024计数：低于此值一律按1024处理。 */
        jump_limit = APP_HEART_JUMP_COUNTS;
    }
    /* 大幅阶跃或多帧累计的光强偏移都需重建基线。 */
    if (detector.seeded != 0 && (raw_difference > jump_limit ||
        (fabsf(detector.optical) > APP_HEART_JUMP_COUNTS && fabsf(detector.optical) > detector.dc * 0.25f)))
    {
        memset(&detector, 0, sizeof(detector));
    }
    if (detector.seeded == 0)
    {
        /* 首次或重建后：以当前原始值作为背景基线，并记录预热起点。 */
        detector.dc = (float)raw;
        detector.warmup_tick = now;
        detector.seeded = 1;
    }
    /* 保存本帧原始值，供下帧突变判断。 */
    detector.previous_raw = raw;
    if ((uint32_t)(now - detector.warmup_tick) < APP_HEART_WARMUP_MS)
    {
        /* 启动/重建期间跟随当前背景，避免首帧未稳定让1.5秒背景滤波长时间追赶。 */
        detector.dc = (float)raw;
        /* 光量、滤波值与幅度统计保持为0。 */
        detector.optical = detector.filtered = detector.amplitude = 0.0f;
        /* 预热时填满零基线窗口，首个真实波峰不会因窗口未满而漏确认。 */
        (void)heart_find_local_peak(now, &local_peak_tick);
        /* 五组峰状态以当前零点重建。 */
        heart_reset_peaks(now);
        /* 对外信号幅度、周期、BPM均清零。 */
        data->signal_x10 = 0;
        data->interval_ms = 0;
        data->bpm = 0;
        data->state = APP_HEART_MEASURING;
        return;
    }
    /* 背景基线按约1.5秒时间常数跟踪原始值。 */
    gain = (float)elapsed / (1500.0f + (float)elapsed);
    detector.dc += gain * ((float)raw - detector.dc);
    ac = (float)raw - detector.dc;
    coherent = heart_signal_coherent(ac, gain);
    /* 去背景后的交流分量按约70ms时间常数低通。 */
    detector.optical += (float)elapsed / (70.0f + (float)elapsed) * (ac - detector.optical);
    if (heart_remove_motion(now, elapsed) != 0)
    {
        /* 运动滤波尚在稳定期或原信号几乎全被运动参考拟合：本轮不判峰，清窗口与输出周期。 */
        heart_reset_peaks(now);
        detector.window_count = detector.window_next = 0;
        detector.amplitude = 0.0f;
        data->bpm = data->interval_ms = 0;
        data->signal_x10 = 0;
        data->state = APP_HEART_MEASURING;
        return;
    }
    /* 滤波信号绝对值按约300ms时间常数平滑，得到显示用信号幅度。 */
    detector.amplitude += (float)elapsed / (300.0f + (float)elapsed) * (fabsf(detector.filtered) - detector.amplitude);
    /* 幅度乘10后四舍五入为整数，单位0.1个ADC计数。 */
    data->signal_x10 = (uint32_t)(detector.amplitude * 10.0f + 0.5f);
    /* 把当前采样写入窗口，再判断窗口中心历史点是否为局部峰，并取回其时刻。 */
    local_peak = heart_find_local_peak(now, &local_peak_tick);
    if (coherent == 0 && detector.output_interval_ms != 0.0f)
    {
        heart_reset_peaks(now);
    }
    tracking = detector.output_interval_ms != 0.0f && (uint32_t)(now - detector.output_beat_tick) <= APP_HEART_BEAT_TIMEOUT;
    for (i = 0; i < APP_HEART_GATE_COUNT; ++i)
    {
        /* 逐个门限更新本帧峰谷与周期。 */
        heart_peak_struct *peak = &detector.peaks[i];
        heart_track_peak(peak, heart_gate_factors[i], now, local_peak, local_peak_tick, coherent);
        /* 汇总是否有任一门限已建立心跳。 */
        active |= peak->have_beat;
        if (coherent == 0 || peak->stable_beats < APP_HEART_STABLE_BEATS)
        {
            continue;
        }
        /* 周期换算为BPM并四舍五入。 */
        bpm = (uint16_t)(60000.0f / peak->interval_ms + 0.5f);
        if (bpm < APP_HEART_MIN_BPM || bpm > APP_HEART_MAX_BPM)
        {
            /* 超出40～200BPM范围：跳过该候选。 */
            continue;
        }
        /* 最近有效周期仍新鲜时，只在原25%周期容差内选优；失去连续性就重新测量。 */
        if (tracking != 0 && fabsf(peak->interval_ms - detector.output_interval_ms) > detector.output_interval_ms * 0.25f)
        {
            /* 与近期输出周期偏差超过25%：视为不连续，跳过。 */
            continue;
        }
        mean = 0.0f;
        for (j = 0; j < APP_HEART_STABLE_BEATS; ++j)
        {
            /* 累加3个RR间隔求平均。 */
            mean += peak->rr[j] / (float)APP_HEART_STABLE_BEATS;
        }
        variance = 0.0f;
        for (j = 0; j < APP_HEART_STABLE_BEATS; ++j)
        {
            /* 累加各RR与均值的偏差平方，得到总体方差。 */
            difference = peak->rr[j] - mean;
            variance += difference * difference / (float)APP_HEART_STABLE_BEATS;
        }
        rr_limit = mean * APP_HEART_ACQUIRE_RR_CV;
        if (variance > rr_limit * rr_limit)
        {
            /* 三个RR按时间为旧、中、新。跟踪时允许一次变速，但连续两次大幅变化不能维持有效值。 */
            unsigned oldest = peak->rr_next;
            unsigned middle = (oldest + 1) % APP_HEART_STABLE_BEATS;
            unsigned newest = (middle + 1) % APP_HEART_STABLE_BEATS;
            if (tracking == 0 || (fabsf(peak->rr[middle] - peak->rr[oldest]) > rr_limit &&
                                  fabsf(peak->rr[newest] - peak->rr[middle]) > rr_limit))
            {
                continue;
            }
        }
        /* 方差相等时选较高门限，减少重复识别小次峰。 */
        if (best == NULL || variance <= best_variance)
        {
            /* 记录当前最优候选及其方差。 */
            best = peak;
            best_variance = variance;
        }
    }
    if (best != NULL)
    {
        /* 选中候选：记录其平滑周期与拍时刻，供下一帧连续性检查。 */
        detector.output_interval_ms = best->interval_ms;
        detector.output_beat_tick = best->beat_tick;
        /* 由选中周期换算对外BPM。 */
        data->bpm = (uint16_t)(60000.0f / best->interval_ms + 0.5f);
        /* 对外周期取该门限最近一次相邻间隔，并把状态置为有效。 */
        data->interval_ms = best->last_interval_ms;
        data->state = APP_HEART_VALID;
        return;
    }
    /* 无候选可输出：BPM清零，周期仍取中间30%门限做诊断。 */
    data->bpm = 0;
    data->interval_ms = detector.peaks[2].last_interval_ms; /* 未选优时保留原30%门限的周期诊断 */
    if (active != 0 || (uint32_t)(now - detector.warmup_tick) <= APP_HEART_BEAT_TIMEOUT)
    {
        /* 仍有心跳活动或从预热起点起尚未超过2.5秒：继续测量。 */
        data->state = APP_HEART_MEASURING;
    }
    else
    {
        /* 长时间无任何心跳：判定无信号。 */
        data->state = APP_HEART_NO_SIGNAL;
    }
}

/* HR、周期和8位序号共4字节，CRC32与现有校准记录使用同一反射多项式。 */
static uint32_t heart_store_crc(const uint8_t *record)
{
    uint32_t crc = UINT32_MAX;
    uint8_t i, bit;
    for (i = 0; i < 4; ++i)
    {
        crc ^= record[i];
        for (bit = 0; bit < 8; ++bit)
        {
            if ((crc & 1) != 0)
            {
                crc = (crc >> 1) ^ 0xEDB88320U;
            }
            else
            {
                crc >>= 1;
            }
        }
    }
    return crc ^ UINT32_MAX;
}

/* 仅解析已完整读出的两槽；相同序号选槽0，8位序号回绕仍按半范围比较。 */
static void heart_store_restore(const uint8_t *records)
{
    uint8_t valid[2], i, latest = 0, difference;
    uint32_t crc;
    const uint8_t *record;
    for (i = 0; i < 2; ++i)
    {
        record = records + i * APP_HEART_STORE_BYTES;
        crc = (uint32_t)record[4] | ((uint32_t)record[5] << 8) | ((uint32_t)record[6] << 16) | ((uint32_t)record[7] << 24);
        valid[i] = record[0] == 'H' && record[1] == 'R' && record[2] <= APP_HEART_AUTO_INTERVAL_1MIN && crc == heart_store_crc(record);
    }
    difference = (uint8_t)(records[APP_HEART_STORE_BYTES + 3] - records[3]);
    if (valid[1] != 0 && (valid[0] == 0 || (difference != 0 && difference < 128)))
    {
        latest = 1;
    }
    s_store.valid = valid[latest];
    s_store.target = 0;
    s_store.sequence = 0;
    if (s_store.valid != 0)
    {
        record = records + latest * APP_HEART_STORE_BYTES;
        s_store.saved_interval = (app_heart_auto_interval)record[2];
        s_store.sequence = record[3];
        s_store.target = latest ^ 1;
    }
}

/* sensor独占总线，页写及读回均分拍进行；失败后重新读清两槽再判断是否需要写入。 */
uint8_t app_heart_store_service(uint8_t allow_start)
{
    app_heart_auto_interval interval;
    uint8_t dirty, result, i;
    uint32_t crc;
    if (heart_mutex == NULL)
    {
        return 0;
    }
    if (s_store.phase == HEART_STORE_IDLE)
    {
        if (allow_start == 0)
        {
            return 0;
        }
        xSemaphoreTake(heart_mutex, portMAX_DELAY);
        dirty = s_store_dirty;
        interval = s_auto_interval;
        xSemaphoreGive(heart_mutex);
        if ((dirty == 0 && s_store.loaded != 0) ||
            (s_store.retry_pending != 0 && (uint32_t)(HAL_GetTick() - s_store.retry_ms) < APP_HEART_STORE_RETRY_MS))
        {
            return 0;
        }
        s_store.retry_pending = 0;
        if (s_store.loaded == 0)
        {
            bl24c02_transfer_begin(&s_store.io, APP_HEART_STORE_BASE, s_store.verify, sizeof(s_store.verify), 0);
            s_store.phase = HEART_STORE_LOAD;
            return 1;
        }
        if (s_store.valid != 0 && interval == s_store.saved_interval)
        {
            xSemaphoreTake(heart_mutex, portMAX_DELAY);
            s_store_dirty = s_auto_interval != interval;
            xSemaphoreGive(heart_mutex);
            return 0;
        }
        s_store.writing_interval = interval;
        s_store.record[0] = 'H';
        s_store.record[1] = 'R';
        s_store.record[2] = (uint8_t)interval;
        s_store.record[3] = (uint8_t)(s_store.sequence + 1);
        crc = heart_store_crc(s_store.record);
        for (i = 0; i < 4; ++i)
        {
            s_store.record[4 + i] = (uint8_t)(crc >> (8 * i));
        }
        bl24c02_transfer_begin(&s_store.io, APP_HEART_STORE_BASE + s_store.target * APP_HEART_STORE_BYTES,
                               s_store.record, APP_HEART_STORE_BYTES, 1);
        s_store.phase = HEART_STORE_WRITE;
        return 1;
    }
    result = bl24c02_transfer_step(&s_store.io);
    if (result == 2)
    {
        return 1;
    }
    if (result != 0 || (s_store.phase == HEART_STORE_VERIFY && memcmp(s_store.record, s_store.verify, APP_HEART_STORE_BYTES) != 0))
    {
        /* 写完成但读回失败时，落盘值可能已改变；重新扫描后才能消除待存请求。 */
        xSemaphoreTake(heart_mutex, portMAX_DELAY);
        s_store.loaded = 0;
        xSemaphoreGive(heart_mutex);
        s_store.retry_pending = 1;
        s_store.retry_ms = HAL_GetTick();
        s_store.phase = HEART_STORE_IDLE;
        return 0;
    }
    if (s_store.phase == HEART_STORE_LOAD)
    {
        heart_store_restore(s_store.verify);
        xSemaphoreTake(heart_mutex, portMAX_DELAY);
        /* 启动读失败时恢复已存周期；用户在等待期间明确选择时，以用户选择为准。 */
        if (s_store_dirty == 0 && s_store.valid != 0)
        {
            s_auto_interval = s_store.saved_interval;
        }
        s_store.loaded = 1;
        xSemaphoreGive(heart_mutex);
        s_store.phase = HEART_STORE_IDLE;
        return 0;
    }
    if (s_store.phase == HEART_STORE_WRITE)
    {
        bl24c02_transfer_begin(&s_store.io, APP_HEART_STORE_BASE + s_store.target * APP_HEART_STORE_BYTES,
                               s_store.verify, APP_HEART_STORE_BYTES, 0);
        s_store.phase = HEART_STORE_VERIFY;
        return 1;
    }
    s_store.saved_interval = s_store.writing_interval;
    s_store.sequence = s_store.record[3];
    s_store.valid = 1;
    s_store.target ^= 1;
    s_store.phase = HEART_STORE_IDLE;
    xSemaphoreTake(heart_mutex, portMAX_DELAY);
    s_store_dirty = s_auto_interval != s_store.writing_interval;
    xSemaphoreGive(heart_mutex);
    return 0;
}

void app_heart_init_hw(void)
{
    app_diag_sensor_init(APP_DIAG_HEART, em7028_init());
}

/* 恢复周期、创建快照锁并保留启动故障；器件待机配置由sensor启动流程完成。 */
void app_heart_init(void)
{
    /* 发布快照锁前保存启动故障，UI此时仍按未初始化处理。 */
    em7028_get_fault(&heart_data.fault);
    if (heart_data.fault.kind != EM7028_FAULT_NONE)
    {
        /* MCU复位时器件可能仍在采样；沿用停测重试，确认待机后才允许STOP。 */
        s_stop_pending = 1;
        s_stop_retry_ms = HAL_GetTick();
        heart_data.state = APP_HEART_ERROR;
        app_diag_heart_fault((uint8_t)heart_data.fault.kind, heart_data.fault.reg, heart_data.fault.value);
    }
    memset(&s_store, 0, sizeof(s_store));
    s_store_dirty = 0;
    s_auto_interval = APP_HEART_AUTO_INTERVAL_10MIN;
    if (bl24c02_read(APP_HEART_STORE_BASE, s_store.verify, sizeof(s_store.verify)) == 0)
    {
        heart_store_restore(s_store.verify);
        s_store.loaded = 1;
        if (s_store.valid != 0)
        {
            s_auto_interval = s_store.saved_interval;
        }
    }
    else
    {
        s_store.retry_pending = 1;
        s_store.retry_ms = HAL_GetTick();
    }
    s_auto_cycle_ms = HAL_GetTick();
    /* 恢复周期后再发布快照互斥锁，供后续跨任务读写heart_data。 */
    heart_mutex = xSemaphoreCreateMutex();
    if (heart_mutex == NULL)
    {
        Error_Handler();
        return;
    }
    xSemaphoreTake(heart_mutex, portMAX_DELAY);
    heart_update_stop_idle();
    xSemaphoreGive(heart_mutex);
}

/* 周期变化立即生效并重新计时；EEPROM未读通时也登记用户对默认值的选择。 */
void app_heart_set_auto_interval(app_heart_auto_interval interval)
{
    if (heart_mutex == NULL || (interval != APP_HEART_AUTO_INTERVAL_10MIN && interval != APP_HEART_AUTO_INTERVAL_1MIN))
    {
        return;
    }
    xSemaphoreTake(heart_mutex, portMAX_DELAY);
    if (s_auto_interval != interval)
    {
        s_auto_interval = interval;
        if (s_sport_mode == 0)
        {
            s_auto_cycle_ms = HAL_GetTick();
        }
        s_store_dirty = 1;
    }
    else if (s_store.loaded == 0)
    {
        s_store_dirty = 1;
    }
    xSemaphoreGive(heart_mutex);
}

app_heart_auto_interval app_heart_get_auto_interval(void)
{
    app_heart_auto_interval interval;
    if (heart_mutex == NULL)
    {
        return APP_HEART_AUTO_INTERVAL_10MIN;
    }
    xSemaphoreTake(heart_mutex, portMAX_DELAY);
    interval = s_auto_interval;
    xSemaphoreGive(heart_mutex);
    return interval;
}

/* 0表示本轮有工作，UINT32_MAX表示当前没有可运行的测量。 */
uint32_t app_heart_sleep_wait_ms(void)
{
    uint32_t wait_ms = 0;
    uint32_t period_ms, elapsed_ms, now;
    if (heart_mutex == NULL)
    {
        return UINT32_MAX;
    }
    xSemaphoreTake(heart_mutex, portMAX_DELAY);
    now = HAL_GetTick();
    if (s_stop_pending != 0)
    {
        period_ms = APP_HEART_STOP_RETRY_MS;
        elapsed_ms = now - s_stop_retry_ms;
    }
    else if (running != 0 || s_auto_active != 0 || (requested != 0 && s_sport_mode == 0))
    {
        xSemaphoreGive(heart_mutex);
        return 0;
    }
    else if (s_sport_failed != 0)
    {
        xSemaphoreGive(heart_mutex);
        return UINT32_MAX;
    }
    else
    {
        period_ms = heart_auto_periods_ms[s_auto_interval];
        if (s_sport_mode != 0)
        {
            period_ms = APP_HEART_SPORT_PERIOD_MS;
        }
        elapsed_ms = now - s_auto_cycle_ms;
    }
    if (elapsed_ms < period_ms)
    {
        wait_ms = period_ms - elapsed_ms;
    }
    xSemaphoreGive(heart_mutex);
    return wait_ms;
}

uint8_t app_heart_sleep_pending(void)
{
    return app_heart_sleep_wait_ms() == 0;
}

uint8_t app_heart_is_stop_idle(void)
{
    return s_stop_idle;
}

/* SPORT覆盖手动请求；接续已开始的窗口，退出后从切换时刻恢复日常周期。 */
void app_heart_set_sport_mode(uint8_t enabled)
{
    uint32_t now;
    if (heart_mutex == NULL)
    {
        /* 锁未创建时无法写入模式，直接返回。 */
        return;
    }
    /* 取快照锁后切换运动模式。 */
    xSemaphoreTake(heart_mutex, portMAX_DELAY);
    if (s_sport_mode != (enabled != 0))
    {
        s_sport_mode = enabled != 0;
        now = HAL_GetTick();
        s_auto_cycle_ms = now;
        if (s_sport_mode != 0)
        {
            s_auto_cycle_ms -= APP_HEART_SPORT_PERIOD_MS; /* 首轮立即到期。 */
            if (s_auto_active != 0)
            {
                s_auto_cycle_ms = s_auto_started_ms;
            }
        }
        s_sport_failed = 0;
        sample_head = sample_count = 0;
        heart_update_stop_idle();
    }
    /* 释放快照锁。 */
    xSemaphoreGive(heart_mutex);
}

/* UI提交START/STOP，实际开关器件由sensor下一轮service完成。 */
void app_heart_set_enabled(uint8_t enabled)
{
    uint32_t period_ms, elapsed_ms;
    if (heart_mutex == NULL)
    {
        /* 锁未创建时无法提交请求，直接返回。 */
        return;
    }
    /* 取快照锁后记录UI的启动/停止意图。 */
    xSemaphoreTake(heart_mutex, portMAX_DELAY);
    if (s_sport_mode == 0)
    {
        if (enabled == 0 && (requested != 0 || s_auto_active != 0))
        {
            /* 跳过手动或在途窗口已盖住的周期点，STOP后不在同一拍自动重启。 */
            period_ms = heart_auto_periods_ms[s_auto_interval];
            elapsed_ms = HAL_GetTick() - s_auto_cycle_ms;
            s_auto_cycle_ms += elapsed_ms / period_ms * period_ms;
        }
        requested = enabled != 0;
        s_auto_active = 0;
        sample_head = sample_count = 0;
        heart_update_stop_idle();
    }
    /* 释放快照锁。 */
    xSemaphoreGive(heart_mutex);
}

/* 日常手动请求或自动窗口算启用；SPORT仅在测量窗口内显示为启用。 */
void app_heart_get_snapshot(app_heart_struct *heart)
{
    uint8_t stop_pending;
    if (heart == NULL)
    {
        /* 无输出缓冲：不写任何数据直接返回。 */
        return;
    }
    if (heart_mutex == NULL)
    {
        /* 锁未建：返回全零快照并把状态置为错误。 */
        memset(heart, 0, sizeof(*heart));
        heart->state = APP_HEART_ERROR;
        return;
    }
    /* 锁内拷贝共享快照与模式标志。 */
    xSemaphoreTake(heart_mutex, portMAX_DELAY);
    *heart = heart_data;
    heart->enabled = s_auto_active != 0 || (requested != 0 && s_sport_mode == 0);
    stop_pending = s_stop_pending;
    /* 释放快照锁。 */
    xSemaphoreGive(heart_mutex);
    if (heart->enabled != 0 && stop_pending == 0 && (heart->state == APP_HEART_OFF || heart->state == APP_HEART_ERROR))
    {
        heart->state = APP_HEART_MEASURING; /* 启动请求可能正在等待 sensor 任务处理 */
    }
    if (heart->enabled == 0 && heart->state != APP_HEART_ERROR)
    {
        /* 间隔期显示关闭，只保留最近一次有效心率。 */
        heart->bpm = 0;
        heart->state = APP_HEART_OFF;
    }
    if (heart->state == APP_HEART_VALID &&
        (uint32_t)(HAL_GetTick() - heart->sample_ms) > APP_HEART_STALE_MS)
    {
        /* 有效值超过250ms未刷新：降级为无信号并清空BPM。 */
        heart->bpm = 0;
        heart->state = APP_HEART_NO_SIGNAL;
    }
}

/* 取走即出队(旧样本不重复发送)；size为调用方缓冲容量，返回实际取出的条数。 */
uint16_t app_heart_read_samples(app_heart_sample_struct *samples, uint16_t size)
{
    uint16_t count = 0; /* 已取出的条数。 */
    if (samples == NULL || heart_mutex == NULL)
    {
        /* 无缓冲或锁未建：无法安全取样本。 */
        return 0;
    }
    /* 锁内独占队列读写。 */
    xSemaphoreTake(heart_mutex, portMAX_DELAY);
    while (count < size && sample_count != 0)
    {
        /* 从队头取一条样本到调用方缓冲。 */
        samples[count++] = heart_samples[sample_head];
        /* 队头前进一格并回绕。 */
        sample_head = (uint16_t)((sample_head + 1) % APP_HEART_SAMPLE_COUNT);
        /* 有效样本数减一。 */
        --sample_count;
    }
    /* 释放快照锁。 */
    xSemaphoreGive(heart_mutex);
    return count;
}

/* sensor每轮调用：补做待机→计算自动窗口和手动请求→启停或限速读取PPG。 */
uint8_t app_heart_service(void)
{
    app_heart_struct data;
    em7028_result result;
    uint16_t raw;
    uint32_t now; /* 取得快照锁后读取本轮时间基准，单位ms。 */
    uint32_t elapsed, period_ms;
    uint8_t enabled, manual, start_needed;
    uint32_t read_started;
    if (heart_mutex == NULL)
    {
        /* 锁未建：不访问器件，直接报告本轮未读总线。 */
        return 0;
    }
    if (s_stop_pending != 0)
    {
        if ((uint32_t)(HAL_GetTick() - s_stop_retry_ms) < APP_HEART_STOP_RETRY_MS)
        {
            return 0;
        }
        /* 旧测量先完成待机，再处理新START或自动窗口；保留最初的故障快照。 */
        (void)heart_stop();
        return 1;
    }
    /* 锁内推导本轮是否应测量，并取一份共享快照副本。 */
    xSemaphoreTake(heart_mutex, portMAX_DELAY);
    now = HAL_GetTick(); /* 取得锁后再取时刻，避免UI刚更新的周期起点晚于now。 */
    manual = requested != 0 && s_sport_mode == 0;
    period_ms = heart_auto_periods_ms[s_auto_interval];
    if (s_sport_mode != 0)
    {
        period_ms = APP_HEART_SPORT_PERIOD_MS;
    }
    if (s_auto_active != 0)
    {
        if ((uint32_t)(now - s_auto_started_ms) >= APP_HEART_AUTO_WINDOW_MS)
        {
            s_auto_active = 0;
        }
    }
    else
    {
        elapsed = now - s_auto_cycle_ms;
        if (s_sport_failed == 0 && elapsed >= period_ms)
        {
            /* 保持固定相位，手动测量或迟到的服务不补开旧窗口。 */
            s_auto_cycle_ms += elapsed / period_ms * period_ms;
            s_auto_started_ms = now;
            s_auto_active = manual == 0;
        }
    }
    enabled = manual != 0 || s_auto_active != 0;
    start_needed = enabled != 0 && running == 0;
    if (start_needed != 0)
    {
        /* 先禁止STOP，再放锁启动。UI在配置期间提交STOP也不能提前释放深睡限制。 */
        running = 1;
    }
    data = heart_data;
    heart_update_stop_idle();
    xSemaphoreGive(heart_mutex);
    if (enabled == 0)
    {
        if (running != 0)
        {
            /* 由启用转为停用且仍在运行：本拍停测并关闭照明/HRS。 */
            result = heart_stop();
            data.bpm = 0;
            if (result == EM7028_OK)
            {
                /* 停测成功：对外状态置关闭。 */
                data.state = APP_HEART_OFF;
            }
            else
            {
                /* 停测失败：对外状态置错误。 */
                data.state = APP_HEART_ERROR;
                /* 刷新失败对应的器件故障快照。 */
                em7028_get_fault(&data.fault);
            }
            /* 发布停测后的结果。 */
            heart_publish(&data);
            return 1;
        }
        /* 本来就没在测量：本轮无总线动作。 */
        return 0;
    }
    if (start_needed != 0)
    {
        /* 需要测量但尚未启动：本拍启动器件。 */
        result = em7028_start();
        /* 记录启动结果供诊断。 */
        app_diag_sensor_init(APP_DIAG_HEART, (uint32_t)result);
        if (result != EM7028_OK)
        {
            /* 启动失败：走统一故障收尾。 */
            heart_fail(&data);
            return 1;
        }
        /* 新一轮测量清空滤波和峰值。 */
        memset(&detector, 0, sizeof(detector));
        /* 清空对外结果，状态置测量中。 */
        memset(&data, 0, sizeof(data));
        data.state = APP_HEART_MEASURING;
        /* I2C 启动完成后再取时刻，对齐首次轮询和波形时间基准。 */
        now = HAL_GetTick();
        xSemaphoreTake(heart_mutex, portMAX_DELAY);
        if (s_auto_active != 0)
        {
            s_auto_started_ms = now;
        }
        xSemaphoreGive(heart_mutex);
        poll_tick = now;
        good_tick = now;
        sample_start_tick = now;
        sample_sequence = 0;
        heart_publish(&data);
        return 1;
    }
    /* 已运行：按30ms下限节流读取。 */
    elapsed = (uint32_t)(now - poll_tick);
    if (elapsed < APP_HEART_POLL_MS)
    {
        /* 未到下一轮读取时刻。 */
        return 0;
    }
    poll_tick = now;
    if (elapsed > APP_HEART_MAX_GAP_MS)
    {
        /* 距上次轮询超过120ms：采样节拍断档，清检测器并重新测量。 */
        memset(&detector, 0, sizeof(detector));
        data.bpm = 0;
        data.state = APP_HEART_MEASURING;
    }
    /* 记录读前时钟计数，用于诊断本次总线耗时。 */
    read_started = app_diag_clock_count();
    result = em7028_read_raw(&raw);
    /* 上报本次读结果与耗时。 */
    app_diag_sensor_record(APP_DIAG_HEART, (uint8_t)result, (uint32_t)result, read_started);
    /* 短暂NACK或跨更新只丢帧，持续超过500ms无有效原始帧才故障停测。 */
    if (result != EM7028_OK && (uint32_t)(now - good_tick) > APP_HEART_FAULT_TIMEOUT_MS)
    {
        heart_fail(&data);
        return 1;
    }
    if (result == EM7028_OK)
    {
        /* 有效读数：计算距上一有效读数的间隔。 */
        elapsed = (uint32_t)(now - good_tick);
        if (elapsed > APP_HEART_MAX_GAP_MS)
        {
            /* 有效读数间隔也超过120ms：滤波与周期需要重建。 */
            memset(&detector, 0, sizeof(detector));
            data.bpm = 0;
            data.state = APP_HEART_MEASURING;
        }
        /* 更新最近有效读数时刻。 */
        good_tick = now;
        heart_process(raw, now, elapsed, &data);
        if (APP_DEBUG_TELEMETRY != 0)
        {
            app_heart_sample_struct sample;

            sample.elapsed_ms = (uint32_t)(now - sample_start_tick);
            sample.raw = raw;
            sample.filtered = detector.filtered;
            sample.dc = detector.dc;
            sample.bpm = data.bpm;
            sample.interval_ms = data.interval_ms;
            sample.state = data.state;
            sample.sequence = sample_sequence++;
            /* 只保留手动测量的波形；亮灭屏时仍沿用同一条采样序列。 */
            xSemaphoreTake(heart_mutex, portMAX_DELAY);
            if (requested != 0 && s_sport_mode == 0)
            {
                if (sample_count == APP_HEART_SAMPLE_COUNT)
                {
                    /* 队列已满时丢弃最旧样本，保留最新波形。 */
                    app_diag_heart_queue(1);
                    sample_head = (uint16_t)((sample_head + 1) % APP_HEART_SAMPLE_COUNT);
                    --sample_count;
                }
                heart_samples[(sample_head + sample_count) % APP_HEART_SAMPLE_COUNT] = sample;
                ++sample_count;
            }
            xSemaphoreGive(heart_mutex);
        }
    }
    /* 发布本轮测量结果。 */
    heart_publish(&data);
    return 1;
}
