# STM32F411 智能手表

基于 STM32F411CEU6、FreeRTOS 和 LVGL 的手表工程，包含 RTC 表盘、蓝牙校时与天气同步、运动与环境传感器、心率采集（手动 START/STOP 及全天每 10 或 1 分钟定时）和电池显示。

普通 APP 和升级 APP 共用低功耗、计步、抬腕、蓝牙及日志源码。默认采用 ECO 省电和静止熄屏 20 Hz MOT，支持 MAG2 椭球磁校准、3250 mV 低压软关机和 STOP 唤醒故障快照。三程序 OTA 由主引导、独立保底和升级 APP 组成，使用 BLE 控制和 SPP 传输固件。各版本的交付记录见[更新记录](#更新记录)，实际电流及佩戴效果待实板测量。

## 重点修复｜熄屏后偶发重启，为什么日志里多了整整一秒？

> **33 条复位记录中，有 25 条指向同一条 STOP 唤醒路径（`TASK=42`）。** 四种异常时长各减去一秒后，全部落在 400 ms 的休眠上限内。这条规律让排查重点转向了 RTC 跨秒计时。

### 从复位记录找到线索

熄屏后，手表会进入 STOP。唤醒时，固件用 RTC 计算经过的时间，补回暂停的系统节拍。单次计划休眠最长 400 ms，加上 10 ms 时钟恢复余量，超过 410 ms 就会记录故障并通过 `Error_Handler()` 触发软件复位。

通过蓝牙导出 `RESET,HISTORY` 后，先按 [STOP 唤醒分支码](https://github.com/Mangta517/watch/blob/a35a09a27e46e3adb515c2f3f865085754d21389/docs/reset-diagnostics.md#stop-唤醒复位)归类。对 `KIND=6`、`TASK=42` 的记录，`PC` 字段保存的是 **RTC 计数差**。按每秒 32,768 个计数换算，得到了下面四组数据。

| 日志中的 PC | 次数 | 旧算法算出的时长 | 扣除一秒后的推算值 |
| --- | ---: | ---: | ---: |
| `0x82CA` | 21 | 1,021.79 ms | 21.79 ms |
| `0x824A` | 2 | 1,017.88 ms | 17.88 ms |
| `0x809A` | 1 | 1,004.70 ms | 4.70 ms |
| `0xB2CA` | 1 | 1,396.79 ms | 396.79 ms |

最常见的 `0x82CA` 恰好能拆成一秒的 `0x8000` 加上 714 个计数（约 21.79 ms）。旧算法把日历秒和亚秒拼成一分钟内的时间戳，再按一分钟取模。跨秒时，如果两项读数来自不同的秒，算出的间隔就可能多一秒，足以触发复位保护。

### 修复计时，保留超时保护

单次 STOP 加恢复时间小于一秒，因此只需知道入睡和唤醒时在这一秒内的位置。[RTC 驱动](https://github.com/Mangta517/watch/blob/a35a09a27e46e3adb515c2f3f865085754d21389/interface/watch_rtc.c)连续两次读取亚秒寄存器 SSR，检查读数稳定后返回亚秒相位。[Tickless 补时逻辑](https://github.com/Mangta517/watch/blob/a35a09a27e46e3adb515c2f3f865085754d21389/application/app_tickless.c)用一秒作为回绕周期，计算过程不再依赖日历秒。

```c
rtc_delta = (rtc_end + WATCH_RTC_SUBSECOND_HZ - rtc_start) % WATCH_RTC_SUBSECOND_HZ;
```

例如从第 990 ms 睡到下一秒的第 12 ms，跨过秒边界后仍能算出约 22 ms。**410 ms 保护门限保持不变。** 如果将来把单次休眠延长到一秒或更久，就需要重新设计这段计时逻辑。

### 如何验证

- **主机回归**　在修复分支运行 `python tests/tickless/run.py`。[测试用例](https://github.com/Mangta517/watch/blob/a35a09a27e46e3adb515c2f3f865085754d21389/tests/tickless/tickless_harness.c)模拟日历多跳一秒和 SSR 跨秒回绕，逐一重放四组数据，验证系统补时正确且不触发复位。另一个用例将差值设为 `0x347B`，比允许的最大值多一个计数，确认仍会记录 `TASK=42`。
- **实机观察**　截至 2026 年 12 月 14 日，修复后日常佩戴期间未再观察到异常重启。日志确认了这 25 次复位的触发分支，跨秒读数不同步是与数据吻合的解释。现场没有捕获寄存器读取瞬间的时序，其余 8 条记录也需分别分析。

## 当前低功耗策略

| 项目 | 当前行为 |
| --- | --- |
| 主频与电压档 | APP 固定84MHz / Scale2，Flash 2等待周期；APB1=42MHz、APB2=84MHz、SPI1=42MHz，背光PWM仍约3.32kHz |
| CPU Sleep / STOP | 默认 ECO 熄屏关闭 BLE、外设空闲时进入 STOP。运动时按 25ms 期限采样，静止 MOT 的心跳上限为 400ms。BLE 保连时使用 Sleep，单次最多 199ms。STOP 启用 Flash 掉电与稳压器低电压模式，醒后恢复 84MHz |
| GPIO与外设停钟 | 空闲PA0/PA6/PA7/PB10/PC13为模拟无上下拉，PA2充电指示保持数字输入无上下拉；PA3和屏幕控制/心率LED推挽输出移除内部下拉；熄屏后停止TIM3并关闭TIM3/SPI1/DMA2时钟，ADC在Sleep期间停钟 |
| 手机性能诊断 | 现有App诊断页发送DIAG,1加换行开启、DIAG,0关闭；采集lvgl/sensor/touch/IDLE及传感器、内存和UART指标，默认静默，心率波形仍关闭 |
| 无触摸待机 | 仅表盘连续 10 秒无操作后自动熄屏；APPS 菜单及功能详情页常亮，返回表盘重新计时，切页动画期间不自动熄屏。所有页面仍可用 PA4 手动熄屏，共用处理：背光 0%、默认ECO关闭蓝牙供电/UART（选择保连时保留）、暂停绘图，LCD/触摸芯片休眠且仅在休眠成功后阻塞等待PA4，失败时首次立即、其后按500ms退避；PA4 或辅助抬腕亮屏，恢复原亮度、当前 RTC 时间和原页面 |
| 显示与触摸轮询 | 活跃目标周期 10ms；熄屏无按键时等待 PA4/UART/sensor 通知或200ms期限，按键消抖/按住期间保持 20ms，触摸休眠后阻塞 |
| MPU6050 | 普通档 40Hz 加速度，sensor 每 25ms 取帧用于计步和抬腕。静止熄屏满足条件后进入 20Hz MOT，PB12 或 400ms 心跳唤醒处理。心率需要参考时切到 100Hz，计步按平均 40Hz 消费 |
| 磁力计 | 指南针页和磁校准启用 LSM303DLHC 加速度与磁场，其他页面和后台休眠。MAG2 椭球校准记录存于 EEPROM，见[磁航向与校准](docs/magnetometer.md) |
| 心率读取 | 测量期间sensor目标10ms，PPG读取下限30ms；MPU配置100Hz；心率页通过`10 MIN`/`1 MIN`选择日常周期并保存到 EEPROM，亮熄屏共用；SPORT 每 10 秒起测。日常和 SPORT 的自动窗口均固定测 5 秒。手动 START 持续测量，STOP 可结束日常在途测量；实际循环率受串行读取和抢占影响，以手机诊断为准 |
| 温湿度采样 | 日常亮屏每 1 秒、熄屏每 10 分钟采样；AHT 窗口在采样及恢复完成后收尾，保留恢复与读回超时。SPORT 暂停采样，CLIMATE 保留有效读数并显示 `PAUSED / SPORT`。普通切页不重置周期 |
| 零偏校准 | MPU6050 六轴零偏校准已停用。旧手机命令 `IMU,CAL` 返回空闲状态和失败结果 |
| 电池估算 | 按3.50V/0%和4.05V/100%线性生成12个节点，3.70V为36%、3.80V为55%、3.90V为73%。慢滤波电压3613mV查表为20%，3614mV为21%。电压经VREFINT校准，启动末4次均值初始化1/8、1/256双低通，本次开机百分比只降不升。详见[当前电量曲线](docs/battery-log.md#2026-11-19-电量曲线) |
| 低压软关机 | 连续 3 次有效原始电压不高于 3250 mV 时，等待在途 EEPROM 页写完成，再释放 PA3 电源锁存。首次低压后每秒复查 |

Tickless 保留 1ms 逻辑节拍，通过 RTC 补齐 HAL 和 FreeRTOS 时间。RTC 未就绪时退回 1ms Sleep。PA4 和 RTC 保持唤醒能力，PB12 只在 MPU 武装 MOT 时开放。ECO 熄屏后等待通信空闲，再关闭蓝牙电源及 UART。未确认手机通信时等待 1 秒，收到合法校时后等待 30 秒。LCD 收尾 DMA 后休眠，触摸由独立任务恢复。采样与唤醒细节见[低功耗策略](docs/low-power.md)。每日步数保存在 Flash sector 7 尾部，校时跨零点处理见[蓝牙协议](docs/bluetooth.md)。

TPS3823 启用后，Sleep、STOP 及唤醒恢复期间保持外部复位通路，LVGL 与 sensor 都有进度才喂狗。STOP 唤醒失败可通过复位快照区分欠压、时钟恢复和 RTC 补时故障。MOT 下的最长喂狗间隔仍待实板测量。详见[看门狗说明](docs/watchdog.md)和[复位诊断](docs/reset-diagnostics.md)。

心率测量已恢复约 30ms 读取，40～200 BPM 合成回归在稳定段逐帧检查有效输出，包含 200 BPM；范围外的估算仍不钳位。实板心率精度、总线时序及功耗尚需测量。具体实现见 [界面与低功耗说明](docs/watch-ui.md)。

## 蓝牙与 OTA

普通 APP 与升级 APP 日常使用 BLE（`T4+01`、`T5+00`），用于校时、天气、诊断和 OTA 控制。独立保底开启 BLE 与 SPP（`T4+01`、`T5+01`），手机升级时先通过 BLE 请求进入保底，再关闭 BLE，通过 SPP 发送升级 APP BIN。首次 SPP 连接可能需要系统配对确认。升级确认后手机等待 APP 启动并自动恢复日常 BLE 连接。

复位期间连续按住KEY_1（PA5，低电平）满2000ms即进入独立保底；APP向量无效、EEPROM读取失败，或EEPROM记录以BL前缀标记升级中/畸形时，主引导也进入保底。记录为空白或非BL遗留标志且APP向量有效时，主引导正常启动APP。当前手机流程经 SPP 向保底发送升级 APP BIN，使用`start:长度:CRC32`协议，收到 ready 后发送正文，连续 30 秒无进展才复位等待。手机先查询并确认 APP 布局，BIN 按 256 字节外层块组织，块间保留 40ms 暂停，最后一块之后直接等待设备回执。SPP 按字节流发送，只有设备回传匹配长度的`ok,len:N`才算固件校验通过。断连或整机复位后一律完整重传，不续传、不回滚。OTA 只擦写 sector 4..6，主引导、保底和日志保留。完整部署见[Bootloader说明](docs/bootloader.md)。

升级 APP 收到 `OTA,START` 加换行后，sensor 保存并读回 EEPROM 标志，再回复 `OTA,REBOOTING,SPP` 并复位进入保底。手机端当前海拔测试版为 `1.95-wave.23-altitude` / code28，使用独立包名。源码、测试版 APK 路径及重建方式见[Android OTA 工具](tools/android-ota/README.md)。首次部署经 SWD 写入主引导与支持 SPP 的独立保底。现有保底支持 SPP 且分区一致时，可直接用手机更新 APP。

## 海拔温度修正与已知海拔校准

手机经日常 BLE 同步海平面气压和天气温度。气压高度在天气有效、来源为本次手机同步且年龄小于一小时时，采用当地空气温度和0.0065K/m递减率换算。天气温度缺失、缓存或过期时使用原标准大气模型。SPL006原始温度继续用于压力补偿。

在室外开阔处站定，手表保持亮屏并连接新版手机 App 的 BLE，再点「用手机定位校准手表海拔」。手机取得合格的平均海平面海拔后将其发给手表，手表用一帧新气压建立校准点。气压页显示 `CALIBRATED / PHONE GPS` 表示生效。也可在气压页的 `KNOWN ALTITUDE / m` 卡片离线输入已知海拔（-1000..9000 m），点 `CALIBRATE`，成功后显示 `CALIBRATED / MANUAL`。

校准后根据相对于校准点的气压变化计算升降，天气同步与温度过期不会挪动校准点。参数存于本次开机 RAM，校准失败保留上次成功的校准点，`RESET` 恢复气象参考。气压日常仍每 5 分钟测量一次，SPORT 暂停气压和 BLE，进入时取消尚在等待新气压的校准请求，保留已生效的校准点。校准与正常采样窗口相遇时合并，五分钟周期沿用原相位。趋势图最右侧 `NOW` 随当前快照刷新，较早的历史柱保留原值。

默认采用手机天气温度作为环境温度估计，AHT21的佩戴与板上热源偏差待实测。单点校准及温度修正的实板效果、天气参考误差仍需对照已知海拔验证。该版历史BIN为`work/decoupling-review-20261113/delivery/F411-OTA-Decoupling-Fix.bin`，当前构建使用下述Keil默认输出。

## 工程与文档

外设层的分区、UART 接管、Flash 忙态轮询、STOP 查询和延时适配见[外设层解耦](docs/peripheral-decoupling.md)。

使用 Keil ARM Compiler 5，按部署方式选择对应工程：

| 工程 / Target | Flash 起始地址 | 可用空间 | 用途 |
| --- | --- | --- | --- |
| [f411ceu6](MDK-ARM/f411ceu6.uvprojx) | `0x08000000` | 384KiB | 独立 APP，直接通过调试器下载 |
| [f411_bootloader](MDK-ARM/f411_bootloader.uvprojx) | `0x08000000` | 32KiB | 主引导，选择手表APP或独立保底 |
| [f411_recovery](MDK-ARM/f411_recovery.uvprojx) | `0x08008000` | 32KiB | 独立保底程序，负责蓝牙接收和APP擦写，向量偏移`0x8000` |
| [f411ceu6_upgrade_app](MDK-ARM/f411ceu6_upgrade_app.uvprojx) | `0x08010000` | 320KiB | 三程序结构的手表APP，向量表偏移`0x10000` |

四个目标默认由构建后命令生成BIN，工具路径使用Keil安装目录宏。输出分别为`MDK-ARM/f411ceu6/f411ceu6.bin`、`MDK-ARM/bootloader/f411_bootloader.bin`、`MDK-ARM/recovery/f411_recovery.bin`、`MDK-ARM/f411ceu6_upgrade_app/f411ceu6_upgrade_app.bin`。APP为84MHz，主引导与保底为100MHz。工程中的Flash范围和链接分区已对齐。CubeMX RTC分频与运行时统一为0/32767。2026-11-16的逐项核查、全量构建与BIN交付见[审查修复记录](work/document-review-20261116/审查与修复结果.md)。

CubeMX 重新生成后，运行 `python -X utf8 tests/startup/run.py` 检查启动入口。四个目标共用的 `SystemInit()` 在 C 运行库初始化前保持 PA3 电源锁存并屏蔽 PB1 外部复位。APP 由 `watch_system_clock_config()` 启动 HSI/PLL，LSE 在首帧后独立等待。

最后128KiB（sector 7）保留给电压历史；普通APP/升级APP及Bootloader均已限制边界，旧Bootloader和只支持SPP接收的旧保底均须通过SWD同步更新，手机OTA不能替换这两个程序。下载时使用按扇区擦除，整片擦除会清掉日志。

直接运行手表可选择独立 APP。部署 OTA 时，通过 SWD 分别下载 `F411-OTA-Bootloader.bin` 到 `0x08000000`、`F411-OTA-Recovery.bin` 到 `0x08008000`、`F411-OTA-Upgrade-App.bin` 到 `0x08010000` 三个 BIN，普通复位即运行 SWD 安装的升级 APP，首次部署不要求先完成一次手机升级；之后手机经 BLE 控制进入保底，再经 SPP 下发升级 APP 的 BIN。主引导与保底由 SWD 部署。下载升级 APP 时保留主引导和保底所在扇区，并使用按扇区擦除。独立 APP 与主引导都占用 `0x08000000`，两者不能共存，应按上表选择部署组合。

主引导按 EEPROM 中的升级记录决定去向：记录为主引导写入且标志有效时启动 APP；标志为升级中或记录损坏时进入独立保底；记录缺失或为旧版、空白时，只有在 APP 向量表有效且 EEPROM 读取成功的情况下才启动 APP，APP 向量无效或 EEPROM 读取失败则进入保底。手动进入保底需按住返回键 KEY_1（PA5，低电平）并持续 2000ms 跨过复位，短按或空闲都正常启动，KEY_1 为高电平时不设无条件延时。升级 APP 的手机入口 `OTA,START` 仍先写入并读回持久的升级中标志再复位，因此升级中断后复位会回到保底等待完整重传，不会凭看似有效的向量表启动未完成镜像。分区保持主引导 `0x08000000`、独立保底 `0x08008000`、升级 APP `0x08010000` 不变。

应用代码在 `application/`，硬件接口在 `interface/`，公共算法与软件 I2C 在 `common/`。

| 内容 | 文档 |
| --- | --- |
| Core / Back 硬件原理图的本机文件路径 | [docs/hardware.md](docs/hardware.md) |
| 界面、低功耗、电池条和电量估算 | [docs/watch-ui.md](docs/watch-ui.md) |
| 电压历史记录、蓝牙导出与清空 | [docs/battery-log.md](docs/battery-log.md) |
| 蓝牙、校时和天气协议 | [docs/bluetooth.md](docs/bluetooth.md) |
| 启动流程与等待优化 | [docs/startup-optimization.md](docs/startup-optimization.md) |
| 运行诊断 | [docs/diagnostics.md](docs/diagnostics.md) |
| 复位现场与 RTC / 天气状态查询 | [docs/reset-diagnostics.md](docs/reset-diagnostics.md) |
| BLE OTA 升级与部署 | [docs/bootloader.md](docs/bootloader.md) |
| 看门狗与任务进度检查 | [docs/watchdog.md](docs/watchdog.md) |
| MPU 零偏及 EEPROM 保存 | [docs/imu-eeprom.md](docs/imu-eeprom.md) |
| 磁航向与校准 | [docs/magnetometer.md](docs/magnetometer.md) |
| 心率与故障诊断 | [docs/em7028.md](docs/em7028.md) |
| 温湿度 | [docs/aht21.md](docs/aht21.md) |

常用主机检查在项目根目录运行：

```powershell
python -X utf8 tests/clock/run.py
python -X utf8 tests/sensors/run.py
python -X utf8 tests/startup/run.py
python -X utf8 tests/ui/run.py
python -X utf8 tests/battery_log/run.py
```

需要 Python、桌面 GCC；UI 渲染还需要 Pillow。主机测试、Keil 编译和实板测试是三种不同证据，不能相互代替。

## 更新记录

### 2026-12-12 · [f661a25](https://github.com/Mangta517/watch/commit/f661a259dbc149bc041149151e1b172484df36a2) · 表盘读数、运动状态与心率趋势刷新

- **表盘与交互**　`application/app_ui.c` 的 `watch_page()` 原先最后创建三针，经过数字时间时会穿过文字。现在先创建指针，再绘制圆角时间卡和双环，保留指针长度及局部刷新。实时和历史心率按颜色区分，测量时心形渐变。菜单改用 14 号字，Motion 更名为 Compass。
- **页面状态**　心率自动周期移入首屏，天气去掉重复温度，电量百分比优先显示。运动模式下设置页显示 `OFF / SPORT` 并保留蓝牙策略。手机仅同步时分秒，日常表盘保留 `LSE`。详见[页面与交互](docs/watch-ui.md#页面与交互)。
- **刷新逻辑**　`application/ui_widgets.c` 的 `ui_trend_update()` 原来每秒向空图写入缺测值。现在先推进采样时间，窗口中仍有有效点时继续补缺测空位，完全空白后跳过写入。心率纵轴在建图时固定为 0～200，海拔仍按历史窗口调整。

  ~~~diff
   trend->sample_tick += slots * trend->sample_period_ms;
  +if (value != LV_CHART_POINT_NONE)
  +{
  +    trend->remaining = UI_TREND_POINTS;
  +}
  +else if (trend->remaining == 0)
  +{
  +    return;
  +}
  ~~~

- **验证**　从独立源码副本运行 `python tests/ui/run.py`，调试和静默配置均通过。空图连续缺测 2.1 秒无像素传输。12 行和 28 行缓冲下，三针 60 次更新各传输 503175 像素，最大单次 9245 像素，局部刷新与整屏重绘逐像素一致。Keil 普通和 OTA APP 全量构建均为 0 错误、0 警告。未烧录，实板触摸、帧率和功耗待测。

### 2026-12-08 · [0d112f9](https://github.com/Mangta517/watch/commit/0d112f9213d16ef5a1a35c03fba8e609fc2d568f) · 心率离腕防误报、气压系数恢复与趋势图空槽补齐

- **问题**　离腕在近暗、近满量程、强背景弱纹波或随机光噪声下容易误报 BPM；MCU 热复位时若 EM7028 初始化报错，芯片可能仍在采样且未阻止 STOP；SPL006 原始读成功但补偿超量程时不会累计离线或重读出厂系数；进入 SPORT 停采气压时未取消等待配对的海拔校准请求；心率停测或熄屏暂停后趋势图未按实际经过时间补齐空槽。
- **改动**　`application/app_heart.c` 新增光强端值保护（`< 128` 或 `> 65407` 立即判 `APP_HEART_NO_SIGNAL` 并重置检测器）、完整周期最低峰谷差（`20` 计数且 ≥ 背景光强 `0.15%`）、低通前 1～3 帧去背景短时自相关（`30%`）及 RR 相对标准差（`12%`）检查；`app_heart_init()` 启动检测到故障时置位 `s_stop_pending = 1`，沿用停测重试待确认待机后再允许 STOP。`application/app_baro.c`、`application/app_baro.h` 将补偿超量程计入连续失败，达离线阈值且原始读成功时触发 `spl006_recover_begin()` 在下个采样窗口重读系数，并新增 `app_baro_cancel_pending_calibration()` 供 `application/app_ui.c` 在进入 SPORT 时取消待定校准请求（保留已生效校准点）。`application/app_ui.c` 与 `application/ui_widgets.c` 在心率停测/无有效值时压入 `LV_CHART_POINT_NONE`，并按实际经过的周期数补齐熄屏或暂停期间的空槽。同步补充 `tests/sensors/`、`tests/ui/` 回归用例及 `README.md`、`docs/em7028.md`、`docs/watch-ui.md`。
- **代码对照**
  - 心率离腕判定（`application/app_heart.c` 的 `heart_track_peak()`）。旧版仅要求峰谷差不少于 16 计数；新版同时检查低通前相关性、绝对摆幅 20 计数与相对背景光强 0.15%。

    ~~~diff
    -if (swing < APP_HEART_MIN_SIGNAL * 2.0f)
    +if (coherent == 0 || swing < APP_HEART_MIN_SWING || swing < detector.dc * APP_HEART_MIN_SWING_RATIO)
    ~~~

  - 气压补偿超量程恢复（`application/app_baro.c` 的 `App_Baro_Service()`）。旧版将补偿失败与未就绪一起清零连败计数；新版计入连败，达到离线阈值且原始读成功时安排下个窗口重读出厂系数。

    ~~~diff
     if (s_err_streak >= APP_BARO_OFFLINE_STREAK)
     {
         s_online = 0;
    +    if (result == 0)
    +    {
    +        spl006_recover_begin();
    +    }
     }
    ~~~

  - 趋势图空槽补齐（`application/ui_widgets.c` 的 `ui_trend_update()`）。旧版恢复后只推进一格；新版按经过的周期数补写空点，超过整图跨度时清空历史后写入当前帧。

    ~~~diff
    -trend->sample_tick = now;
    +slots = elapsed / trend->sample_period_ms;
    +trend->sample_tick += slots * trend->sample_period_ms;
    +if (slots >= UI_TREND_POINTS)
    +    lv_chart_set_all_value(trend->chart, trend->series, LV_CHART_POINT_NONE);
    +else
    +    while (slots > 1) { lv_chart_set_next_value(trend->chart, trend->series, LV_CHART_POINT_NONE); --slots; }
    ~~~
- **验证结果**　`sensors`（含新增 `off_wrist`、热复位停测重试、气压系数重读与取消校准）与 `ui`（含趋势图补空槽与 SPORT 取消校准）两套主机回归及 Git 空白检查通过。未运行 Keil 构建或实板测试。
- **剩余问题**　心率离腕门限与自相关初值在真实桌面与佩戴条件下的误报率、静止与运动出值率，以及气压系数异常恢复的实板表现仍待实测标定。

### 2026-12-04 · [d239904](https://github.com/Mangta517/watch/commit/d239904bb28e77fffa7f6ad7aa484899b7b33855) · 自动心率固定测量 5 秒

- **触发条件**　旧版到 5 秒仍在判定心搏时，会延长这一轮，最多测 8 秒。用户选择日常 `1 MIN` 或 `10 MIN`，以及进入 SPORT 时，每轮自动测量统一使用固定的 5 秒窗口。
- **改动**　`application/app_heart.c` 的 `app_heart_service()` 从传感器启动成功后计时，到 5 秒结束自动测量，无论此时是否已有有效 BPM。`tests/sensors/heart_harness.c` 更新停测边界与低心率用例，`docs/em7028.md`、`docs/low-power.md` 和 `docs/watch-ui.md` 同步现行行为。

  ~~~diff
  -elapsed = now - s_auto_started_ms;
  -if (elapsed >= APP_HEART_AUTO_MAX_MS ||
  -    (elapsed >= APP_HEART_AUTO_WINDOW_MS && heart_data.state != APP_HEART_MEASURING))
  +if ((uint32_t)(now - s_auto_started_ms) >= APP_HEART_AUTO_WINDOW_MS)
  ~~~

- **验证结果**　`clock`、`sensors`、`startup`、`ui` 四套主机回归及 Git 空白检查通过。日常与 SPORT 分别覆盖 35、40、45、50、60 BPM 合成波形的 12 个起始相位，均在 5 秒结束。未运行 Keil 构建或实板测试。
- **剩余问题**　固定窗口可能在低心率或信号不稳定时结束而未取得新值，实际出值率和功耗待实板测量。

### 2026-12-03 · 全天自动心率与 SPORT 采样

- **自动心率**　`application/app_heart.c` 的 `app_heart_service()` 从依赖熄屏状态改为亮熄屏共用日常周期。固定 5 秒的试测窗口在低心率时可能早于三个稳定间隔，改为先测 5 秒，届时仍在判定心搏才延长至最多 8 秒。SPORT 每 10 秒起测，MPU 加速度全程保持 100 Hz。

  ~~~diff
  -else if (s_sleep_mode != 0)
  +if (s_auto_active != 0)
  +    if (elapsed >= APP_HEART_AUTO_MAX_MS ||
  +        (elapsed >= APP_HEART_AUTO_WINDOW_MS && heart_data.state != APP_HEART_MEASURING))
  ~~~

- **心率按钮**　`application/app_ui.c` 的 `heart_toggle_cb()` 改为提交按钮刷新时记录的动作。自动窗口在两次刷新之间结束或开始时，点击仍按当前显示的 `STOP` 或 `START` 执行。

  ~~~diff
  -app_heart_set_enabled(!heart.enabled);
  +app_heart_set_enabled(s_view.heart.start_action);
  ~~~

- **SPORT 温湿度和休眠**　`application/app_task.c` 仅在 `sleeping == 0 && sporting == 0` 时走亮屏温湿度服务路径，SPORT 取消在途温湿度窗口。`refresh_aht21()` 保留有效读数，显示 `PAUSED / SPORT` 和累计次数。`app_tickless_stop_allowed()` 增加 `app_heart_is_stop_idle()`，覆盖测量与待机重试。
- **验证**　16 套固件主机回归通过。40、45、50、60 BPM 合成波形在日常与 SPORT 下均为 12/12 个相位出值。普通与 OTA APP 的 Keil 构建均为 0 错误、0 警告。实板出值率和功耗待测。

### 2026-12-02 · [a35a09a](https://github.com/Mangta517/watch/commit/a35a09a27e46e3adb515c2f3f865085754d21389) · 低功耗补时、传感器调度与 Android OTA 稳定性

- **问题**　RTC 跨秒和同步超时影响休眠补时，电池 ADC 切换通道时有瞬态，亮灭屏切换会扰动气压采样。旧天气可能在时基回绕后被重新视为有效，Android 选固件时可能卡住界面。
- **改动**　`watch_rtc` 与 `app_tickless` 使用稳定的 RTC 亚秒读数计算跨秒间隔，RTC 同步超时后重新进入有界恢复。电池 ADC 丢弃首帧并取三帧中值，低压复查纳入任务唤醒期限，气压计保留五分钟相位并单独重试待机写入。蓝牙模式移至 `APPS → Settings`，熄屏可继续导出电池日志，日志锁不可用时直接报错。过期天气等待新帧刷新。Android 保留合格海拔候选供超时回选，并在后台读取和校验 OTA BIN，界面可继续响应文件选择。
- **代码对照**
  - RTC 补时（`application/app_tickless.c` 的 `app_tickless_sleep()`）。旧版用日历秒数和亚秒读数拼成一分钟计数，跨秒读数不同步时可能得到错误差值。新版直接读取经稳定性检查的 SSR 亚秒相位，一轮休眠加恢复限定在一秒以内。

    ~~~diff
    -rtc_start = watch_rtc_get_counter();
    -rtc_delta = (rtc_end + WATCH_RTC_COUNTER_MOD - rtc_start) % WATCH_RTC_COUNTER_MOD;
    +rtc_start = watch_rtc_get_subsecond();
    +rtc_delta = (rtc_end + WATCH_RTC_SUBSECOND_HZ - rtc_start) % WATCH_RTC_SUBSECOND_HZ;
    ~~~

  - 电池采样（`interface/battery_adc.c` 的 `battery_adc_read_channel()`）。旧版直接采用通道切换后的首个转换值，瞬态可能影响电量或低压判定。新版执行四次转换，丢弃第 0 帧，把第 3 帧限制在第 1、2 帧之间，得到后三帧的中值。

    ~~~diff
    -*raw = (uint16_t)HAL_ADC_GetValue(&hadc1);
    +samples[i] = (uint16_t)HAL_ADC_GetValue(&hadc1);
    +*raw = samples[3];
    ~~~

  - 天气有效期（`application/app_ui.c` 的 `refresh_weather()` 和 `application/app_weather.c` 的 `app_weather_is_fresh()`）。旧版每次用 32 位时间差重判，一轮完整回绕后可能把过期帧重新判为有效。新版在满一小时后清除有效标志，收到合法新帧时才置位。

    ~~~diff
    -if (weather.cached != 0 || lv_tick_elaps(weather.received_ms) >= 3600000)
    +if (app_weather_is_fresh(lv_tick_get()) == 0)
    ~~~

  - Android 选 BIN（`tools/android-ota/src/dev/mangta/wave/OtaActivity.java`）。旧版在界面线程打开文件，文件提供方响应慢时页面会卡住。新版由后台线程读取并校验，主线程只接收当前仍有效的请求结果。

    ~~~diff
    -try (InputStream input = getContentResolver().openInputStream(uri);
    +new Thread(() -> read_image(resolver, uri, request, activity), "ota-bin-reader").start();
    ~~~
- **验证结果**　推送前通过 battery_log、ble_service、clock、sensors、startup、tickless、ota、ui 共 8 套固件主机回归，以及 AltitudeFixSelectorTest、GgaAltitudeTest 两项 Java 测试。
- **剩余问题**　该次推送未重跑 Keil，RTC 恢复、实测功耗、手机定位和 OTA 仍待实板联调。

### 2026-11-25 · [83383e5](https://github.com/Mangta517/watch/commit/83383e5e696fe31e3dcfc46b4fb896e9bf09dca9) · 静止唤醒、磁校准与手机海拔定位

- **问题**　静止熄屏仍持续轮询，磁校准和手机海拔候选筛选需要改进，STOP 恢复失败缺少现场信息。
- **改动**　MPU6050 在静止熄屏后进入 20 Hz 运动检测（MOT），由 PB12 或最长 400 ms 的 RTC 定期唤醒推进。指南针采用 MAG2 椭球校准并保存至 EEPROM。连续三次原始电压不高于 3250 mV 后等待在途 EEPROM 写入收尾再软关机。新增 STOP 唤醒故障快照，增加合法手机校时后的 BLE 安静期，Android 海拔校准重新组织定位候选与 GGA 解析。
- **代码对照**
  - 静止熄屏（`application/app_task.c` 的 `app_sensor_task()`）。旧版后台 IMU 会继续每 25 ms 取帧。新版在满足静止、没有测量或保存等准入条件后切入 MOT，暂停常规取帧；PB12 检出运动可通知传感器任务，静止档的进度检查最长间隔为 400 ms。

    ~~~diff
    -imu_active = imu_continuous != 0 || imu_sample_pending != 0;
    +imu_active = s_sensor_mot_sleeping == 0 && (imu_continuous != 0 || imu_sample_pending != 0);
    ~~~

  - 磁校准记录（`application/app_mag_store.c`）。旧 MAG1 保存三轴偏置和三轴比例。新版写 MAG2，记录椭球校准参数并保留 MAG1 读取兼容。

    ~~~diff
    -#define MAG_STORE_MAGIC        0x3147414D /* 小端字符MAG1 */
    +#define MAG_STORE_MAGIC_V1     0x3147414D /* 小端字符MAG1 */
    +#define MAG_STORE_MAGIC_V2     0x3247414D /* 小端字符MAG2 */
    ~~~
- **验证结果**　该次推送通过 10 套固件主机回归及 AltitudeFixSelectorTest、GgaAltitudeTest，核对升级工程文件路径列表一致。
- **剩余问题**　该次推送未重跑 Keil。计步、抬腕、喂狗间隔、磁航向和手机海拔精度仍待实测。

### 2026-11-20 · [c64ef20](https://github.com/Mangta517/watch/commit/c64ef2097355f766791f7105a3a9b5b81c8c3c29) · 手机海拔锚点、线性电量曲线与休眠恢复

- **问题**　海平面气压参考误差会影响当前海拔，旧电量曲线在 4.00 V 到 3.95 V 间由 83% 跳到 48%，休眠补时可能跨过任务到期点。
- **改动**　手机通过 BLE 发送定位海拔，固件将已知高度与当时的手表实测气压配对，之后可离线计算相对高度，并拒绝过时的手机校准请求。电量改为 3.50 V 到 4.05 V 的全段线性估算，减少高电压区间的表显跳变。Tickless 将到期及超期节拍交给 FreeRTOS 逐拍处理，避免直接越过任务解阻塞点。
- **代码对照**
  - 电量节点（`application/app_battery.c` 的 `s_curve[]`）。4.00 V 降到 3.95 V 时，旧曲线的节点相差 35 个百分点，新曲线相差 9 个百分点。这里对比的是曲线节点的估算值。

    ~~~diff
    -{3900, 34}, {3950, 48}, {4000, 83}, {4050, 100}
    +{3800, 55}, {3850, 64}, {3900, 73}, {3950, 82}, {4000, 91}, {4050, 100}
    ~~~

  - 任务到期补时（`application/app_tickless.c` 的 `app_tickless_sleep()`）。旧版实测休眠达到或超过任务到期点时，把 `complete_ticks` 截到到期前一拍，再挂起一次 SysTick。新版保留完整实测节拍，只把可直接跳过的部分放进 `step_ticks`，到期及其余超期节拍逐拍记入内核。

    ~~~diff
    -complete_ticks = expected_ticks - 1;
    -SCB->ICSR = SCB_ICSR_PENDSTSET_Msk;
    +step_ticks = expected_ticks - 1;
    +for (; step_ticks < complete_ticks; ++step_ticks)
     {
    +    (void)xTaskIncrementTick();
     }
    ~~~

  - 海拔锚点（`application/app_baro.c`）。旧版用已知海拔处的模型气压求固定气压偏移。新版保存校准当时的表端实测气压和已知海拔，后续按气压比计算相对高度。

    ~~~diff
    -s_pressure_correction_pa = reference_pressure_pa - (float)ppa;
    +s_anchor_pressure_pa = ppa;
    +s_anchor_altitude_m = s_calibration_altitude_m;
    ~~~
- **验证结果**　提交更新了气压、Tickless 和 Android 定位相关回归。该提交的独立运行结果未记录。
- **剩余问题**　校准锚点只保留到重启，GNSS 正高精度、气压漂移和线性曲线对应的实际续航仍待实测。

### 2026-11-19 · [58e624f](https://github.com/Mangta517/watch/commit/58e624f21c85a2f2482cae044fe29763f50afb8f) · 待机功耗、电池曲线页与指南针轴向

- **问题**　SENSOR 软件 I2C 每轮反复切换引脚状态，电池页缺少曲线和当前工作点，磁力计安装朝向与表盘参考方向不一致。
- **改动**　SENSOR 总线空闲保持开漏释放，减少引脚切换。ADC 按需开钟，STOP 前后管理 DWT，亮屏表盘闲置后放宽轮询节拍，熄屏心率无信号时提前关灯。电池页增加曲线和工作点，显示上限调整为 4.05 V。指南针同步映射 LSM303DLHC 的加速度和磁场，以表盘 12 点为航向基准。
- **代码对照**
  - SENSOR 软件 I2C（`common/my_i2c.c` 的 `my_i2c_wait_ack()`）。旧版在应答位把 SDA 改配为输入。新版保持开漏配置，只释放 SDA，让从机正常拉低产生 ACK，减少 GPIO 方向切换。

    ~~~diff
    -my_i2c_sda_dir(bus, 1); /* 释放 SDA 让从机拉低 */
    +sda_hi(bus); /* 在应答位释放 SDA，让从机拉低。 */
    ~~~

  - 指南针倾斜补偿（`application/app_imu.c` 的 `app_imu_compass_service()`）。旧版把芯片坐标的加速度与已映射的磁场一起传给航向计算。新版先将两者映射到同一表盘坐标再计算。

    ~~~diff
    -heading_result = common_imu_compass_heading(&s_compass_accel, body, &heading);
    +compass_map_accel(&s_compass_accel, &body_accel);
    +heading_result = common_imu_compass_heading_with_limit(&body_accel, body, max_field_uT, &heading);
    ~~~
- **验证结果**　提交包含电池、传感器、UI 和 Tickless 的回归更新。该提交的独立运行结果未记录。
- **剩余问题**　待机电流、I2C 波形、指南针四向指示和高压段放电锚点仍待实测。线性电量曲线见后续提交 `c64ef20`。

### 2026-11-19 · [90ddb01](https://github.com/Mangta517/watch/commit/90ddb01cbdd50aa923639985cd1835093c3a116c) · 优化前基线快照

- **问题**　后续功耗与传感器优化需要可检出的基线。
- **改动**　保存当时工作区的 84 MHz 普通 APP 和升级 APP、三程序 BLE/SPP OTA、版本 2 界面、传感器调度及日志。该快照为后续对照提供 Git 基线。
- **基线对照**
  - 后续可用这份快照对照优化前后的休眠补时实现。下例比较快照与最新功能提交的 `application/app_tickless.c`。

    ~~~shell
    git diff 90ddb01 a35a09a -- application/app_tickless.c
    ~~~
- **验证结果**　原有 2026-11-16 条目保留版本 2 的主机回归与 Keil 构建结果。快照提交没有独立的验证记录。
- **剩余问题**　实板功耗、低压续航和完整手机 OTA 未在此快照单独验证。

### 2026-11-14 · [d8c42e3](https://github.com/Mangta517/watch/commit/d8c42e3fe4c92f54dbc68cd7000a0ede93d48828) · 外设边界修正与共享数据类型

- **问题**　应用公共头文件仍间接依赖芯片驱动，LCD 空闲检查依赖 DMA 句柄，串口回调和 ADC 错误路径的边界需要收紧。
- **改动**　将 IMU、心率和温湿度的数据定义抽到 `common/`，保留原 EEPROM 数据布局。LCD 直接读取实际 DMA 通道状态，防止漏判。ADC 拒绝空输出指针，USART1 优先处理 OTA 接管回调。主机回归改用生产源码中的 STOP 查询和启动逻辑，减少测试副本与实际实现的偏差。
- **代码对照**
  - LCD STOP 判定（`interface/lcd.c` 的 `lcd_is_stop_idle()`）。旧版通过 HAL 的 SPI DMA 句柄访问 DMA 寄存器。新版直接查 SPI1 TX 对应的 DMA2 Stream2，判定时可直接读取通道的硬件状态。

    ~~~diff
    -(SPI1->SR & SPI_SR_BSY) == 0 && (hspi1.hdmatx->Instance->CR & DMA_SxCR_EN) == 0;
    +(SPI1->SR & SPI_SR_BSY) == 0 && (DMA2_Stream2->CR & DMA_SxCR_EN) == 0;
    ~~~

  - ADC 参数校验（`interface/battery_adc.c` 的 `battery_adc_read_raw()`）。旧版转换成功后直接写 `*raw`。新版在启动 ADC 前拒绝空指针并返回 `HAL_ERROR`。

    ~~~diff
    -HAL_StatusTypeDef result = HAL_ADC_Start(&hadc1);
    +HAL_StatusTypeDef result;
    +if (raw == NULL)
    +{
    +    return HAL_ERROR;
    +}
    +result = HAL_ADC_Start(&hadc1);
    ~~~
- **验证结果**　提交内的[外设解耦说明](docs/peripheral-decoupling.md)记录了当时工作区的主机回归、四个 Keil 目标及两套 APP 的 MAP 和反汇编检查。
- **剩余问题**　真实 BLE/SPP OTA、日志写入时的串口并发、STOP 唤醒和电流仍待实板测量。

### 2026-11-14 · [56abe6c](https://github.com/Mangta517/watch/commit/56abe6c7e13fc2ac0e81ecc8f2c356f0ba77d45f) · 驱动解耦与 BLE、天气服务整合

- **问题**　应用直接依赖多处外设细节，Flash 布局、UART 升级接管和天气同步缺少统一入口。
- **改动**　统一 Flash 分区定义、UART 升级接管与 SRAM 日志轮询，封装 STOP 空闲查询、ADC、按键与驱动延时，由传感器服务管理器件生命周期。拆分 BLE 服务及 UI 控件，增加手机气压参考和已知海拔校准，更新 Android 气压同步和 DEX 打包逻辑。
- **代码对照**
  - 传感器初始化（`application/app_task.c` 的 `app_sensor_task()`）。旧版任务直接调用 MPU6050 驱动并写诊断；新版把初始化和诊断交给 IMU 服务，传感器任务继续负责调用顺序。

    ~~~diff
    -app_diag_sensor_init(APP_DIAG_MPU, my_mpu6050_init());
    +app_imu_init_hw();
    ~~~

  - STOP 判定（`application/app_tickless.c` 的 `app_tickless_stop_allowed()`）。旧版直接检查背光、SPI、DMA、蓝牙、串口和 ADC 寄存器；新版将各外设是否空闲交给对应模块，Tickless 汇总结果。下面摘录两版判定末行。

    ~~~diff
    -(ADC1->CR2 & ADC_CR2_ADON) == 0;
    +lcd_is_stop_idle() != 0 && kt6368a_is_stop_idle() != 0 && battery_adc_is_stop_idle() != 0;
    ~~~
- **验证结果**　原提交说明记录 16 套固件主机回归通过，四个 Keil ARMCC5 目标均 0 错误、0 警告。SRAM 轮询段反汇编、Android 构建路由、权限、DEX 打包和 WeatherPressure 测试均完成检查。
- **剩余问题**　当时未烧录，手机气压参考误差与实板收发时序仍待验证。

### 2026-11-04 · [3b502b2](https://github.com/Mangta517/watch/commit/3b502b2c11bcf74eb0cbdaa44e7797427a295af7) · 一键 SPP OTA 与低功耗整合

- **问题**　手机升级需要完成进入保底、切换传输和恢复日常连接，低功耗策略需与升级和传感器调度协调。
- **改动**　Android 一键经 BLE 请求进入保底，切到 SPP 查询布局并发送 APP BIN，收到校验回执后恢复 BLE。保底同时开启 BLE 和 SPP，APP 日常保持 BLE。汇入 ECO 待机、心率定时及当时的 STOP 看门狗暂停与恢复策略。
- **代码对照**
  - Android 升级流程（`tools/android-ota/src/dev/mangta/wave/OtaActivity.java` 和 `OtaUpgrade.java`）。旧版由两个界面动作分别触发进入保底和选择 SPP 设备传输。新版由 `OtaUpgrade.run()` 串起 BLE 控制、等待保底 SPP、发送 BIN 和恢复日常连接。SPP 在旧版已用于传输，本次把手工操作接成一键流程。

    ~~~diff
    -OtaBridge.requestUpgrade();
    +control.write(start, 0, start.length);
    +OtaProtocol.awaitReboot(control, REBOOT_ACK_TIMEOUT_MS);
    +link = awaitRecovery(actions);
    +OtaProtocol.send(link, image, progress);
    ~~~
- **验证结果**　当时的[升级说明](docs/bootloader.md)记录了 Android 扩充 APK 及重新构建的保底、升级 APP BIN。该提交的独立回归结果未记录。
- **剩余问题**　仅支持 BLE 的旧保底需先通过 SWD 更新，首次 SPP 可能需要系统配对，实际传输和掉电恢复仍需实板验证。

### 2026-11-16 · 版本2视觉重构与3.50V电量曲线

- 表盘精简为四个小时数字，顶部心率/电量双胶囊，底部对称步数/温湿度细环。APPS使用无边框磁贴和矢量图标，详情页统一卡片、状态胶囊、趋势图与亮度滑条。WATCH/APPS显示页签点，详情页底栏显示BACK。
- 电量曲线采用3.50V/0%、3.70V/14%、3.75V/20%、4.20V/100%。3.85V以上保留本日校准节点，低压段采用估算节点，完整放电校准与供电保护阈值待测。
- 16套主机回归通过，四个Keil目标均0错误、0警告。LVGL池最低空闲由10224B增至11272B，三针局部刷新通过12/28行分块逐像素对照。普通APP ROM为239964B，升级APP为239932B，二者RW+ZI均104764B。实板显示、OTA及低压续航待验证。
- 本次完整固件还纳入此前工作区中的84MHz、低功耗、传感器、日志与OTA修复。具体界面和资源验证见[UI说明](docs/watch-ui.md#2026-11-16-版本2视觉与电量升级)，电压口径见[版本2曲线](docs/battery-log.md#2026-11-16-版本2电量曲线)。


### 2026-11-03 · [47790a7](https://github.com/Mangta517/watch/commit/47790a76d4641694bebb2a5604bdf6bca50aeea7) · 三程序OTA与ECO低功耗整合发布

- **问题**：OTA、低功耗、传感器调度与维护日志的累计改动尚未统一发布；现有说明仍含旧分区容量及采样周期，weather_store主机测试遗漏公共头文件路径。
- **改动**：该提交位于`codex/release-20261103`，相对`main`汇总197个文件。三程序布局为主引导0x08000000、独立保底0x08008000、320KiB升级APP 0x08010000；正常启动运行有效APP，PA5复位连续按2秒进保底，BLE`OTA,START`进保底，SPP支持查询布局/长度/CRC/回读及中断完整重传，sector7日志保留。默认64MHz/Scale3与ECO，后台采样200/400ms；所有实际STOP屏蔽MPU EXTI并精确恢复，以减少不必要唤醒。AHT亮屏1秒、熄屏10分钟，心率独立`AUTO`10分钟默认OFF，电量3.50V=0%、4.00V=100%，并整合电压/复位BLE日志、天气持久化、看门狗与触摸恢复。本次发布整理仅为测试脚本补`weather_store`的`-Icommon`，保留累计固件行为。
- **验证结果**：battery_log、ble、bootloader、clock、diagnostics、ota、reset、reset_ble、sensors、startup、tickless、touch、ui、watchdog、weather_store共15套主机回归最终通过（weather_store首次漏路径失败、补后重跑通过；UI/diagnostics开关及tickless STOP开关均覆盖；clock可选外部手机帧夹具缺失未运行）。4个Keil目标f411_bootloader/f411_recovery/f411ceu6/f411ceu6_upgrade_app ARMCC5.06增量构建均0错误0警告；Android OtaProtocolTest通过，javac有3条Java8选项过时警告。
- **剩余问题**：未烧录，未测实际功耗收益、传感器精度、真实SPP与掉电恢复；完整APK未重新构建，重建仍需外部base.apk、本地工具链与扩充版签名。

### 2026-11-02 · 当前工作区 · 低功耗默认ECO、心率自动定时与慢待机

- **改动**：蓝牙默认改为ECO省电，重启恢复ECO且模式仅存RAM、不写EEPROM；心率页新增独立`AUTO / 10 MIN`开关（默认OFF、仅RAM），启用后熄屏每10分钟测最多10秒、有效BPM即停，从启用/熄屏起算而非立即触发，与手动START/STOP及SPORT强制连续各自独立，关闭AUTO时sensor停止在途测量并拉低PB15；稳定熄屏无其它业务且加速度约10秒稳定后进入慢待机，CPU采样/基础服务由200ms放宽至400ms（RTC STOP最长400ms，慢STOP临时屏蔽MPU DATA_RDY EXTI并保留PA4/RTC，双任务进度与100ms最小喂狗及0.9s硬件超时不变）；AHT测量窗口改为采样/恢复完成即收尾；触摸仅在休眠成功后阻塞等待PA4、失败首次立即其后500ms退避、亮屏通知可打断。
- **验证结果**：sensors、startup、UI（诊断开/关）、BLE、clock、tickless、touch、watchdog、diagnostics 共9套主机回归通过。普通APP与升级APP的Keil ARMCC构建均0错误、0警告，已生成HEX；未烧录，电流、计步/抬腕精度及唤醒时序尚未实板验证。Sleep单次按SysTick容量限制为最多199ms，RTC STOP最长400ms。

### 2026-10-28 · 当前工作区 · 64MHz Scale3与初始化省电配置

- **改动位置**：`Core/Src/main.c`、`tim.c`、`adc.c`、`gpio.c`、`FreeRTOSConfig.h`及`.ioc`同步64MHz/Scale3/Flash2、PWM分频、ADC Sleep停钟和空闲GPIO；`app_tickless.*`恢复默认STOP；`interface/lcd.c`在面板休眠后停止TIM3并关闭TIM3/SPI1/DMA2时钟，亮屏先恢复时钟再发命令。软件I2C/触摸按64MHz缩放位延时，Bootloader保留原时钟和总线延时。
- **行为与作用**：移除PA3及LCD_CS/LCD_DC/HEART_LED推挽输出的内部下拉，空闲引脚配置模拟无上下拉，不开启未使用的GPIOH总线时钟。STOP启用Flash掉电与低功耗稳压器低电压模式；普通模式继续保持BLE实时接收，SPORT熄屏满足原资格时进入STOP。TIM2诊断计时、1ms逻辑节拍、传感器档位、喂狗与GPIO电源保持顺序继续使用原流程。
- **验证结果**：tickless、startup、sensors、UI（诊断开/关）、clock、BLE、bootloader、diagnostics、watchdog、touch、reset、reset_ble、battery_log共13套主机回归通过。新增检查覆盖显示外设停钟前DMA空闲、亮屏命令前恢复时钟、背光保持0至恢复亮度，以及真实GPIO初始化只将选定空闲引脚置为模拟模式。三个Keil目标增量构建均0 errors、0 warnings；两套APP的MAP压缩后ROM均220316 B、RW+ZI均104216 B，HEX已生成。
- **实板边界**：未烧录；实际整板电流、64MHz下采样裕量、软件I2C时序、连续BLE与STOP唤醒延迟仍待测量。此前84MHz/Sleep条目保留为历史性能测试记录。

除注明“当前工作区”的条目外，以下日期取自 Git 提交日期。记录按新到旧排列，旧条目中的 4.2V 电量曲线等限制为当时状态，已由上述低功耗版本更新；各条目的验证结果仅适用于对应版本。

### 2026-10-31 · 当前工作区 · 恢复10分钟熄屏温湿度采样

- **行为与作用**：AHT21亮屏保持1秒、熄屏恢复10分钟，待机温湿度窗口同步采用10分钟周期；不改变气压5分钟、电池ADC熄屏10秒、BLE策略及自动心率周期。
- **改动位置**：`application/app_aht21.h`统一周期，sensors及startup回归同步检查10分钟边界、唤醒恢复、气压独立周期及tick回绕。
- **验证结果**：sensors与startup主机回归通过，两套APP的Keil构建均0错误、0警告，已生成HEX；未烧录或实板验证。

### 2026-10-31 · 当前工作区 · 以3.50V为电量下限

- **改动位置**：`application/app_battery.c`更新显示电量节点，`tests/sensors/battery_harness.c`同步边界、插值及回弹回归；标定依据见[3.50V下限标定](docs/battery-log.md#2026-10-31-以350v为显示下限重新标定)。
- **行为与作用**：按本次2851条同电池、未充电记录中的开机3～5重算3.50～4.00V节点；3.50V及以下显示0%，4.00V及以上显示100%，3.60V为24%、3.55V为14%。不增加低压关机，不调整ADC换算、采样、滤波及本次开机百分比只降不升的规则。
- **验证结果**：sensors及UI（含诊断开/关）主机回归通过；普通APP与升级APP的Keil增量构建均0错误、0警告，已生成HEX，未烧录或实板验证。

### 2026-10-28 · 当前工作区 · 蓝牙心率报错与显式清空日志

- **改动位置**：`application/app_heart.c`在发布快照锁前保存启动失败，在停测前保留原始故障；`app_diag.*`将详细故障写入原EM7028结果字段；`app_reset_ble.*`复用异步发送增加HEART,READ查询。`tests/diagnostics/`、`tests/sensors/heart_harness.c`、`tests/reset_ble/`和`tests/battery_log/`补充对应编码、初始化故障及查询回归。
- **行为与作用**：HEART,READ加换行返回状态、启用标志、READ/WRITE/PID/CONFIG等故障、REG与VALUE；DIAG导出的last_result低字节保留ERROR=2，其余三字节依次为故障类型、寄存器和值，成功读数恢复0。帧布局、现有App、采样档位保持，不新增任务或动态分配；避免只能看到init_result=2而无法确定失败步骤。
- **验证结果**：diagnostics、sensors、reset_ble、battery_log、UI（开/关）、startup共6套主机回归通过，覆盖启动CONFIG故障、原始READ不被stop失败覆盖、分包命令、BUSY后的固定快照及TX归属。普通/升级APP构建均0 errors、0 warnings，ROM均219332 B（增加452 B）、RW+ZI仍104216 B，两套HEX已生成；新增报错固件尚未烧录。
- **实板清除**：本轮已用电脑BLE连接现有固件执行一次BATLOG,CLEAR。清除前STATUS为2217条电压/2469占用槽，收到CLEARING_REBOOT后重连确认为0条/0槽、READY；只清sector 7的电压和复位历史，EEPROM校准与累计运行时间不变，后台记录重启后继续。

### 2026-10-28 · 当前工作区 · sensor超期后取消整周期等待

- **改动位置**：`application/app_task.c`修正sensor循环末尾的等待策略；`tests/startup/startup_harness.c`和`run.py`新增真实任务的耗时与超期回归；串行读取核查、模型结果和实板复测方法记录在`docs/diagnostics.md`。
- **行为与作用**：旧实现超期后重新计时，再完整等待一个周期，心率同轮读取约11.2ms时会额外停10ms；现在按时完成等待剩余时间，超期或恰好到期只让出一个tick，按实际唤醒时刻重排，避免连续补跑并保留低优先级任务执行机会。84MHz/Sleep、采样档位、总线延时、读取一致性检查、任务优先级和栈大小保持。
- **验证结果**：startup、sensors、tickless、diagnostics、watchdog共5套主机回归通过。新增覆盖8ms IMU/磁力计与额外3ms PPG重叠、持续15ms工作、120ms抢占、恰好到期、tick回绕和电池/气压/喂狗推进；真实任务模型282轮/3006ms（约93.8Hz），旧等待策略触发新增回归断言。普通APP与升级APP的Keil ARMCC构建均0 errors、0 warnings，ROM均218880 B（增加12 B），RW+ZI均104216 B；两套HEX已更新。
- **实板边界**：未烧录；93.8Hz为主机耗时模型结果。单轮串行读取仍可能超过10ms，是否恢复稳定100Hz及触摸、BLE、心率表现需新CSV和实板时序确认。

### 2026-10-28 · 当前工作区 · 84MHz Sleep与手机任务性能采集

- **改动位置**：`Core/Src/main.c`、`tim.c`、`FreeRTOSConfig.h`和`.ioc`恢复84MHz/Scale 2/Flash 2及PWM分频；`common/my_i2c.c`、`interface/touch.c`恢复位延时；`application/app_tickless.*`默认只用Sleep；`application/app_diag.*`和`app_task.c`开放手机按需诊断并补齐touch业务计时。时钟相关注释及`tests/diagnostics/`、`tests/tickless/`同步更新。
- **行为与作用**：默认不自动发送，现有App的DIAG,1/DIAG,0加换行可开启/关闭WDG1；心率波形仍关闭。四个任务提供CPU/栈指标，lvgl/sensor/touch提供周期、处理耗时和超预算；保留传感器、内存及UART统计。沿用原帧布局和CSV，约1.4秒一组，普通熄屏可持续采集；不增加任务和动态分配。Sleep保留PLL配置，唤醒继续84MHz，减少本轮实验中跨STOP恢复的变量；实际功耗变化待测。
- **验证结果**：diagnostics、tickless、startup、sensors、UI（诊断开/关）、BLE、clock、watchdog共8套主机回归通过，覆盖默认静默/分包开启/关闭后收取在途TX、四任务栈与CPU、touch周期及耗时、84MHz补时、默认禁止STOP及原可选STOP回归。普通APP、升级APP的Keil ARMCC构建均0 errors、0 warnings，ROM均218868 B、RW+ZI均104216 B；已生成各目标HEX。
- **实板边界**：未烧录，尚无实测CPU负载或BLE结果。逐字节RX中断及Flash日志机制保持，未消除Flash编程重叠接收的潜在丢字节风险；现场采集步骤、CPU首窗口及历史极值含义见[诊断说明](docs/diagnostics.md#当前测试方式2026-10-28)。

### 2026-10-28 · 当前工作区 · 偶发手机同步失败与复位风险修复

- **改动位置**：`interface/kt6368a.*`、`application/app_ui.c`记录并消费UART实际到达时间及错误边界；`application/app_reset.c`缩短正常存档的关中断窗口；`interface/watch_rtc.*`改为有界运行期校时；`tests/ble/`、`tests/ui/`、`tests/reset/`、`tests/clock/`补充对应故障回归。
- **行为与作用**：修复后半包已到队列、显示任务延迟超过200ms才消费时将完整时间/天气拆坏的问题；真实空闲和无换行消息仍按200ms分帧。UART错误不再清空错误后全部队列，按损坏位置恢复；错误字节不作为有效业务输入。喂狗检查点在开中断时计算CRC，异常现场仍优先完整提交。RTC时钟丢失或同步失败时校时有界退出，下一条合法消息可在时钟恢复后重试，避免显示任务进入HAL的1s等待。
- **资源与验证**：接收队列增加4096字节到达时间及256字节边界元数据，不新增任务。clock、sensors、startup、UI（诊断开/关）、BLE、bootloader、battery_log、reset、reset_ble、tickless、touch、watchdog、diagnostics共13套主机回归通过；新增覆盖250ms消费延迟、真实空闲和错误后的首帧、199/200ms入队竞态、UART错误回调顺序、RTC有界失败/恢复及1088个CRC中途异常注入点。普通/升级APP与Bootloader本次Keil增量构建均0 errors、0 warnings；两套APP的MAP压缩后ROM均219564 B、RW+ZI均104136 B，Bootloader ROM17916 B、RW+ZI15720 B。实际ARM反汇编确认正常检查点的CRC在恢复IRQ后计算，提交前重新核对异常状态；CRLF空白检查通过。
- **实板边界**：没有烧录。软件修复不能覆盖MCU硬件复位时PA3释放导致TPS_EN掉锁的电源保持缺口；关机最初触发源仍需实板日志和波形确认。当前首页仍显示板载AHT21温湿度，手机天气在独立天气页显示，布局本次不改。

### 2026-10-27 · 当前工作区 · 最新放电记录校准电量

- **改动位置**：`application/app_battery.c`更新电压—百分比节点，`tests/sensors/battery_harness.c`同步标定与回弹回归；计算依据见[电压日志说明](docs/battery-log.md#2026-10-27-最新电压记录校准)。
- **行为与作用**：依据1818条同电池、未充电且末尾仍正常运行的记录，使用1815条连续记录及末6小时下降趋势重标3.55～4.0V。3.60V由10%调整到约31%，新增3.55V/18%节点，改善旧低压段偏低的显示；保留4.00V/100%、3.50V/5%和3.30V/0%显示锚点。每秒采样、启动均值、1/8滤波、ADC失败处理及本次开机电量只降不升均不变。
- **验证结果**：sensors与UI（诊断开/关）主机回归通过，覆盖新曲线插值、启动、电压回弹及ADC恢复；两套APP本次Keil增量构建均0 errors、0 warnings，ROM均218876 B、RW+ZI均99784 B。
- **验证边界**：未烧录。3500mV到达时间来自短程趋势外推，5%与0%锚点仍待完整放电实测，不能把本次显示估算当作容量或精确剩余续航。

### 2026-10-27 · 当前工作区 · STOP混合休眠与48MHz运行

- **改动位置**：`application/app_tickless.*`、`application/app_task.*`、`interface/watch_rtc.*`、`Core/Src/stm32f4xx_it.c`及头文件负责STOP资格、RTC唤醒、时钟恢复和补时；`Core/Src/main.c`、`Core/Src/tim.c`、`FreeRTOSConfig.h`、`.ioc`同步48MHz/Scale3/Flash1及PWM；`common/my_i2c.c`、`interface/touch.c`同步软件总线延时，Bootloader保留100MHz原延时。
- **行为与作用**：BLE开启时使用Tickless Sleep，保留115200串口接收；BLE关闭且熄屏、外设空闲时使用低功耗调压器STOP，由RTC/EXTI唤醒，恢复PLL和RTC影子后补齐HAL/RTOS/TIM2时间。降低运行主频及电压档，减少合适空闲间隙的MCU功耗；传感器采样周期、按键、辅助抬腕及双任务进度喂狗策略保持原配置。当前普通待机仍保留BLE，STOP主要用于SPORT熄屏后的采样间隙。
- **验证结果**：clock、sensors、startup、UI（含诊断开/关）、BLE、bootloader、tickless、touch、watchdog、diagnostics共10套主机回归通过。两套APP全量Keil重编译均0 errors、13条既有LVGL warnings，最终增量构建均0 errors、0 warnings；ROM均218876 B，RW+ZI均99784 B。RTC/STOP测试覆盖有界等待、失败回退、提前唤醒、时钟/中断顺序、节拍及诊断补时、最近任务截止时间和外设忙时回退；CRLF空白检查通过。
- **验证边界**：未烧录或实板测量；实际整板电流、100Hz采样裕量、软件I2C时序、UI帧率、连续BLE及STOP唤醒延迟待验证。硬件依据见[ST数据手册](https://www.st.com/resource/en/datasheet/stm32f411ce.pdf)：Scale3适用于HCLK≤64MHz，STOP停止USART所需时钟。

### 2026-10-26 · [84f62b5](https://github.com/Mangta517/watch/commit/84f62b54a0650cafcabe11460740da64ae6885e4) · 后台活动识别、熄屏通信与复位 / 电压日志

- **问题**：原先 5 秒无操作只调暗背光，普通手动熄屏会关闭蓝牙；缺少后台计步、辅助抬腕及跨重启的电压记录，偶发重启也缺少可查询的异常现场。显示分块调度、拖动后的点击判断和电量插值也需要调整。
- **改动与优化效果**：

| 模块 / 主要文件 | 改了哪里 | 优化效果 |
| --- | --- | --- |
| 后台采样：`application/app_task.c`、`application/app_imu.c`、`interface/mpu6050.c`、`interface/lsm303dlhc.c` | 无姿态需求时使用 MPU 自主 5Hz 加速度低功耗循环，关闭陀螺仪和温度、休眠磁力计，sensor 每 200ms 取新帧；姿态页与校准保留 50Hz，运动和心率保留 100Hz 六轴采样 | 减少普通亮屏 / 熄屏后台的传感器与总线工作量，同时保留活跃场景所需采样频率；节电幅度尚未实测 |
| 计步与辅助抬腕：`common/common_activity.c`、`application/app_imu.c`、`application/app_ui.c` | 增加加速度峰谷计步，连续 3 个有效步态后回补；首页显示本次开机累计步数和脚印图标；放下后转向观看姿态可触发一次亮屏，并丢弃过期唤醒事件 | 低频后台也能提供日常步行计数和辅助亮屏；步数只存 RAM，重启后重新累计 |
| 待机与 BLE：`application/app_ui.c`、`application/app_task.c`、`application/app_touch.c`、`interface/kt6368a.c` | 由 5 秒调暗改为 10 秒完整熄屏；LCD / 触摸芯片休眠、触摸任务阻塞；普通熄屏保留 BLE 电源、UART 和消息解析，接收达到水位时通知任务；SPORT 启停仍控制蓝牙电源 | 减少熄屏绘图和轮询，待机时继续接收校时、天气及查询，无需因屏幕明暗重启蓝牙 |
| 显示与触摸：`interface/lcd.c`、`Middlewares/LVGL/lvgl/examples/porting/lv_port_disp_template.c`、`application/app_ui.c` | 先启动像素 DMA 再让 sensor 运行；LCD 地址参数按组发送、SPI 阻塞超时缩短为 50ms；指南针只重绘旧 / 新指针覆盖区域；睡眠前等 DMA 完成或安全收尾，唤醒后等待至少 120ms；卡片拖动后取消点击、详情右滑返回功能页并恢复滚动位置 | 让传感器执行与像素传输重叠，减少重复发送和重绘，避免面板休眠与在途传输冲突，并减少拖动误入页面 |
| 复位与状态诊断：`application/app_reset.c`、`application/app_reset_ble.c`、`Core/Src/stm32f4xx_it.c`、`interface/watch_rtc.c` | 在 RTC 备份寄存器保存复位标志和可取得的异常现场，支持 `RESET,READ`；`STATE,READ` 查询 RTC / LSE、校时和天气快照；LSE 停振时不把冻结时间当作有效读取，LVGL 断言也记录停机原因 | 为偶发重启、校时及显示异常提供可导出的证据，帮助区分异常现场、同步状态和读取失败；不代表已确定或修复物理复位原因 |
| 电压历史与升级：`application/app_battery_log*.c`、`interface/int_battery_log.c`、`interface/int_bootloader.c`、`bootloader/boot_main.c`、`MDK-ARM/*.uvprojx`、`tools/send_bootloader.py` | 每分钟追加滤波电压与开机秒数，按开机编号通过 `BATLOG` 查询 / 导出；写满停止，显式 CLEAR 才擦除并重启。sector 7 的 128KiB 留给日志，普通 / 升级 APP 限制为 384 / 352KiB；EEPROM 保存升级中 / 有效标志 | 保留跨重启的放电趋势，并使链接边界和升级长度上限避开日志区；升级未完成时留在 Bootloader，避免启动残缺镜像 |
| 电量估算与首页：`application/app_battery.c`、`application/app_ui.c` | 按未充电日志局部修正 3.6～4.0V 的插值节点，保留 4.0V 满电、启动均值、Q8 滤波及本次开机百分比只降不升；调整首页步数和脚印位置 | 让已测电压区间的估算更贴合本地记录，避免脚印贴顶裁切；3.6V 以下仍是估算节点，不能据此给出精确剩余时长 |
| 上次开机时长：`application/app_uptime.c`、`application/app_ui.c` | 将启动时读到的上次记录单独保存，在收到合法手机校时消息后每次开机只报告一次，并与日志 / 诊断发送共享 UART | 避免本次运行的新存档覆盖“上次开机”报告内容，保留消息分包、BUSY 和发送失败时的处理 |

- **验证结果**：`84f62b5` 推送前，在独立工作树中通过 clock、sensors、startup、UI（含诊断开 / 关）、BLE、bootloader（含发送脚本）、battery_log、reset、reset_ble、tickless、touch、watchdog、diagnostics 共 13 套现有主机回归；CRLF 空白检查通过，远端提交号一致且同步差异为 `0 0`。本次 README 补充只修改文档，沿用该功能提交的测试结果，没有重新运行固件测试、Keil 编译或实板验证。
- **剩余问题**：实际待机电流、唤醒延迟、屏幕帧率、连续 BLE / SPP 传输和 Flash 操作时序尚需实测；偶发重启的物理触发原因仍未确定。计步算法即使在 100Hz 六轴模式下也按至少 200ms 间隔消费，5Hz 面向日常步行，快速跑步可能混叠漏计，佩戴精度尚未验证。电池低压端尚未完成耗尽标定，充电期间百分比回升仍需重新上电估算。

### 2026-10-22 · [91036d2](https://github.com/Mangta517/watch/commit/91036d2dd975e360ba9e01752055bac17a4ec5e0) · 低功耗、4.0V 电量估算与 OTA 蓝牙策略

- **问题**：无触摸时表盘仍刷新、背光偏亮；CPU 和传感器持续以较高频率运行；日常 SPP 开启多余；旧电量曲线以 4.2V 为满电点。
- **改动**：5 秒无触摸后降至 2% 背光并暂停表盘刷新；APP 固定 84MHz/Scale 2，空闲进入 Sleep，待机轮询约 20ms。运动、心率与校准时 MPU 为 50Hz，后台 25Hz；同步调整磁力计、心率读取、滤波与校准超时。电量满电点改为 4.0V。日常仅 BLE，Bootloader 进入 OTA 时开启 SPP，并补齐两个 APP 与 Bootloader 工程及其触摸任务、看门狗、分步恢复和保存依赖。
- **验证结果**：`91036d2` 发布前，在独立 worktree 中通过 clock、sensors、startup、UI（含关闭诊断发送）、BLE、bootloader、touch、watchdog、diagnostics 主机回归；三个工程引用的源码齐全，远端同步为 `0 0`。同源本地普通 APP 与升级 APP 此前 Keil 编译均为 0 错误、0 警告；发布时没有重新执行 Keil。本次 README 补充仅做文档检查，不重跑固件测试。
- **剩余问题**：未烧录或完成实板功耗、心率准确率及完整 OTA 链路验证。40ms 心率采样在接近 200 BPM 时可能间歇回到测量状态；电量仍为软件估算，充电期间百分比回升需要重新上电估算。

### 2026-10-22 · [afeba21](https://github.com/Mangta517/watch/commit/afeba210018c5abc351a7669eb8a0d3ce010df64) · 电池条、滤波与放电估算

- **问题**：原界面只显示电压；直接显示采样值易跳动；用户观察到接电池后约 3.8V 在六七秒内升至约 3.9V，百分比跟随回升，造成电量虚增。
- **改动**：增加绿色电池形进度条、估算百分比和低电量红色提示。启动采集 8 次有效读数，以后 4 次均值初始化显示，正常约等待 7 秒；随后电压按 1/8 低通更新。电压可升降，本次开机百分比只降不升；保留原始 ADC 值及采样错误状态。
- **验证结果**：实际待推送版本在独立 worktree 中通过 clock、sensors、startup、UI 四套主机测试和空白检查。新增用例覆盖启动 3.8V→3.9V、电压回弹、电量不回涨、ADC 故障恢复，以及电池条半电/空电/满电、像素填充和切页。该独立分支版本未单独运行 Keil 或实板验证。
- **剩余问题**：电池标签标称 4.0V，但充电限制电压尚未确认；估算曲线暂按板上 TP4056 的 4.2V 上限，仍需用实际电芯校准。未接入充电状态检测，充电期间电量也不会增长，需重新上电重新估算。约 7 秒的启动采样窗口是否足够、启动电压变化的实际原因，仍需实板确认。

### 2026-10-18 · [de4da10](https://github.com/Mangta517/watch/commit/de4da10bfc9d1236f62e58692b4ef6968e00e67e) · 天气状态和图标

- **问题**：天气页需要更直观地区分晴、多云、雨雪等天气，并展示手机同步状态。
- **改动**：复用已有 WMO 天气码和手机协议，增加天气文字、LVGL 绘制的天气图标、温湿度和同步时间；覆盖未知天气码及过期状态，不引入额外位图资源。
- **验证结果**：当次推送记录中的 clock、sensors、startup、UI 四套主机测试通过，界面渲染及 CRLF 空白检查通过；测试包含天气标签、图标、过期颜色和无效帧保留。
- **剩余问题**：未在该次推送中运行 Keil、烧录或手机实测。手机定位、天气服务、真实 BLE 传输和屏幕显示仍需联调。

### 2026-10-17 · [201290f](https://github.com/Mangta517/watch/commit/201290fd4ec60690f9ba18744b8ffb0d71da3161) · UART 丢包后的解析恢复

- **问题**：UART 丢字节或接收错误后，校时、天气、诊断解析器可能继续使用残留半帧，导致错误拼接或恢复不完整。
- **改动**：为相关解析器增加接收状态重置，接收入口在丢包、错误及计数变化时清理残帧，并在换行或接收空闲后恢复解析；保留最后有效的时间和天气数据。
- **验证结果**：提交包含诊断和 UI 故障注入用例，覆盖错误、计数回绕、残留后缀丢弃和有效帧恢复。未找到该旧版本独立执行结果的完整记录，本次文档整理未重跑该版本。
- **剩余问题**：用例存在不等于实机验证通过；真实 UART 溢出、蓝牙断续发送及板上恢复时序仍需验证。

### 2026-10-14 · [fbd8928](https://github.com/Mangta517/watch/commit/fbd89280178acf4a51e80f919e7f96468b4967f0) · 启动诊断、IMU 保存与代码规范

- **问题**：RTC/蓝牙启动等待影响早期采样；MPU 零偏需要掉电保存；缺少分阶段诊断，部分自定义代码不符合项目风格。
- **改动**：分阶段推进 RTC、蓝牙与 IMU 校准，增加启动和传感器诊断；增加 MPU EEPROM 双副本、CRC、恢复及重新校准流程；减少重复 UI 更新并缓存主页面。统一自定义代码的大括号、缩进和运行时条件分支，保留接口与参数。
- **验证结果**：当时的提交文档和验证记录记载 sensors、startup、diagnostics、UI、clock、BLE 主机回归通过，Keil ARMCC 5.06 构建 0 错误、0 警告；手机端另有构建及签名检查。依据见该版本的 [启动文档](https://github.com/Mangta517/watch/blob/fbd89280178acf4a51e80f919e7f96468b4967f0/docs/startup-optimization.md) 和 [EEPROM 文档](https://github.com/Mangta517/watch/blob/fbd89280178acf4a51e80f919e7f96468b4967f0/docs/imu-eeprom.md)。
- **剩余问题**：实际启动时间、EEPROM 断电重启恢复、手机真实通信和调度表现仍需实板验证。构建与签名结果不能证明已经烧录或安装。

### 2026-10-13 · [d6ba327](https://github.com/Mangta517/watch/commit/d6ba327c612b318e759625cea150c5f20e9e96a7) · 电池电压与手机天气服务

- **问题**：原工程缺少独立电池电压服务及手机天气快照，表盘和功能入口需要统一整理。
- **改动**：增加 PA1/ADC1_IN1 电池采样、互斥快照和异常显示；增加天气消息解析与快照，更新 SYDNEY 表盘、七项功能入口及相关 RTC、任务、CubeMX 和 Keil 配置。
- **验证结果**：当次推送记录中的 clock、sensors、startup、UI 四套主机测试通过，UI 导航、天气、电池、蓝牙及压力场景通过。该次推送没有重新运行 Keil，也没有实板验证。
- **剩余问题**：该版显示电压，不显示电量百分比；参考电压按标称 3.3V，需实测校准。天气依赖手机同步；实体电路、RTC、触摸和通信表现仍需上板确认。

### 2026-10-13 · [7a54097](https://github.com/Mangta517/watch/commit/7a5409764cb3778cc2122034b4dda62e4c35b2b0) · 心率、温湿度与蓝牙波形

- **问题**：缺少完整心率与温湿度应用服务，心率基线和突变恢复影响连续输出，调试时需要原始波形与状态。
- **改动**：接入 EM7028 心率和 AHT21 温湿度服务、页面及诊断；蓝牙发送八通道 JustFloat 波形，补充实测 CSV 回放；调整心率启动基线、突变恢复、峰间隔处理及 SENSOR I2C 时序，并同步 RTC、背光等配置。
- **验证结果**：提交说明记载 UI、蓝牙、RTC、传感器主机测试通过，Keil 构建 0 错误、0 警告；两段实测数据完成离线回放。
- **剩余问题**：离线回放不是实时测量准确度证明；佩戴、运动、接触情况及参考心率对照仍需实板验证。

### 2026-10-12 · [2b03bf1](https://github.com/Mangta517/watch/commit/2b03bf1623912f293927f45e7f0e1dae3a26251f) · 蓝牙校时与驱动故障处理

- **问题**：需要通过蓝牙设置时间；SPL006 初始化、LCD 单色填充及触摸总线恢复的错误处理不完整，任务内硬件等待影响其他任务运行。
- **改动**：接入 KT6368A 收发、LSE RTC 和分段时分校时；整理表盘与设置页；检查气压系数和状态、LCD 分块写入结果，增强触摸恢复；调度器运行后使用可让出 CPU 的等待。
- **验证结果**：提交说明记载四套主机测试通过，Keil 构建 0 错误、0 警告；补充 RTC、BLE、UI 和真实驱动故障注入测试。
- **剩余问题**：当次未进行实物验证，真实 I2C 波形、外设恢复、RTC 走时、触摸及蓝牙收发仍需确认。

### 2026-10-11 · [ff238aa](https://github.com/Mangta517/watch/commit/ff238aaa42e8f3fb4c4274aa0b34f7e44d406b10) · 磁航向与 EEPROM 校准

- **问题**：需要结合磁力计获得航向，校准结果需要掉电保存；EEPROM 引脚定义需要与硬件一致。
- **改动**：加入 LSM303DLHC 磁航向融合、BL24C02F 双副本校准记录与桌面测试；修正 EEPROM 为 PA12=SCL、PA11=SDA，同步 UI、运动参数、CubeMX 和 Keil 配置。
- **验证结果**：提交说明记载 ARMCC5 编译 0 错误、0 警告，传感器、EEPROM 保存恢复及界面测试通过。版本文档也记录过 LVGL 重编译产生的第三方警告，不能将一次无警告结果推广到所有构建。
- **剩余问题**：实物上拉、I2C 波形、装配磁干扰、航向精度及运行时栈余量仍需测量；没有硬件功耗测量结果。

### 2026-09-17 · [5f21046](https://github.com/Mangta517/watch/commit/5f21046babcf79756eb5f0cadb9e72024011966d) · 初始工程

- **问题**：建立可继续开发的 STM32F411CEU6 手表工程基线。
- **改动**：初次导入 FreeRTOS、LVGL 8.2、MPU6050、SPL006 等工程内容。
- **验证结果**：初始提交没有完整的项目级验证结果记录，本次未重新检出和验证该旧版。
- **剩余问题**：该基线的完整功能覆盖及实板运行状态未记录，不能推断为已经全部验证。

## 后续记录规则

1. 每次提交的提交说明都必须写清“改动：涉及模块 / 文件及行为变化”和“优化：解决的问题或带来的作用”，不能只写“更新”或“优化”。功能或修复提交完成后，把确定的提交号、日期和四项说明补入本页，并在推送时同步提交文档。
2. “问题”写具体触发现象；“改动”写涉及模块 / 主要文件、修改后的行为、优化效果及必要代价，不能只写“优化了一下”；没有实测的数据不写成已验证的收益。
3. “验证结果”写实际执行的检查、对应代码版本及结果；没有执行写“未运行”，没有历史证据写“未记录”。
4. “剩余问题”保留未解决缺陷、待实板验证项和功能限制；后续修复用新提交链接追溯，不抹去旧版交付时的限制。
5. 纯文档维护提交不重复列为功能版本，避免为填写本条记录自身的提交号而反复提交。

新条目沿用以下格式：

```text
日期 · 提交号链接 · 版本主题
问题：具体触发现象或功能缺口。
改动：涉及模块 / 主要文件、修改后的行为、优化效果及必要代价。
验证结果：代码版本、实际执行的检查及结果。
剩余问题：尚未解决或尚待验证的内容。
```
