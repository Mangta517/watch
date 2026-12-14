# STM32F411 智能手表

基于 STM32F411CEU6、FreeRTOS 和 LVGL 的智能手表项目。下文记录的 STOP 修复位于 [低功耗开发分支](https://github.com/Mangta517/watch/tree/backup/pre-lowpower-20261119)，对应[提交 a35a09a](https://github.com/Mangta517/watch/commit/a35a09a27e46e3adb515c2f3f865085754d21389)。当前 `main` 分支尚未合入该固件改动。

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
