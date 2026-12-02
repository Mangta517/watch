#ifndef APP_WEATHER_H
#define APP_WEATHER_H

#include <stdint.h>

typedef struct
{
    int16_t temperature_x10;
    uint8_t humidity_rh;
    uint8_t code;
    uint8_t valid;
    uint8_t cached;       /* EEPROM恢复的旧天气，更新时间未知；新手机帧清除此标记。 */
    uint32_t received_ms; /* 最近有效帧的LVGL毫秒tick；所有读写归显示任务。 */
    uint32_t sea_level_pa; /* 手机同步的海平面气压，Pa；0表示尚未同步，仅本次开机有效。 */
} app_weather_struct;

/* 与蓝牙日志/校时共用接收数据，仅由LVGL任务调用，不另行读取UART。
 * ASCII协议：WEATHER,WMO天气码,摄氏温度乘10,相对湿度百分比\n；BARO,REF,海平面气压Pa\n；
 * BARO,ALT,平均海平面海拔m\n。 */
void app_weather_receive(const uint8_t *data, uint16_t size, uint32_t now_ms);
/* LVGL每轮调用：仅收尾超过200ms无新字节的残帧，有换行时由receive直接解析。 */
void app_weather_service(uint32_t now_ms);
void app_weather_reset_receive(void); /* 不清除最后一份有效天气。 */
/* 每份定位海拔只消费一次；0=有新请求，1=没有或已过时。 */
uint8_t app_weather_take_altitude(int16_t *altitude_m, uint32_t now_ms);
/* LVGL任务内取当前快照；不跨任务加锁，NULL不处理。 */
void app_weather_get_snapshot(app_weather_struct *snapshot);
/* LVGL任务周期检查；过期后仅由下一帧有效手机天气重新置为新鲜。 */
uint8_t app_weather_is_fresh(uint32_t now_ms);
/* LVGL启动时恢复已校验的记录；已有手机天气时不覆盖，不恢复上次开机tick。 */
void app_weather_restore(const app_weather_struct *snapshot);
/* WMO天气码到显示文本的映射；未知码返回"UNKNOWN"，不修改快照。 */
const char *app_weather_description(uint8_t code);

#endif
