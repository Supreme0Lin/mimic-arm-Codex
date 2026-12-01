#ifndef STS_BUS_H
#define STS_BUS_H
#include "sts_protocol.h"
/* 一个总线对象由一个执行任务独占。read/write 均须有界，时间使用单调毫秒时钟。 */
typedef struct {
    void *context;
    int (*write)(void *, const uint8_t *, size_t, uint32_t timeout_ms);
    int (*read)(void *, uint8_t *, size_t, uint32_t timeout_ms);
    uint32_t (*now_ms)(void *);
} sts_transport_t;
typedef struct {
    sts_transport_t io;
    uint32_t timeout_ms;
    bool echo, initialized, needs_recovery;
    uint8_t last_servo_error, last_param_len;
    uint32_t transactions, failures, recovered;
} sts_bus_t;
typedef struct {
    uint8_t id, acceleration;
    uint16_t position, speed;
} sts_profile_t;
sts_status_t sts_bus_init(sts_bus_t *, const sts_transport_t *, uint32_t timeout_ms, bool echo);
sts_status_t sts_bus_recover(sts_bus_t *);
sts_status_t sts_bus_ping(sts_bus_t *, uint8_t);
sts_status_t sts_bus_read(sts_bus_t *, uint8_t, uint8_t, uint8_t *, uint8_t);
sts_status_t sts_bus_write(sts_bus_t *, uint8_t, uint8_t, const uint8_t *, uint8_t);
/* 广播成功仅表示完整帧已发出，不代表每个舵机都已接受；必须用反馈确认。 */
sts_status_t sts_bus_sync_profiles(sts_bus_t *, const sts_profile_t *, size_t);
#endif
