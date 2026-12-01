#ifndef STS_PROTOCOL_H
#define STS_PROTOCOL_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#define STS_INST_PING 0x01
#define STS_INST_READ 0x02
#define STS_INST_WRITE 0x03
#define STS_INST_SYNC_READ 0x82
#define STS_INST_SYNC_WRITE 0x83
#define STS_BROADCAST_ID 0xFE
#define STS_MAX_PARAMS 128
#define STS_MAX_FRAME (STS_MAX_PARAMS + 6)
#define STS_ADDR_TORQUE_ENABLE 0x28
#define STS_ADDR_GOAL_POSITION 0x2A
#define STS_ADDR_PRESENT_POSITION 0x38
#define STS_ADDR_ID 0x05
#define STS_ADDR_LOCK 0x37
#define STS_ADDR_PRESENT_VOLTAGE 0x3E
#define STS_ADDR_PRESENT_TEMP 0x3F

typedef struct {
    uint8_t id, error;
    const uint8_t *params;
    uint8_t param_len;
} sts_reply_t;
typedef enum {
    STS_OK = 0,
    STS_ERR_SHORT,
    STS_ERR_HEADER,
    STS_ERR_LENGTH,
    STS_ERR_CHECKSUM,
    STS_ERR_TIMEOUT,
    STS_ERR_ID_MISMATCH,
    STS_ERR_SERVO,
    STS_ERR_ECHO,
    STS_ERR_UART,
    STS_ERR_INVALID_PARAM,
    STS_ERR_NOT_INIT,
    STS_ERR_RECOVERY
} sts_status_t;
uint8_t sts_checksum(const uint8_t *, size_t);
size_t sts_build_frame(uint8_t, uint8_t, const uint8_t *, size_t, uint8_t *, size_t);
size_t sts_build_ping(uint8_t, uint8_t *, size_t);
size_t sts_build_read(uint8_t, uint8_t, uint8_t, uint8_t *, size_t);
size_t sts_build_write(uint8_t, uint8_t, const uint8_t *, size_t, uint8_t *, size_t);
size_t sts_build_sync_write(uint8_t addr, uint8_t width, const uint8_t *ids, const uint8_t *data,
                            size_t count, uint8_t *out, size_t capacity);
void sts_u16_to_le(uint16_t, uint8_t out[2]);
uint16_t sts_le_to_u16(const uint8_t in[2]);
sts_status_t sts_parse_reply(const uint8_t *, size_t, sts_reply_t *);
/* 输入统一为细档速度单位（0.0146 RPM），粗档向下折算，避免更换相位后超速。 */
uint16_t sts_speed_to_native(uint16_t fine_units, uint8_t phase);
const char *sts_status_str(sts_status_t);
#endif
