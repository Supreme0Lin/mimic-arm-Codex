#ifndef HOST_PROTOCOL_H
#define HOST_PROTOCOL_H
#include "arm_driver.h"
#define HP_VERSION 1
#define HP_MAX_PAYLOAD 512
#define HP_MAX_FRAME (HP_MAX_PAYLOAD + 10)
enum {
    HP_HELLO = 1,
    HP_STATE,
    HP_ENABLE,
    HP_TARGETS,
    HP_STOP,
    HP_CLEAR_FAULT,
    HP_HEARTBEAT,
    HP_CONFIG,
    HP_SET_CONFIG,
    HP_SAVE_CONFIG
};
typedef struct {
    uint8_t command;
    uint16_t sequence, length;
    uint8_t payload[HP_MAX_PAYLOAD];
} hp_frame_t;
typedef struct {
    uint8_t bytes[HP_MAX_FRAME];
    size_t length;
    uint32_t crc_errors, dropped;
} hp_parser_t;
typedef struct {
    arm_driver_t *arm;
    void *storage_context;
    bool (*save)(void *, const uint8_t *, size_t);
    bool session, have_last;
    uint32_t nonce;
    uint16_t last_sequence, last_length;
    uint8_t last_command;
    uint8_t last_payload[HP_MAX_PAYLOAD], cached[HP_MAX_FRAME];
    size_t cached_length;
} hp_server_t;
uint16_t hp_crc16(const uint8_t *, size_t);
size_t hp_encode(uint8_t, uint16_t, const uint8_t *, size_t, uint8_t *, size_t);
bool hp_feed(hp_parser_t *, uint8_t, hp_frame_t *);
void hp_server_init(hp_server_t *, arm_driver_t *, bool (*save)(void *, const uint8_t *, size_t),
                    void *);
size_t hp_server_handle(hp_server_t *, const hp_frame_t *, uint8_t *, size_t);
#endif
