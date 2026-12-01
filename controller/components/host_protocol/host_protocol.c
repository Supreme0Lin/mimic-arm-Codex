#include "host_protocol.h"
#include <string.h>
static uint16_t get16(const uint8_t *p) {
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}
static uint32_t get32(const uint8_t *p) {
    return (uint32_t)get16(p) | ((uint32_t)get16(p + 2) << 16);
}
uint16_t hp_crc16(const uint8_t *p, size_t n) {
    uint16_t crc = 0xffff;
    while (n--) {
        crc ^= (uint16_t)*p++ << 8;
        for (unsigned j = 0; j < 8; j++)
            crc = (uint16_t)((crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1);
    }
    return crc;
}
size_t hp_encode(uint8_t cmd, uint16_t seq, const uint8_t *data, size_t n, uint8_t *out,
                 size_t cap) {
    if (!out || n > HP_MAX_PAYLOAD || cap < n + 10 || (n && !data))
        return 0;
    out[0] = 0xa5;
    out[1] = 0x5a;
    out[2] = HP_VERSION;
    out[3] = cmd;
    out[4] = (uint8_t)seq;
    out[5] = (uint8_t)(seq >> 8);
    out[6] = (uint8_t)n;
    out[7] = (uint8_t)(n >> 8);
    if (n)
        memcpy(out + 8, data, n);
    uint16_t crc = hp_crc16(out + 2, n + 6);
    out[n + 8] = (uint8_t)crc;
    out[n + 9] = (uint8_t)(crc >> 8);
    return n + 10;
}
static void drop(hp_parser_t *p, size_t n) {
    memmove(p->bytes, p->bytes + n, p->length - n);
    p->length -= n;
    p->dropped += (uint32_t)n;
}
bool hp_feed(hp_parser_t *p, uint8_t byte, hp_frame_t *out) {
    if (!p || !out)
        return false;
    if (p->length == HP_MAX_FRAME)
        drop(p, 1);
    p->bytes[p->length++] = byte;
    while (p->length >= 2) {
        if (p->bytes[0] != 0xa5 || p->bytes[1] != 0x5a) {
            drop(p, 1);
            continue;
        }
        if (p->length < 8)
            return false;
        uint16_t n = get16(p->bytes + 6);
        if (p->bytes[2] != HP_VERSION || n > HP_MAX_PAYLOAD) {
            drop(p, 1);
            continue;
        }
        size_t full = (size_t)n + 10;
        if (p->length < full)
            return false;
        if (hp_crc16(p->bytes + 2, (size_t)n + 6) != get16(p->bytes + n + 8)) {
            p->crc_errors++;
            drop(p, 1);
            continue;
        }
        out->command = p->bytes[3];
        out->sequence = get16(p->bytes + 4);
        out->length = n;
        if (n)
            memcpy(out->payload, p->bytes + 8, n);
        memmove(p->bytes, p->bytes + full, p->length - full);
        p->length -= full;
        return true;
    }
    return false;
}
void hp_server_init(hp_server_t *s, arm_driver_t *a, bool (*save)(void *, const uint8_t *, size_t),
                    void *context) {
    memset(s, 0, sizeof *s);
    s->arm = a;
    s->save = save;
    s->storage_context = context;
}
static size_t response_frame(const hp_server_t *s, const hp_frame_t *f, const uint8_t *p, size_t n,
                             uint8_t *out, size_t cap) {
    uint8_t body[HP_MAX_PAYLOAD];
    if (!n || n + 4 > sizeof body)
        return 0;
    body[0] = p[0];
    for (unsigned i = 0; i < 4; i++)
        body[1 + i] = (uint8_t)(s->nonce >> (8 * i));
    if (n > 1)
        memcpy(body + 5, p + 1, n - 1);
    return hp_encode(f->command | 0x80, f->sequence, body, n + 4, out, cap);
}
size_t hp_server_handle(hp_server_t *s, const hp_frame_t *f, uint8_t *out, size_t cap) {
    if (!s || !f || !out || !s->arm || f->length > HP_MAX_PAYLOAD || cap < HP_MAX_FRAME)
        return 0;
    arm_driver_t *a = s->arm;
    if (!a->initialized) {
        uint8_t err = ARM_NOT_READY;
        return response_frame(s, f, &err, 1, out, cap);
    }
    if (a->mode == ARM_ACTIVE &&
        a->io.now_ms(a->io.context) - a->last_host_ms > a->config.heartbeat_ms)
        arm_tick(a);
    uint8_t payload[HP_MAX_PAYLOAD] = {ARM_OK};
    size_t length = 1;
    arm_result_t result = ARM_OK;
    if (f->command == HP_HELLO) {
        if (f->length != 4)
            result = ARM_INVALID;
        else {
            uint32_t nonce = get32(f->payload);
            if (!s->session || nonce != s->nonce) {
                if (a->mode == ARM_ACTIVE)
                    (void)arm_stop(a, false);
                s->session = true;
                s->nonce = nonce;
                s->have_last = false;
            }
            payload[1] = HP_VERSION;
            payload[2] = 6;
            length = 3;
        }
        payload[0] = (uint8_t)result;
        return response_frame(s, f, payload, length, out, cap);
    }
    /* 每个请求带本次 HELLO 的随机 nonce，拒绝重连前尚未排空的旧控制帧。 */
    if (!s->session || f->length < 4 || get32(f->payload) != s->nonce) {
        payload[0] = ARM_BAD_STATE;
        return response_frame(s, f, payload, 1, out, cap);
    }
    if (s->have_last) {
        uint16_t delta = (uint16_t)(f->sequence - s->last_sequence);
        if (!delta) {
            if (f->command == s->last_command && f->length == s->last_length &&
                !memcmp(f->payload, s->last_payload, f->length)) {
                memcpy(out, s->cached, s->cached_length);
                return s->cached_length;
            }
            payload[0] = ARM_SEQUENCE;
            return response_frame(s, f, payload, 1, out, cap);
        }
        if (delta >= 32768) {
            payload[0] = ARM_SEQUENCE;
            return response_frame(s, f, payload, 1, out, cap);
        }
    }
    const uint8_t *data = f->payload + 4;
    size_t n = f->length - 4;
    switch (f->command) {
    case HP_STATE:
        if (n)
            result = ARM_INVALID;
        else {
            arm_encode_state(a, payload + 1);
            length += ARM_STATE_WIRE_SIZE;
        }
        break;
    case HP_ENABLE:
        result = n ? ARM_INVALID : arm_enable(a);
        break;
    case HP_TARGETS:
        if (n != 24)
            result = ARM_INVALID;
        else {
            int32_t target[6];
            for (unsigned i = 0; i < 6; i++)
                target[i] = (int32_t)get32(data + i * 4);
            result = arm_set_targets(a, target);
        }
        break;
    case HP_STOP:
        result = n != 1 || data[0] > 1 ? ARM_INVALID : arm_stop(a, data[0] != 0);
        break;
    case HP_CLEAR_FAULT:
        result = n ? ARM_INVALID : arm_clear_fault(a);
        break;
    case HP_HEARTBEAT:
        if (n)
            result = ARM_INVALID;
        else
            arm_heartbeat(a);
        break;
    case HP_CONFIG:
        if (n)
            result = ARM_INVALID;
        else {
            arm_encode_config(&a->config, payload + 1);
            length += ARM_CONFIG_WIRE_SIZE;
        }
        break;
    case HP_SET_CONFIG: {
        arm_config_t config;
        result = !arm_decode_config(data, n, &config) ? ARM_CONFIG : arm_apply_config(a, &config);
        break;
    }
    case HP_SAVE_CONFIG:
        if (n)
            result = ARM_INVALID;
        else if (!arm_can_configure(a))
            result = ARM_BAD_STATE;
        else {
            uint8_t config[ARM_CONFIG_WIRE_SIZE];
            arm_encode_config(&a->config, config);
            if (!s->save || !s->save(s->storage_context, config, sizeof config))
                result = ARM_IO;
        }
        break;
    default:
        result = ARM_INVALID;
        break;
    }
    payload[0] = (uint8_t)result;
    size_t size = response_frame(s, f, payload, length, out, cap);
    s->have_last = true;
    s->last_sequence = f->sequence;
    s->last_command = f->command;
    s->last_length = f->length;
    memcpy(s->last_payload, f->payload, f->length);
    s->cached_length = size;
    memcpy(s->cached, out, size);
    return size;
}
