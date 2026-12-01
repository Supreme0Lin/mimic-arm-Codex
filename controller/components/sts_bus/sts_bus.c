#include "sts_bus.h"
#include <string.h>
static uint32_t now(sts_bus_t *b) {
    return b->io.now_ms(b->io.context);
}
static int read_before(sts_bus_t *b, uint8_t *p, size_t n, uint32_t start, uint32_t timeout) {
    uint32_t used = now(b) - start;
    if (used >= timeout)
        return 0;
    return b->io.read(b->io.context, p, n, timeout - used);
}
sts_status_t sts_bus_init(sts_bus_t *b, const sts_transport_t *io, uint32_t timeout, bool echo) {
    if (!b || !io || !io->read || !io->write || !io->now_ms || timeout < 1 || timeout > 100)
        return STS_ERR_INVALID_PARAM;
    memset(b, 0, sizeof *b);
    b->io = *io;
    b->timeout_ms = timeout;
    b->echo = echo;
    b->initialized = true;
    b->needs_recovery = true;
    return STS_OK;
}
sts_status_t sts_bus_recover(sts_bus_t *b) {
    if (!b || !b->initialized)
        return STS_ERR_NOT_INIT;
    /* 等待至少两倍应答期限的静默窗口；一直有字节时有界失败，绝不带病重发。 */
    uint32_t start = now(b), quiet = start;
    uint8_t discard[64];
    while (now(b) - start < 8 * b->timeout_ms) {
        int n = b->io.read(b->io.context, discard, sizeof discard, b->timeout_ms);
        if (n < 0)
            return STS_ERR_UART;
        if (n)
            quiet = now(b);
        if (now(b) - quiet >= 2 * b->timeout_ms) {
            b->needs_recovery = false;
            b->recovered++;
            return STS_OK;
        }
    }
    return STS_ERR_RECOVERY;
}
static sts_status_t send(sts_bus_t *b, const uint8_t *tx, size_t len) {
    int n = b->io.write(b->io.context, tx, len, b->timeout_ms);
    if (n < 0 || (size_t)n != len)
        return STS_ERR_UART;
    if (b->echo) {
        uint8_t echo[STS_MAX_FRAME];
        size_t k = 0;
        uint32_t start = now(b);
        while (k < len) {
            n = read_before(b, echo + k, len - k, start, b->timeout_ms);
            if (n < 0)
                return STS_ERR_UART;
            if (!n)
                return STS_ERR_ECHO;
            k += (size_t)n;
        }
        if (memcmp(echo, tx, len))
            return STS_ERR_ECHO;
    }
    return STS_OK;
}
static sts_status_t transact(sts_bus_t *b, const uint8_t *tx, size_t len, uint8_t id, uint8_t *out,
                             size_t expected, bool ack) {
    if (!b || !b->initialized)
        return STS_ERR_NOT_INIT;
    if (!len || expected > STS_MAX_PARAMS || (expected && !out))
        return STS_ERR_INVALID_PARAM;
    if (b->needs_recovery) {
        sts_status_t r = sts_bus_recover(b);
        if (r != STS_OK)
            return r;
    }
    b->transactions++;
    b->last_servo_error = 0;
    b->last_param_len = 0;
    sts_status_t error = send(b, tx, len);
    if (error != STS_OK)
        goto fail;
    if (!ack)
        return STS_OK;
    uint8_t frame[STS_MAX_FRAME];
    size_t k = 0, needed = 4;
    uint32_t start = now(b);
    error = STS_ERR_TIMEOUT;
    while (now(b) - start < b->timeout_ms) {
        uint8_t byte;
        int n = read_before(b, &byte, 1, start, b->timeout_ms);
        if (n < 0) {
            error = STS_ERR_UART;
            break;
        }
        if (!n)
            break;
        if (k < 2) {
            if (byte == 255)
                frame[k++] = byte;
            else
                k = 0;
            continue;
        }
        if (k == 2 && byte == 255)
            continue; /* 连续 FF 帧头可重新对齐。 */
        frame[k++] = byte;
        if (k == 4) {
            if (frame[2] >= 254 || frame[3] < 2 || frame[3] > STS_MAX_PARAMS + 2) {
                k = 0;
                error = STS_ERR_LENGTH;
                continue;
            }
            needed = (size_t)frame[3] + 4;
        }
        if (k >= 4 && k == needed) {
            sts_reply_t reply;
            sts_status_t s = sts_parse_reply(frame, k, &reply);
            k = 0;
            if (s != STS_OK) {
                error = s;
                continue;
            }
            if (reply.id != id) {
                error = STS_ERR_ID_MISMATCH;
                continue;
            }
            if (now(b) - start >= b->timeout_ms) {
                error = STS_ERR_TIMEOUT;
                break;
            }
            if (reply.error) {
                b->last_servo_error = reply.error;
                if (reply.param_len == expected) {
                    if (expected)
                        memcpy(out, reply.params, expected);
                    b->last_param_len = reply.param_len;
                    b->failures++;
                    return STS_ERR_SERVO;
                }
                if (reply.param_len == 0) {
                    b->failures++;
                    return STS_ERR_SERVO;
                }
                error = STS_ERR_LENGTH;
                continue;
            }
            if (reply.param_len != expected) {
                error = STS_ERR_LENGTH;
                continue;
            }
            if (expected)
                memcpy(out, reply.params, expected);
            b->last_param_len = reply.param_len;
            return STS_OK;
        }
    }
    if (k && error == STS_ERR_TIMEOUT)
        error = STS_ERR_SHORT;
fail:
    b->failures++;
    b->needs_recovery = true;
    return error;
}
sts_status_t sts_bus_ping(sts_bus_t *b, uint8_t id) {
    uint8_t tx[6];
    size_t n = sts_build_ping(id, tx, sizeof tx);
    return n ? transact(b, tx, n, id, NULL, 0, true) : STS_ERR_INVALID_PARAM;
}
sts_status_t sts_bus_read(sts_bus_t *b, uint8_t id, uint8_t addr, uint8_t *out, uint8_t count) {
    uint8_t tx[8];
    size_t n = sts_build_read(id, addr, count, tx, sizeof tx);
    return n && out ? transact(b, tx, n, id, out, count, true) : STS_ERR_INVALID_PARAM;
}
sts_status_t sts_bus_write(sts_bus_t *b, uint8_t id, uint8_t addr, const uint8_t *data,
                           uint8_t count) {
    uint8_t tx[STS_MAX_FRAME];
    if (id >= 254)
        return STS_ERR_INVALID_PARAM;
    size_t n = sts_build_write(id, addr, data, count, tx, sizeof tx);
    return n ? transact(b, tx, n, id, NULL, 0, true) : STS_ERR_INVALID_PARAM;
}
sts_status_t sts_bus_sync_profiles(sts_bus_t *b, const sts_profile_t *p, size_t count) {
    uint8_t ids[6], data[42], tx[STS_MAX_FRAME];
    if (!p || !count || count > 6)
        return STS_ERR_INVALID_PARAM;
    for (size_t i = 0; i < count; i++) {
        if (p[i].id >= 254 || p[i].position > 4095 || !p[i].speed || p[i].speed > 32767 ||
            !p[i].acceleration || p[i].acceleration > 254)
            return STS_ERR_INVALID_PARAM;
        ids[i] = p[i].id;
        uint8_t *v = data + i * 7;
        v[0] = p[i].acceleration;
        sts_u16_to_le(p[i].position, v + 1);
        v[3] = v[4] = 0;
        sts_u16_to_le(p[i].speed, v + 5);
    }
    size_t n = sts_build_sync_write(0x29, 7, ids, data, count, tx, sizeof tx);
    return n ? transact(b, tx, n, 254, NULL, 0, false) : STS_ERR_INVALID_PARAM;
}
