#include "sts_protocol.h"
#include <string.h>
uint8_t sts_checksum(const uint8_t *p, size_t n) {
    uint8_t sum = 0;
    if (!p && n)
        return 0;
    while (n--)
        sum = (uint8_t)(sum + *p++);
    return (uint8_t)~sum;
}
size_t sts_build_frame(uint8_t id, uint8_t inst, const uint8_t *params, size_t n, uint8_t *out,
                       size_t cap) {
    if (!out || id == 255 || n > STS_MAX_PARAMS || (n && !params) || cap < n + 6)
        return 0;
    out[0] = out[1] = 255;
    out[2] = id;
    out[3] = (uint8_t)(n + 2);
    out[4] = inst;
    if (n)
        memcpy(out + 5, params, n);
    out[n + 5] = sts_checksum(out + 2, n + 3);
    return n + 6;
}
size_t sts_build_ping(uint8_t id, uint8_t *o, size_t c) {
    return id < 254 ? sts_build_frame(id, STS_INST_PING, NULL, 0, o, c) : 0;
}
size_t sts_build_read(uint8_t id, uint8_t addr, uint8_t n, uint8_t *o, size_t c) {
    uint8_t p[] = {addr, n};
    return id < 254 && n && n <= STS_MAX_PARAMS && (unsigned)addr + n <= 256
               ? sts_build_frame(id, STS_INST_READ, p, 2, o, c)
               : 0;
}
size_t sts_build_write(uint8_t id, uint8_t addr, const uint8_t *data, size_t n, uint8_t *o,
                       size_t c) {
    uint8_t p[STS_MAX_PARAMS];
    if (!data || !n || n >= sizeof p || (size_t)addr + n > 256)
        return 0;
    p[0] = addr;
    memcpy(p + 1, data, n);
    return sts_build_frame(id, STS_INST_WRITE, p, n + 1, o, c);
}
size_t sts_build_sync_write(uint8_t addr, uint8_t width, const uint8_t *ids, const uint8_t *data,
                            size_t count, uint8_t *out, size_t cap) {
    uint8_t p[STS_MAX_PARAMS];
    if (!width || !count || !ids || !data || (unsigned)addr + width > 256 ||
        count > (STS_MAX_PARAMS - 2) / (width + 1u))
        return 0;
    p[0] = addr;
    p[1] = width;
    size_t k = 2;
    for (size_t i = 0; i < count; i++) {
        if (ids[i] >= 254)
            return 0;
        for (size_t j = 0; j < i; j++)
            if (ids[j] == ids[i])
                return 0;
        p[k++] = ids[i];
        memcpy(p + k, data + i * width, width);
        k += width;
    }
    return sts_build_frame(STS_BROADCAST_ID, STS_INST_SYNC_WRITE, p, k, out, cap);
}
void sts_u16_to_le(uint16_t v, uint8_t o[2]) {
    o[0] = (uint8_t)v;
    o[1] = (uint8_t)(v >> 8);
}
uint16_t sts_le_to_u16(const uint8_t p[2]) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}
sts_status_t sts_parse_reply(const uint8_t *p, size_t n, sts_reply_t *r) {
    if (!p || !r)
        return STS_ERR_INVALID_PARAM;
    if (n < 4)
        return STS_ERR_SHORT;
    if (p[0] != 255 || p[1] != 255)
        return STS_ERR_HEADER;
    if (p[2] >= 254 || p[3] < 2 || p[3] > STS_MAX_PARAMS + 2)
        return STS_ERR_LENGTH;
    size_t len = (size_t)p[3] + 4;
    if (n < len)
        return STS_ERR_SHORT;
    if (sts_checksum(p + 2, len - 3) != p[len - 1])
        return STS_ERR_CHECKSUM;
    r->id = p[2];
    r->error = p[4];
    r->params = p + 5;
    r->param_len = (uint8_t)(p[3] - 2);
    return STS_OK;
}
const char *sts_status_str(sts_status_t s) {
    static const char *const names[] = {
        "OK",    "SHORT", "HEADER", "LENGTH",        "CHECKSUM", "TIMEOUT", "ID_MISMATCH",
        "SERVO", "ECHO",  "UART",   "INVALID_PARAM", "NOT_INIT", "RECOVERY"};
    return (unsigned)s < sizeof names / sizeof names[0] ? names[s] : "UNKNOWN";
}

uint16_t sts_speed_to_native(uint16_t fine_units, uint8_t phase) {
    if (fine_units < 50 || fine_units > 32767)
        return 0;
    return (phase & 0x04u) ? fine_units : (uint16_t)(fine_units / 50u);
}
