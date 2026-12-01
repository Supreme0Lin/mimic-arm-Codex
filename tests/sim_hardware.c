#include "sim_hardware.h"
#include <stdlib.h>
#include <string.h>
static uint32_t now_ms(void *c) {
    return ((sim_hardware_t *)c)->now;
}
static sts_status_t read_servo(void *c, uint8_t id, arm_feedback_t *out) {
    sim_hardware_t *s = c;
    s->reads++;
    if (!id || id > 6 || (s->missing_mask & (1u << (id - 1))))
        return STS_ERR_TIMEOUT;
    unsigned i = id - 1;
    *out = s->servo[i];
    return STS_OK;
}
static sts_status_t check(void *c, uint8_t id) {
    sim_hardware_t *s = c;
    if (s->move_during_check)
        s->servo[id - 1].position = (uint16_t)((s->servo[id - 1].position + 20) % 4096);
    return s->bad_mode ? STS_ERR_INVALID_PARAM : STS_OK;
}
static sts_status_t write_profiles(void *c, const sts_profile_t *p, size_t n) {
    sim_hardware_t *s = c;
    s->writes++;
    if (s->write_fail)
        return STS_ERR_UART;
    for (size_t k = 0; k < n; k++) {
        if (!p[k].id || p[k].id > 6)
            return STS_ERR_INVALID_PARAM;
        s->goal[p[k].id - 1] = p[k].position;
        s->profile_speed[p[k].id - 1] = p[k].speed;
    }
    return STS_OK;
}
static sts_status_t torque(void *c, uint8_t id, bool on) {
    sim_hardware_t *s = c;
    s->torque_writes++;
    if (s->torque_fail)
        return STS_ERR_TIMEOUT;
    if (!id || id > 6)
        return STS_ERR_INVALID_PARAM;
    s->servo[id - 1].torque = on;
    if (!on) {
        s->servo[id - 1].speed = 0;
        s->servo[id - 1].load = 0;
    }
    return STS_OK;
}
void sim_init(sim_hardware_t *s, const arm_config_t *cfg) {
    memset(s, 0, sizeof *s);
    for (unsigned i = 0; i < 6; i++) {
        s->servo[i].position = cfg->joint[i].zero;
        s->goal[i] = s->servo[i].position;
        s->profile_speed[i] = cfg->joint[i].speed;
        s->servo[i].voltage = 74;
        s->servo[i].temperature = 30;
        s->servo[i].phase = 4;
    }
}
arm_io_t sim_io(sim_hardware_t *s) {
    return (arm_io_t){s, read_servo, check, write_profiles, torque, now_ms};
}
void sim_advance(sim_hardware_t *s, uint32_t ms) {
    s->now += ms;
    if (s->stall)
        return;
    for (unsigned i = 0; i < 6; i++) {
        if (!s->servo[i].torque) {
            s->servo[i].speed = 0;
            s->servo[i].load = 0;
            s->updated[i] = s->now;
            continue;
        }
        int d = (int)s->goal[i] - s->servo[i].position;
        if (d > 2047)
            d -= 4096;
        if (d < -2048)
            d += 4096;
        uint32_t spd = s->profile_speed[i] ? s->profile_speed[i] : 200u;
        uint32_t elapsed = s->now - s->updated[i];
        int limit = (int)((uint64_t)elapsed * spd / 1000u);
        if (!d) {
            s->servo[i].speed = 0;
            s->servo[i].load = (i == 1 || i == 2) ? 42 : 14;
            s->updated[i] = s->now;
        } else if (limit) {
            int sign = d > 0 ? 1 : -1;
            int raw_spd = sign * (int)spd;
            s->servo[i].speed =
                (int16_t)((s->servo[i].phase & 4) ? raw_spd : (raw_spd / 50));
            s->servo[i].load = (int16_t)(sign * 115);
            s->updated[i] += (uint32_t)(((uint64_t)(unsigned)limit * 1000u) / spd);
        }
        if (d > limit)
            d = limit;
        if (d < -limit)
            d = -limit;
        s->servo[i].position = (uint16_t)(((int)s->servo[i].position + d + 4096) % 4096);
    }
}
