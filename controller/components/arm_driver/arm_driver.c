#include "arm_driver.h"
#include <limits.h>
#include <stdlib.h>
#include <string.h>
static uint32_t clock_ms(const arm_driver_t *a) {
    return a->io.now_ms(a->io.context);
}
static int32_t divide_nearest(int64_t n, int32_t d) {
    return (int32_t)(n >= 0 ? (n + d / 2) / d : -((-n + d / 2) / d));
}
static int32_t offset(uint16_t p, uint16_t start) {
    return ((int32_t)p - start + 4096) % 4096;
}
static void put16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}
static uint16_t get16(const uint8_t *p) {
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}
static void put32(uint8_t *p, uint32_t v) {
    for (unsigned i = 0; i < 4; i++)
        p[i] = (uint8_t)(v >> (8 * i));
}
static uint32_t get32(const uint8_t *p) {
    return (uint32_t)get16(p) | ((uint32_t)get16(p + 2) << 16);
}
bool arm_position_to_angle(uint16_t p, const arm_joint_config_t *c, int32_t *out) {
    if (!c || !out || p > 4095 || c->zero > 4095 || c->range_start > 4095 || c->range_span > 4095 ||
        (c->direction != 1 && c->direction != -1))
        return false;
    int32_t x = offset(p, c->range_start), z = offset(c->zero, c->range_start);
    if (x > c->range_span || z > c->range_span)
        return false;
    *out = divide_nearest((int64_t)(x - z) * c->direction * 360000, 4096);
    return true;
}
bool arm_angle_to_position(int32_t mdeg, const arm_joint_config_t *c, uint16_t *out) {
    if (!c || !out || mdeg < c->min_mdeg || mdeg > c->max_mdeg || mdeg < -360000 || mdeg > 360000)
        return false;
    int32_t probe;
    if (!arm_position_to_angle(c->zero, c, &probe))
        return false;
    int32_t x = offset(c->zero, c->range_start) +
                divide_nearest((int64_t)mdeg * 4096, 360000) * c->direction;
    if (x < 0 || x > c->range_span)
        return false;
    uint16_t candidate = (uint16_t)((c->range_start + x) % 4096);
    if (!arm_position_to_angle(candidate, c, &probe) || probe < c->min_mdeg || probe > c->max_mdeg)
        return false;
    *out = candidate;
    return true;
}
void arm_default_config(arm_config_t *c) {
    static const uint16_t zeros[] = {4086, 4075, 356, 4052, 990, 142};
    static const uint16_t starts[] = {2726, 2915, 3152, 2939, 2164, 3962};
    static const uint16_t spans[] = {2632, 2404, 2201, 2234, 3737, 1447};
    static const int8_t dirs[] = {-1, 1, 1, -1, 1, 1};
    memset(c, 0, sizeof *c);
    c->heartbeat_ms = 1000;
    for (unsigned i = 0; i < 6; i++) {
        arm_joint_config_t *j = &c->joint[i];
        j->id = (uint8_t)(i + 1);
        j->zero = zeros[i];
        j->range_start = starts[i];
        j->range_span = spans[i];
        j->direction = dirs[i];
        int32_t l, r;
        arm_position_to_angle(j->range_start, j, &l);
        arm_position_to_angle((uint16_t)((j->range_start + j->range_span) % 4096), j, &r);
        j->min_mdeg = (l < r ? l : r) + 3000;
        j->max_mdeg = (l > r ? l : r) - 3000;
        j->speed = 200;
        j->acceleration = 10;
        j->max_temp = 65;
        j->min_voltage = 40;
        j->max_voltage = 140;
        j->rate_mdeg_s = 10000;
    }
    /* 腕部保留原工程已采用的保守实验窗口，扩大它需要重新核对机械行程。 */
    c->joint[4].min_mdeg = -8500;
    c->joint[4].max_mdeg = 6200;
}
bool arm_config_valid(const arm_config_t *c) {
    if (!c || c->heartbeat_ms < 300 || c->heartbeat_ms > 5000)
        return false;
    for (unsigned i = 0; i < 6; i++) {
        const arm_joint_config_t *j = &c->joint[i];
        int32_t l, r;
        if (!j->id || j->id >= 254 || !j->range_span || j->speed < 50 || j->speed > 32767 ||
            !j->acceleration || j->acceleration > 254 || j->max_temp < 20 || j->max_temp > 90 ||
            !j->min_voltage || j->max_voltage <= j->min_voltage || j->rate_mdeg_s < 100 ||
            j->rate_mdeg_s > 50000 || j->min_mdeg >= j->max_mdeg)
            return false;
        for (unsigned k = 0; k < i; k++)
            if (c->joint[k].id == j->id)
                return false;
        if (!arm_position_to_angle(j->range_start, j, &l) ||
            !arm_position_to_angle((uint16_t)((j->range_start + j->range_span) % 4096), j, &r))
            return false;
        if (j->min_mdeg < (l < r ? l : r) || j->max_mdeg > (l > r ? l : r))
            return false;
        uint16_t p;
        int32_t midpoint = (j->min_mdeg + j->max_mdeg) / 2;
        if (!arm_angle_to_position(midpoint, j, &p))
            return false;
    }
    return true;
}
void arm_init(arm_driver_t *a, const arm_config_t *c, const arm_io_t *io) {
    memset(a, 0, sizeof *a);
    if (!io || !io->read || !io->profiles || !io->torque || !io->check_mode || !io->now_ms ||
        !arm_config_valid(c)) {
        a->mode = ARM_FAULT;
        a->fault = ARM_CONFIG_FAULT;
        return;
    }
    a->config = *c;
    a->io = *io;
    a->initialized = true;
    a->mode = ARM_DISABLED;
    a->last_step_ms = clock_ms(a);
    for (unsigned i = 0; i < 6; i++)
        a->angle[i] = INT32_MIN;
}
static void refresh(arm_driver_t *a) {
    a->online_mask = 0;
    for (unsigned i = 0; i < 6; i++) {
        arm_feedback_t f = {0};
        sts_status_t s = a->io.read(a->io.context, a->config.joint[i].id, &f);
        if (s == STS_OK && f.position <= 4095 && f.torque <= 2) {
            a->feedback[i] = f;
            a->sampled_ms[i] = clock_ms(a);
            a->online_mask |= (uint8_t)(1u << i);
            /* 每轴首次有效反馈都检查启动扭矩，包括上电后迟到/恢复的舵机。
             * 这里只锁存故障，不因启动读取而自动写入目标或关闭扭矩。 */
            if (!(a->observed_mask & (1u << i))) {
                a->observed_mask |= (uint8_t)(1u << i);
                if (f.torque && !a->fault) {
                    a->fault = ARM_BOOT_TORQUE;
                    a->mode = ARM_FAULT;
                }
            }
            if (!arm_position_to_angle(f.position, &a->config.joint[i], &a->angle[i]))
                a->angle[i] = INT32_MIN;
        } else {
            a->feedback[i].error = (s == STS_ERR_SERVO && !f.error) ? 0x80u : f.error;
        }
    }
}
static bool fresh_all(const arm_driver_t *a) {
    if (a->online_mask != 63)
        return false;
    for (unsigned i = 0; i < 6; i++)
        if (clock_ms(a) - a->sampled_ms[i] > ARM_FRESH_MS)
            return false;
    return true;
}
static arm_fault_t health(const arm_driver_t *a) {
    for (unsigned i = 0; i < 6; i++)
        if (a->feedback[i].error)
            return ARM_DEVICE_FAULT;
    if (!fresh_all(a))
        return ARM_COMM_FAULT;
    for (unsigned i = 0; i < 6; i++) {
        const arm_joint_config_t *j = &a->config.joint[i];
        const arm_feedback_t *f = &a->feedback[i];
        if (f->temperature >= j->max_temp || f->voltage < j->min_voltage ||
            f->voltage > j->max_voltage)
            return ARM_DEVICE_FAULT;
        if (a->angle[i] == INT32_MIN || a->angle[i] < j->min_mdeg || a->angle[i] > j->max_mdeg)
            return ARM_LIMIT_FAULT;
    }
    return ARM_NO_FAULT;
}
/* 默认故障策略是向仍有新鲜位置的轴发送保持目标，保留扭矩支撑负载。
 * 失联轴的实际状态无法由软件保证；hold_sent_mask 仅代表发送成功，不能当作物理急停。 */
static bool hold(arm_driver_t *a, bool preparing_enable) {
    sts_profile_t p[6];
    size_t n = 0;
    uint8_t mask = 0, already_off = 0;
    for (unsigned i = 0; i < 6; i++) {
        if (!(a->online_mask & (1u << i)) || clock_ms(a) - a->sampled_ms[i] > ARM_FRESH_MS)
            continue;
        if (!preparing_enable && a->feedback[i].torque != 1) {
            if (a->feedback[i].torque == 0)
                already_off |= (uint8_t)(1u << i);
            continue; /* 停机收尾绝不向已关扭矩的轴写目标，避免某些固件隐式使能。 */
        }
        const arm_joint_config_t *j = &a->config.joint[i];
        p[n++] = (sts_profile_t){j->id, j->acceleration, a->feedback[i].position, j->speed};
        mask |= (uint8_t)(1u << i);
        a->desired[i] = a->commanded[i] = a->angle[i];
    }
    a->reached_mask = 0;
    a->hold_sent_mask = 0;
    if (n && a->io.profiles(a->io.context, p, n) != STS_OK)
        return false;
    a->hold_sent_mask = mask;
    return (mask | already_off) == 63;
}
static void fault(arm_driver_t *a, arm_fault_t why) {
    if (a->fault == ARM_NO_FAULT)
        a->fault = why;
    a->mode = ARM_FAULT;
    (void)hold(a, false);
}
static uint32_t effective_rate_mdeg_s(const arm_joint_config_t *j, uint8_t phase,
                                      bool phase_valid) {
    uint32_t counts_s = j->speed;
    if (phase_valid && !(phase & 0x04u))
        counts_s = (j->speed / 50u) * 50u;
    uint32_t hw_mdeg_s = (uint32_t)((uint64_t)counts_s * 360000u / 4096u);
    if (hw_mdeg_s < 100u)
        hw_mdeg_s = 100u;
    return j->rate_mdeg_s < hw_mdeg_s ? j->rate_mdeg_s : hw_mdeg_s;
}
static uint16_t matched_servo_speed(const arm_joint_config_t *j, uint32_t axis_rate_mdeg_s) {
    if (!axis_rate_mdeg_s)
        return j->speed;
    /* 按当前插补角速度匹配舵机速度档（预留约 15% 跟踪裕量），消除低速/协同运动下的 20Hz 启停顿挫。 */
    uint32_t fine = (uint32_t)(((uint64_t)axis_rate_mdeg_s * 4096u * 23u + 7199999u) / 7200000u);
    if (fine < 50u)
        fine = 50u;
    if (fine > j->speed)
        fine = j->speed;
    return (uint16_t)fine;
}
void arm_heartbeat(arm_driver_t *a) {
    if (a && a->initialized)
        a->last_host_ms = clock_ms(a);
}
void arm_tick(arm_driver_t *a) {
    if (!a || !a->initialized)
        return;
    uint32_t start = clock_ms(a);
    bool late = a->has_polled && start - a->last_poll_ms > ARM_POLL_MS + 5;
    a->last_poll_ms = start;
    a->has_polled = true;
    if (late && a->overruns < 65535)
        a->overruns++;
    /* 先检查控制租约，再读总线；读取返回后还会再次检查，避免阻塞期间继续运动。 */
    if (a->mode == ARM_ACTIVE && start - a->last_host_ms > a->config.heartbeat_ms) {
        refresh(a);
        fault(a, ARM_HEARTBEAT_FAULT);
        return;
    }
    refresh(a);
    uint32_t t = clock_ms(a);
    if (!late && t - start > ARM_POLL_MS && a->overruns < 65535)
        a->overruns++;
    if (a->mode != ARM_ACTIVE) {
        if (!a->fault) {
            arm_fault_t h = health(a);
            if (a->mode == ARM_HOLD) {
                if (h)
                    fault(a, h);
            } else
                a->mode = h ? ARM_DISABLED : ARM_READY;
        }
        return;
    }
    arm_fault_t h = health(a);
    if (t - a->last_host_ms > a->config.heartbeat_ms)
        h = ARM_HEARTBEAT_FAULT;
    if (h) {
        fault(a, h);
        return;
    }
    for (unsigned i = 0; i < 6; i++)
        if (a->feedback[i].torque != 1) {
            fault(a, ARM_TORQUE_FAULT);
            return;
        }
    uint32_t dt = t - a->last_step_ms;
    if (dt > 100)
        dt = 100;
    a->last_step_ms = t;
    /* 六轴关节空间等时协同插补：以剩余耗时最长的轴为主导，其余轴按比例平顺同步推进，同时到点。 */
    uint32_t eff_rate[6], rem[6];
    unsigned lead = 0;
    for (unsigned i = 0; i < 6; i++) {
        const arm_joint_config_t *j = &a->config.joint[i];
        eff_rate[i] = effective_rate_mdeg_s(j, a->feedback[i].phase, true);
        int64_t diff_rem = (int64_t)a->desired[i] - (int64_t)a->commanded[i];
        rem[i] = (uint32_t)(diff_rem < 0 ? -diff_rem : diff_rem);
        if ((uint64_t)rem[i] * eff_rate[lead] > (uint64_t)rem[lead] * eff_rate[i])
            lead = i;
    }
    uint32_t lead_step = 0;
    if (rem[lead] && dt) {
        uint64_t raw_step = (uint64_t)eff_rate[lead] * dt / 1000u;
        if (!raw_step)
            raw_step = 1;
        lead_step = raw_step >= rem[lead] ? rem[lead] : (uint32_t)raw_step;
    }
    sts_profile_t p[6];
    int32_t next[6];
    bool changed = false;
    a->reached_mask = 0;
    for (unsigned i = 0; i < 6; i++) {
        const arm_joint_config_t *j = &a->config.joint[i];
        int32_t d = 0;
        uint32_t axis_rate = 0;
        if (rem[i] && lead_step) {
            axis_rate = (uint32_t)((uint64_t)rem[i] * eff_rate[lead] / rem[lead]);
            if (axis_rate > eff_rate[i])
                axis_rate = eff_rate[i];
            if (lead_step >= rem[lead]) {
                d = a->desired[i] - a->commanded[i];
            } else {
                int64_t total_d = (int64_t)a->desired[i] - (int64_t)a->commanded[i];
                int32_t max_step = (int32_t)((uint64_t)eff_rate[i] * dt / 1000u);
                if (!max_step)
                    max_step = 1;
                d = divide_nearest(total_d * (int64_t)lead_step, (int32_t)rem[lead]);
                if (!d)
                    d = total_d > 0 ? 1 : -1;
                if (d > max_step)
                    d = max_step;
                if (d < -max_step)
                    d = -max_step;
            }
        }
        next[i] = a->commanded[i] + d;
        uint16_t goal;
        if (!arm_angle_to_position(next[i], j, &goal)) {
            fault(a, ARM_LIMIT_FAULT);
            return;
        }
        p[i] = (sts_profile_t){j->id, j->acceleration, goal, matched_servo_speed(j, axis_rate)};
        changed |= next[i] != a->commanded[i];
        int64_t fdiff = (int64_t)a->angle[i] - (int64_t)a->commanded[i];
        int32_t following = (int32_t)(fdiff < 0 ? -fdiff : fdiff);
        if (following > 2000) {
            if (!a->tracking_since[i])
                a->tracking_since[i] = t ? t : 1;
            else if (t - a->tracking_since[i] > 1000) {
                fault(a, ARM_MOTION_TIMEOUT);
                return;
            }
        } else
            a->tracking_since[i] = 0;
        uint16_t final;
        if (!arm_angle_to_position(a->desired[i], j, &final)) {
            fault(a, ARM_LIMIT_FAULT);
            return;
        }
        int32_t diff = offset(a->feedback[i].position, j->range_start) -
                       offset(final, j->range_start);
        if (abs(diff) <= 4) {
            if (a->stable[i] < 3)
                a->stable[i]++;
        } else
            a->stable[i] = 0;
        if (a->stable[i] >= 3)
            a->reached_mask |= (uint8_t)(1u << i);
    }
    if (a->reached_mask == 63)
        a->motion_budget_ms = 0; /* 已稳定到位后解除本次到位时限，后续持位由跟随误差门限监护。 */
    if (a->motion_budget_ms && t - a->motion_start_ms > a->motion_budget_ms) {
        fault(a, ARM_MOTION_TIMEOUT);
        return;
    }
    if (changed) {
        if (a->io.profiles(a->io.context, p, 6) != STS_OK) {
            fault(a, ARM_COMM_FAULT);
            return;
        }
        memcpy(a->commanded, next, sizeof next);
    }
}
arm_result_t arm_enable(arm_driver_t *a) {
    if (!a || !a->initialized)
        return ARM_NOT_READY;
    if (a->fault)
        return ARM_FAULTED;
    if (a->mode == ARM_ACTIVE)
        return ARM_BAD_STATE;
    refresh(a);
    if (a->fault)
        return ARM_FAULTED;
    if (health(a))
        return ARM_NOT_READY;
    uint16_t previous[6];
    for (unsigned i = 0; i < 6; i++)
        previous[i] = a->feedback[i].position;
    for (unsigned i = 0; i < 6; i++)
        if (a->io.check_mode(a->io.context, a->config.joint[i].id) != STS_OK)
            return ARM_CONFIG;
    refresh(a);
    if (health(a))
        return ARM_NOT_READY;
    for (unsigned i = 0; i < 6; i++) {
        const arm_joint_config_t *j = &a->config.joint[i];
        int32_t d = offset(a->feedback[i].position, j->range_start) -
                    offset(previous[i], j->range_start);
        if (abs(d) > 4)
            return ARM_BUSY;
    }
    if (!hold(a, true)) {
        fault(a, ARM_COMM_FAULT);
        return ARM_IO;
    }
    for (unsigned i = 0; i < 6; i++)
        if (a->io.torque(a->io.context, a->config.joint[i].id, true) != STS_OK) {
            refresh(a);
            fault(a, ARM_TORQUE_FAULT);
            return ARM_IO;
        }
    refresh(a);
    if (health(a)) {
        fault(a, ARM_COMM_FAULT);
        return ARM_IO;
    }
    for (unsigned i = 0; i < 6; i++)
        if (a->feedback[i].torque != 1) {
            fault(a, ARM_TORQUE_FAULT);
            return ARM_IO;
        }
    for (unsigned i = 0; i < 6; i++)
        a->desired[i] = a->commanded[i] = a->angle[i];
    memset(a->stable, 0, sizeof a->stable);
    memset(a->tracking_since, 0, sizeof a->tracking_since);
    a->mode = ARM_ACTIVE;
    a->last_step_ms = a->last_host_ms = clock_ms(a);
    a->motion_budget_ms = 0;
    a->hold_sent_mask = 0;
    return ARM_OK;
}
arm_result_t arm_set_targets(arm_driver_t *a, const int32_t target[6]) {
    if (!a || !target || !a->initialized)
        return ARM_INVALID;
    if (a->fault)
        return ARM_FAULTED;
    if (a->mode != ARM_ACTIVE)
        return ARM_BAD_STATE;
    arm_fault_t h = health(a);
    if (h) {
        fault(a, h);
        return ARM_NOT_READY;
    }
    int32_t actual[6];
    uint32_t budget = 3000;
    for (unsigned i = 0; i < 6; i++) {
        uint16_t p;
        const arm_joint_config_t *j = &a->config.joint[i];
        if (!arm_angle_to_position(target[i], j, &p))
            return ARM_RANGE;
        arm_position_to_angle(p, j, &actual[i]);
        uint32_t eff_rate = effective_rate_mdeg_s(j, a->feedback[i].phase, true);
        int64_t diff = (int64_t)actual[i] - (int64_t)a->angle[i];
        uint32_t travel = (uint32_t)(diff < 0 ? -diff : diff);
        uint32_t ms = (uint32_t)((uint64_t)travel * 1000u / eff_rate) + 3000u;
        if (ms > budget)
            budget = ms;
    }
    if (memcmp(actual, a->desired, sizeof actual)) {
        memcpy(a->desired, actual, sizeof actual);
        memset(a->stable, 0, sizeof a->stable);
        a->reached_mask = 0;
        a->motion_start_ms = clock_ms(a);
        a->motion_budget_ms = budget;
    }
    arm_heartbeat(a);
    return ARM_OK;
}
arm_result_t arm_stop(arm_driver_t *a, bool release) {
    if (!a || !a->initialized)
        return ARM_NOT_READY;
    refresh(a);
    bool ok = true;
    if (release) {
        for (unsigned i = 0; i < 6; i++)
            if (a->io.torque(a->io.context, a->config.joint[i].id, false) != STS_OK)
                ok = false;
        refresh(a);
        if (!fresh_all(a))
            ok = false;
        for (unsigned i = 0; i < 6; i++)
            if (a->feedback[i].torque)
                ok = false;
    } else
        ok = hold(a, false);
    a->mode = a->fault ? ARM_FAULT : (release ? ARM_DISABLED : ARM_HOLD);
    if (!ok) {
        a->fault = ARM_COMM_FAULT;
        a->mode = ARM_FAULT;
        return ARM_IO;
    }
    return ARM_OK;
}
arm_result_t arm_clear_fault(arm_driver_t *a) {
    if (!a || !a->initialized || a->mode == ARM_ACTIVE)
        return ARM_BAD_STATE;
    refresh(a);
    if (health(a))
        return ARM_NOT_READY;
    bool any_torque = false;
    for (unsigned i = 0; i < 6; i++)
        if (a->feedback[i].torque)
            any_torque = true;
    a->fault = ARM_NO_FAULT;
    a->mode = any_torque ? ARM_HOLD : ARM_READY;
    a->motion_budget_ms = 0;
    memset(a->tracking_since, 0, sizeof a->tracking_since);
    return ARM_OK;
}
bool arm_can_configure(const arm_driver_t *a) {
    if (!a || !a->initialized || a->mode == ARM_ACTIVE || !fresh_all(a))
        return false;
    for (unsigned i = 0; i < 6; i++)
        if (a->feedback[i].torque || a->feedback[i].error)
            return false;
    return true;
}
arm_result_t arm_apply_config(arm_driver_t *a, const arm_config_t *c) {
    if (!arm_config_valid(c))
        return ARM_CONFIG;
    if (!arm_can_configure(a))
        return ARM_BAD_STATE;
    a->config = *c;
    memset(a->feedback, 0, sizeof a->feedback);
    memset(a->stable, 0, sizeof a->stable);
    memset(a->tracking_since, 0, sizeof a->tracking_since);
    for (unsigned i = 0; i < 6; i++)
        a->angle[i] = INT32_MIN;
    a->online_mask = 0;
    a->observed_mask = 0;
    a->mode = ARM_DISABLED;
    a->fault = ARM_NO_FAULT;
    a->reached_mask = 0;
    a->hold_sent_mask = 0;
    a->motion_budget_ms = 0;
    return ARM_OK;
}
void arm_encode_config(const arm_config_t *c, uint8_t out[ARM_CONFIG_WIRE_SIZE]) {
    memset(out, 0, ARM_CONFIG_WIRE_SIZE);
    put16(out, c->heartbeat_ms);
    for (unsigned i = 0; i < 6; i++) {
        const arm_joint_config_t *j = &c->joint[i];
        uint8_t *p = out + 2 + i * 28;
        p[0] = j->id;
        p[1] = (uint8_t)j->direction;
        put16(p + 2, j->zero);
        put16(p + 4, j->range_start);
        put16(p + 6, j->range_span);
        put32(p + 8, (uint32_t)j->min_mdeg);
        put32(p + 12, (uint32_t)j->max_mdeg);
        put16(p + 16, j->speed);
        p[18] = j->acceleration;
        p[19] = j->max_temp;
        p[20] = j->min_voltage;
        p[21] = j->max_voltage;
        put32(p + 22, j->rate_mdeg_s);
    }
}
bool arm_decode_config(const uint8_t *data, size_t n, arm_config_t *out) {
    if (!data || !out || n != ARM_CONFIG_WIRE_SIZE)
        return false;
    arm_config_t c = {0};
    c.heartbeat_ms = get16(data);
    for (unsigned i = 0; i < 6; i++) {
        arm_joint_config_t *j = &c.joint[i];
        const uint8_t *p = data + 2 + i * 28;
        if (p[26] || p[27])
            return false;
        j->id = p[0];
        j->direction = (int8_t)p[1];
        j->zero = get16(p + 2);
        j->range_start = get16(p + 4);
        j->range_span = get16(p + 6);
        j->min_mdeg = (int32_t)get32(p + 8);
        j->max_mdeg = (int32_t)get32(p + 12);
        j->speed = get16(p + 16);
        j->acceleration = p[18];
        j->max_temp = p[19];
        j->min_voltage = p[20];
        j->max_voltage = p[21];
        j->rate_mdeg_s = get32(p + 22);
    }
    if (!arm_config_valid(&c))
        return false;
    *out = c;
    return true;
}
void arm_encode_state(const arm_driver_t *a, uint8_t out[ARM_STATE_WIRE_SIZE]) {
    memset(out, 0, ARM_STATE_WIRE_SIZE);
    uint32_t t = clock_ms(a);
    put32(out, t);
    out[4] = (uint8_t)a->mode;
    out[5] = (uint8_t)a->fault;
    out[6] = a->online_mask;
    out[7] = a->reached_mask;
    out[9] = a->hold_sent_mask;
    put16(out + 10, a->overruns);
    put32(out + 12, a->last_host_ms);
    for (unsigned i = 0; i < 6; i++) {
        const arm_feedback_t *f = &a->feedback[i];
        uint8_t *p = out + 16 + i * 21;
        uint32_t age = t - a->sampled_ms[i];
        if (f->torque == 1)
            out[8] |= (uint8_t)(1u << i);
        put16(p, f->position);
        put32(p + 2, (uint32_t)a->angle[i]);
        put32(p + 6, (uint32_t)a->desired[i]);
        put16(p + 10, (uint16_t)(age > 65535 ? 65535 : age));
        put16(p + 12, (uint16_t)f->speed);
        put16(p + 14, (uint16_t)f->load);
        p[16] = f->voltage;
        p[17] = f->temperature;
        p[18] = f->error;
        p[19] = f->torque;
        p[20] = f->phase;
    }
}
const char *arm_result_str(arm_result_t r) {
    static const char *const s[] = {"OK",      "INVALID",  "BAD_STATE", "RANGE",     "IO",
                                    "FAULTED", "SEQUENCE", "CONFIG",    "NOT_READY", "BUSY"};
    return (unsigned)r < sizeof s / sizeof s[0] ? s[r] : "UNKNOWN";
}
