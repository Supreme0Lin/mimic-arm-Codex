#include "sim_hardware.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static unsigned checks;
#define CHECK(x)                                                                                   \
    do {                                                                                           \
        checks++;                                                                                  \
        if (!(x)) {                                                                                \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #x);                           \
            abort();                                                                               \
        }                                                                                          \
    } while (0)
static void setup(arm_driver_t *a, sim_hardware_t *s, arm_config_t *c) {
    arm_default_config(c);
    sim_init(s, c);
    s->now = 100;
    arm_io_t io = sim_io(s);
    arm_init(a, c, &io);
    arm_tick(a);
    CHECK(a->mode == ARM_READY);
    CHECK(s->writes == 0 && s->torque_writes == 0);
}
static void test_coordinates(void) {
    arm_config_t c;
    arm_default_config(&c);
    CHECK(arm_config_valid(&c));
    for (unsigned i = 0; i < 6; i++)
        for (uint16_t p = 0; p < 4096; p++) {
            int32_t angle;
            uint16_t back = 9999;
            if (arm_position_to_angle(p, &c.joint[i], &angle) && angle >= c.joint[i].min_mdeg &&
                angle <= c.joint[i].max_mdeg) {
                CHECK(arm_angle_to_position(angle, &c.joint[i], &back));
                CHECK(back == p);
            }
        }
    arm_joint_config_t *j = &c.joint[0];
    j->direction = 0;
    int32_t angle;
    CHECK(!arm_position_to_angle(j->zero, j, &angle));
    arm_default_config(&c);
    c.joint[1].id = c.joint[0].id;
    CHECK(!arm_config_valid(&c));
    arm_default_config(&c);
    uint8_t wire[ARM_CONFIG_WIRE_SIZE];
    arm_encode_config(&c, wire);
    arm_config_t decoded;
    CHECK(arm_decode_config(wire, sizeof wire, &decoded));
    uint8_t again[ARM_CONFIG_WIRE_SIZE];
    arm_encode_config(&decoded, again);
    CHECK(!memcmp(wire, again, sizeof wire));
    wire[28] = 1;
    CHECK(!arm_decode_config(wire, sizeof wire, &decoded));
}
static void test_control(void) {
    arm_driver_t a;
    sim_hardware_t s;
    arm_config_t c;
    setup(&a, &s, &c);
    CHECK(arm_set_targets(&a, (int32_t[6]){0}) == ARM_BAD_STATE);
    CHECK(arm_stop(&a, false) == ARM_OK);
    CHECK(s.writes == 0 && s.torque_writes == 0);
    CHECK(arm_enable(&a) == ARM_OK);
    CHECK(s.writes == 1 && s.torque_writes == 6);
    int32_t desired[6];
    memcpy(desired, a.desired, sizeof desired);
    int32_t invalid[6] = {0};
    invalid[5] = 360000;
    CHECK(arm_set_targets(&a, invalid) == ARM_RANGE);
    CHECK(!memcmp(desired, a.desired, sizeof desired));
    CHECK(arm_set_targets(&a, (int32_t[6]){1000, 1000, 1000, 1000, 1000, 1000}) == ARM_OK);
    for (unsigned t = 0; t < 25; t++) {
        int32_t old = a.commanded[0];
        sim_advance(&s, 50);
        arm_heartbeat(&a);
        arm_tick(&a);
        CHECK(abs(a.commanded[0] - old) <= 500);
        CHECK(!a.fault);
    }
    CHECK(a.reached_mask == 63);
    CHECK(arm_stop(&a, false) == ARM_OK);
    CHECK(a.mode == ARM_HOLD);
    for (unsigned i = 0; i < 6; i++)
        CHECK(s.servo[i].torque == 1);
    CHECK(arm_apply_config(&a, &c) == ARM_BAD_STATE);
    CHECK(arm_stop(&a, true) == ARM_OK);
    CHECK(a.mode == ARM_DISABLED);
    for (unsigned i = 0; i < 6; i++)
        CHECK(s.servo[i].torque == 0);
    CHECK(arm_apply_config(&a, &c) == ARM_OK);
    setup(&a, &s, &c);
    CHECK(arm_enable(&a) == ARM_OK);
    CHECK(arm_set_targets(&a, (int32_t[6]){-2000, 0, 0, 0, 0, 0}) == ARM_OK);
    for (unsigned k = 0; k < 30; k++) {
        sim_advance(&s, 50);
        arm_heartbeat(&a);
        arm_tick(&a);
    }
    CHECK(!a.fault && a.reached_mask == 63);
    CHECK(s.servo[0].position < 100);
}
static void test_faults(void) {
    arm_driver_t a;
    sim_hardware_t s;
    arm_config_t c;
    setup(&a, &s, &c);
    s.missing_mask = 1;
    sim_advance(&s, 50);
    arm_tick(&a);
    CHECK(a.mode == ARM_DISABLED && !a.fault);
    setup(&a, &s, &c);
    s.bad_mode = true;
    CHECK(arm_enable(&a) == ARM_CONFIG);
    CHECK(!s.writes && !s.torque_writes);
    setup(&a, &s, &c);
    s.move_during_check = true;
    CHECK(arm_enable(&a) == ARM_BUSY);
    CHECK(!s.writes && !s.torque_writes);
    setup(&a, &s, &c);
    CHECK(arm_enable(&a) == ARM_OK);
    sim_advance(&s, 1001);
    arm_tick(&a);
    CHECK(a.fault == ARM_HEARTBEAT_FAULT && a.mode == ARM_FAULT);
    CHECK(a.hold_sent_mask == 63);
    CHECK(s.torque_writes == 6);
    CHECK(arm_enable(&a) == ARM_FAULTED);
    CHECK(arm_clear_fault(&a) == ARM_OK);
    CHECK(a.mode == ARM_HOLD);
    setup(&a, &s, &c);
    CHECK(arm_enable(&a) == ARM_OK);
    s.missing_mask = 8;
    sim_advance(&s, 50);
    arm_tick(&a);
    CHECK(a.fault == ARM_COMM_FAULT);
    CHECK(a.hold_sent_mask == 55);
    CHECK(arm_set_targets(&a, (int32_t[6]){0}) == ARM_FAULTED);
    setup(&a, &s, &c);
    CHECK(arm_enable(&a) == ARM_OK);
    s.servo[2].temperature = 80;
    sim_advance(&s, 50);
    arm_tick(&a);
    CHECK(a.fault == ARM_DEVICE_FAULT);
    setup(&a, &s, &c);
    CHECK(arm_enable(&a) == ARM_OK);
    s.servo[4].position = 1100;
    sim_advance(&s, 50);
    arm_tick(&a);
    CHECK(a.fault == ARM_LIMIT_FAULT);
    setup(&a, &s, &c);
    CHECK(arm_enable(&a) == ARM_OK);
    s.stall = true;
    CHECK(arm_set_targets(&a, (int32_t[6]){5000, 5000, 5000, 5000, 5000, 5000}) == ARM_OK);
    for (unsigned k = 0; k < 50 && !a.fault; k++) {
        sim_advance(&s, 50);
        arm_heartbeat(&a);
        arm_tick(&a);
    }
    CHECK(a.fault == ARM_MOTION_TIMEOUT);
    arm_default_config(&c);
    sim_init(&s, &c);
    s.servo[0].torque = 1;
    arm_io_t io = sim_io(&s);
    arm_init(&a, &c, &io);
    arm_tick(&a);
    CHECK(a.fault == ARM_BOOT_TORQUE);
    CHECK(s.writes == 0 && s.torque_writes == 0);
    /* A servo missing during the first scan still gets a read-only boot check. */
    for (unsigned via_enable = 0; via_enable < 2; via_enable++) {
        sim_init(&s, &c);
        s.missing_mask = 1;
        s.servo[0].torque = 1;
        arm_init(&a, &c, &io);
        arm_tick(&a);
        CHECK(a.mode == ARM_DISABLED && !a.fault);
        s.missing_mask = 0;
        if (via_enable)
            CHECK(arm_enable(&a) == ARM_FAULTED);
        else
            arm_tick(&a);
        CHECK(a.fault == ARM_BOOT_TORQUE && a.mode == ARM_FAULT);
        CHECK(s.writes == 0 && s.torque_writes == 0);
    }
    setup(&a, &s, &c);
    s.torque_fail = true;
    CHECK(arm_enable(&a) == ARM_IO && a.fault == ARM_TORQUE_FAULT);
    setup(&a, &s, &c);
    CHECK(arm_enable(&a) == ARM_OK);
    s.write_fail = true;
    CHECK(arm_set_targets(&a, (int32_t[6]){1000}) == ARM_OK);
    sim_advance(&s, 50);
    arm_tick(&a);
    CHECK(a.fault == ARM_COMM_FAULT && a.hold_sent_mask == 0);
    /* uint32 monotonic clock wraps without defeating the lease. */
    setup(&a, &s, &c);
    s.now = 0xffffff00u;
    arm_tick(&a);
    CHECK(arm_enable(&a) == ARM_OK);
    sim_advance(&s, 500);
    arm_heartbeat(&a);
    arm_tick(&a);
    CHECK(!a.fault);
    sim_advance(&s, 1001);
    arm_tick(&a);
    CHECK(a.fault == ARM_HEARTBEAT_FAULT);
}
typedef struct {
    uint32_t now, ready;
    uint8_t rx[1024];
    size_t used, pos;
    unsigned mode, writes;
    bool echo, noise_forever;
} fake_uart_t;
static void append(fake_uart_t *s, const uint8_t *p, size_t n) {
    CHECK(s->used + n <= sizeof s->rx);
    memcpy(s->rx + s->used, p, n);
    s->used += n;
}
static uint32_t fake_now(void *c) {
    return ((fake_uart_t *)c)->now;
}
static int fake_read(void *c, uint8_t *p, size_t n, uint32_t timeout) {
    fake_uart_t *s = c;
    if (s->noise_forever) {
        s->now++;
        p[0] = 0x12;
        return 1;
    }
    if (s->pos < s->used && s->now < s->ready) {
        uint32_t dt = s->ready - s->now;
        if (dt > timeout) {
            s->now += timeout;
            return 0;
        }
        s->now = s->ready;
    }
    if (s->pos == s->used) {
        s->now += timeout;
        s->used = s->pos = 0;
        return 0;
    }
    (void)n;
    p[0] = s->rx[s->pos++];
    return 1; /* 强制碎片化接收。 */
}
static int fake_write(void *c, const uint8_t *tx, size_t n, uint32_t timeout) {
    fake_uart_t *s = c;
    (void)timeout;
    s->writes++;
    if (s->echo)
        append(s, tx, n);
    if (tx[2] == 254)
        return (int)n;
    uint8_t data[128], reply[STS_MAX_FRAME];
    size_t count = tx[4] == STS_INST_READ ? tx[6] : 0;
    for (size_t i = 0; i < count; i++)
        data[i] = (uint8_t)(33 + i);
    if (s->mode == 5 && s->writes == 1) {
        data[0] = 120;
        s->ready = s->now + 25;
    } else
        s->ready = s->now;
    uint8_t err_byte = s->mode == 1 ? 4 : (s->mode == 6 ? 0x24 : 0);
    size_t len = sts_build_frame(tx[2], err_byte, data, s->mode == 1 ? 0 : count, reply,
                                 sizeof reply);
    if (s->mode == 2)
        reply[len - 1] ^= 1;
    if (s->mode == 3)
        append(s, (uint8_t[]){0, 0x55, 0xff, 0}, 4);
    if (s->mode == 4) {
        uint8_t wrong[STS_MAX_FRAME];
        size_t k = sts_build_frame(22, 0, data, count, wrong, sizeof wrong);
        append(s, wrong, k);
    }
    append(s, reply, len);
    return (int)n;
}
static void test_protocol_bounds(void) {
    uint8_t out[STS_MAX_FRAME], data[42] = {0}, ids[6] = {1, 2, 3, 4, 5, 6};
    CHECK(sts_build_sync_write(0x29, 7, ids, data, 6, out, sizeof out) == 56);
    CHECK(out[2] == 254 && out[3] == 52 && out[4] == 0x83);
    CHECK(sts_checksum(out + 2, 53) == out[55]);
    CHECK(sts_build_sync_write(0x29, 7, ids, data, 6, out, 55) == 0);
    ids[1] = 1;
    CHECK(sts_build_sync_write(0x29, 7, ids, data, 6, out, sizeof out) == 0);
    CHECK(sts_build_ping(1, NULL, 100) == 0);
    CHECK(sts_build_frame(1, 3, NULL, 1, out, sizeof out) == 0);
    sts_reply_t reply;
    CHECK(sts_parse_reply(NULL, 0, &reply) == STS_ERR_INVALID_PARAM);
    CHECK(sts_parse_reply(out, sizeof out, NULL) == STS_ERR_INVALID_PARAM);
}
static void test_bus(void) {
    for (unsigned mode = 0; mode <= 6; mode++) {
        fake_uart_t s = {.mode = mode};
        sts_bus_t b;
        sts_transport_t io = {&s, fake_write, fake_read, fake_now};
        CHECK(sts_bus_init(&b, &io, 20, false) == STS_OK);
        uint8_t value = 99;
        sts_status_t result = sts_bus_read(&b, 5, 0x3e, &value, 1);
        if (mode == 1) {
            CHECK(result == STS_ERR_SERVO && b.last_servo_error == 4 && b.last_param_len == 0);
            CHECK(value == 99 && !b.needs_recovery);
        } else if (mode == 2)
            CHECK(result == STS_ERR_CHECKSUM);
        else if (mode == 5) {
            CHECK(result == STS_ERR_TIMEOUT);
            CHECK(sts_bus_read(&b, 5, 0x3f, &value, 1) == STS_OK);
            CHECK(value == 33);
            CHECK(b.recovered == 2);
        } else if (mode == 6) {
            CHECK(result == STS_ERR_SERVO && b.last_servo_error == 0x24 && b.last_param_len == 1);
            CHECK(value == 33 && !b.needs_recovery);
        } else
            CHECK(result == STS_OK && value == 33);
    }
    fake_uart_t s = {.echo = true};
    sts_bus_t b;
    sts_transport_t io = {&s, fake_write, fake_read, fake_now};
    CHECK(sts_bus_init(&b, &io, 20, true) == STS_OK);
    CHECK(sts_bus_ping(&b, 1) == STS_OK);
    sts_profile_t profiles[6];
    for (unsigned i = 0; i < 6; i++)
        profiles[i] = (sts_profile_t){(uint8_t)(i + 1), 10, 1000, 200};
    CHECK(sts_bus_sync_profiles(&b, profiles, 6) == STS_OK);
    fake_uart_t missing_echo = {0};
    sts_bus_t echo_bus;
    sts_transport_t echo_io = {&missing_echo, fake_write, fake_read, fake_now};
    CHECK(sts_bus_init(&echo_bus, &echo_io, 20, true) == STS_OK);
    CHECK(sts_bus_ping(&echo_bus, 1) == STS_ERR_ECHO);
    s.noise_forever = true;
    b.needs_recovery = true;
    uint32_t t = s.now;
    CHECK(sts_bus_ping(&b, 1) == STS_ERR_RECOVERY);
    CHECK(s.now - t <= 160);
}
static hp_frame_t request(uint8_t cmd, uint16_t seq, uint32_t nonce, const uint8_t *p, size_t n) {
    hp_frame_t f = {.command = cmd, .sequence = seq, .length = (uint16_t)(n + 4)};
    for (unsigned i = 0; i < 4; i++)
        f.payload[i] = (uint8_t)(nonce >> (8 * i));
    if (n)
        memcpy(f.payload + 4, p, n);
    return f;
}
static unsigned handle(hp_server_t *s, const hp_frame_t *f) {
    uint8_t reply[HP_MAX_FRAME];
    size_t n = hp_server_handle(s, f, reply, sizeof reply);
    CHECK(n > 0);
    hp_parser_t p = {0};
    hp_frame_t r;
    bool got = false;
    for (size_t i = 0; i < n; i++)
        if (hp_feed(&p, reply[i], &r))
            got = true;
    CHECK(got && r.sequence == f->sequence && r.command == (f->command | 0x80));
    return r.payload[0];
}
static void test_host(void) {
    CHECK(sts_speed_to_native(200, 4) == 200);
    CHECK(sts_speed_to_native(200, 0) == 4);
    CHECK(sts_speed_to_native(249, 0) == 4);
    CHECK(sts_speed_to_native(49, 0) == 0);
    CHECK(hp_crc16((const uint8_t *)"123456789", 9) == 0x29b1);
    uint8_t packet[HP_MAX_FRAME];
    size_t n = hp_encode(HP_STATE, 123, (uint8_t[]){1, 2, 3}, 3, packet, sizeof packet);
    hp_parser_t parser = {0};
    hp_frame_t frame;
    bool got = false;
    for (size_t i = 0; i < 50; i++)
        CHECK(!hp_feed(&parser, (uint8_t)i, &frame));
    uint8_t corrupt[HP_MAX_FRAME];
    memcpy(corrupt, packet, n);
    corrupt[n - 1] ^= 1;
    for (size_t i = 0; i < n; i++)
        CHECK(!hp_feed(&parser, corrupt[i], &frame));
    for (size_t i = 0; i < n; i++)
        if (hp_feed(&parser, packet[i], &frame))
            got = true;
    CHECK(got && parser.crc_errors == 1 && frame.sequence == 123 && frame.length == 3);
    uint32_t random = 12345;
    for (unsigned k = 0; k < 100000; k++) {
        random = random * 1664525u + 1013904223u;
        (void)hp_feed(&parser, (uint8_t)(random >> 24), &frame);
        CHECK(parser.length <= HP_MAX_FRAME);
    }
    arm_driver_t a;
    sim_hardware_t sim;
    arm_config_t cfg;
    setup(&a, &sim, &cfg);
    hp_server_t server;
    hp_server_init(&server, &a, NULL, NULL);
    hp_frame_t f = request(HP_ENABLE, 2, 42, NULL, 0);
    CHECK(handle(&server, &f) == ARM_BAD_STATE);
    f = request(HP_HELLO, 1, 42, NULL, 0);
    CHECK(handle(&server, &f) == ARM_OK);
    f = request(HP_ENABLE, 2, 42, NULL, 0);
    CHECK(handle(&server, &f) == ARM_OK);
    unsigned writes = sim.torque_writes;
    CHECK(handle(&server, &f) == ARM_OK && sim.torque_writes == writes);
    f.command = HP_STOP;
    CHECK(handle(&server, &f) == ARM_SEQUENCE && a.mode == ARM_ACTIVE);
    f = request(HP_HELLO, 10, 99, NULL, 0);
    CHECK(handle(&server, &f) == ARM_OK && a.mode == ARM_HOLD);
    f = request(HP_ENABLE, 3, 42, NULL, 0);
    CHECK(handle(&server, &f) == ARM_BAD_STATE && a.mode == ARM_HOLD);
    f = request(HP_STATE, 65535, 99, NULL, 0);
    CHECK(handle(&server, &f) == ARM_OK);
    f = request(HP_STATE, 0, 99, NULL, 0);
    CHECK(handle(&server, &f) == ARM_OK);
    f = request(HP_ENABLE, 1, 99, NULL, 0);
    CHECK(handle(&server, &f) == ARM_OK);
    sim_advance(&sim, 1001);
    f = request(HP_HEARTBEAT, 2, 99, NULL, 0);
    CHECK(handle(&server, &f) == ARM_OK);
    CHECK(a.fault == ARM_HEARTBEAT_FAULT);
}
static void test_coordination_and_regressions(void) {
    arm_driver_t a;
    sim_hardware_t s;
    arm_config_t c;
    /* 1. 六轴等时协同插补 + 动态舵机速度档匹配 + 到位后持位抗微扰。 */
    setup(&a, &s, &c);
    CHECK(arm_enable(&a) == ARM_OK);
    CHECK(arm_set_targets(&a, (int32_t[6]){4000, 2000, 1000, -2000, 1000, 0}) == ARM_OK);
    for (unsigned k = 0; k < 4; k++) {
        sim_advance(&s, 50);
        arm_heartbeat(&a);
        arm_tick(&a);
        CHECK(!a.fault);
    }
    /* 半程时刻（200ms / 400ms）：各轴按目标比例同步推进至约 50%，次动轴自动降速平顺跟随。 */
    CHECK(abs(a.commanded[0] - 2000) <= 150);
    CHECK(abs(a.commanded[1] - 1000) <= 150);
    CHECK(abs(a.commanded[2] - 500) <= 150);
    CHECK(abs(a.commanded[3] + 1000) <= 150);
    CHECK(s.profile_speed[2] >= 50 && s.profile_speed[2] < s.profile_speed[0]);
    for (unsigned k = 0; k < 12; k++) {
        sim_advance(&s, 50);
        arm_heartbeat(&a);
        arm_tick(&a);
        CHECK(!a.fault);
    }
    CHECK(a.reached_mask == 63 && a.motion_budget_ms == 0);
    /* 到位 5 秒后在持位态出现 6 格（< 2°）微扰，不应误触发 ARM_MOTION_TIMEOUT。 */
    for (unsigned k = 0; k < 100; k++) {
        sim_advance(&s, 50);
        arm_heartbeat(&a);
        arm_tick(&a);
    }
    s.servo[0].position = (uint16_t)((s.servo[0].position + 6) % 4096);
    arm_heartbeat(&a);
    arm_tick(&a);
    CHECK(!a.fault && a.mode == ARM_ACTIVE);
    /* 2. 软件斜坡 rate_mdeg_s 高于硬件速度档 speed 时自动受硬件速度上限约束，长行程不超前脱节。 */
    setup(&a, &s, &c);
    c.joint[0].speed = 60;
    c.joint[0].rate_mdeg_s = 50000;
    CHECK(arm_stop(&a, true) == ARM_OK);
    CHECK(arm_apply_config(&a, &c) == ARM_OK);
    sim_init(&s, &c);
    s.now = 200;
    arm_tick(&a);
    CHECK(arm_enable(&a) == ARM_OK);
    CHECK(arm_set_targets(&a, (int32_t[6]){8000, 0, 0, 0, 0, 0}) == ARM_OK);
    for (unsigned k = 0; k < 60; k++) {
        sim_advance(&s, 50);
        arm_heartbeat(&a);
        arm_tick(&a);
        CHECK(!a.fault);
    }
    CHECK(a.reached_mask == 63);
    /* 3. 舵机设备报警优先报告 ARM_DEVICE_FAULT；无扭矩下清除故障应回到 ARM_READY 而非 ARM_HOLD。 */
    s.servo[2].error = 0x20;
    sim_advance(&s, 50);
    arm_heartbeat(&a);
    arm_tick(&a);
    CHECK(a.fault == ARM_DEVICE_FAULT && a.mode == ARM_FAULT);
    CHECK(arm_stop(&a, true) == ARM_OK);
    CHECK(arm_clear_fault(&a) == ARM_NOT_READY);
    s.servo[2].error = 0;
    CHECK(arm_clear_fault(&a) == ARM_OK);
    CHECK(a.mode == ARM_READY && !a.fault);
    /* 4. 接近整圈行程（range_span=4094）首尾相差 359.7°（圆周差仅 3 格）时绝不误判为到位。 */
    arm_default_config(&c);
    c.joint[0].range_start = 0;
    c.joint[0].range_span = 4094;
    c.joint[0].zero = 2048;
    c.joint[0].direction = 1;
    c.joint[0].min_mdeg = -179912;
    c.joint[0].max_mdeg = 179824;
    CHECK(arm_config_valid(&c));
    sim_init(&s, &c);
    s.now = 100;
    s.servo[0].position = 4094; /* 行程上端（+179.824°），与目标位置 1（-179.912°）圆周仅差 3 格 */
    arm_io_t io = sim_io(&s);
    arm_init(&a, &c, &io);
    arm_tick(&a);
    CHECK(arm_enable(&a) == ARM_OK);
    s.stall = true;
    CHECK(arm_set_targets(&a, (int32_t[6]){-179912, 0, 0, 0, 0, 0}) == ARM_OK);
    for (unsigned k = 0; k < 4; k++) {
        sim_advance(&s, 50);
        arm_heartbeat(&a);
        arm_tick(&a);
        CHECK(!a.fault);
    }
    CHECK(!(a.reached_mask & 1u));
}
int main(void) {
    test_coordinates();
    test_control();
    test_faults();
    test_protocol_bounds();
    test_bus();
    test_host();
    test_coordination_and_regressions();
    printf("PASS: %u assertions, protocol/bus/coordinates/control/faults/session tests\n", checks);
    return 0;
}
