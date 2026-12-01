#define _POSIX_C_SOURCE 200809L
#include "sim_hardware.h"
#include <errno.h>
#include <stdio.h>
#include <sys/select.h>
#include <time.h>
#include <unistd.h>
static uint64_t millis(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000 + (uint64_t)t.tv_nsec / 1000000;
}
static bool save(void *c, const uint8_t *p, size_t n) {
    (void)c;
    (void)p;
    return n == ARM_CONFIG_WIRE_SIZE;
}
int main(void) {
    arm_config_t config;
    arm_default_config(&config);
    sim_hardware_t sim;
    sim_init(&sim, &config);
    arm_driver_t arm;
    arm_io_t io = sim_io(&sim);
    arm_init(&arm, &config, &io);
    hp_server_t server;
    hp_server_init(&server, &arm, save, NULL);
    hp_parser_t parser = {0};
    hp_frame_t frame;
    uint8_t out[HP_MAX_FRAME];
    uint64_t previous = millis();
    uint32_t last = 0, last_rx = 0;
    arm_tick(&arm);
    for (;;) {
        uint64_t t = millis();
        if (t > previous) {
            sim_advance(&sim, (uint32_t)(t - previous));
            previous = t;
        }
        if (sim.now - last >= ARM_POLL_MS) {
            last = sim.now;
            arm_tick(&arm);
        }
        fd_set rd;
        FD_ZERO(&rd);
        FD_SET(STDIN_FILENO, &rd);
        struct timeval tv = {0, 1000};
        int ready = select(STDIN_FILENO + 1, &rd, NULL, NULL, &tv);
        if (ready < 0) {
            if (errno == EINTR)
                continue;
            return 1;
        }
        if (!ready) {
            if (parser.length && sim.now - last_rx > 200)
                parser.length = 0;
            continue;
        }
        if (parser.length && sim.now - last_rx > 200)
            parser.length = 0;
        uint8_t input[256];
        ssize_t n = read(STDIN_FILENO, input, sizeof input);
        if (n <= 0)
            return n == 0 ? 0 : 1;
        last_rx = sim.now;
        for (ssize_t i = 0; i < n; i++)
            if (hp_feed(&parser, input[i], &frame)) {
                size_t len = hp_server_handle(&server, &frame, out, sizeof out), sent = 0;
                while (sent < len) {
                    ssize_t w = write(STDOUT_FILENO, out + sent, len - sent);
                    if (w <= 0)
                        return 1;
                    sent += (size_t)w;
                }
            }
    }
}
