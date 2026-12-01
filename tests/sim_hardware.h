#ifndef SIM_HARDWARE_H
#define SIM_HARDWARE_H
#include "host_protocol.h"
typedef struct {
    uint32_t now, updated[6];
    uint16_t goal[6], profile_speed[6];
    arm_feedback_t servo[6];
    unsigned writes, torque_writes, reads;
    uint8_t missing_mask;
    bool bad_mode, stall, write_fail, torque_fail, move_during_check;
} sim_hardware_t;
void sim_init(sim_hardware_t *, const arm_config_t *);
arm_io_t sim_io(sim_hardware_t *);
void sim_advance(sim_hardware_t *, uint32_t);
#endif
