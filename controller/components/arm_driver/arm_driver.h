#ifndef ARM_DRIVER_H
#define ARM_DRIVER_H
#include "sts_bus.h"
#define ARM_JOINTS 6
#define ARM_POLL_MS 50u
#define ARM_FRESH_MS 200u
#define ARM_CONFIG_WIRE_SIZE 170u
#define ARM_STATE_WIRE_SIZE 142u
/* 对外统一使用毫度（1 度=1000），夹爪也是标定坐标角度；host 可自行映射开合百分比。 */
typedef struct {
    uint8_t id;
    int8_t direction;
    uint16_t zero, range_start, range_span;
    int32_t min_mdeg, max_mdeg;
    uint16_t speed;
    uint8_t acceleration, max_temp, min_voltage, max_voltage;
    uint32_t rate_mdeg_s;
} arm_joint_config_t;
typedef struct {
    uint16_t heartbeat_ms;
    arm_joint_config_t joint[ARM_JOINTS];
} arm_config_t;
typedef struct {
    uint16_t position;
    int16_t speed, load;
    uint8_t voltage, temperature, torque, error, phase;
} arm_feedback_t;
typedef struct {
    void *context;
    sts_status_t (*read)(void *, uint8_t, arm_feedback_t *);
    sts_status_t (*check_mode)(void *, uint8_t);
    sts_status_t (*profiles)(void *, const sts_profile_t *, size_t);
    sts_status_t (*torque)(void *, uint8_t, bool);
    uint32_t (*now_ms)(void *);
} arm_io_t;
typedef enum {
    ARM_OK = 0,
    ARM_INVALID,
    ARM_BAD_STATE,
    ARM_RANGE,
    ARM_IO,
    ARM_FAULTED,
    ARM_SEQUENCE,
    ARM_CONFIG,
    ARM_NOT_READY,
    ARM_BUSY
} arm_result_t;
typedef enum { ARM_DISABLED = 0, ARM_READY, ARM_ACTIVE, ARM_HOLD, ARM_FAULT } arm_mode_t;
typedef enum {
    ARM_NO_FAULT = 0,
    ARM_COMM_FAULT,
    ARM_LIMIT_FAULT,
    ARM_DEVICE_FAULT,
    ARM_HEARTBEAT_FAULT,
    ARM_MOTION_TIMEOUT,
    ARM_TORQUE_FAULT,
    ARM_BOOT_TORQUE,
    ARM_CONFIG_FAULT
} arm_fault_t;
typedef struct {
    arm_config_t config;
    arm_io_t io;
    arm_feedback_t feedback[6];
    uint32_t tracking_since[6];
    uint32_t last_poll_ms;
    bool has_polled;
    uint32_t sampled_ms[6], last_host_ms, last_step_ms, motion_start_ms, motion_budget_ms;
    int32_t angle[6], desired[6], commanded[6];
    uint8_t online_mask, observed_mask, reached_mask, hold_sent_mask, stable[6];
    arm_mode_t mode;
    arm_fault_t fault;
    uint16_t overruns;
    bool initialized;
} arm_driver_t;
void arm_default_config(arm_config_t *);
bool arm_config_valid(const arm_config_t *);
bool arm_position_to_angle(uint16_t, const arm_joint_config_t *, int32_t *);
bool arm_angle_to_position(int32_t, const arm_joint_config_t *, uint16_t *);
void arm_init(arm_driver_t *, const arm_config_t *, const arm_io_t *);
void arm_tick(arm_driver_t *);
arm_result_t arm_enable(arm_driver_t *);
arm_result_t arm_set_targets(arm_driver_t *, const int32_t targets[6]);
arm_result_t arm_stop(arm_driver_t *, bool release);
arm_result_t arm_clear_fault(arm_driver_t *);
arm_result_t arm_apply_config(arm_driver_t *, const arm_config_t *);
bool arm_can_configure(const arm_driver_t *);
void arm_heartbeat(arm_driver_t *);
void arm_encode_config(const arm_config_t *, uint8_t out[ARM_CONFIG_WIRE_SIZE]);
bool arm_decode_config(const uint8_t *, size_t, arm_config_t *);
void arm_encode_state(const arm_driver_t *, uint8_t out[ARM_STATE_WIRE_SIZE]);
const char *arm_result_str(arm_result_t);
#endif
