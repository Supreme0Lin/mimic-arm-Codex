#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "sts_bus.h"
#include "joint_calibration.h"
#include <stddef.h>

/*
 * 阅读路线：配置与辅助函数 -> app_main() 的可选实验 -> 六个关节的持续采集。
 * 编码器一圈为 4096 格，原始位置为 0～4095；跨过 4095 后回到 0。
 * 下文的 position/goal 是编码器格数，deg 是角度，raw 是寄存器原始值。
 */
#define TEST_ECHO false /* 实验时切换：是否打开回声处理 */
#define NUM_SERVOS 6    /* 机械臂上的舵机数量 */

/*
 * 开关修改后需要重新编译。全部为 0 时，进入普通位置/角度/电压/温度轮询。
 * 各开关不会自动互斥：按原位保持 -> DRY RUN -> 腕部实验 -> 标定入口检查 -> 待机的顺序执行。
 * DRY RUN、腕部实验和待机分支结束时会 return，不再进入后面的 poll_servos()。
 * 原位保持会写目标并开启扭矩；即使同时打开后面的只读实验，它也会先执行。
 * 待机分支内 PRECHECK 优先；否则先判断 SEQUENCE，最后才判断单独的 GRIPPER 测试。
 */
#define RUN_TORQUE_TEST 0           /* 5 号原位保持实验；写入目标位置可能使能扭矩。 */
#define RUN_GOAL_DRY_RUN 0          /* 仅在本分支计算并验证目标，不发送运动指令。 */
#define RUN_WRIST_PRECHECK 0        /* 检查腕部状态并计算第一个目标，随后退出。 */
#define RUN_WRIST_MOVE_TEST 0       /* 通过检查后依次运动到 5°、0°；PRECHECK 优先。 */
#define RUN_MANUAL_CALIBRATION 0    /* 确认全部关节扭矩关闭，再持续记录手动采样范围。 */
#define RUN_STANDBY_PRECHECK 0      /* 只读六轴位置并检查待机目标。 */
#define RUN_STANDBY_GRIPPER_TEST 0  /* 六轴预检查通过后，仅执行 6 号夹爪待机测试。 */
#define RUN_STANDBY_SEQUENCE_TEST 1 /* 六轴预检查通过后，先确认 5 号腕部到位，再运行 6 号夹爪。 */

static const char *TAG = "Mimic";

/*
 * 腕部运动故障后的处理，只针对 ID 5。
 * 写操作未确认时仍回读：应答丢失不代表舵机一定没有执行关闭扭矩。
 * 回读也失败时只能报告状态未知，不能把函数返回理解为已确认关闭。
 */
static void wrist_disable_torque_on_fault(void)
{
    const sts_status_t write_st = sts_bus_set_torque(5, false);
    if (write_st != STS_OK)
    {
        ESP_LOGW(TAG, "WRIST FAULT: torque-off write not confirmed: %s",
                 sts_status_str(write_st));
    }

    uint8_t torque;
    const sts_status_t read_st =
        sts_bus_read(5, STS_ADDR_TORQUE_ENABLE, &torque, 1);

    if (read_st != STS_OK)
    {
        ESP_LOGE(TAG, "WRIST FAULT: torque state unknown: %s",
                 sts_status_str(read_st));
        return;
    }

    if (torque != 0)
    {
        ESP_LOGE(TAG, "WRIST FAULT: torque off not confirmed, torque=%u",
                 (unsigned)torque);
        return;
    }

    ESP_LOGW(TAG, "WRIST FAULT: torque off confirmed");
}

/* 腕部小角度运动实验的零位和正方向；实验限位在 app_main() 中单独生成。 */
static const joint_calibration_t wrist_config = {
    .zero = 990,
    .direction = 1};

/*
 * 六关节的实测行程配置，用于按完整行程显示角度和打印候选限位。
 * 行程可以跨编码器零点、超过半圈，因此用“起点 + 跨度”描述。
 * 此处不是腕部运动实验使用的窄限位，也不会自动写入舵机限位寄存器。
 */
typedef struct
{
    joint_calibration_t calibration;
    uint16_t range_start; // 沿编码器计数增加方向展开行程的起点，不一定是角度最小端
    uint16_t range_span;  // 从起点沿计数增加方向到另一端的格数，允许跨过 4095 -> 0
} joint_range_config_t;

/* 数组下标为 ID - 1；zero 是定义的关节零位，direction 决定角度正负。 */
static const joint_range_config_t joint_ranges[NUM_SERVOS] = {
    /* ID     zero              direction           range_start       range_span */
    /* 1 */ {{.zero = 4086, .direction = -1}, .range_start = 2726, .range_span = 2632},
    /* 2 */ {{.zero = 4075, .direction = 1}, .range_start = 2915, .range_span = 2404},
    /* 3 */ {{.zero = 356, .direction = 1}, .range_start = 3152, .range_span = 2201},
    /* 4 */ {{.zero = 4052, .direction = -1}, .range_start = 2939, .range_span = 2234},
    /* 5 */ {{.zero = 990, .direction = 1}, .range_start = 2164, .range_span = 3737},
    /* 6 */ {{.zero = 142, .direction = 1}, .range_start = 3962, .range_span = 1447},
};

/* 低位待机姿态，按舵机 ID 1～6 排列，单位为编码器格数。 */
static const uint16_t standby_positions[NUM_SERVOS] = {
    4044, 3475, 1129, 544, 1001, 146};

/*
 * 沿实测行程展开位置，再计算它相对零位的角度；失败时不写入 *out_deg。
 * 与 position_to_angle() 的最短半圈差不同，这里可表示超过 ±180° 的角度。
 * config 来自上面的配置表，要求零位/起点有效、跨度小于一圈、方向为 ±1。
 */
static bool joint_range_position_to_angle(uint16_t position,
                                          const joint_range_config_t *config,
                                          float *out_deg)
{
    if (config == NULL || out_deg == NULL || position > 4095)
    {
        return false;
    }

    /* 以行程起点作为临时原点，把跨零点的原始位置映射为 0～4095 的偏移。 */
    const int32_t position_offset =
        ((int32_t)position - config->range_start + 4096) % 4096;
    const int32_t zero_offset =
        ((int32_t)config->calibration.zero - config->range_start + 4096) % 4096;

    /* 当前位置和定义的零位都必须落在实测行程内，两个端点均包含。 */
    if (position_offset > config->range_span || zero_offset > config->range_span)
    {
        return false;
    }

    /* direction 只改变角度正负，不改变上面沿计数增加方向展开行程的方式。 */
    const int32_t signed_counts =
        (position_offset - zero_offset) * config->calibration.direction;
    *out_deg = (float)signed_counts * 360.0f / 4096.0f;
    return true;
}

/*
 * 只检查待机目标，不发送指令：起点和目标都须在实测行程内，角度差不超过 ±5°。
 * 角度差沿已展开的实测行程计算，不能直接用可能跨零点的原始位置相减。
 * 成功时将 target_pos 写入 *out_goal；失败时保留原输出。
 */
static bool prepare_joint_standby(uint8_t id,
                                  uint16_t current_pos,
                                  const joint_limits_t *wrist_limits,
                                  uint16_t *out_goal)
{
    if (id == 0 || id > NUM_SERVOS || out_goal == NULL)
    {
        return false;
    }

    const size_t index = (size_t)(id - 1);
    const joint_range_config_t *config = &joint_ranges[index];
    const uint16_t target_pos = standby_positions[index];
    float current_deg;
    float target_deg;

    if (!joint_range_position_to_angle(current_pos, config, &current_deg) ||
        !joint_range_position_to_angle(target_pos, config, &target_deg))
    {
        return false;
    }

    if (id == 5 &&
        (wrist_limits == NULL ||
         current_deg < wrist_limits->min_deg || current_deg > wrist_limits->max_deg ||
         target_deg < wrist_limits->min_deg || target_deg > wrist_limits->max_deg))
    {
        return false;
    }

    const float max_travel_deg = id == 5 ? 10.0f : 5.0f;
    const float travel_deg = target_deg - current_deg;
    if (travel_deg < -max_travel_deg || travel_deg > max_travel_deg)
    {
        return false;
    }

    *out_goal = target_pos;
    return true;
}

/*
 * 通用待机到位等待：从调用方给出的 start_us 起限时 3 秒，连续 3 次误差在 ±4 格内才成功。
 * 所有反馈都检查完整实测行程；feedback_limits 非 NULL 时，再检查额外的角度限位。
 * 读取失败、越限或超时均返回 false；本函数只读反馈，扭矩收尾由调用方负责。
 */
static bool wait_standby_position(uint8_t id,
                                  uint16_t goal,
                                  const joint_range_config_t *config,
                                  int64_t start_us,
                                  const joint_limits_t *feedback_limits)
{
    /* start_us 在发送目标前记录，因此 3 秒也包含写入和应答等待的时间。 */
    const int64_t deadline_us = start_us + 3000000;
    unsigned consecutive_samples = 0;

    while (esp_timer_get_time() < deadline_us)
    {
        uint16_t feedback_pos;
        const sts_status_t st = sts_bus_read_position(id, &feedback_pos);
        if (st != STS_OK)
        {
            ESP_LOGW(TAG, "STANDBY id=%u feedback read failed: %s",
                     (unsigned)id, sts_status_str(st));
            return false;
        }

        float feedback_deg;
        if (!joint_range_position_to_angle(feedback_pos, config, &feedback_deg))
        {
            ESP_LOGW(TAG, "STANDBY id=%u feedback outside range, pos=%u",
                     (unsigned)id, (unsigned)feedback_pos);
            return false;
        }

        /* 腕部额外使用小角度实验限位；夹爪传 NULL，只保留上面的完整行程检查。 */
        if (feedback_limits != NULL &&
            (feedback_deg < feedback_limits->min_deg ||
             feedback_deg > feedback_limits->max_deg))
        {
            ESP_LOGW(TAG, "STANDBY id=%u feedback exceeds test limits, angle=%.2f deg",
                     (unsigned)id, feedback_deg);
            return false;
        }

        /* 串口读取可能等待到期限之后，过期的反馈不计作到位样本。 */
        const int64_t now_us = esp_timer_get_time();
        if (now_us >= deadline_us)
        {
            break;
        }

        /* 任一次离开容差范围都会清零，避免把不连续的 3 次接近误判为稳定到位。 */
        if (joint_position_within_tolerance(feedback_pos, goal, 4))
        {
            if (++consecutive_samples == 3)
            {
                ESP_LOGI(TAG, "STANDBY reached: id=%u feedback=%u goal=%u elapsed=%lld ms",
                         (unsigned)id, (unsigned)feedback_pos, (unsigned)goal,
                         (long long)((now_us - start_us) / 1000));
                return true;
            }
        }
        else
        {
            consecutive_samples = 0;
        }

        /* 每次未完成的采样后让出 CPU；实际间隔还包含串口通信耗时。 */
        vTaskDelay(pdMS_TO_TICKS(50));
    }

    ESP_LOGW(TAG, "STANDBY id=%u arrival timeout, goal=%u",
             (unsigned)id, (unsigned)goal);
    return false;
}

/*
 * 6 号夹爪单次待机测试：检查起点、位置模式和速度单位后发送目标。
 * 起点已在目标 ±4 格内时直接返回，不改变扭矩。
 * 一旦尝试下发目标，无论写入/等待是否成功，最后都尝试关闭夹爪扭矩并回读。
 */
static void run_standby_gripper_test(void)
{
    const uint8_t id = 6;
    const joint_range_config_t *config = &joint_ranges[id - 1];
    uint16_t current_pos;
    uint16_t goal;

    sts_status_t st = sts_bus_read_position(id, &current_pos);
    if (st != STS_OK)
    {
        ESP_LOGW(TAG, "STANDBY id=6 start read failed: %s", sts_status_str(st));
        return;
    }

    if (!prepare_joint_standby(current_pos, standby_positions[id - 1],
                               config, &goal))
    {
        ESP_LOGW(TAG, "STANDBY id=6 start blocked, current=%u",
                 (unsigned)current_pos);
        return;
    }

    if (joint_position_within_tolerance(current_pos, goal, 4))
    {
        ESP_LOGI(TAG, "STANDBY id=6 already at target");
        return;
    }

    /* 0x21 的模式须为位置模式 0，0x12 的 bit 2 须符合本实验的速度单位配置。 */
    uint8_t mode = 0xFF;
    uint8_t phase = 0;

    st = sts_bus_read(id, 0x21, &mode, 1);
    if (st != STS_OK)
    {
        ESP_LOGW(TAG, "STANDBY id=6 mode read failed: %s", sts_status_str(st));
        return;
    }
    st = sts_bus_read(id, 0x12, &phase, 1);
    if (st != STS_OK)
    {
        ESP_LOGW(TAG, "STANDBY id=6 phase read failed: %s", sts_status_str(st));
        return;
    }

    if (mode != 0 || (phase & 0x04u) == 0u)
    {
        ESP_LOGW(TAG, "STANDBY id=6 blocked, mode=%u phase=0x%02X",
                 (unsigned)mode, (unsigned)phase);
        return;
    }

    /* 200 和 10 分别是速度、加速度寄存器原始值，不是直接填写的角度单位。 */
    const int64_t start_us = esp_timer_get_time();
    st = sts_bus_write_position_with_profile(id, goal, 200, 10);

    if (st == STS_OK)
    {
        /* 两种等待结果都执行相同的扭矩收尾，因此这里不使用返回值。 */
        (void)wait_standby_position(id, goal, config, start_us, NULL);
    }
    else
    {
        ESP_LOGW(TAG, "STANDBY id=6 goal write unconfirmed: %s", sts_status_str(st));
    }

    /* 写入应答未确认也要收尾，因为舵机仍有可能已经收到并执行目标。 */
    {
        const sts_status_t off_st = sts_bus_set_torque(id, false);
        if (off_st != STS_OK)
        {
            ESP_LOGW(TAG, "STANDBY id=6 torque-off write unconfirmed: %s",
                     sts_status_str(off_st));
        }

        uint8_t torque = 0xFF;
        const sts_status_t read_st =
            sts_bus_read(id, STS_ADDR_TORQUE_ENABLE, &torque, 1);

        if (read_st != STS_OK)
        {
            ESP_LOGE(TAG, "STANDBY id=6 torque state unknown: %s",
                     sts_status_str(read_st));
        }
        else if (torque != 0)
        {
            ESP_LOGE(TAG, "STANDBY id=6 torque still enabled, value=%u",
                     (unsigned)torque);
        }
        else
        {
            ESP_LOGI(TAG, "STANDBY id=6 torque off confirmed");
        }
    }
}

/*
 * 5 号腕部待机测试；app_main() 在实验限位生成成功后传入 limits。
 * 只有起点已在目标 ±4 格内，或下发后连续 3 次反馈到位，才返回 true 放行夹爪。
 * 若已尝试发送目标，写入未确认或等待失败时会尝试关闭腕部扭矩，再返回 false。
 * 成功路径不发送关闭腕部扭矩的指令；起点/模式检查失败则不发送运动目标。
 */
static bool run_standby_wrist_test(const joint_limits_t *limits)
{
    const uint8_t id = 5;

    const joint_range_config_t *config = &joint_ranges[id - 1];
    uint16_t current_pos;
    uint16_t goal;

    sts_status_t st = sts_bus_read_position(id, &current_pos);
    if (st != STS_OK)
    {
        ESP_LOGW(TAG, "STANDBY id=5 start read failed: %s", sts_status_str(st));
        return false;
    }

    if (!prepare_joint_standby(current_pos, standby_positions[id - 1],
                               config, &goal))
    {
        ESP_LOGW(TAG, "STANDBY id=5 start blocked, current=%u",
                 (unsigned)current_pos);
        return false;
    }

    /* 已满足位置条件时直接放行，不重复发送目标，也不进入后面的模式/单位检查。 */
    if (joint_position_within_tolerance(current_pos, goal, 4))
    {
        ESP_LOGI(TAG, "STANDBY id=5 already at target");
        return true;
    }

    uint8_t mode = 0xFF;
    uint8_t phase = 0;

    st = sts_bus_read(id, 0x21, &mode, 1);
    if (st != STS_OK)
    {
        ESP_LOGW(TAG, "STANDBY id=5 mode read failed: %s", sts_status_str(st));
        return false;
    }
    st = sts_bus_read(id, 0x12, &phase, 1);
    if (st != STS_OK)
    {
        ESP_LOGW(TAG, "STANDBY id=5 phase read failed: %s", sts_status_str(st));
        return false;
    }

    if (mode != 0 || (phase & 0x04u) == 0u)
    {
        ESP_LOGW(TAG, "STANDBY id=5 blocked, mode=%u phase=0x%02X",
                 (unsigned)mode, (unsigned)phase);
        return false;
    }

    const int64_t start_us = esp_timer_get_time();
    st = sts_bus_write_position_with_profile(id, goal, 200, 10);
    if (st != STS_OK)
    {
        ESP_LOGW(TAG, "STANDBY id=5 goal write unconfirmed: %s", sts_status_str(st));
        wrist_disable_torque_on_fault();
        return false;
    }

    /* limits 传入等待函数，恢复腕部 [-8.5°, 6.2°] 的额外反馈保护。 */
    if (!wait_standby_position(id, goal, config, start_us, limits))
    {
        wrist_disable_torque_on_fault();
        return false;
    }

    return true;
}

/* 手动标定的运行状态：以第一次有效采样为起点，累计位移并记录到过的两端。 */
typedef struct
{
    uint16_t previous_position; // 上一次采样的舵机位置
    int32_t offset_counts;      // 累计的偏移量（相对于初始位置的增量）
    int32_t min_offset_counts;  // 采样期间的最小偏移量
    int32_t max_offset_counts;  // 采样期间的最大偏移量
    uint16_t start_position;    // 初始采样位置（用于计算偏移量）
} joint_calibration_sample_t;

/*
 * 用相邻采样的最短位置差累加位移，避免 4095 -> 0 时产生约一圈的假跳变。
 * 前提：previous_position 已初始化，且相邻有效采样间真实位移小于半圈。
 * 累计值可超过一圈；若采样间隔内移动过大，就无法从两次位置判断真实方向。
 */
static bool update_calibration_sample(joint_calibration_sample_t *sample,
                                      uint16_t position)
{
    /* 无效输入不更新已有采样状态。 */
    if (sample == NULL || position > 4095)
    {
        return false;
    }
    /* 本次增量叠加到起点以来的累计位移，而不是直接使用原始位置差。 */
    int32_t delta = position_delta(position, sample->previous_position);
    sample->offset_counts += delta;
    sample->previous_position = position;
    /* 极值使用累计坐标，记录跨编码器零点后仍然连续的采样范围。 */
    if (sample->offset_counts < sample->min_offset_counts)
    {
        sample->min_offset_counts = sample->offset_counts;
    }
    if (sample->offset_counts > sample->max_offset_counts)
    {
        sample->max_offset_counts = sample->offset_counts;
    }
    return true;
}

/* 持续采集六个关节；限位指针为 NULL 时，腕部限位检查不通过。 */
static void poll_servos(const joint_limits_t *wrist_limits)
{
    sts_status_t st;

    /* 每个关节独立保存采样状态；第一次读到有效位置时才确定它的采样起点。 */
    joint_calibration_sample_t samples[NUM_SERVOS] = {0};
    bool sample_started[NUM_SERVOS] = {false};

    /* ---------- 7. 持续轮询：手动标定记录范围，否则显示状态 ---------- */
    while (1)
    {
        for (int id = 1; id <= NUM_SERVOS; id++)
        // /* 通信排查：暂时只读取 5 号舵机。 */
        // for (int id = 5; id <= 5; id++)
        {
            uint16_t pos = 0;

            /* t1 - t0 仅统计当前位置这一笔读取的耗时，不含后续其他寄存器读取。 */
            int64_t t0 = esp_timer_get_time();
            st = sts_bus_read_position((uint8_t)id, &pos);
            int64_t t1 = esp_timer_get_time();

            if (st == STS_OK)
            {
                if (RUN_MANUAL_CALIBRATION)
                {
                    if (pos <= 4095)
                    {
                        const size_t index = (size_t)(id - 1);
                        joint_calibration_sample_t *sample = &samples[index];

                        /* 首次有效位置同时作为 start 和 previous，第一次增量为 0。 */
                        const bool first_sample = !sample_started[index];
                        if (first_sample)
                        {
                            sample->start_position = pos;
                            sample->previous_position = pos;
                            sample_started[index] = true;
                        }

                        const int32_t previous_min = sample->min_offset_counts;
                        const int32_t previous_max = sample->max_offset_counts;

                        /* 只在首次采样或扩大已知范围时输出，避免静止时重复刷屏。 */
                        if (update_calibration_sample(sample, pos) &&
                            (first_sample ||
                             sample->min_offset_counts != previous_min ||
                             sample->max_offset_counts != previous_max))
                        {
                            /* 先在连续累计坐标中求中点，不能直接平均跨零点的原始值。 */
                            const int32_t midpoint_offset = sample->min_offset_counts +
                                                            (sample->max_offset_counts - sample->min_offset_counts) / 2;

                            /*
                             * 将中点还原为编码器位置；C 的负数取模仍可能为负，需补一圈。
                             * 这只是当前采样范围的中点，不会自动改写关节零位配置。
                             */
                            int32_t midpoint_position =
                                ((int32_t)sample->start_position + midpoint_offset) % 4096;
                            if (midpoint_position < 0)
                            {
                                midpoint_position += 4096;
                            }

                            ESP_LOGI(TAG,
                                     "CAL id=%d pos=%u offset=%ld min=%ld max=%ld midpoint_position=%ld",
                                     id, (unsigned)pos, (long)sample->offset_counts,
                                     (long)sample->min_offset_counts, (long)sample->max_offset_counts,
                                     (long)midpoint_position);
                        }
                    }

                    /* 标定模式只读位置并记录范围，跳过本关节后面的状态读取。 */
                    continue;
                }

                /* 普通轮询按完整实测行程换算角度，越出行程则报告位置而不输出角度。 */
                float angle_deg;
                const joint_range_config_t *config = &joint_ranges[id - 1];

                if (joint_range_position_to_angle(pos, config, &angle_deg))
                {
                    ESP_LOGI(TAG, "id %d -> position=%u, angle=%.2f deg (%lld us)",
                             id, (unsigned)pos, angle_deg, (long long)(t1 - t0));
                }
                else
                {
                    ESP_LOGW(TAG, "id %d -> position=%u, outside measured range",
                             id, (unsigned)pos);
                }

                /* 腕部另做窄限位/扭矩观察；这里只打印检查结果，不发送运动或停机指令。 */
                if (id == 5)
                {

                    const bool position_in_limits =
                        wrist_limits != NULL &&
                        joint_position_in_limits(pos, wrist_config, *wrist_limits);

                    ESP_LOGI(TAG, "id 5 -> start position: %s",
                             position_in_limits ? "in range" : "rejected");

                    uint8_t torque = 0;
                    sts_status_t torque_st = sts_bus_read(
                        5, STS_ADDR_TORQUE_ENABLE, &torque, 1);

                    if (torque_st == STS_OK)
                    {
                        ESP_LOGI(TAG, "id 5 -> torque=%u", (unsigned)torque);
                    }
                    else
                    {
                        ESP_LOGW(TAG, "id 5 -> torque read failed: %s",
                                 sts_status_str(torque_st));
                    }
                    const bool torque_enabled = torque_st == STS_OK && torque == 1;
                    const bool precheck_ok = position_in_limits && torque_enabled;

                    ESP_LOGI(TAG, "id 5 -> position/torque check: %s",
                             precheck_ok ? "passed" : "blocked");
                }
                uint8_t volt = 0, temp = 0;

                /* 只观察 6 号舵机的当前位置和目标位置 */
                if (id == 6)
                {
                    uint8_t goal_bytes[2];

                    sts_status_t goal_st = sts_bus_read(
                        (uint8_t)id, STS_ADDR_GOAL_POSITION, goal_bytes, 2);

                    if (goal_st == STS_OK)
                    {
                        uint16_t goal = sts_le_to_u16(goal_bytes);

                        ESP_LOGI(TAG, "id %d -> present=%u, goal=%u",
                                 id, (unsigned)pos, (unsigned)goal);
                    }
                    else
                    {
                        ESP_LOGW(TAG, "id %d -> read goal failed: %s",
                                 id, sts_status_str(goal_st));
                    }
                }

                /* 电压原始值以 0.1 V 为单位，用整数除法和余数打印一位小数。 */
                st = sts_bus_read((uint8_t)id, STS_ADDR_PRESENT_VOLTAGE, &volt, 1);
                if (st == STS_OK)
                {
                    ESP_LOGI(TAG, "id %d -> voltage %u.%uV", id, volt / 10, volt % 10);
                }
                else
                {
                    ESP_LOGW(TAG, "id %d -> read voltage failed: %s", id, sts_status_str(st));
                }

                st = sts_bus_read((uint8_t)id, STS_ADDR_PRESENT_TEMP, &temp, 1);
                if (st == STS_OK)
                {
                    ESP_LOGI(TAG, "id %d -> temperature %uC", id, temp);
                }
                else
                {
                    ESP_LOGW(TAG, "id %d -> read temperature failed: %s", id, sts_status_str(st));
                }
            }
            else
            {
                ESP_LOGW(TAG, "id %d -> %s (%lld us)",
                         id, sts_status_str(st), (long long)(t1 - t0));
            }
        }
        ESP_LOGI(TAG, "----");
        /* 一轮读完后再等待 1 秒；实际轮询周期还要加上所有通信和日志耗时。 */
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

void app_main(void)
{
    /* ---------- 1. 初始化总线，生成腕部小角度实验限位 ---------- */
    const sts_bus_config_t cfg = {
        .uart_num = UART_NUM_1,
        .tx_pin = 17,
        .rx_pin = 18,
        .baud_rate = 1000000,
        .timeout_ms = 20,
        .echo = TEST_ECHO};

    sts_status_t st = sts_bus_init(&cfg); /* 只调用一次，结果存起来 */
    if (st != STS_OK)
    {
        ESP_LOGE(TAG, "sts_bus_init failed: %s", sts_status_str(st));
        return;
    }

    /*
     * 腕部小角度实验：实测 [-11.5°, 9.2°]，两端各向内留 3°，得到 [-8.5°, 6.2°]。
     * 这组限位用于腕部实验和轮询中的腕部检查，与 joint_ranges 的完整行程分开。
     * limits_ready 为 false 时，不能使用 wrist_limits 中的输出值。
     */
    joint_limits_t wrist_limits;

    const bool limits_ready = derive_joint_limits(
        -11.5f,
        9.2f,
        3.0f,
        &wrist_limits);

#if RUN_TORQUE_TEST

    /* ---------- 2. 可选：给 5 号腕部写入原位保持目标，再开启扭矩 ---------- */
    const uint8_t test_id = 5;
    uint8_t torque_value = 0xFF;

    st = sts_bus_read(test_id, STS_ADDR_TORQUE_ENABLE,
                      &torque_value, 1);
    if (st != STS_OK)
    {
        ESP_LOGE(TAG, "id %u -> read torque failed: %s",
                 (unsigned)test_id, sts_status_str(st));
        return;
    }
    ESP_LOGI(TAG, "id %u -> torque register = %u",
             (unsigned)test_id, (unsigned)torque_value);

    /* 确认扭矩关闭后，才进行本次目标位置实验 */
    if (torque_value != 0)
    {
        ESP_LOGE(TAG, "torque is not off, stop test");
        return;
    }

    /* ① 保存当前位置快照；目标回读一致不代表此后的实际姿态没有变化。 */
    uint16_t hold_pos;
    st = sts_bus_read_position(test_id, &hold_pos);
    if (st != STS_OK)
    {
        ESP_LOGE(TAG, "read present failed: %s", sts_status_str(st));
        return;
    }

    /* ② 先验证快照的限位和舵机工作配置，再将它写成保持目标。 */
    if (!limits_ready ||
        !joint_position_in_limits(hold_pos, wrist_config, wrist_limits))
    {
        ESP_LOGW(TAG, "WRIST HOLD: start position rejected, position=%u",
                 (unsigned)hold_pos);
        return;
    }

    /* 0x21 是工作模式；本实验只接受位置模式 0。 */
    uint8_t hold_mode = 0xFF;
    st = sts_bus_read(test_id, 0x21, &hold_mode, 1);
    if (st != STS_OK || hold_mode != 0)
    {
        ESP_LOGW(TAG, "WRIST HOLD: mode check failed, status=%s, mode=%u",
                 sts_status_str(st), (unsigned)hold_mode);
        return;
    }

    /* 0x12 配置字节的 bit 2 对应本实验要求的速度单位；避免误解速度原始值。 */
    uint8_t hold_phase = 0;
    st = sts_bus_read(test_id, 0x12, &hold_phase, 1);
    if (st != STS_OK || (hold_phase & 0x04u) == 0u)
    {
        ESP_LOGW(TAG, "WRIST HOLD: speed unit check failed, status=%s, phase=0x%02X",
                 sts_status_str(st), (unsigned)hold_phase);
        return;
    }

    /* 同一次写入目标位置、速度原始值 200 和加速度原始值 10。 */
    st = sts_bus_write_position_with_profile(test_id, hold_pos, 200, 10);

    if (st != STS_OK)
    {
        ESP_LOGE(TAG, "write goal failed: %s", sts_status_str(st));
        return;
    }

    /* ③ 回读目标寄存器并比较；这里只验证目标值，不代表舵机已经到位。 */
    uint8_t goal_check[2];
    st = sts_bus_read(test_id, STS_ADDR_GOAL_POSITION, goal_check, 2);
    if (st != STS_OK)
    {
        ESP_LOGE(TAG, "read goal failed: %s", sts_status_str(st));
        return;
    }

    uint16_t goal_after = sts_le_to_u16(goal_check);

    ESP_LOGI(TAG, "id %u -> captured present=%u, goal readback=%u",
             (unsigned)test_id,
             (unsigned)hold_pos,
             (unsigned)goal_after);

    if (goal_after != hold_pos)
    {
        ESP_LOGE(TAG, "goal verification failed");
        return;
    }

    /* 目标回读一致后，显式请求使能扭矩，随后回读确认。 */
    st = sts_bus_set_torque(test_id, true);
    if (st != STS_OK)
    {
        ESP_LOGE(TAG, "torque on failed: %s", sts_status_str(st));
        return;
    }

    /* 回读，确认开启状态 */
    st = sts_bus_read(test_id, STS_ADDR_TORQUE_ENABLE,
                      &torque_value, 1);
    if (st != STS_OK)
    {
        ESP_LOGE(TAG, "read torque failed: %s", sts_status_str(st));
        return;
    }

    ESP_LOGI(TAG, "id %u -> torque after enable = %u",
             (unsigned)test_id, (unsigned)torque_value);

    if (torque_value != 1)
    {
        ESP_LOGE(TAG, "torque enable verification failed");
        return;
    }

#endif

#if RUN_GOAL_DRY_RUN

    /* ---------- 3. 可选：只验证角度到目标位置的计算 ---------- */
    /* 生成失败时结束本轮实验，不使用无效限位。 */
    if (!limits_ready)
    {
        ESP_LOGE(TAG, "DRY RUN: measured limits rejected");
        return;
    }

    ESP_LOGI(TAG, "DRY RUN: limits=[%.1f, %.1f] deg",
             wrist_limits.min_deg,
             wrist_limits.max_deg);

    const float targets[] = {5.0f, -5.0f, 7.0f};
    uint16_t dry_run_goal = wrist_config.zero;

    for (size_t i = 0;
         i < sizeof targets / sizeof targets[0];
         i++)
    {
        /* 保存调用前的值，用来检查拒绝时是否保持不变。 */
        const uint16_t previous_goal = dry_run_goal;

        /* 同时检查请求角度和取整后的实际角度是否越限，拒绝时保留原输出。 */
        const bool ready = prepare_joint_goal(
            targets[i],
            wrist_limits.min_deg,
            wrist_limits.max_deg,
            wrist_config,
            &dry_run_goal);

        if (ready)
        {
            ESP_LOGI(TAG,
                     "DRY RUN: target=%.1f deg accepted, goal=%u",
                     targets[i], (unsigned)dry_run_goal);
        }
        else if (dry_run_goal == previous_goal)
        {
            ESP_LOGI(TAG,
                     "DRY RUN: target=%.1f deg rejected, goal unchanged=%u",
                     targets[i], (unsigned)dry_run_goal);
        }
        else
        {
            ESP_LOGE(TAG,
                     "DRY RUN: rejected target changed goal unexpectedly");
        }
    }

    /* 本分支只做计算，结束后不进入腕部实验、手动标定或舵机轮询。 */
    return;
#endif

    /* ---------- 4. 可选：腕部预检查，或执行 5° -> 0° 的往返实验 ---------- */
    if (RUN_WRIST_PRECHECK || RUN_WRIST_MOVE_TEST)
    {
        if (!limits_ready)
        {
            ESP_LOGW(TAG, "WRIST PRECHECK: blocked, limits unavailable");
            return;
        }

        /* 起点必须有效且在窄限位内；每段到位后会用反馈更新它。 */
        uint16_t current_pos;
        st = sts_bus_read_position(5, &current_pos);
        if (st != STS_OK)
        {
            ESP_LOGW(TAG, "WRIST PRECHECK: position read failed: %s",
                     sts_status_str(st));
            return;
        }

        if (!joint_position_in_limits(current_pos, wrist_config, wrist_limits))
        {
            ESP_LOGW(TAG, "WRIST PRECHECK: blocked, position=%u",
                     (unsigned)current_pos);
            return;
        }

        /* 再读一次实际工作模式，不以先前保持实验的检查结果代替此处检查。 */
        uint8_t operating_mode;
        st = sts_bus_read(5, 0x21, &operating_mode, 1);
        if (st != STS_OK)
        {
            ESP_LOGW(TAG, "WRIST PRECHECK: mode read failed: %s",
                     sts_status_str(st));
            return;
        }

        ESP_LOGI(TAG, "WRIST PRECHECK: operating mode=%u",
                 (unsigned)operating_mode);

        if (operating_mode != 0)
        {
            ESP_LOGW(TAG, "WRIST PRECHECK: blocked, operating mode=%u",
                     (unsigned)operating_mode);
            return;
        }

        /*
         * 从 0x29 连读 7 字节：加速度(1) + 目标位置(2) + 时间(2) + 速度(2)。
         * 多字节字段为小端序；这里只记录现有参数，发目标时会写入本轮参数。
         */
        uint8_t motion_params[7];
        st = sts_bus_read(5, 0x29, motion_params, sizeof motion_params);
        if (st != STS_OK)
        {
            ESP_LOGW(TAG, "WRIST PRECHECK: motion parameter read failed: %s",
                     sts_status_str(st));
            return;
        }

        const uint8_t acceleration_raw = motion_params[0];
        const uint16_t speed_raw = sts_le_to_u16(&motion_params[5]);

        ESP_LOGI(TAG, "WRIST PRECHECK: acceleration_raw=%u, speed_raw=%u",
                 (unsigned)acceleration_raw, (unsigned)speed_raw);
        /* 保存速度单位配置，下面发送每段目标之前会核对 bit 2。 */
        uint8_t phase_raw;
        st = sts_bus_read(5, 0x12, &phase_raw, 1);
        if (st != STS_OK)
        {
            ESP_LOGW(TAG, "WRIST PRECHECK: phase read failed: %s",
                     sts_status_str(st));
            return;
        }

        ESP_LOGI(TAG, "WRIST PRECHECK: phase_raw=0x%02X",
                 (unsigned)phase_raw);

        /* 移动实验要求扭矩已经开启；本分支不会替代原位保持流程自动上扭矩。 */
        uint8_t current_torque;
        st = sts_bus_read(5, STS_ADDR_TORQUE_ENABLE, &current_torque, 1);
        if (st != STS_OK)
        {
            ESP_LOGW(TAG, "WRIST PRECHECK: torque read failed: %s",
                     sts_status_str(st));
            return;
        }

        if (current_torque != 1)
        {
            ESP_LOGW(TAG, "WRIST PRECHECK: blocked, torque=%u",
                     (unsigned)current_torque);
            return;
        }
        /* 第一段去 5°，确认到位后第二段回 0°；每段都独立检查步幅和超时。 */
        const float targets[] = {5.0f, 0.0f};

        for (size_t i = 0; i < sizeof targets / sizeof targets[0]; i++)
        {
            uint16_t goal;
            if (!prepare_joint_goal(targets[i], wrist_limits.min_deg,
                                    wrist_limits.max_deg, wrist_config, &goal))
            {
                ESP_LOGW(TAG, "WRIST PRECHECK: target=%.1f deg rejected",
                         targets[i]);
                return;
            }

            ESP_LOGI(TAG, "WRIST PRECHECK: target=%.1f deg, goal=%u",
                     targets[i], (unsigned)goal);

            /* PRECHECK 优先：仅检查到第一个目标，随后退出，不发送本分支目标。 */
            if (RUN_WRIST_PRECHECK)
            {
                return;
            }

            /*
             * 这里的符号是编码器计数方向；当前 wrist_config.direction 为 +1。
             * 第一段只接受 +5～+80 格，返回段只接受 -80～-5 格。
             * 这限制的是每段起点到目标的位移，与下面的到位容差 ±4 格不同。
             */
            const int32_t step_counts = position_delta(goal, current_pos);
            const bool step_ok = i == 0
                                     ? (step_counts >= 5 && step_counts <= 80)
                                     : (step_counts >= -80 && step_counts <= -5);

            if ((phase_raw & 0x04u) == 0u || !step_ok)
            {
                ESP_LOGW(TAG, "WRIST MOVE: blocked, current=%u, goal=%u, step=%ld",
                         (unsigned)current_pos, (unsigned)goal, (long)step_counts);
                return;
            }

            ESP_LOGI(TAG, "WRIST MOVE: start=%u, goal=%u",
                     (unsigned)current_pos, (unsigned)goal);

            /* 在发送前开始计时，因此 3 秒期限包含目标写入及应答等待时间。 */
            const int64_t move_start_us = esp_timer_get_time();
            st = sts_bus_write_position_with_profile(5, goal, 200, 10);
            if (st != STS_OK)
            {
                ESP_LOGW(TAG, "WRIST MOVE: goal write not confirmed: %s",
                         sts_status_str(st));
                wrist_disable_torque_on_fault();
                return;
            }

            ESP_LOGI(TAG, "WRIST MOVE: goal write acknowledged, goal=%u",
                     (unsigned)goal);

            /* esp_timer_get_time() 的单位为微秒；3000000 us = 3 s。 */
            const int64_t deadline_us = move_start_us + 3000000;
            const uint16_t tolerance_counts = 4;
            const unsigned required_samples = 3;
            unsigned consecutive_samples = 0;

            /* 写入应答只表示命令已被确认，必须通过位置反馈单独判断到位。 */
            bool reached = false;

            while (esp_timer_get_time() < deadline_us)
            {
                uint16_t feedback_pos;
                st = sts_bus_read_position(5, &feedback_pos);
                if (st != STS_OK)
                {
                    ESP_LOGW(TAG, "WRIST MOVE: feedback read failed: %s",
                             sts_status_str(st));
                    wrist_disable_torque_on_fault();

                    return;
                }

                /* 反馈非法或超限时，尝试关闭 5 号扭矩并结束试验；关闭结果以回读为准。 */
                if (!joint_position_in_limits(feedback_pos, wrist_config,
                                              wrist_limits))
                {
                    ESP_LOGW(TAG, "WRIST MOVE: feedback invalid or out of limits, position=%u",
                             (unsigned)feedback_pos);
                    wrist_disable_torque_on_fault();
                    return;
                }

                /* 串口读取本身会等待；读取返回后再次检查，过期样本不计作到位。 */
                if (esp_timer_get_time() >= deadline_us)
                {
                    break;
                }

                /* 连续 3 次进入 ±4 格才到位；任一次偏离都重新开始计数。 */
                if (joint_position_within_tolerance(feedback_pos, goal,
                                                    tolerance_counts))
                {
                    consecutive_samples++;
                    if (consecutive_samples == required_samples)
                    {
                        const long long elapsed_ms =
                            (long long)((esp_timer_get_time() - move_start_us) / 1000);
                        ESP_LOGI(TAG, "WRIST MOVE: reached, feedback=%u, goal=%u, elapsed=%lld ms",
                                 (unsigned)feedback_pos, (unsigned)goal, elapsed_ms);
                        /* 下一段步幅以本次实际到位反馈为起点，不直接假定等于 goal。 */
                        current_pos = feedback_pos;
                        reached = true;
                        break;
                    }
                }
                else
                {
                    consecutive_samples = 0;
                }

                /* 给其他任务运行机会；采样间隔还包含本次串口读操作的耗时。 */
                vTaskDelay(pdMS_TO_TICKS(50));
            }

            /* while 因超时结束时也必须走故障处理，不能继续发送返回段目标。 */
            if (!reached)
            {
                ESP_LOGW(TAG, "WRIST MOVE: arrival timeout, goal=%u",
                         (unsigned)goal);
                wrist_disable_torque_on_fault();
                return;
            }
        }

        return;
    }
    /* ---------- 5. 可选：手动标定入口，只检查扭矩，不主动关闭它 ---------- */
    if (RUN_MANUAL_CALIBRATION)
    {
        for (uint8_t id = 1; id <= NUM_SERVOS; ++id)
        {
            uint8_t torque = 0xFF;
            st = sts_bus_read(id, STS_ADDR_TORQUE_ENABLE, &torque, 1);
            if (st != STS_OK || torque != 0)
            {
                ESP_LOGW(TAG, "CAL blocked: id=%u torque=%u status=%s",
                         (unsigned)id, (unsigned)torque, sts_status_str(st));
                return;
            }
        }

        ESP_LOGI(TAG, "CAL ready: ids 1-6 torque=0");
    }

    /* ---------- 6. 打印完整实测行程及向内留 3° 后的候选限位 ---------- */
    for (size_t i = 0; i < NUM_SERVOS; ++i)
    {
        const joint_range_config_t *config = &joint_ranges[i];
        /* 终点可能跨编码器零点，用取模还原为原始的 0～4095 位置。 */
        const uint16_t range_end =
            (uint16_t)((config->range_start + config->range_span) % 4096);

        float start_deg;
        float end_deg;
        if (!joint_range_position_to_angle(config->range_start, config, &start_deg) ||
            !joint_range_position_to_angle(range_end, config, &end_deg))
        {
            ESP_LOGW(TAG, "LIMIT id=%u: measured endpoint invalid", (unsigned)(i + 1));
            continue;
        }

        /* direction 为 -1 时角度顺序会反转，因此按换算结果选真正的大小端。 */
        const float measured_min = start_deg < end_deg ? start_deg : end_deg;
        const float measured_max = start_deg < end_deg ? end_deg : start_deg;
        /* 候选限位仅输出供核对，没有在此校验、保存或用于运动控制。 */
        const float candidate_min = measured_min + 3.0f;
        const float candidate_max = measured_max - 3.0f;

        ESP_LOGI(TAG, "LIMIT id=%u measured=[%.2f, %.2f] deg, candidate=[%.2f, %.2f] deg",
                 (unsigned)(i + 1), measured_min, measured_max,
                 candidate_min, candidate_max);
    }

    /*
     * 可选待机流程：先逐一核对六轴起点和目标，再决定是否发送运动指令。
     * 当前动作分支只向 5、6 号发送待机目标，1～4 号仅参加预检查。
     */
    if (RUN_STANDBY_PRECHECK || RUN_STANDBY_GRIPPER_TEST || RUN_STANDBY_SEQUENCE_TEST)
    {
        for (uint8_t id = 1; id <= NUM_SERVOS; ++id)
        {
            const size_t index = (size_t)(id - 1);
            uint16_t current_pos;
            uint16_t goal;

            st = sts_bus_read_position(id, &current_pos);
            if (st != STS_OK)
            {
                ESP_LOGW(TAG, "STANDBY blocked: id=%u read failed: %s",
                         (unsigned)id, sts_status_str(st));
                return;
            }

            if (!prepare_joint_standby(current_pos, standby_positions[index],
                                       &joint_ranges[index], &goal))
            {
                ESP_LOGW(TAG, "STANDBY blocked: id=%u current=%u target=%u",
                         (unsigned)id, (unsigned)current_pos,
                         (unsigned)standby_positions[index]);
                return;
            }

            ESP_LOGI(TAG, "STANDBY id=%u current=%u goal=%u",
                     (unsigned)id, (unsigned)current_pos, (unsigned)goal);
        }

        ESP_LOGI(TAG, "STANDBY precheck passed");
        /* 只读预检查优先；打开它时，即使运动宏也为 1，下面的动作仍全部跳过。 */
        if (!RUN_STANDBY_PRECHECK)
        {
            if (RUN_STANDBY_SEQUENCE_TEST)
            {
                /* 限位生成失败或腕部测试失败时短路，不向 6 号发送后续待机目标。 */
                if (limits_ready && run_standby_wrist_test(&wrist_limits))
                {
                    run_standby_gripper_test();
                }
                else
                {
                    ESP_LOGW(TAG, "STANDBY sequence stopped at id=5");
                }
            }
            else if (RUN_STANDBY_GRIPPER_TEST)
            {
                /* 未选择联动时，才运行独立夹爪测试。 */
                run_standby_gripper_test();
            }
        }
        /* 本次待机流程到此结束，不再进入下面的持续轮询。 */
        return;
    }

    /* 限位生成失败时传 NULL；轮询仍继续，但腕部限位检查结果记为不通过。 */
    poll_servos(limits_ready ? &wrist_limits : NULL);
}
