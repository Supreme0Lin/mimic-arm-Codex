#include <stdio.h>
#include "joint_calibration.h"

/*
 * 计算一圈内的最短有符号位置差。
 * position、zero 的有效范围均为 0～4095。
 * 返回范围：-2048～2047；恰好半圈统一表示为 -2048。
 */
int32_t position_delta(uint16_t position, uint16_t zero)
{
    int32_t delta = (int32_t)position - (int32_t)zero;

    if (delta > 2047)
    {
        delta -= 4096;
    }
    else if (delta < -2048)
    {
        delta += 4096;
    }

    return delta;
}

/* 将有符号编码器计数换算为角度，一圈为 4096 个计数。 */
static float counts_to_degrees(int32_t counts)
{
    return (float)counts * 360.0f / 4096.0f;
}

bool position_to_angle(uint16_t position,
                              joint_calibration_t calibration,
                              float *out_angle)
{
    // 如果当前位置大于 4095，或者零位大于 4095，或者方向不合法，或者输出指针为空，则返回 false
    if (position > 4095 || calibration.zero > 4095 ||
        (calibration.direction != 1 && calibration.direction != -1) ||
        out_angle == NULL)
    {
        return false;
    }

    const int32_t delta = position_delta(position, calibration.zero);
    *out_angle = calibration.direction * counts_to_degrees(delta);
    return true;
}

// 它负责根据 ID 查找关节配置，把“先检查 ID、再访问数组”放在同一个函数里。
// 这样 main() 拿到有效配置后，就可以直接调用角度换算函数。
const joint_calibration_t *find_joint_config(
    const joint_calibration_t configs[],
    size_t config_count,
    unsigned id)
{
    /* TODO 1：检查 ID 是否在 1～config_count，越界时返回 NULL。 */
    if (id < 1 || id > config_count)
    {
        return NULL;
    }
    /* TODO 2：把有效 ID 换算成数组下标，返回对应元素的地址。 */
    return &configs[id - 1];
}

/**
 * @brief 检查目标角度是否在指定范围内
 *
 * @param target_deg    目标角度（单位：度）
 * @param min_deg       最小允许角度（单位：度）
 * @param max_deg       最大允许角度（单位：度）
 * @return true         如果目标角度在范围内
 * @return false        如果目标角度超出范围
 */
static bool joint_angle_in_range(float target_deg, float min_deg, float max_deg)
{
    return target_deg >= min_deg && target_deg <= max_deg;
}

/* 将已通过限位检查的目标角度换算为计数偏移。 */
/**
 * @brief 将目标角度转换为计数偏移
 *
 * @param target_deg    目标角度（单位：度）
 * @return int32_t      对应的计数偏移
 */
static int32_t angle_to_delta(float target_deg)
{
    // 将目标角度转换为对应的编码器计数（浮点数）
    const float counts = target_deg * 4096.0f / 360.0f;

    //如果计数为非负数，四舍五入；取最近的整数计数。恰好半格时，向远离零的方向取整。
    if (counts >= 0.0f)
    {
        return (int32_t)(counts + 0.5f);
    }

    return (int32_t)(counts - 0.5f);
}

/* 输入约定：零位在 0～4095，方向为 ±1，偏移不超过半圈。 */
/**
 * @brief 根据计数偏移和关节标定计算目标位置
 *
 * @param delta         计数偏移
 * @param calibration   关节标定信息
 * @return uint16_t     目标位置（0～4095）
 */
static uint16_t goal_from_delta(int32_t delta, joint_calibration_t calibration)
{
    int32_t goal = (int32_t)calibration.zero + calibration.direction * delta;

    /* TODO：goal 小于 0 时，加 4096。 */
    if (goal < 0)
    {
        goal += 4096;
    }

    /* TODO：goal 大于或等于 4096 时，减 4096。 */
    if (goal >= 4096)
    {
        goal -= 4096;
    }

    return (uint16_t)goal;
}

bool prepare_joint_goal(float target_deg,
                               float min_deg,
                               float max_deg,
                               joint_calibration_t calibration,
                               uint16_t *out_goal)
{
    if (out_goal == NULL || calibration.zero > 4095 ||
        (calibration.direction != 1 && calibration.direction != -1) ||
        !joint_angle_in_range(target_deg, -180.0f, 180.0f) ||
        !joint_angle_in_range(target_deg, min_deg, max_deg))
    {
        return false;
    }

    const int32_t delta = angle_to_delta(target_deg);
    const uint16_t candidate = goal_from_delta(delta, calibration);
    float actual_deg;

    if (!position_to_angle(candidate, calibration, &actual_deg) ||
        !joint_angle_in_range(actual_deg, min_deg, max_deg))
    {
        return false;
    }

    *out_goal = candidate;
    return true;
}

/**
 * @brief 根据采样的最小和最大角度以及余量，推导关节的允许角度区间
 *
 * @param sampled_min_deg   采样得到的最小角度（单位：度）
 * @param sampled_max_deg   采样得到的最大角度（单位：度）
 * @param margin_deg        允许的余量（单位：度）
 * @param out_limits        输出的关节角度区间
 * @return true             成功推导出关节角度区间
 * @return false            输入参数不合法或推导失败
 */
bool derive_joint_limits(float sampled_min_deg,
                                float sampled_max_deg,
                                float margin_deg,
                                joint_limits_t *out_limits)
{
    if (out_limits == NULL)
    {
        return false;
    }

    if (!(sampled_min_deg > -180.0f && sampled_min_deg < 0.0f) ||
        !(sampled_max_deg > 0.0f && sampled_max_deg < 180.0f) ||
        !(margin_deg >= 0.0f))
    {
        return false;
    }

    const float new_min = sampled_min_deg + margin_deg;
    const float new_max = sampled_max_deg - margin_deg;

    if (!(new_min < 0.0f && new_max > 0.0f))
    {
        return false;
    }

    out_limits->min_deg = new_min;
    out_limits->max_deg = new_max;
    return true;
}

bool joint_position_in_limits(uint16_t position,
                              joint_calibration_t calibration,
                              joint_limits_t limits)
{
    float current_deg;

    /* TODO 1：调用 position_to_angle()，用 &current_deg 接收角度。
       如果换算失败，立即返回 false。 */
    if(!position_to_angle(position, calibration, &current_deg)){
        return false;
    }

    /* TODO 2：调用 joint_angle_in_range()，传入 current_deg、
       limits.min_deg 和 limits.max_deg，直接返回检查结果。 */
    return joint_angle_in_range(current_deg, limits.min_deg, limits.max_deg);
}

bool joint_position_within_tolerance(uint16_t current_position,
                                     uint16_t goal_position,
                                     uint16_t tolerance_counts)
{
    /* TODO 1：当前位置或目标位置大于 4095 时，返回 false。 */
    if(current_position > 4095 || goal_position >4095){
        return false;
    }

    /* TODO 2：调用 position_delta(current_position, goal_position)
       计算有符号偏差。
       将 tolerance_counts 转成 int32_t，再判断偏差是否落在
       [-tolerance, +tolerance] 内，包含两个端点。 */
    int32_t delta = position_delta(current_position, goal_position);
    int32_t tolerance = (int32_t)tolerance_counts;

    return delta >= -tolerance && delta <= tolerance;
}
