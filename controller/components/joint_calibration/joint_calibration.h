#ifndef JOINT_CALIBRATION_H
#define JOINT_CALIBRATION_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* 关节标定信息结构体，包含零位和方向 */
typedef struct
{
    uint16_t zero;
    int direction;
} joint_calibration_t;

/* 关节允许角度区间，单位为度。 */
typedef struct
{
    float min_deg;
    float max_deg;
} joint_limits_t;

/* position 和 zero 均须在 0～4095 范围内。 */
/**
 * @param position      当前关节位置，范围 0～4095
 * @param zero          零位，范围 0～4095
 * @return              最短有符号位置差，范围 -2048～2047，恰好半圈统一表示为 -2048
 */
int32_t position_delta(uint16_t position, uint16_t zero);

/* 将关节位置转换为角度，返回是否成功。 */
/**
 * @param position      当前关节位置，范围 0～4095
 * @param calibration   关节标定信息
 * @param out_angle     输出角度指针，单位为度
 * @return              是否成功转换
 */
bool position_to_angle(uint16_t position,
                       joint_calibration_t calibration,
                       float *out_angle);

/* 根据关节 ID 查找对应的标定配置，ID 从 1 开始。越界时返回 NULL。 */
/**
 * @param configs       关节标定配置数组
 * @param config_count  配置数组长度
 * @param id            关节 ID，从 1 开始
 * @return              对应的标定配置指针，越界时返回 NULL
 */
const joint_calibration_t *find_joint_config(
    const joint_calibration_t configs[],
    size_t config_count,
    unsigned id);

/**
 * @brief 根据目标角度和关节标定信息准备关节目标位置
 *
 * @param target_deg    目标角度（单位：度）
 * @param min_deg       最小允许角度（单位：度）
 * @param max_deg       最大允许角度（单位：度）
 * @param calibration   关节标定信息
 * @param out_goal      输出的目标位置指针
 * @return true         如果目标角度在范围内并成功计算目标位置
 * @return false        如果输入无效或目标角度超出范围
 */
/* 检查目标角度并生成编码器位置。失败时保留 *out_goal 的原值。 */
bool prepare_joint_goal(float target_deg,
                        float min_deg,
                        float max_deg,
                        joint_calibration_t calibration,
                        uint16_t *out_goal);

/**
 * @brief 根据采样范围和余量生成关节限位
 * @param sampled_min_deg 采样的最小角度（单位：度）
 * @param sampled_max_deg 采样的最大角度（单位：度）
 * @param margin_deg      余量（单位：度），用于向内收缩
 * @param out_limits      输出的关节限位指针
 * @return true          如果成功生成限位
 * @return false         如果输入无效或生成失败，保留原输出值
 * 根据采样范围向内收缩生成限位。
 * 要求零位严格位于生成区间内部；失败时保留原输出。
 */
bool derive_joint_limits(float sampled_min_deg,
                         float sampled_max_deg,
                         float margin_deg,
                         joint_limits_t *out_limits);

/* 将当前位置换算为角度，判断它是否在给定限位内。 */
/**
 * @brief 检查关节当前位置是否在允许范围内
 * @param position      当前关节位置，范围 0～4095
 * @param calibration   关节标定信息
 * @param limits        关节允许角度区间
 * @return true         如果当前位置在允许范围内
 * @return false        如果当前位置超出允许范围
 */
bool joint_position_in_limits(uint16_t position,
                              joint_calibration_t calibration,
                              joint_limits_t limits);

/**
 * @brief 检查当前位置是否在目标位置的容差范围内
 * @param current_position 当前关节位置，范围 0～4095
 * @param goal_position    目标关节位置，范围 0～4095
 * @param tolerance_counts 容差范围，单位为编码器计数
 * @return true            如果当前位置在目标位置的容差范围内
 * @return false           如果当前位置超出目标位置的容差范围
 */
bool joint_position_within_tolerance(uint16_t current_position,
                                     uint16_t goal_position,
                                     uint16_t tolerance_counts);
#endif
