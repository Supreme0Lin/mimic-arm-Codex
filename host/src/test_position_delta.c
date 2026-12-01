#include <stdio.h>
#include "joint_calibration.h"
#include <assert.h>

// typedef struct
// {
//     float min_deg;
//     float max_deg;
// } joint_limits_t;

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
// static bool derive_joint_limits(float sampled_min_deg,
//                                 float sampled_max_deg,
//                                 float margin_deg,
//                                 joint_limits_t *out_limits)
// {
//     if (out_limits == NULL)
//     {
//         return false;
//     }

//     if (!(sampled_min_deg > -180.0f && sampled_min_deg < 0.0f) ||
//         !(sampled_max_deg > 0.0f && sampled_max_deg < 180.0f) ||
//         !(margin_deg >= 0.0f))
//     {
//         return false;
//     }

//     const float new_min = sampled_min_deg + margin_deg;
//     const float new_max = sampled_max_deg - margin_deg;

//     if (!(new_min < 0.0f && new_max > 0.0f))
//     {
//         return false;
//     }

//     out_limits->min_deg = new_min;
//     out_limits->max_deg = new_max;
//     return true;
// }

/**
 * @brief 尝试发送模拟的目标角度，如果在允许范围内则计数
 *
 * @param target_deg    目标角度（单位：度）
 * @param min_deg       最小允许角度（单位：度）
 * @param max_deg       最大允许角度（单位：度）
 * @param calibration   关节标定信息
 * @param sent_count    已发送次数的指针
 * @return true         如果目标角度在范围内并计数
 * @return false        如果目标角度超出范围
 */
static bool try_send_simulated_target(float target_deg,
                                      float min_deg,
                                      float max_deg,
                                      joint_calibration_t calibration,
                                      unsigned *sent_count)
{
    uint16_t goal;

    /* TODO：调用 prepare_joint_goal()，用 &goal 接收目标位置。
       如果返回 false，就在这里返回 false。 */
    if (!prepare_joint_goal(target_deg, min_deg, max_deg, calibration, &goal))
    {
        return false;
    }

    printf("simulated send: goal=%u\n", (unsigned)goal);
    (*sent_count)++;
    return true;
}

int main(void)
{
    const uint16_t position = 4079;
    joint_calibration_t calibration = {
        .zero = 4089,
        .direction = 1};

    // 首先用 position_delta() 计算位置增量，然后用 position_to_angle() 将位置转换为角度，并打印结果。
    const int32_t delta = position_delta(position, calibration.zero);
    // 创建一个 float 类型的变量 angle，用于存储转换后的角度值。
    float angle;

    // 判断 position_to_angle() 函数是否成功执行，如果失败则返回 1。
    if (!position_to_angle(position, calibration, &angle))
    {
        return 1;
    }
    // 打印出关节的方向、位置增量和转换后的角度值。
    printf("\ndirection=%d, delta=%ld, angle=%.3f deg\n",
           calibration.direction, (long)delta, angle);

    calibration.direction = -1;
    if (!position_to_angle(position, calibration, &angle))
    {
        return 1;
    }
    printf("direction=%d, delta=%ld, angle=%.3f deg\n",
           calibration.direction, (long)delta, angle);

    // 创建一个新的 joint_calibration_t 结构体 test_calibration，并初始化其 zero 为 0，direction 为 1。
    const joint_calibration_t test_calibration = {
        .zero = 0,
        .direction = 1};

    // 测试不同位置的转换，范围从 2047 到 2049。
    for (uint16_t test_position = 2047; test_position <= 2049; test_position++)
    {
        const int32_t test_delta =
            position_delta(test_position, test_calibration.zero);

        if (!position_to_angle(test_position, test_calibration, &angle))
        {
            return 1;
        }
        printf("position=%u, delta=%ld, angle=%.3f deg\n",
               (unsigned)test_position, (long)test_delta, angle);
    }

    // 先判断 position_to_angle() 函数在 position 为 0 时是否成功执行，如果失败则打印错误信息并返回 1。
    if (!position_to_angle(0, test_calibration, &angle))
    {
        // puts的作用是将字符串输出到标准输出（通常是终端或控制台），并在字符串末尾自动添加一个换行符。
        // 它的返回值是一个整数，表示输出的字符数，如果输出失败则返回 EOF（通常为 -1）。
        puts("position=0: unexpected failure");
        return 1;
    }
    printf("position=0: success, angle=%.3f deg\n", angle);

    // 判断 position_to_angle() 函数在 position 为 4096 时是否成功执行，如果成功则打印错误信息并返回 1。
    if (position_to_angle(4096, test_calibration, &angle))
    {
        puts("position=4096: unexpected success");
        return 1;
    }
    puts("position=4096: rejected");

    /* 练习配置。数组下标 0 对应 ID 1，下标 1 对应 ID 2。 */
    const joint_calibration_t joint_configs[2] = {
        {.zero = 4089, .direction = 1},
        {.zero = 4084, .direction = -1}};

    // 计算 joint_configs 数组的元素数量，并将其存储在 config_count 变量中。
    const size_t config_count =
        sizeof joint_configs / sizeof joint_configs[0];

    for (unsigned id = 0; id <= 3; id++)
    {
        // 创建一个指向 joint_calibration_t 类型的指针 config，并调用 find_joint_config() 函数查找对应 ID 的关节配置。
        const joint_calibration_t *config =
            find_joint_config(joint_configs, config_count, id);

        // 如果 config 为 NULL，表示 ID 无效，则打印错误信息并继续下一个循环迭代。
        if (config == NULL)
        {
            printf("joint=%u: invalid ID\n", id);
            continue;
        }

        // 如果position_to_angle() 函数在给定的 position 和 config 下执行失败,
        // 也就是说无法将位置转换为角度，则打印错误信息并返回 1。
        if (!position_to_angle(position, *config, &angle))
        {
            printf("joint=%u: conversion failed\n", id);
            return 1;
        }

        printf("joint=%u, position=%u, angle=%.3f deg\n", id, (unsigned)position, angle);
    }

    // 创建一个名为 wrist_config 的 joint_calibration_t 结构体，用于表示手腕关节的标定信息，其零位为 990，方向为 1。
    const joint_calibration_t wrist_config = {
        .zero = 990,
        .direction = 1};

    const uint16_t wrist_positions[] = {990, 996};

    // 遍历 wrist_positions 数组中的每个位置，并调用 position_to_angle() 函数将其转换为角度。
    for (size_t i = 0; i < sizeof wrist_positions / sizeof wrist_positions[0]; i++)
    {
        if (!position_to_angle(wrist_positions[i], wrist_config, &angle))
        {
            puts("wrist: conversion failed");
            return 1;
        }

        printf("joint=5, position=%u, angle=%.3f deg\n",
               (unsigned)wrist_positions[i], angle);
    }

    // 创建一个名为 limit_goal 的 uint16_t 变量，用于存储关节目标位置。
    uint16_t limit_goal;

    // 使用 assert() 函数测试 prepare_joint_goal() 函数在不同目标角度下的行为，确保其在合法范围内返回 true，
    // 并在非法范围内返回 false。
    assert(prepare_joint_goal(0.0f, -30.0f, 45.0f, wrist_config, &limit_goal));
    assert(prepare_joint_goal(-30.0f, -30.0f, 45.0f, wrist_config, &limit_goal));
    assert(prepare_joint_goal(45.0f, -30.0f, 45.0f, wrist_config, &limit_goal));

    assert(!prepare_joint_goal(-30.1f, -30.0f, 45.0f, wrist_config, &limit_goal));
    assert(!prepare_joint_goal(45.1f, -30.0f, 45.0f, wrist_config, &limit_goal));
    assert(!prepare_joint_goal(0.0f, 45.0f, -30.0f, wrist_config, &limit_goal));

    puts("joint angle limits: passed");

    printf("*************** 0 ***************\n");
    unsigned sent_count = 0;

    // 调用 try_send_simulated_target() 函数尝试发送模拟的目标角度，并根据返回值和 sent_count 的值进行断言检查。
    bool accepted = try_send_simulated_target(
        45.1f, -30.0f, 44.99f, wrist_config, &sent_count);
    // 此时 accepted 应该为 false，sent_count 应该为 0，因为目标角度超出了允许范围。
    // 只有在目标角度在范围内时，sent_count 才会增加。
    // 断言检查 accepted 是否为 false，并且 sent_count 是否为 0。
    // 如果accepted 为 true 或 sent_count 不为 0，则程序会在此处中断执行。
    assert(!accepted && sent_count == 0);
    printf("target=45.10 deg: rejected, sent_count=%u\n", sent_count);

    accepted = try_send_simulated_target(
        44.99f, -30.0f, 44.99f, wrist_config, &sent_count);
    assert(!accepted && sent_count == 0);
    printf("target=44.99 deg: rejected, sent_count=%u\n", sent_count);

    accepted = try_send_simulated_target(
        44.90f, -30.0f, 44.99f, wrist_config, &sent_count);
    assert(accepted && sent_count == 1);
    printf("target=44.90 deg: accepted, sent_count=%u\n", sent_count);

    printf("*************** 1-2 ***************\n");
    // 创建一个名为 inverse_goal 的 uint16_t 变量，用于存储关节目标位置。
    uint16_t inverse_goal;

    // 断言检查 prepare_joint_goal() 函数在不同目标角度下的行为，确保其在合法范围内返回 true，并计算出正确的目标位置。
    // 此时target_deg 为 0.0f，min_deg 为 -30.0f，max_deg 为 45.0f，calibration 为 wrist_config，out_goal 为 &inverse_goal。
    //
    assert(prepare_joint_goal(0.0f, -30.0f, 45.0f, wrist_config, &inverse_goal));
    // 此时 inverse_goal 应该为 990，因为目标角度为 0 度，零位为 990，方向为 1。
    assert(inverse_goal == 990);

    assert(prepare_joint_goal(-30.0f, -30.0f, 45.0f, wrist_config, &inverse_goal));
    assert(inverse_goal == 649);

    assert(prepare_joint_goal(-0.05f, -30.0f, 45.0f, wrist_config, &inverse_goal));
    assert(inverse_goal == 989);

    const joint_calibration_t wrap_high = {.zero = 4089, .direction = 1};
    const joint_calibration_t wrap_low = {.zero = 10, .direction = 1};

    /* 17 个计数对应 1.494140625 度。 */
    assert(prepare_joint_goal(1.494140625f, -30.0f, 45.0f, wrap_high, &inverse_goal));
    assert(inverse_goal == 10);

    assert(prepare_joint_goal(-1.494140625f, -30.0f, 45.0f, wrap_low, &inverse_goal));
    assert(inverse_goal == 4089);

    puts("encoder target position: passed");

    printf("*************** 3 ***************\n");
    uint16_t goal = 0;

    bool goal_ready = prepare_joint_goal(45.0f, -30.0f, 45.0f, wrist_config, &goal);
    assert(goal_ready && goal == 1502);
    printf("target=45.0 deg: goal=%u\n", (unsigned)goal);

    goal_ready = prepare_joint_goal(
        45.1f, -30.0f, 45.0f, wrist_config, &goal);
    assert(!goal_ready && goal == 1502);
    printf("target=45.1 deg: rejected, goal unchanged=%u\n", (unsigned)goal);

    printf("*************** 4 ***************\n");
    goal = 990;
    goal_ready = prepare_joint_goal(
        44.99f, -30.0f, 44.99f, wrist_config, &goal);
    assert(!goal_ready && goal == 990);
    printf("target=44.99 deg: rejected after rounding, goal unchanged=%u\n",
           (unsigned)goal);

    printf("*************** 5 ***************\n");
    goal_ready = prepare_joint_goal(
        44.90f, -30.0f, 44.99f, wrist_config, &goal);
    assert(goal_ready && goal == 1501);
    printf("target=44.90 deg: goal=%u\n", (unsigned)goal);

    printf("*************** 6 ***************\n");
    const joint_calibration_t reverse_config = {
        .zero = 990,
        .direction = -1};

    goal_ready = prepare_joint_goal(
        45.0f, -30.0f, 45.0f, reverse_config, &goal);
    assert(goal_ready && goal == 478);
    printf("direction=-1, target=45.0 deg: goal=%u\n", (unsigned)goal);

    printf("*************** 7 ***************\n");
    joint_limits_t limits;

    bool limits_ready = derive_joint_limits(-15.0f, 14.0f, 3.0f, &limits);
    assert(limits_ready);
    assert(limits.min_deg == -12.0f && limits.max_deg == 11.0f);
    printf("derived limits: [%.1f, %.1f] deg\n",
           limits.min_deg, limits.max_deg);

    limits_ready = derive_joint_limits(-15.0f, 14.0f, 15.0f, &limits);
    assert(!limits_ready);
    assert(limits.min_deg == -12.0f && limits.max_deg == 11.0f);
    puts("oversized margin: rejected, limits unchanged");

    printf("*************** 8 ***************\n");
    uint16_t derived_goal = 0;

    bool derived_goal_ready = prepare_joint_goal(
        9.0f, limits.min_deg, limits.max_deg, wrist_config, &derived_goal);
    assert(derived_goal_ready && derived_goal == 1092);
    printf("target=9.0 deg: accepted, goal=%u\n", (unsigned)derived_goal);

    derived_goal_ready = prepare_joint_goal(
        13.0f, limits.min_deg, limits.max_deg, wrist_config, &derived_goal);
    assert(!derived_goal_ready && derived_goal == 1092);
    printf("target=13.0 deg: rejected, goal unchanged=%u\n",
           (unsigned)derived_goal);

    puts("*************** 9 ***************");
    unsigned derived_sent_count = 0;
    bool derived_sent = false;

    /* 本轮限位生成失败，旧的 limits 里仍有数值。 */
    if (limits_ready)
    {
        derived_sent = try_send_simulated_target(
            9.0f, limits.min_deg, limits.max_deg,
            wrist_config, &derived_sent_count);
    }
    assert(!limits_ready && !derived_sent && derived_sent_count == 0);
    printf("limits not ready: sent_count=%u\n", derived_sent_count);

    /* 重新生成合法限位，再试同一个目标。 */
    limits_ready = derive_joint_limits(-15.0f, 14.0f, 3.0f, &limits);

    if (limits_ready)
    {
        derived_sent = try_send_simulated_target(
            9.0f, limits.min_deg, limits.max_deg,
            wrist_config, &derived_sent_count);
    }
    assert(limits_ready && derived_sent && derived_sent_count == 1);
    printf("limits ready: sent_count=%u\n", derived_sent_count);

    puts("*************** 10: measured limits ***************");

    joint_limits_t measured_limits;

    /* TODO 1：用本次采样下限、上限和余量生成限位。 */
    bool measured_ready = derive_joint_limits(
        /* 填采样下限 */
        -11.5f,
        /* 填采样上限 */
        9.2f,
        /* 填余量 */
        3.0f,
        &measured_limits);

    assert(measured_ready);

    printf("measured limits: [%.1f, %.1f] deg\n",
           measured_limits.min_deg,
           measured_limits.max_deg);

    uint16_t measured_goal = 990;
    bool measured_goal_ready;

    /* TODO 2：依次完成下表三组目标验证。 */
    measured_goal_ready = prepare_joint_goal(
        /* 填目标角度 */
        5.0f,
        /* 填下限 */
        measured_limits.min_deg,
        /* 填上限 */
        measured_limits.max_deg,
        wrist_config,
        &measured_goal);
    assert(measured_goal_ready && measured_goal == 1047);
    printf("target=5.0 deg: accepted, goal=%u\n", (unsigned)measured_goal);
    measured_goal_ready = prepare_joint_goal(
        /* 填目标角度 */
        -5.0f,
        /* 填下限 */
        measured_limits.min_deg,
        /* 填上限 */
        measured_limits.max_deg,
        wrist_config,
        &measured_goal);
    assert(measured_goal_ready && measured_goal == 933);
    printf("target=-5.0 deg: accepted, goal=%u\n", (unsigned)measured_goal);
    measured_goal_ready = prepare_joint_goal(
        /* 填目标角度 */
        7.0f,
        /* 填下限 */
        measured_limits.min_deg,
        /* 填上限 */
        measured_limits.max_deg,
        wrist_config,
        &measured_goal);
    assert(!measured_goal_ready && measured_goal == 933);
    printf("target=7.0 deg: rejected, goal unchanged=%u\n",(unsigned)measured_goal);

    puts("*************** 11: measured limits ***************");
    assert(joint_position_in_limits(1001, wrist_config, measured_limits));
    assert(!joint_position_in_limits(1095, wrist_config, measured_limits));
    assert(!joint_position_in_limits(4096, wrist_config, measured_limits));

    puts("joint start position checks: passed");

    puts("*************** 12: joint_position_within_tolerance ***************");
    assert(joint_position_within_tolerance(1043, 1047, 4));
    assert(!joint_position_within_tolerance(1042, 1047, 4));
    assert(!joint_position_within_tolerance(971, 1047, 4));
    assert(!joint_position_within_tolerance(4096, 1047, 4));

    puts("joint_position_within_tolerance checks: passed");
    return 0;
}
