#ifndef __KINEMATICS_H__
#define __KINEMATICS_H__ /* 防止头文件被多次包含 */

#include <Arduino.h> /* 包含 Arduino 核心库 */

// 定义一个结构体用于存储电动机参数
typedef struct
{
    float per_pulse_distance;  /* 单个脉冲对应轮子前进距离 */
    int16_t motor_speed;       /* 当前电动机速度 mm/s，计算时使用 */
    int64_t last_encoder_tick; /* 上次电动机的编码器读数 */
    uint64_t last_update_time; /* 上次更新数据的时间，单位 ms */
} motor_param_t;

typedef struct
{
    float x;             // 坐标x
    float y;             // 坐标y
    float angle;        // yaw
    float linear_speed;  // 线速度
    float angle_speed; // 角速度
} odom_t;

/* 定义一个类用于处理机器人运动学 */
class Kinematics
{
public:
    /* 构造函数，默认实现 */
    Kinematics() = default;
    /* 析构函数，默认实现 */
    ~Kinematics() = default;

    /* 设置电动机参数，包括编号和每个脉冲对应的轮子前进距离 */
    void set_motor_param(uint8_t id, float per_pulse_distance);
    /* 设置轮子间距 */
    void set_wheel_distance(float wheel_distance);
    /* 逆运动学计算，将线速度和角速度转换为左右轮的速度 */
    void kinematic_inverse(float linear_speed, float angle_speed,
                           float &out_left_speed, float &out_right_speed);
    /* 正运动学计算，将左右轮的速度转换为线速度和角速度 */
    void kinematic_forward(float left_speed, float right_speed,
                           float &out_linear_speed, float &out_angle_speed);
    /* 更新电动机速度和编码器数据 */
    void update_motor_speed(uint64_t current_time, int32_t left_tick, int32_t right_tick);
    /* 获取电动机速度 */
    int16_t get_motor_speed(uint8_t id);

    // 更新里程计数据
    void update_odom(uint16_t dt);
    //获取里程计数据
    odom_t &get_odom();
    // 用于将角度转换到-pi到pi之间
    static void TransAngleInPI(float angle, float &out_angle);

private:
    odom_t odom_;
    motor_param_t motor_param_[2]; /* 存储两个电动机的参数 */
    uint64_t last_update_time;     /* 上次更新数据的时间，单位 ms */
    float wheel_distance_;         /* 轮子间距 */
};

#endif // __KINEMATICS_H__