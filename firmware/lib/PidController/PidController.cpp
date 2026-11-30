#include "PidController.h"
#include "Arduino.h"
//构造函数，传入相应的pid参数
PidController::PidController(float kp, float ki, float kd)
{
    kp_ = kp;
    ki_ = ki;
    kd_ = kd;
}

float PidController::update(float current)
{
    // 计算误差及其变化率
    error_ = target_ - current; // 计算误差
    
    // 计算积分项并进行积分限制
    error_sum_ += error_;
    if (error_sum_ > intergral_up_)
        error_sum_ = intergral_up_;
    if (error_sum_ < -1 * intergral_up_)
        error_sum_ = -1 * intergral_up_;

    derror_ = pre_error_ - error_; // 计算误差变化率
    pre_error_ = error_; //下次使用
    
    // 计算控制输出值
    float output = kp_ * error_ + ki_ * error_sum_ + kd_ * derror_;

    // 控制输出限幅
    if (output > out_max_)
        output = out_max_;
    if (output < out_min_)
        output = out_min_;

    return output;
}

void PidController::update_target(float target)
{
    target_ = target; // 更新控制目标值
}

void PidController::update_pid(float kp, float ki, float kd)
{
    reset(); // 重置控制器状态
    kp_ = kp; // 更新比例项系数
    ki_ = ki; // 更新积分项系数
    kd_ = kd; // 更新微分项系数
}

void PidController::reset()
{
   error_sum_ = 0;
   pre_error_ = 0;
   error_ = 0;
   derror_ = 0;
   kp_ = 0;
   ki_ = 0;
   kd_ = 0;
   intergral_up_ =2500;
   out_min_ = 0;
   out_max_ = 0;   
}

void PidController::out_limit(float out_min, float out_max)
{
    out_min_ = out_min; // 控制输出最小值
    out_max_ = out_max; // 控制输出最大值
}