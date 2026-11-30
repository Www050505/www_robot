#include <Arduino.h>
#include <Esp32McpwmMotor.h>
#include <Esp32PcntEncoder.h>
#include <Kinematics.h>
#include <PidController.h>
#include <WiFi.h>
#include <micro_ros_platformio.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <geometry_msgs/msg/twist.h>
#include <nav_msgs/msg/odometry.h>
#include <micro_ros_utilities/string_utilities.h>


Esp32McpwmMotor motor;
Esp32PcntEncoder encoders[2];
PidController pid_controller[2];
Kinematics kinematics;

float target_linear_speed  = 0.0;      // 目标线速度单位：mm/s
float target_angular_speed = 0.0f;      // 目标角速度单位：rad/s
float out_left_speed;
float out_right_speed;

//声明相关结构体对象
rcl_allocator_t allocator;//内存分配器，用与动态内存分配管理
rclc_support_t support; //用于储存时钟，内存分配器和上下文，提供支持
rclc_executor_t executor; //执行器，用于管理和调度ROS2节点的回调函数
rcl_node_t node; //ROS2节点
rcl_subscription_t subscriber; //订阅器，用于接收ROS2主题消息
geometry_msgs__msg__Twist sub_msg;//存储订阅到的速度消息
rcl_publisher_t odom_publisher;       // 发布者
nav_msgs__msg__Odometry odom_msg;     // 里程计消息
rcl_timer_t timer;                    // 定时器，可以定时调用某个函数

// 在定时器回调函数中完成话题发布
void callback_publisher(rcl_timer_t *timer, int64_t last_call_time) {
    odom_t odom = kinematics.get_odom();        // 获取里程计
    int64_t stamp = rmw_uros_epoch_millis();    // 获取当前时间

    odom_msg.header.stamp.sec = static_cast<int32_t>(stamp / 1000);   // 秒部分
    // 纳秒部分
    odom_msg.header.stamp.nanosec = static_cast<uint32_t>((stamp % 1000) * 1e6);

    odom_msg.pose.pose.position.x = odom.x;
    odom_msg.pose.pose.position.y = odom.y;
    odom_msg.pose.pose.orientation.w = cos(odom.angle * 0.5);
    odom_msg.pose.pose.orientation.x = 0;
    odom_msg.pose.pose.orientation.y = 0;
    odom_msg.pose.pose.orientation.z = sin(odom.angle * 0.5);
    odom_msg.twist.twist.angular.z = odom.angle_speed;
    odom_msg.twist.twist.linear.x = odom.linear_speed;

    // 发布里程计
    if(rcl_publish(&odom_publisher, &odom_msg, NULL) != RCL_RET_OK) {
        Serial.printf("error: odom publisher failed!\n");
    }
}

void twist_callback(const void * msg_in)
{
    //将收到的消息转换为geometry_msgs__msg__Twist类型
    const geometry_msgs__msg__Twist * msg = (const geometry_msgs__msg__Twist *)msg_in;
    //将线速度和角速度转换为左右轮的速度，逆运动学计算
    kinematics.kinematic_inverse(msg->linear.x * 1000, msg->angular.z,
                                 out_left_speed, out_right_speed);
    pid_controller[0].update_target(out_left_speed);
    pid_controller[1].update_target(out_right_speed);
}

//单独创建一个任务运行——microROS，相当于一个线程
void micro_ros_task(void *arg)
{
    //设置延时协议等待设置完成
    IPAddress agent_ip;
    agent_ip.fromString("192.168.2.178");
    //初始化micro-ROS
    set_microros_wifi_transports("118-2.4G", "12345678", agent_ip,8888);
    delay(2000);
    //初始化内存分配器
    allocator = rcl_get_default_allocator();
    //初始化支持结构体
    rclc_support_init(&support, 0, NULL, &allocator);
    //创建节点
    rclc_node_init_default(&node, "www_motion_control_microros", "", &support);
    //创建执行器
    unsigned int num_handles = 2; //设置执行器的句柄数量
    rclc_executor_init(&executor, &support.context, num_handles, &allocator);
    //初始化订阅者并添加到执行器中
    rclc_subscription_init_best_effort(
        &subscriber,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
        "cmd_vel");
    rclc_executor_add_subscription(
        &executor,
        &subscriber,
        &sub_msg,
        &twist_callback,
        ON_NEW_DATA 
    );

     //  初始化发布者和定时器
    odom_msg.header.frame_id =
        micro_ros_string_utilities_set(odom_msg.header.frame_id, "odom");
    odom_msg.child_frame_id =
        micro_ros_string_utilities_set(odom_msg.child_frame_id, "base_footprint");

    rclc_publisher_init_best_effort(
        &odom_publisher, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry), "/odom");

    // 时间同步
    while (!rmw_uros_epoch_synchronized()) {  // 如果没有同步
        rmw_uros_sync_session(1000);          // 尝试进行时间同步
        delay(10);
    }

    // 创建定时器，间隔 50 ms 发布调用一次 callback_publisher 发布里程计话题
    rclc_timer_init_default(&timer, &support, RCL_MS_TO_NS(50),
        callback_publisher);
    rclc_executor_add_timer(&executor, &timer);

    //循环执行器
    rclc_executor_spin(&executor);
}

void setup() {
    Serial.begin(115200);
    // 初始化编码器
    encoders[0].init(0, 32, 33);
    encoders[1].init(1, 26, 25);
    // 初始化电动机
    motor.attachMotor(0, 22, 23);
    motor.attachMotor(1, 12, 13);
    // 初始化 PID 控制器参数
    pid_controller[0].update_pid(0.625, 0.125, 0.0);
    pid_controller[1].update_pid(0.625, 0.125, 0.0);
    pid_controller[0].out_limit(-100, 100);
    pid_controller[1].out_limit(-100, 100);
    // 初始化轮子间距和电动机参数
    kinematics.set_wheel_distance(175);
    kinematics.set_motor_param(0, 0.1051566);
    kinematics.set_motor_param(1, 0.1051566);
    // 运动学逆解并设置速度
    kinematics.kinematic_inverse(target_linear_speed, target_angular_speed,
                                 out_left_speed, out_right_speed);
    pid_controller[0].update_target(out_left_speed);
    pid_controller[1].update_target(out_right_speed);
}

void loop() {
    delay(10);                                   // 等待 10ms
    kinematics.update_motor_speed(millis(), encoders[0].getTicks(),
                                  encoders[1].getTicks());
    motor.updateMotorSpeed(
        0, pid_controller[0].update(kinematics.get_motor_speed(0)));
    motor.updateMotorSpeed(
        1, pid_controller[1].update(kinematics.get_motor_speed(1)));
      Serial.printf("x=%f,y=%f,angle=%f\n", kinematics.get_odom().x,kinematics.get_odom().y, kinematics.get_odom().angle);
      //创建任务运行micro-ROS
        xTaskCreate(micro_ros_task, "micro_ros_task", 100240, NULL, 1, NULL);
    }