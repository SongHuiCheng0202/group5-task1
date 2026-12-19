#include <ros/ros.h>
#include <mavros_msgs/State.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/PositionTarget.h>
#include <nav_msgs/Odometry.h>

#include <cmath>
#include <cstdio>

// ===========================================================================
//  注意：下面这些全局量 / 回调 / 函数都在 circle.h 里定义，本文件不要再写一遍
//  （否则 multiple definition）：
//      setpoint_raw, current_state, local_pos, yaw
//      init_position_{x,y,z}_take_off, init_yaw_take_off, flag_init_position
//      state_cb, local_pos_cb
//      mission_pos_cruise(), mission_circle(), circle_start(),
//      hover(), precision_land() ...
// ===========================================================================
#include "circle.h"

// 状态机：
//   TAKEOFF : 起飞点竖直升到 altitude，保持起飞朝向 init_yaw_take_off（不转向）
//   HOLD    : 起飞到位后悬停 takeoff_hold 秒
//   CIRCLE  : mission_circle —— 飞到圆起点（此时转成切向偏航）→ 绕圈 → 终点刹停保持
//   LAND    : precision_land —— 位置控制：锁 xy/yaw、z 目标设为起飞点下方 0.15 m，
//             落地（上锁/贴地）或超时 5 s 后完成
//   DONE    : 任务结束退出
enum State { TAKEOFF, HOLD, CIRCLE, LAND, DONE };

int main(int argc, char** argv)
{
    ros::init(argc, argv, "circle_node_1");
    ros::NodeHandle nh;

    // ---------------- 参数（与 config/circle.yaml 一一对应）----------------
    // 圆心 / 半径 / 高度均在 takeoff 系（原点 = 锁存的起飞点；轴与 odom 平行）
    double center_x    =  -1.2;      // 柱心
    double center_y    =  0.0;
    double radius      =  1.00;     // 绕飞半径
    double altitude    =  ALTITUDE; // circle.h 中定义的 0.8
    double speed       =  1.6;      // 名义切向速度
    int    laps        =  10;
    int    if_debug    =  0;        // 实飞建议 0：遥控器切 OFFBOARD/解锁
    double approach_err = 0.08;     // 到点判定阈值（位置误差 8 cm）
    double takeoff_hold = 0.5;      // 起飞到位后悬停时长(s)
    double theta0       = 0.0;      // 绕圆起始相位(rad)，0 → 起点在圆心 +x 方向

    nh.param("center_x", center_x, -1.2);
    nh.param("center_y", center_y, 0.0);
    nh.param("radius", radius, 1.00);
    nh.param("altitude", altitude, 0.8);
    nh.param("speed", speed, 1.6);
    nh.param("laps", laps, 10);
    nh.param("if_debug", if_debug, 0);
    // 绕圈限幅写入 circle.h 的 MISSION_V_MAX / MISSION_A_MAX，仅用于 mission_circle
    // （起飞/进圆/刹停走 mission_pos_cruise：位置控制+三次速度前馈，限幅用 CRUISE_V_MAX/A_MAX）
    nh.param<float>("max_speed", MISSION_V_MAX, 2.2f);
    nh.param<float>("max_acc", MISSION_A_MAX, 4.0f);
    nh.param("approach_err", approach_err, 0.08);
    nh.param("takeoff_hold", takeoff_hold, 0.5);
    nh.param("theta0", theta0, 0.0);

    // mission_circle 外环径向修调增益（circle.h 中的 static double）
    // 与飞控位置环 MPC_XY_P 叠加；0 = 纯位置环 + 前馈
    nh.param("k_v", k_v, 0.6);

    if (radius < 0.90)
    {
        ROS_WARN("radius %.2f too small, use 0.90", radius);
        radius = 0.90;
    }

    // 向心要求 a = v^2/r，超了 mission_circle 会按 max_acc 自动把角速度压下来（会变慢）
    const double need_acc = speed * speed / radius;
    if (need_acc > MISSION_A_MAX)
    {
        ROS_WARN("speed^2/radius = %.2f > max_acc %.2f, circle will be slowed down",
                 need_acc, (double)MISSION_A_MAX);
    }

    ROS_INFO("=== circle task (takeoff frame) ===");
    ROS_INFO("center=(%.2f, %.2f) radius=%.2f alt=%.2f speed=%.2f laps=%d theta0=%.2f",
             center_x, center_y, radius, altitude, speed, laps, theta0);
    ROS_INFO("max_speed=%.2f max_acc=%.2f k_v=%.2f if_debug=%d",
             MISSION_V_MAX, MISSION_A_MAX, k_v, if_debug);

    // ---------------- 订阅/发布 ----------------
    ros::Subscriber state_sub =
        nh.subscribe<mavros_msgs::State>("mavros/state", 10, state_cb);
    ros::Subscriber odom_sub =
        nh.subscribe<nav_msgs::Odometry>("/mavros/local_position/odom", 10, local_pos_cb);

    ros::Publisher sp_pub =
        nh.advertise<mavros_msgs::PositionTarget>("/mavros/setpoint_raw/local", 100);

    ros::ServiceClient arming_client =
        nh.serviceClient<mavros_msgs::CommandBool>("mavros/cmd/arming");
    ros::ServiceClient set_mode_client =
        nh.serviceClient<mavros_msgs::SetMode>("mavros/set_mode");

    ros::Rate rate(20.0);

    while (ros::ok() && !current_state.connected)
    {
        ros::spinOnce();
        rate.sleep();
    }

    while (ros::ok() && local_pos.header.stamp == ros::Time(0))
    {
        ros::spinOnce();
        rate.sleep();
    }

    // 起飞点偏移由 local_pos_cb 在第一帧 odom 锁存，必须等它完成：
    // mission_pos_cruise / mission_circle 都依赖 init_position_*_take_off。
    while (ros::ok() && !flag_init_position)
    {
        ros::spinOnce();
        rate.sleep();
    }

    // 位置换算统一用 circle.h 的 init_position_*_take_off / init_yaw_take_off，
    // mission_pos_cruise / mission_circle 内部完成 odom <-> takeoff 转换。

    mavros_msgs::SetMode offb;
    offb.request.custom_mode = "OFFBOARD";

    mavros_msgs::CommandBool arm;
    arm.request.value = true;

    ros::Time last_req = ros::Time::now();

    State state = TAKEOFF;

    // ---------------- 时间戳/计时 ----------------
    bool off_ground = false;
    ros::Time t_off_ground;
    ros::Time t_circle_start;

    // 绕圈名义角速度；起飞朝向量在 TAKEOFF 保持 init_yaw_take_off，
    // 到 mission_circle 的进圆起点阶段再转向切向 yaw = θ0 + π/2。
    const double omega = speed / radius;

    circle_start();   // 清一次 circle 模块状态，防止残留

    while (ros::ok())
    {
        // if_debug=1 自动切 OFFBOARD/解锁；实飞 if_debug=0 交给遥控器操作
        if (if_debug == 1)
        {
            if (current_state.mode != "OFFBOARD" &&
                (ros::Time::now() - last_req).toSec() > 3.0)
            {
                if (set_mode_client.call(offb) && offb.response.mode_sent)
                    ROS_INFO("OFFBOARD enabled");
                last_req = ros::Time::now();
            }
            else if (!current_state.armed &&
                     (ros::Time::now() - last_req).toSec() > 3.0)
            {
                if (arming_client.call(arm) && arm.response.success)
                    ROS_INFO("Vehicle armed");
                last_req = ros::Time::now();
            }
        }
        else
        {
            ROS_INFO_THROTTLE(2.0, "waiting RC OFFBOARD/arm ... mode=%s armed=%d",
                              current_state.mode.c_str(), current_state.armed ? 1 : 0);
        }

        const double pz = local_pos.pose.pose.position.z;

        switch (state)
        {
        // ---------------- 起飞 ----------------
        case TAKEOFF:
        {
            // 在起飞点竖直升到 altitude（takeoff 系目标 (0,0,altitude)），
            // 偏航目标用 init_yaw_take_off（保持起飞朝向，不转向）；
            // 机头转向切向放到 mission_circle 的进圆起点阶段。
            if (mission_pos_cruise(0.0, 0.0, altitude, init_yaw_take_off, approach_err))
            {
                ROS_INFO("takeoff done, approach circle start");
                t_circle_start = ros::Time::now();
                if (takeoff_hold > 0.0)
                    state = HOLD;
                else
                {
                    circle_start();     // 下一拍 mission_circle 从“去起点”开始
                    state = CIRCLE;
                }
                break;
            }

            if (!off_ground && (pz - init_position_z_take_off) > 0.05)
            {
                off_ground = true;
                t_off_ground = ros::Time::now();
                ROS_INFO("[time] off_ground");
            }
            break;
        }

        // ---------------- 起飞后停顿 ----------------
        case HOLD:
        {
            // 起飞到位后悬停 takeoff_hold 秒（hover 锁当前位姿发位置 setpoint）
            if (hover(takeoff_hold))
            {
                circle_start();         // 清 circle 内部状态，然后交给 mission_circle
                state = CIRCLE;
            }
            break;
        }

        // ---------------- 绕圈（含到起点 + 绕圈 + 终点刹停） ----------------
        case CIRCLE:
        {
            // 圆心/高度/半径/起始相位均为 takeoff 系；绕圈限幅用全局 MISSION_V_MAX/A_MAX。
            // 返回 true = 整段完成（飞到起点 → 绕满 laps 圈 → 终点停稳并保持 1.0 s）。
            if (mission_circle(center_x, center_y, altitude, radius,
                               theta0, omega, static_cast<double>(laps)))
            {
                ROS_INFO("[time] circle done, %d laps total %.2f s",
                         laps, (ros::Time::now() - t_circle_start).toSec());
                state = LAND;
            }
            break;
        }

        // ---------------- 降落 ----------------
        case LAND:
        {
            // 降落由 circle.h 的 precision_land() 做位置控制（锁 xy/yaw，z 目标设在
            // 起飞点下方 0.15 m；落地/贴地或超时 5 s 后返回 true），节点只记录总时间。
            if (precision_land())
            {
                if (off_ground)
                {
                    ROS_INFO("[time] touchdown, total %.2f s",
                             (ros::Time::now() - t_off_ground).toSec());
                }
                state = DONE;
            }
            break;
        }

        case DONE:
            return 0;
        }

        sp_pub.publish(setpoint_raw);
        ros::spinOnce();
        rate.sleep();
    }

    return 0;
}
