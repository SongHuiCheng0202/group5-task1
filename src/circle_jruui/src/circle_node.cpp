#include <ros/ros.h>
#include <mavros_msgs/State.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/PositionTarget.h>
#include <nav_msgs/Odometry.h>

#include <cmath>
#include <cstdio>

// ---------------- 全局 ----------------
mavros_msgs::State current_state;
nav_msgs::Odometry local_pos;
double yaw = 0.0;

void state_cb(const mavros_msgs::State::ConstPtr& msg)
{
    current_state = *msg;
}

void odom_cb(const nav_msgs::Odometry::ConstPtr& msg)
{
    local_pos = *msg;

    double qx = msg->pose.pose.orientation.x;
    double qy = msg->pose.pose.orientation.y;
    double qz = msg->pose.pose.orientation.z;
    double qw = msg->pose.pose.orientation.w;

    double siny = 2.0 * (qw * qz + qx * qy);
    double cosy = 1.0 - 2.0 * (qy * qy + qz * qz);
    yaw = atan2(siny, cosy);
}

enum State { TAKEOFF, APPROACH, CIRCLE, LAND, DONE };

int main(int argc, char** argv)
{
    ros::init(argc, argv, "circle_node");
    ros::NodeHandle nh;

    // ---------------- 参数 ----------------
    double center_x   = -1.2;   // 柱心（takeoff 系）
    double center_y   =  0.0;
    double radius     =  1.05;  // 绕飞半径
    double altitude   =  0.8;
    double speed      =  1.4;   // 切向速度
    int    laps       = 10;
    int    if_debug   = 0;      // 实飞建议 0：遥控器切 OFFBOARD/解锁
    double kp_radial  =  1.5;   // 径向位置修正
    double max_speed  =  1.8;
    double approach_err = 0.08;
    double takeoff_hold = 0.5;

    nh.param("center_x", center_x, -1.2);
    nh.param("center_y", center_y, 0.0);
    nh.param("radius", radius, 1.05);
    nh.param("altitude", altitude, 0.8);
    nh.param("speed", speed, 1.4);
    nh.param("laps", laps, 10);
    nh.param("if_debug", if_debug, 0);
    nh.param("kp_radial", kp_radial, 1.5);
    nh.param("max_speed", max_speed, 1.8);
    nh.param("approach_err", approach_err, 0.08);
    nh.param("takeoff_hold", takeoff_hold, 0.5);

    if (radius < 0.90)
    {
        ROS_WARN("radius %.2f too small, use 0.90", radius);
        radius = 0.90;
    }

    ROS_INFO("=== circle task ===");
    ROS_INFO("center=(%.2f, %.2f) radius=%.2f alt=%.2f speed=%.2f laps=%d",
             center_x, center_y, radius, altitude, speed, laps);
    ROS_INFO("if_debug=%d (0: RC OFFBOARD/arm)", if_debug);

    // ---------------- 订阅/发布 ----------------
    ros::Subscriber state_sub =
        nh.subscribe<mavros_msgs::State>("mavros/state", 10, state_cb);
    ros::Subscriber odom_sub =
        nh.subscribe<nav_msgs::Odometry>("/mavros/local_position/odom", 10, odom_cb);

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

    // 起飞点 odom
    const double init_x = local_pos.pose.pose.position.x;
    const double init_y = local_pos.pose.pose.position.y;
    const double init_z = local_pos.pose.pose.position.z;

    mavros_msgs::SetMode offb;
    offb.request.custom_mode = "OFFBOARD";

    mavros_msgs::CommandBool arm;
    arm.request.value = true;

    ros::Time last_req = ros::Time::now();

    mavros_msgs::PositionTarget sp;
    sp.coordinate_frame = 1;

    State state = TAKEOFF;

    // ---------------- 时间戳 ----------------
    bool off_ground = false;
    ros::Time t_off_ground;
    ros::Time t_circle_start;
    ros::Time t_land_start;
    ros::Time t_touchdown;

    ros::Time last_loop = ros::Time::now();

    double theta = 0.0;
    double theta0 = 0.0;                       // 从 +x 方向开始
    double theta_end = 2.0 * M_PI * laps;
    double omega = speed / radius;

    int lap = 0;
    ros::Time t_lap = ros::Time::now();

    bool land_requested = false;

    while (ros::ok())
    {
        // 自动 OFFBOARD/解锁；实飞 if_debug=0 交给遥控器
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
                              current_state.mode.c_str(),
                              current_state.armed ? 1 : 0);
        }

        const double px = local_pos.pose.pose.position.x;
        const double py = local_pos.pose.pose.position.y;
        const double pz = local_pos.pose.pose.position.z;

        switch (state)
        {
        // ---------------- 起飞 ----------------
        case TAKEOFF:
        {
            sp.type_mask = 8 + 16 + 32 + 64 + 128 + 256 + 2048; // 位置 + yaw
            sp.position.x = init_x;
            sp.position.y = init_y;
            sp.position.z = init_z + altitude;
            sp.yaw = M_PI / 2.0;   // 起点切向

            if (!off_ground && (pz - init_z) > 0.05)
            {
                off_ground = true;
                t_off_ground = ros::Time::now();
                ROS_INFO("[time] off_ground");
            }

            if ((pz - init_z) > altitude - 0.10)
            {
                state = APPROACH;
                ROS_INFO("takeoff done, approach circle start");
            }
            break;
        }

        // ---------------- 到圆周起点 ----------------
        case APPROACH:
        {
            const double tx = init_x + center_x + radius;
            const double ty = init_y + center_y;

            sp.type_mask = 8 + 16 + 32 + 64 + 128 + 256 + 2048;
            sp.position.x = tx;
            sp.position.y = ty;
            sp.position.z = init_z + altitude;
            sp.yaw = M_PI / 2.0;

            const double dx = tx - px;
            const double dy = ty - py;
            if (sqrt(dx * dx + dy * dy) < approach_err)
            {
                theta = theta0;
                theta_end = theta0 + 2.0 * M_PI * laps;
                omega = speed / radius;

                t_circle_start = ros::Time::now();
                t_lap = t_circle_start;
                lap = 0;
                last_loop = t_circle_start;

                state = CIRCLE;
                ROS_INFO("circle start");
            }
            break;
        }

        // ---------------- 绕圈 ----------------
        case CIRCLE:
        {
            ros::Time now = ros::Time::now();
            double dt = (now - last_loop).toSec();
            if (dt < 0.001) dt = 0.001;
            if (dt > 0.10) dt = 0.10;
            last_loop = now;

            theta += omega * dt;

            const double tx = init_x + center_x + radius * cos(theta);
            const double ty = init_y + center_y + radius * sin(theta);

            // 切向速度前馈 + 径向位置修正
            const double ex = tx - px;
            const double ey = ty - py;

            double vx = -speed * sin(theta) + kp_radial * ex;
            double vy =  speed * cos(theta) + kp_radial * ey;

            double vmag = sqrt(vx * vx + vy * vy);
            if (vmag > max_speed && vmag > 1e-6)
            {
                vx = vx * max_speed / vmag;
                vy = vy * max_speed / vmag;
            }

            sp.type_mask = 1 + 2 + 32 + 64 + 128 + 256 + 2048; // vx/vy + pz + yaw
            sp.position.z = init_z + altitude;
            sp.velocity.x = vx;
            sp.velocity.y = vy;
            sp.velocity.z = 0.0;
            sp.yaw = theta + M_PI / 2.0;   // 切向

            // 每圈计时
            if (theta >= theta0 + 2.0 * M_PI * (lap + 1))
            {
                const double lap_time = (ros::Time::now() - t_lap).toSec();
                lap++;
                t_lap = ros::Time::now();
                ROS_INFO("[lap %d] %.2f s", lap, lap_time);
            }

            if (theta >= theta_end)
            {
                ROS_INFO("[time] circle done, 10 laps total %.2f s",
                         (ros::Time::now() - t_circle_start).toSec());
                state = LAND;
            }
            break;
        }

        // ---------------- 降落 ----------------
        case LAND:
        {
            if (!land_requested)
            {
                mavros_msgs::SetMode sm;
                sm.request.custom_mode = "AUTO.LAND";
                set_mode_client.call(sm);
                land_requested = true;
                t_land_start = ros::Time::now();
                ROS_INFO("AUTO.LAND");
            }

            sp.velocity.x = 0.0;
            sp.velocity.y = 0.0;
            sp.velocity.z = 0.0;

            if ((pz - init_z) < 0.05)
            {
                t_touchdown = ros::Time::now();
                if (off_ground)
                {
                    ROS_INFO("[time] touchdown, total %.2f s",
                             (t_touchdown - t_off_ground).toSec());
                }
                state = DONE;
            }

            if ((ros::Time::now() - t_land_start).toSec() > 30.0)
            {
                ROS_WARN("landing timeout");
                state = DONE;
            }
            break;
        }

        case DONE:
            return 0;
        }

        sp_pub.publish(sp);
        ros::spinOnce();
        rate.sleep();
    }

    return 0;
}
