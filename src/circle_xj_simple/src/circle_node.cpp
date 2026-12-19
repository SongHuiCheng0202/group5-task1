// ============================================================
//  circle_xj_simple / circle_node.cpp
//  绕方柱十圈 —— 全位置控制版（保底版）
//
//  设计：
//    TAKEOFF -> HOLD -> GOTO(圆起点) -> CIRCLE -> BRAKE -> LAND
//    - 全程只用【位置 + yaw】指令（type_mask = 3064）
//    - 绕圈 = 圆周上的“移动目标点” + 内圈保护
//    - 计圈用实际方位角累计（不是时间），每圈打印耗时
//
//  注意：PX4 位置环是 P 控制（vel_sp = Kp · pos_err），跟踪移动点会有
//        相位滞后 Δ，实际半径 = R_cmd · cosΔ，速度 = Kp · R_cmd · sinΔ。
//        因此代码自动把“指令半径”补偿为：
//            R_cmd = sqrt(R_desired² + (v / Kp)²)
//        这样实际飞出来的半径 ≈ R_desired。
//
//  参数见 config/circle.yaml
// ============================================================
#include <ros/ros.h>
#include <cmath>
#include <cstdio>

#include <mavros_msgs/State.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/PositionTarget.h>
#include <nav_msgs/Odometry.h>

// ---------------- 参数 ----------------
double center_x  =  1.20;   // 柱心（相对起飞点，x）
double center_y  =  0.00;   // 柱心（相对起飞点，y）
double radius    =  1.00;   // 期望的【实际】飞行半径
double altitude  =  0.80;   // 飞行高度
double speed     =  0.60;   // 期望切向速度 m/s
int    laps      =  10;     // 圈数
int    direction =  1;      // +1 逆时针(θ 增大), -1 顺时针
double theta0    =  M_PI;   // 起始相位
double px4_xy_p  =  0.95;   // PX4 位置环增益 MPC_XY_P（用于半径补偿）
double r_safe    =  0.85;   // 内圈保护半径
double arrive_tol = 0.12;   // 到点判定（圆起点/起飞）
int    if_debug  =  1;      // 1=自动 OFFBOARD+解锁；实飞建议 0

// ---------------- 全局 ----------------
mavros_msgs::State g_state;
nav_msgs::Odometry g_odom;
bool   g_has_odom = false;
bool   g_init = false;
double g_ox = 0, g_oy = 0, g_oz = 0, g_yaw0 = 0;

double cur_x() { return g_odom.pose.pose.position.x - g_ox; }
double cur_y() { return g_odom.pose.pose.position.y - g_oy; }
double cur_z() { return g_odom.pose.pose.position.z - g_oz; }

void state_cb(const mavros_msgs::State::ConstPtr &m) { g_state = *m; }

void odom_cb(const nav_msgs::Odometry::ConstPtr &m)
{
    g_odom = *m;
    g_has_odom = true;
    if (!g_init)
    {
        g_ox = m->pose.pose.position.x;
        g_oy = m->pose.pose.position.y;
        g_oz = m->pose.pose.position.z;
        const auto &q = m->pose.pose.orientation;
        double siny = 2.0 * (q.w * q.z + q.x * q.y);
        double cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
        g_yaw0 = std::atan2(siny, cosy);
        g_init = true;
        ROS_INFO("takeoff point (odom): (%.2f, %.2f, %.2f) yaw=%.1f deg",
                 g_ox, g_oy, g_oz, g_yaw0 * 180.0 / M_PI);
    }
}

double wrapPi(double a)
{
    while (a >  M_PI) a -= 2.0 * M_PI;
    while (a < -M_PI) a += 2.0 * M_PI;
    return a;
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "circle_node");
    ros::NodeHandle nh;

    nh.param("center_x",  center_x,  1.20);
    nh.param("center_y",  center_y,  0.00);
    nh.param("radius",    radius,    1.00);
    nh.param("altitude",  altitude,  0.80);
    nh.param("speed",     speed,     0.60);
    nh.param("laps",      laps,      10);
    nh.param("direction", direction, 1);
    nh.param("theta0",    theta0,    M_PI);
    nh.param("px4_xy_p",  px4_xy_p,  0.95);
    nh.param("r_safe",    r_safe,    0.85);
    nh.param("arrive_tol", arrive_tol, 0.12);
    nh.param("if_debug",  if_debug,  1);

    if (radius < 0.90)
    {
        ROS_WARN("radius %.2f too small (use >= 0.90)", radius);
        radius = 0.90;
    }

    // 半径补偿：R_cmd² = radius² + (v/Kp)²
    const double R_cmd = std::sqrt(radius * radius + (speed / px4_xy_p) * (speed / px4_xy_p));
    const double omega = speed / R_cmd;   // target 角速度 rad/s

    ROS_INFO("=== circle_xj_simple (position control) ===");
    ROS_INFO("center=(%.2f, %.2f) R_des=%.2f R_cmd=%.2f alt=%.2f speed=%.2f dir=%d theta0=%.2f laps=%d",
             center_x, center_y, radius, R_cmd, altitude, speed, direction, theta0, laps);
    ROS_INFO("px4_xy_p=%.2f r_safe=%.2f arrive_tol=%.2f if_debug=%d  (预计单圈 %.2f s)",
             px4_xy_p, r_safe, arrive_tol, if_debug, 2.0 * M_PI * R_cmd / speed);

    ros::Subscriber state_sub = nh.subscribe("/mavros/state", 10, state_cb);
    ros::Subscriber odom_sub  = nh.subscribe("/mavros/local_position/odom", 20, odom_cb);
    ros::Publisher  sp_pub    = nh.advertise<mavros_msgs::PositionTarget>(
                                    "/mavros/setpoint_raw/local", 10);

    ros::ServiceClient arming_client  = nh.serviceClient<mavros_msgs::CommandBool>("mavros/cmd/arming");
    ros::ServiceClient setmode_client = nh.serviceClient<mavros_msgs::SetMode>("mavros/set_mode");

    ros::Rate rate(20);

    while (ros::ok() && !g_state.connected) { ros::spinOnce(); rate.sleep(); }
    while (ros::ok() && !g_has_odom)        { ros::spinOnce(); rate.sleep(); }
    while (ros::ok() && !g_init)            { ros::spinOnce(); rate.sleep(); }

    mavros_msgs::PositionTarget sp;
    sp.coordinate_frame = 1;   // FRAME_LOCAL_NED

    // 全位置控制：只发 position + yaw
    const uint16_t MASK_POS = 8 + 16 + 32 + 64 + 128 + 256 + 512 + 2048;  // 3064

    // 目标点（takeoff 系），自动加回 odom 偏移
    auto send_pos = [&](double tx, double ty, double tz)
    {
        sp.type_mask = MASK_POS;
        sp.position.x = tx + g_ox;
        sp.position.y = ty + g_oy;
        sp.position.z = tz + g_oz;
        sp.yaw = g_yaw0;
        sp.header.stamp = ros::Time::now();
        sp_pub.publish(sp);
    };

    enum S { TAKEOFF, HOLD, GOTO, CIRCLE, BRAKE, LAND, DONE };
    S st = TAKEOFF;

    ros::Time last_req  = ros::Time::now();
    ros::Time t_off_gnd = ros::Time(0);
    ros::Time t_hold    = ros::Time(0);
    ros::Time t_circle  = ros::Time(0);
    ros::Time t_lap     = ros::Time(0);
    ros::Time t_brake   = ros::Time(0);
    bool off_ground = false;
    bool land_sent  = false;

    double phi_prev = 0.0;
    double travel   = 0.0;
    int    lap      = 0;

    // 圆起点（用指令半径 R_cmd）
    const double sx = center_x + R_cmd * std::cos(theta0);
    const double sy = center_y + R_cmd * std::sin(theta0);

    while (ros::ok())
    {
        ros::spinOnce();

        // ---- OFFBOARD / 解锁 ----
        if (if_debug == 1)
        {
            if (g_state.mode != "OFFBOARD" && (ros::Time::now() - last_req).toSec() > 3.0)
            {
                mavros_msgs::SetMode sm;
                sm.request.custom_mode = "OFFBOARD";
                if (setmode_client.call(sm) && sm.response.mode_sent)
                    ROS_INFO("OFFBOARD enabled");
                last_req = ros::Time::now();
            }
            else if (!g_state.armed && (ros::Time::now() - last_req).toSec() > 3.0)
            {
                mavros_msgs::CommandBool cb;
                cb.request.value = true;
                if (arming_client.call(cb) && cb.response.success)
                    ROS_INFO("Vehicle armed");
                last_req = ros::Time::now();
            }
        }
        else
        {
            ROS_INFO_THROTTLE(2.0, "waiting RC OFFBOARD/arm ... mode=%s armed=%d",
                              g_state.mode.c_str(), g_state.armed ? 1 : 0);
        }

        const double x = cur_x(), y = cur_y(), z = cur_z();

        if (!off_ground && z > 0.05)
        {
            off_ground = true;
            t_off_gnd = ros::Time::now();
            ROS_INFO("[time] off_ground");
        }

        switch (st)
        {
        // ==================== 起飞（竖直）====================
        case TAKEOFF:
        {
            send_pos(0.0, 0.0, altitude);
            if (std::fabs(z - altitude) < 0.03)
            {
                st = HOLD;
                t_hold = ros::Time::now();
                ROS_INFO("takeoff reached z=%.2f", z);
            }
            break;
        }

        // ==================== 悬停 0.5 s ====================
        case HOLD:
        {
            send_pos(0.0, 0.0, altitude);
            if ((ros::Time::now() - t_hold).toSec() > 0.5)
            {
                st = GOTO;
                ROS_INFO("go to circle start (%.2f, %.2f)", sx, sy);
            }
            break;
        }

        // ==================== 飞到圆起点 ====================
        case GOTO:
        {
            send_pos(sx, sy, altitude);
            const double d = std::hypot(sx - x, sy - y);
            if (d < arrive_tol)
            {
                st = CIRCLE;
                t_circle = ros::Time::now();
                t_lap    = t_circle;
                phi_prev = std::atan2(y - center_y, x - center_x);
                travel   = 0.0;
                lap      = 0;
                ROS_INFO("circle start, phi=%.1f deg", phi_prev * 180.0 / M_PI);
            }
            break;
        }

        // ==================== 绕圈（全位置控制）====================
        case CIRCLE:
        {
            // 目标角按时间推进
            const double t = (ros::Time::now() - t_circle).toSec();
            const double theta = theta0 + direction * omega * t;

            // 计圈：用实际方位角累计
            {
                const double phi = std::atan2(y - center_y, x - center_x);
                const double dphi = wrapPi(phi - phi_prev);
                if (dphi * direction > 0.0)
                    travel += std::fabs(dphi);
                phi_prev = phi;
            }

            // 目标位置（在指令圆 R_cmd 上）
            double tx = center_x + R_cmd * std::cos(theta);
            double ty = center_y + R_cmd * std::sin(theta);

            // 内圈保护：实际半径太小 → 目标改到沿当前方向往外推
            const double r_now = std::hypot(x - center_x, y - center_y);
            if (r_now < r_safe)
            {
                const double phi_now = std::atan2(y - center_y, x - center_x);
                const double r_tgt = r_safe + 0.10;
                tx = center_x + r_tgt * std::cos(phi_now);
                ty = center_y + r_tgt * std::sin(phi_now);
                ROS_WARN_THROTTLE(0.5, "[guard] r=%.2f < %.2f -> push out", r_now, r_safe);
            }

            send_pos(tx, ty, altitude);

            const double r_des_now = std::hypot(x - center_x, y - center_y);

            // 每圈计时
            if (travel >= 2.0 * M_PI * (lap + 1))
            {
                lap++;
                const double lap_t = (ros::Time::now() - t_lap).toSec();
                ROS_INFO("[lap %d/%d] %.2f s  (r=%.2f)", lap, laps, lap_t, r_des_now);
                t_lap = ros::Time::now();
            }

            if (travel >= 2.0 * M_PI * laps)
            {
                ROS_INFO("[time] circle done, total %.2f s",
                         (ros::Time::now() - t_circle).toSec());
                st = BRAKE;
                t_brake = ros::Time::now();
            }
            break;
        }

        // ==================== 刹停 1 秒 ====================
        case BRAKE:
        {
            // 位置锁在当前点（全位置控制下，这就是“停”）
            send_pos(x, y, altitude);
            if ((ros::Time::now() - t_brake).toSec() > 1.0)
            {
                st = LAND;
                ROS_INFO("brake done -> AUTO.LAND");
            }
            break;
        }

        // ==================== 降落 ====================
        case LAND:
        {
            send_pos(x, y, altitude);
            if (!land_sent)
            {
                mavros_msgs::SetMode sm;
                sm.request.custom_mode = "AUTO.LAND";
                if (setmode_client.call(sm))
                    ROS_INFO("AUTO.LAND sent");
                land_sent = true;
            }
            if (z < 0.10 || !g_state.armed)
            {
                ROS_INFO("[time] touchdown, total %.2f s",
                         (ros::Time::now() - t_off_gnd).toSec());
                st = DONE;
            }
            if ((ros::Time::now() - t_brake).toSec() > 60.0)
            {
                ROS_WARN("land timeout -> done");
                st = DONE;
            }
            break;
        }

        case DONE:
            return 0;
        }

        ROS_INFO_THROTTLE(0.5, "st=%d pos=(%.2f,%.2f,%.2f) r=%.2f travel=%.1f deg",
                          (int)st, x, y, z,
                          std::hypot(x - center_x, y - center_y),
                          travel * 180.0 / M_PI);

        rate.sleep();
    }
    return 0;
}
