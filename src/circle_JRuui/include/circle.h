#pragma once

#include <algorithm>
#include <cmath>
#include <ros/ros.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/PositionTarget.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>
#include <nav_msgs/Odometry.h>
#include <tf/transform_datatypes.h>
#include <math.h>

#define ALTITUDE 0.8f

mavros_msgs::PositionTarget setpoint_raw;

// 飞控状态。
mavros_msgs::State current_state;
void state_cb(const mavros_msgs::State::ConstPtr &msg)
{
	current_state = *msg;
}

// 里程计与起飞初始位置。
tf::Quaternion quat;
nav_msgs::Odometry local_pos;
double roll, pitch, yaw;
float init_position_x_take_off = 0;
float init_position_y_take_off = 0;
float init_position_z_take_off = 0;
float init_yaw_take_off = 0;
bool flag_init_position = false;



void local_pos_cb(const nav_msgs::Odometry::ConstPtr &msg)
{
	local_pos = *msg;
	tf::quaternionMsgToTF(local_pos.pose.pose.orientation, quat);
	tf::Matrix3x3(quat).getRPY(roll, pitch, yaw);
	// 收到第一帧有效 odom 就把当前位置/朝向锁为起飞点（takeoff 系原点）。
	// 不要求 z != 0：地面 odom z 恰为 0 时会永远不锁存，节点会卡在等 flag_init_position。
	if (flag_init_position == false)
	{
		init_position_x_take_off = local_pos.pose.pose.position.x;
		init_position_y_take_off = local_pos.pose.pose.position.y;
		init_position_z_take_off = local_pos.pose.pose.position.z;
		init_yaw_take_off = yaw;
		flag_init_position = true;
	}
}

// ===========================================================================
//  通用“连续保持”计时器：条件连续成立 HOLD_SEC 秒才返回一次 true；
//  中途任何一拍不满足即清零重新计时。
// ===========================================================================
static constexpr double HOLD_SEC = 1.0;            // 到位/刹停的连续保持时间 [s]
static constexpr double ARRIVE_POS_TOL   = 0.08;   // 到位位置带 [m]
static constexpr double ARRIVE_SPEED_TOL = 0.08;   // 到位静止速度 [m/s]
static constexpr double ARRIVE_YAW_TOL   = 0.15;   // 到位偏航误差 [rad]
class ContinuousHold
{
public:
	double hold_sec;
	ros::Time since;

	explicit ContinuousHold(double sec = HOLD_SEC) : hold_sec(sec), since(0) {}

	bool update(bool condition)
	{
		const ros::Time now = ros::Time::now();
		if (!condition)
		{
			since = ros::Time(0);
			return false;
		}
		if (since.isZero() || now < since)
		{
			since = now;
			return false;
		}
		return (now - since).toSec() >= hold_sec;
	}

	void reset()
	{
		since = ros::Time(0);
	}
};

// ===========================================================================
//  点对点三次速度曲线巡航（mission_pos_cruise）
//
//  - 目标 (x, y, z) 为 takeoff 系；实际位置读 odom 后减起飞点偏移再比较；
//  - 只发 velocity + yaw（type_mask 忽略 position / acceleration / yaw_rate）；
//  - 距离 d 与临界距离 d0 比较：
//        d >= d0 : 匀速 set_V_max
//        d <  d0 : smoothstep(3r² - 2r³) 从 set_V_max 平滑降到 0（r = d/d0）
//    d0 = 0.990209 * V_max² / A_max；若起始距离 < d0，则按剩余距离反推实际
//    可用 V_max，保证加减速不超 A_max；
//  - 末端 0.8 m 内叠加最低趋近速度 0.10~0.35 m/s，避免曲线末端趋零；
//  - 到位判定：|Δx|,|Δy|,|Δz| < error_max、|yaw_error| < ARRIVE_YAW_TOL、
//    实际速度 < ARRIVE_SPEED_TOL，并且必须【连续 HOLD_SEC=1.0 s】才返回 true；
//    误差带内速度发 0 并复位曲线（离开误差带会重新规划剩余距离）。
// ===========================================================================

// 绕圈上限（只给 mission_circle 的 w_cap 用；由节点从 yaml 的 max_speed/max_acc 写入）
// ⚠ 不要给点对点巡航共用：短距离（如 0.2 m）用 A_max=4 会算出 ~0.9 m/s，
//   误差带边界仍有 0.45 m/s，入带即切 0 + 速度环滞后 → 冲出再拉回，形成震荡。
static float MISSION_V_MAX = 2.2f;   // 绕圈速度上限 [m/s]   ← yaml: max_speed
static float MISSION_A_MAX = 4.0f;   // 绕圈加速度上限 [m/s²] ← yaml: max_acc

// 点对点巡航的保守限幅（与绕圈分开）
static float CRUISE_V_MAX = 0.6f;    // [m/s]
static float CRUISE_A_MAX = 0.3f;    // [m/s²]

// 点对点巡航状态（目标切换检测 / 三次曲线状态 / 连续到位计时）
static bool   cruise_d_init_flag = false;
static double cruise_d0 = 0.0;
static double cruise_d_raw = 0.0;
static double cruise_set_vmax = 0.0;
static float  cruise_last_target_x = 0.0f;
static float  cruise_last_target_y = 0.0f;
static float  cruise_last_target_z = 0.0f;
static bool   cruise_last_target_valid = false;

// 到位连续计时：1.0 s
static ContinuousHold mission_arrival_check(HOLD_SEC);
// circle_done 刹停段的独立连续计时：1.0 s
static ContinuousHold circle_done_check(HOLD_SEC);

void mission_reset_navigation_state()
{
	cruise_d_init_flag = false;
	mission_arrival_check.reset();
}

bool mission_velicity_cruise(float x, float y, float z, float target_yaw,
							 float error_max, float V_max, float A_max)
{
	// 目标切换：重置速度曲线与到位计时（同一目标连续调用时保持计时）
	const float target_change_x = x - cruise_last_target_x;
	const float target_change_y = y - cruise_last_target_y;
	const float target_change_z = z - cruise_last_target_z;
	const float target_change = sqrt(target_change_x * target_change_x +
									 target_change_y * target_change_y +
									 target_change_z * target_change_z);
	if (!cruise_last_target_valid || target_change > 1e-6f)
	{
		mission_reset_navigation_state();
	}
	cruise_last_target_x = x;
	cruise_last_target_y = y;
	cruise_last_target_z = z;
	cruise_last_target_valid = true;

	if (error_max < 0.01f) error_max = 0.01f;

	// 实际位置：odom → takeoff 系
	const double cur_x = local_pos.pose.pose.position.x - init_position_x_take_off;
	const double cur_y = local_pos.pose.pose.position.y - init_position_y_take_off;
	const double cur_z = local_pos.pose.pose.position.z - init_position_z_take_off;

	const double now_distance_x = x - cur_x;   // 目标 − 当前（指向目标为正）
	const double now_distance_y = y - cur_y;
	const double now_distance_z = z - cur_z;
	const double d = sqrt(now_distance_x * now_distance_x +
						  now_distance_y * now_distance_y +
						  now_distance_z * now_distance_z);

	// 到位条件（位置带内 + 偏航带内 + 已降速），必须连续 HOLD_SEC(1.0 s) 成立
	const bool in_position =
		fabs(now_distance_x) < error_max &&
		fabs(now_distance_y) < error_max &&
		fabs(now_distance_z) < error_max;
	const double yaw_error = atan2(sin(target_yaw - yaw), cos(target_yaw - yaw));
	// “保持在一个位置”同时要求实际速度已降下来，避免在误差带内晃动凑满计时、
	// 带着残余速度交接给绕圈。
	const double speed_now = sqrt(local_pos.twist.twist.linear.x * local_pos.twist.twist.linear.x +
								  local_pos.twist.twist.linear.y * local_pos.twist.twist.linear.y +
								  local_pos.twist.twist.linear.z * local_pos.twist.twist.linear.z);
	const bool arrival_condition = in_position && fabs(yaw_error) < ARRIVE_YAW_TOL &&
									speed_now < ARRIVE_SPEED_TOL;
	const bool arrived = mission_arrival_check.update(arrival_condition);

	// 速度控制模式：忽略 position、acceleration、yaw_rate，只用 velocity + yaw
	setpoint_raw.type_mask = 1 + 2 + 4 + 64 + 128 + 256 + 2048;
	setpoint_raw.coordinate_frame = 1;
	setpoint_raw.yaw = target_yaw;
	setpoint_raw.header.stamp = ros::Time::now();

	if (V_max < 0.05f) V_max = 0.05f;
	if (A_max < 0.05f) A_max = 0.05f;

	if (in_position)
	{
		// 到位带内：零速度保持，复位曲线；若仍连续 HOLD_SEC 在带内才返回 true
		setpoint_raw.velocity.x = 0.0;
		setpoint_raw.velocity.y = 0.0;
		setpoint_raw.velocity.z = 0.0;
		cruise_d_init_flag = false;
	}
	else
	{
		if (!cruise_d_init_flag)
		{
			cruise_d0 = (0.990209 * V_max * V_max) / A_max;
			cruise_d_raw = d;
			if (cruise_d_raw < cruise_d0)
			{
				cruise_d0 = cruise_d_raw;
				cruise_set_vmax = sqrt((cruise_d0 * A_max) / 0.990209);
			}
			else
			{
				cruise_set_vmax = V_max;
			}
			cruise_d_init_flag = true;
		}

		double want_v = cruise_set_vmax;
		if (d < cruise_d0)
		{
			const double ratio = d / cruise_d0;
			want_v = cruise_set_vmax * (3.0 * ratio * ratio - 2.0 * ratio * ratio * ratio);
		}

		// 末端 0.8 m：保证最低趋近速度 0.10~0.35 m/s
		if (d < 0.8)
		{
			double terminal_v = 0.8 * d;
			if (terminal_v < 0.10) terminal_v = 0.10;
			if (terminal_v > 0.35) terminal_v = 0.35;
			if (terminal_v > cruise_set_vmax) terminal_v = cruise_set_vmax;
			if (want_v < terminal_v) want_v = terminal_v;
		}

		if (d > 1e-6)
		{
			setpoint_raw.velocity.x = want_v * now_distance_x / d;
			setpoint_raw.velocity.y = want_v * now_distance_y / d;
			setpoint_raw.velocity.z = want_v * now_distance_z / d;
		}
		else
		{
			setpoint_raw.velocity.x = 0.0;
			setpoint_raw.velocity.y = 0.0;
			setpoint_raw.velocity.z = 0.0;
		}
	}

	const double cmd_speed = sqrt(setpoint_raw.velocity.x * setpoint_raw.velocity.x +
								  setpoint_raw.velocity.y * setpoint_raw.velocity.y +
								  setpoint_raw.velocity.z * setpoint_raw.velocity.z);
	ROS_INFO_THROTTLE(0.5,
		"cruise: set_V=(%.3f,%.3f,%.3f) |v|=%.3f now_takeoff=(%.2f,%.2f,%.2f) "
		"target_takeoff=(%.2f,%.2f,%.2f) err=%.2f v_now=%.2f yaw_err=%.2f arrived=%d",
		setpoint_raw.velocity.x, setpoint_raw.velocity.y, setpoint_raw.velocity.z, cmd_speed,
		cur_x, cur_y, cur_z, x, y, z, d, speed_now, yaw_error, arrived ? 1 : 0);

	return arrived;
}

// mission_pos_cruise：位置目标为 takeoff 系，yaw 为绝对偏航。
// V_max / A_max 使用独立的保守巡航值 CRUISE_V_MAX / CRUISE_A_MAX。
bool mission_pos_cruise(float x, float y, float z, float target_yaw, float error_max)
{
	return mission_velicity_cruise(x, y, z, target_yaw, error_max,
								   CRUISE_V_MAX, CRUISE_A_MAX);
}

// ===========================================================================
//  精准降落（全流程都在头文件里；节点只需每拍调用 precision_land()）
//
//  用法：主循环 LAND 状态里：
//      if (precision_land()) { /* 已落地/上锁，切 DONE */ }
//
//  三阶段状态机（状态保存在本文件）：
//    [0] 刹车     : 锁当前 xy 与偏航，位置保持并清零速度/加速度
//                   （清掉 mission_circle 残留的前馈），等水平速度降到
//                   LAND_BRAKE_TOL 以下（或超时）。
//    [1] 定点下降 : 固定 xy/yaw，位置目标以 LAND_DESCEND_SPEED 线性下降，
//                   下降段同时给 vz 前馈（纯位置 P 跟踪斜坡有 v/Kp 的滞后）；
//                   降到离地面 LAND_HANDOVER_Z 时交给飞控。
//    [2] AUTO.LAND: 每 1 s 重试切 AUTO.LAND；等自动上锁或贴近地面静止
//                   判落地；超时兜底返回 true 防卡死。
//
//  坐标：位置目标全部是 odom 绝对坐标（飞控 setpoint 只认 odom 系）；
//        地面基准用 init_position_z_take_off（takeoff 原点 = 起飞点）。
// ===========================================================================
static constexpr double LAND_BRAKE_TOL        = 0.10;  // 水平速度低于此值算刹住 [m/s]
static constexpr double LAND_BRAKE_TIMEOUT    = 3.0;   // 刹车最长等待 [s]
static constexpr double LAND_DESCEND_SPEED    = 0.20;  // 下降速度 [m/s]
static constexpr double LAND_HANDOVER_Z       = 0.25;  // 距地面多少米交给 AUTO.LAND [m]
static constexpr double LAND_DESCEND_TIMEOUT  = 20.0;  // 下降最长等待 [s]
static constexpr double LAND_AUTOLAND_TIMEOUT = 30.0;  // AUTO.LAND 最长等待 [s]

static bool      pl_inited    = false;   // precision_land 内部状态是否已初始化
static int       pl_phase     = 0;       // 0=刹车, 1=定点下降, 2=AUTO.LAND
static double    pl_x         = 0.0;     // 降落锁定的 x（odom 绝对）
static double    pl_y         = 0.0;     // 降落锁定的 y（odom 绝对）
static double    pl_yaw       = 0.0;     // 降落锁定的偏航（绝对）
static double    pl_z0        = 0.0;     // 开始下降时的高度
static double    pl_ground_z  = 0.0;     // 起飞点地面高度（odom 绝对）
static ros::Time pl_phase_t;             // 当前阶段开始时刻
static bool      pl_mode_sent = false;   // AUTO.LAND 是否已成功下发
static ros::Time pl_last_mode_req;       // 上次尝试切 AUTO.LAND 的时刻

bool precision_land()
{
    const ros::Time now = ros::Time::now();
    const double px = local_pos.pose.pose.position.x;
    const double py = local_pos.pose.pose.position.y;
    const double pz = local_pos.pose.pose.position.z;
    const double vh = std::hypot(local_pos.twist.twist.linear.x,
                                 local_pos.twist.twist.linear.y);
    const double vz = local_pos.twist.twist.linear.z;

    // 地面基准：优先用锁存的起飞点高度；未锁存时用当前高度兜底（至少能走完流程）
    const double ground_z = flag_init_position
                          ? static_cast<double>(init_position_z_take_off) : pz;

    if (!pl_inited)
    {
        pl_inited        = true;
        pl_phase         = 0;
        pl_x             = px;
        pl_y             = py;
        pl_yaw           = yaw;
        pl_z0            = pz;
        pl_ground_z      = ground_z;
        pl_phase_t       = now;
        pl_mode_sent     = false;
        pl_last_mode_req = ros::Time(0);
        ROS_INFO("[land] start: pos(%.2f, %.2f, %.2f) h=%.2f z_ground=%.2f",
                 px, py, pz, pz - pl_ground_z, pl_ground_z);
    }

    // ---------------- 阶段 0：刹车 ----------------
    if (pl_phase == 0)
    {
        // 位置锁当前点，速度/加速度显式清零（不能留着 mission_circle 的最后一拍前馈）
        setpoint_raw.type_mask = 2048;       // 只忽略 yaw_rate；位置/速度/加速度全有效
        setpoint_raw.coordinate_frame = 1;
        setpoint_raw.position.x = pl_x;
        setpoint_raw.position.y = pl_y;
        setpoint_raw.position.z = pz;        // 先保持当前高度
        setpoint_raw.velocity.x = 0.0;
        setpoint_raw.velocity.y = 0.0;
        setpoint_raw.velocity.z = 0.0;
        setpoint_raw.acceleration_or_force.x = 0.0;
        setpoint_raw.acceleration_or_force.y = 0.0;
        setpoint_raw.acceleration_or_force.z = 0.0;
        setpoint_raw.yaw = pl_yaw;
        setpoint_raw.header.stamp = now;

        const bool brake_done = (vh < LAND_BRAKE_TOL) ||
                                ((now - pl_phase_t).toSec() > LAND_BRAKE_TIMEOUT);
        if (brake_done)
        {
            pl_phase   = 1;
            pl_phase_t = now;
            pl_z0      = pz;
            ROS_INFO("[land] brake done (vh=%.2f m/s) -> descend at %.2f m/s",
                     vh, LAND_DESCEND_SPEED);
        }
        return false;
    }

    // ---------------- 阶段 1：固定 xy / yaw，低速下降 ----------------
    if (pl_phase == 1)
    {
        const double z_hand = pl_ground_z + LAND_HANDOVER_Z;
        const double t      = (now - pl_phase_t).toSec();
        double z_cmd        = pl_z0 - LAND_DESCEND_SPEED * t;
        const bool ramping  = (z_cmd > z_hand);       // 还在下降段
        if (!ramping) z_cmd = z_hand;                 // 到达交接高度后停住目标

        setpoint_raw.type_mask = 2048;
        setpoint_raw.coordinate_frame = 1;
        setpoint_raw.position.x = pl_x;
        setpoint_raw.position.y = pl_y;
        setpoint_raw.position.z = z_cmd;
        setpoint_raw.velocity.x = 0.0;
        setpoint_raw.velocity.y = 0.0;
        // 下降段给 vz 前馈：纯位置 P 跟踪斜坡有 v/Kp 的滞后（Kp≈1 → 约 0.2 m），
        // 加前馈才跟得上；到交接高度后前馈清零，只做位置保持。
        setpoint_raw.velocity.z = ramping ? -LAND_DESCEND_SPEED : 0.0;
        setpoint_raw.acceleration_or_force.x = 0.0;
        setpoint_raw.acceleration_or_force.y = 0.0;
        setpoint_raw.acceleration_or_force.z = 0.0;
        setpoint_raw.yaw = pl_yaw;
        setpoint_raw.header.stamp = now;

        const bool low_enough = (pz - pl_ground_z) <= (LAND_HANDOVER_Z + 0.03);
        if (low_enough || ((now - pl_phase_t).toSec() > LAND_DESCEND_TIMEOUT))
        {
            pl_phase         = 2;
            pl_phase_t       = now;
            pl_mode_sent     = false;
            pl_last_mode_req = ros::Time(0);
            ROS_INFO("[land] descend done (z=%.2f, h=%.2f) -> AUTO.LAND",
                     pz, pz - pl_ground_z);
        }
        return false;
    }

    // ---------------- 阶段 2：AUTO.LAND ----------------
    // 继续保持交接高度悬停：切模式成功后飞控忽略它；切失败时它保证飞机不漂。
    setpoint_raw.type_mask = 2048;
    setpoint_raw.coordinate_frame = 1;
    setpoint_raw.position.x = pl_x;
    setpoint_raw.position.y = pl_y;
    setpoint_raw.position.z = pl_ground_z + LAND_HANDOVER_Z;
    setpoint_raw.velocity.x = 0.0;
    setpoint_raw.velocity.y = 0.0;
    setpoint_raw.velocity.z = 0.0;
    setpoint_raw.acceleration_or_force.x = 0.0;
    setpoint_raw.acceleration_or_force.y = 0.0;
    setpoint_raw.acceleration_or_force.z = 0.0;
    setpoint_raw.yaw = pl_yaw;
    setpoint_raw.header.stamp = now;

    // 请求 AUTO.LAND；失败每 1 s 重试
    if (!pl_mode_sent && (now - pl_last_mode_req).toSec() >= 1.0)
    {
        static ros::NodeHandle land_nh;
        static ros::ServiceClient set_mode_client =
            land_nh.serviceClient<mavros_msgs::SetMode>("mavros/set_mode");
        mavros_msgs::SetMode sm;
        sm.request.custom_mode = "AUTO.LAND";
        if (set_mode_client.call(sm) && sm.response.mode_sent)
            pl_mode_sent = true;
        pl_last_mode_req = now;
        ROS_INFO("[land] AUTO.LAND request %s",
                 pl_mode_sent ? "sent" : "failed, retry");
    }

    // 落地判据：飞控自动上锁，或已贴近地面且竖直速度很小
    const bool disarmed  = !current_state.armed;
    const bool on_ground = ((pz - pl_ground_z) < 0.04) && (std::fabs(vz) < 0.05);
    if (disarmed || on_ground)
    {
        ROS_INFO("[land] touchdown (armed=%d h=%.2f vz=%.2f)",
                 current_state.armed ? 1 : 0, pz - pl_ground_z, vz);
        pl_inited = false;   // 复位，下次任务可复用
        pl_phase  = 0;
        return true;
    }

    if ((now - pl_phase_t).toSec() > LAND_AUTOLAND_TIMEOUT)
    {
        ROS_WARN("[land] timeout waiting touchdown, treat as done");
        pl_inited = false;
        pl_phase  = 0;
        return true;
    }
    return false;
}

// 保持当前位置悬停。
bool hover_started = false;
ros::Time hover_last_time;
float hover_x = 0;
float hover_y = 0;
float hover_z = 0;
float hover_yaw = 0;
bool hover(float time_duration)
{
    if(!hover_started)
    {
        hover_last_time = ros::Time::now();
        hover_started = true;
        hover_x = local_pos.pose.pose.position.x;
        hover_y = local_pos.pose.pose.position.y;
        hover_z = local_pos.pose.pose.position.z;
        hover_yaw = yaw;
    }
    ros::Duration elapsed = ros::Time::now() - hover_last_time;
    setpoint_raw.type_mask = /*1 + 2 + 4 */ +8 + 16 + 32 + 64 + 128 + 256 + 512 /*+ 1024 */ + 2048;
    setpoint_raw.coordinate_frame = 1;
    setpoint_raw.position.x = hover_x;
    setpoint_raw.position.y = hover_y;
    setpoint_raw.position.z = hover_z;
    setpoint_raw.yaw = hover_yaw;
    ROS_INFO("Hovering at (%.2f, %.2f, %.2f) for %.2f seconds", hover_x, hover_y, hover_z, elapsed.toSec());
     // 如果已经过去超过 time_duration 秒，返回 true 并重置状态 
    if (elapsed.toSec() >= time_duration) {
        hover_started = false; // Reset for next hover
        return true;
    }
    return false;
}



/*=============================================================================
 *  mission_circle —— 绕圆飞行（位置 + 速度前馈 + 加速度前馈，相位锁相）
 *
 *  ---------------------------------------------------------------------------
 *  一、坐标系
 *  ---------------------------------------------------------------------------
 *  takeoff 系：原点 = 起飞点（init_position_*_take_off），轴与 odom(ENU) 平行，
 *              仅原点平移，不随起飞朝向旋转。
 *  本函数入参/内部计算/状态/日志都在 takeoff 系；odom 只出现在两个边界：
 *      读 local_pos    → 减起飞点偏移（odom → takeoff）
 *      写 setpoint_raw → 加起飞点偏移（takeoff → odom）
 *  本函数所有 yaw 均为绝对偏航；init_yaw_take_off 只用于日志显示相对朝向。
 *
 *  ---------------------------------------------------------------------------
 *  二、控制结构
 *  ---------------------------------------------------------------------------
 *  外环（本函数，~20 Hz）：
 *      · 相位 θ : PLL 把 θ 锁到飞机真实方位角 φ，参考点始终位于飞机当前
 *                 方位对应的圆环上（切向误差≈0，位置误差≈纯径向）
 *      · 径向   : k_v·(p_ref − p) 以速度形式叠加到速度指令
 *      · 起步   : ω 在 RAMP_T 内从 0 线性升到 w_base；斜坡段切向加速度前馈
 *                 a_t = r·ω̇ 同步给出
 *  内环（PX4，高频）：
 *      v_sp = v_ff + Kp_pos·(p_sp − p)        位置环（P）
 *      a_sp = a_ff + Kp_vel·(v_sp − v) + I    速度环（PI）
 *  三个 setpoint 字段同时有效（坐标量全部 ENU，MAVROS 负责转 NED）：
 *      position     = p_ref（圆上参考点）
 *      velocity     = v_ff + k_v(p_ref − p)，其中 v_ff = r·we·t̂
 *      acceleration = 向心项 + 切向项：
 *          向心 = −(v_t_meas² / r)·r̂   （v_t_meas：实测切向速度，机体系速度转 ENU 后投影）
 *          切向 = r·ω̇·t̂               （仅 RAMP_T 斜坡段非零）
 *      ⚠ 向心项必须用实测切向速度而不是参考 r·we²：起步速度环跟不上时，
 *        r·we² 远大于实际需要的 v_t²/r，会把飞机往圆心方向吸；按实测速度算
 *        则起步时向心前馈≈0，随速度建立平滑增大到 r·we²。
 *  k_v 与 PX4 的 Kp_pos 是同一误差上的两条并联 P 路径：总位置增益 = Kp_pos + k_v。
 *
 *  ---------------------------------------------------------------------------
 *  三、状态机（to_init_point / cir_done）
 *  ---------------------------------------------------------------------------
 *    to_init_point == false : 用 mission_pos_cruise 飞到圆周起点 (θ = theta0)
 *                             并转到该点切向偏航 θ0+π/2
 *    to_init_point == true  : 绕圈，直到 |θ − theta0| >= 2πn
 *    cir_done      == true  : 用 mission_pos_cruise 刹停保持，circle_done_check
 *                             连续 HOLD_SEC(1.0 s) 满足后 cir_final=true
 *  返回：true = 整段任务完成；false = 进行中（参数非法也返回 false）
 *
 *  ---------------------------------------------------------------------------
 *  四、安全边界
 *  ---------------------------------------------------------------------------
 *    1) w_cap = min( sqrt(MISSION_A_MAX/r), MISSION_V_MAX/r )：由绕圈限幅反推
 *       最大角速度，保证参考切向速度 r·we <= MISSION_V_MAX。
 *    2) PLL 修正并入 we 后再 min(w_cap, ...) 封顶，防止 PLL 瞬态超限。
 *    3) RAMP_T=1.5 s 软启动 + 切向加速度前馈，避免起步猛加速。
 *    4) K_GUARD：径向偏外(dr>0.08 m)主动降速，给飞控位置环留回拉余量。
 *    5) |dr| < 0.3r 门控锁相：偏太远不锁相，并避开圆心 atan2 奇异。
 *===========================================================================*/

/*----------------------------------------------------------------------------
 *  常量与参数
 *----------------------------------------------------------------------------*/
static constexpr double DT_NOMINAL = 0.02;   // 无时间戳时的名义步长（50 Hz）
static constexpr double DT_MIN     = 0.001;  // dt 下限，防除零/抖动
static constexpr double DT_MAX     = 0.2;    // dt 上限，防卡顿后单步跳太远
static constexpr double RAMP_T     = 1.5;    // 起转软启动时长 [s]：ω 在此时长内从 0 线性升到 w_base
                                             //   速度环时间常数≈0.56 s，斜坡过短会跟不上参考

static double K_TH    = 2.0;   // PLL 增益(1/s)，相位环时间常数 = 1/K_TH = 0.5 s
static double k_v     = 0.6;   // 径向修调(1/s)，与飞控 MPC_XY_P(≈0.95) 相加
                               //   置 0 即“纯位置环+前馈”，径向完全交给飞控
static double K_GUARD = 2.5;   // 半径守护斜率(1/m)：dr 超过 0.08 m 后按此降速；0 关闭

/*----------------------------------------------------------------------------
 *  状态（全部在 takeoff 系）
 *----------------------------------------------------------------------------*/
static double cir_theta  = 0.0;      // 参考相位 θ(rad)，takeoff 系极角
static double cir_w_eff  = 0.0;      // 实际角速度 = 标称(w_cmd) + PLL 修正 [rad/s]
static double cir_theta0 = 0.0;      // 起始相位（circle_start 复位用）
static double final_x, final_y;      // 绕完 n 圈时的实际位置（takeoff 系），作为刹停点
static double final_theta;           // 刹停偏航（绝对偏航，给 mission_pos_cruise）
static bool   cir_final  = false;    // 已停稳，整段完成
static bool   cir_done   = false;    // 圈数已满，进入刹停交接
static bool   to_init_point = false; // 已到圆周起点
static int    lap_cnt    = 0;        // 已完成整圈数（仅日志用）
static ros::Time lap_t0;             // 上一圈计时起点
static ros::Time cir_t0;             // 起转时刻（软启动起点）
static ros::Time cir_last_t;         // 上一拍时刻（算 dt）
static bool   cir_has_last = false;  // cir_last_t 是否有效（第一拍不差分）

/* wrapPi：把角度折到 (−π, π]。
 * PLL 中 φ−θ 跨 ±π 时（经过 −x 轴）atan2 会翻号，不折会出现 2π 假误差把 θ 踢飞。 */
inline double wrapPi(double a)
{
    while (a >  M_PI) a -= 2.0 * M_PI;
    while (a < -M_PI) a += 2.0 * M_PI;
    return a;
}

/* 每次重新开始任务时清状态，防止上一趟残留污染（尤其 cir_has_last）。 */
void circle_start()
{
    cir_theta = 0.0;   cir_theta0 = 0.0;   cir_w_eff = 0.0;
    cir_done  = false; cir_final  = false; to_init_point = false;
    cir_has_last = false; cir_last_t = ros::Time(0);
    lap_cnt = 0;
    final_x = final_y = final_theta = 0.0;
    // 复位三次速度曲线状态、到位计时、circle_done 计时
    mission_reset_navigation_state();
    cruise_last_target_valid = false;
    circle_done_check.reset();
}

/*----------------------------------------------------------------------------
 *  mission_circle —— 单拍调用（主循环 ~20 Hz）
 *
 *  入参（位置/角度均在 takeoff 系）：
 *      cx, cy, cz   圆心的 x, y 与飞行高度
 *      r            圆半径 (m)
 *      theta0       起始相位 (rad)，圆周起点 = (cx + r·cosθ0, cy + r·sinθ0)
 *      w            名义角速度 (rad/s)，会被 w_cap 截断
 *      n            绕飞圈数
 *      （绕圈速度/加速度上限用全局 MISSION_V_MAX / MISSION_A_MAX，由节点从
 *        yaml 的 max_speed / max_acc 读入；点对点巡航用 CRUISE_V_MAX/A_MAX）
 *      dt           时间步长；<= 0 表示按 ros::Time 自行差分（默认）
 *
 *  返回：true  = 整段任务完成（到位 → 绕 n 圈 → 刹停）
 *        false = 进行中（参数非法也返回 false，调用方需自行区分）
 *----------------------------------------------------------------------------*/
bool mission_circle(double cx, double cy, double cz, double r,
                    double theta0, double w, double n, double dt = -1.0)
{
    // 起飞点锁存值（odom ↔ takeoff 换算常数，全程不变）
    const double ox   = init_position_x_take_off;
    const double oy   = init_position_y_take_off;
    const double oz   = init_position_z_take_off;
    const double oyaw = init_yaw_take_off;

    if (r <= 0.0 || n <= 0.0) return false;   // 参数非法，直接拒绝

    /*========================================================================
     *  阶段 1：飞到圆周起点
     *  mission_pos_cruise 位置收 takeoff 系、yaw 收绝对偏航，直接给起点：
     *      (cx + r·cosθ0, cy + r·sinθ0, cz)，朝向取该点切向 θ0 + π/2
     *  这样进圆瞬间没有偏航跳变。未到位前本拍不输出任何绕圈前馈。
     *========================================================================*/
    if (!to_init_point)
    {
        if (mission_pos_cruise(cx + r * std::cos(theta0),
                               cy + r * std::sin(theta0),
                               cz,
                               wrapPi(M_PI / 2 + theta0), ARRIVE_POS_TOL))
        {
            to_init_point = true;
            cir_theta = theta0;              // 相位从 θ0 起算
            cir_w_eff = 0.0;                 // 前馈从 0 起（软启动）
            cir_t0    = ros::Time::now();    // 软启动计时起点
            lap_cnt   = 0;
            lap_t0    = cir_t0;
        }
        else {
            return false;                    // 仍在飞向起点
        }
    }

    /*========================================================================
     *  时间步长
     *  夹在 [DT_MIN, DT_MAX]：下限防除零，上限防卡顿后单步跳变过大
     *  （位置/速度/加速度前馈同时跳变会被飞控硬拽）。固定调用节奏下也可
     *  直接传入 dt。
     *========================================================================*/
    if (dt <= 0.0) {
        const ros::Time now = ros::Time::now();
        dt = cir_has_last ? (now - cir_last_t).toSec() : DT_NOMINAL;
        cir_last_t   = now;
        cir_has_last = true;
        dt = std::max(DT_MIN, std::min(DT_MAX, dt));
    }

    /*========================================================================
     *  阶段 3：绕完刹停交接（必须提前 return）
     *
     *  mission_pos_cruise 自己会写 setpoint_raw；若本函数继续往下写，
     *  两套控制器会覆盖同一个结构体（谁生效看调用顺序），因此提前 return。
     *  mission_pos_cruise 的 type_mask 忽略加速度，上一拍的加速度不会被用。
     *  final_theta 是绝对偏航（与 mission_pos_cruise 接口一致）。
     *========================================================================*/
    if (cir_done)
    {
        // 刹停交接：速度三次曲线接管（其内部也有“连续 1.0 s 到位”计时，
        // 这里忽略其返回值，仅用它的 velocity/yaw 指令；完成判定由下面的
        // circle_done_check 独立计时，两个计时并行，总等待约 1.0 s）。
        mission_pos_cruise(final_x, final_y, cz, final_theta, ARRIVE_POS_TOL);

        // circle_done 独立计时：位置误差、偏航、水平速度同时满足并【连续 1.0 s】
        const double cur_x = local_pos.pose.pose.position.x - ox;
        const double cur_y = local_pos.pose.pose.position.y - oy;
        const double cur_z = local_pos.pose.pose.position.z - oz;
        const bool hold_ok =
            std::fabs(cur_x - final_x) < ARRIVE_POS_TOL &&
            std::fabs(cur_y - final_y) < ARRIVE_POS_TOL &&
            std::fabs(cur_z - cz) < ARRIVE_POS_TOL &&
            std::fabs(wrapPi(yaw - final_theta)) < ARRIVE_YAW_TOL &&
            std::hypot(local_pos.twist.twist.linear.x,
                       local_pos.twist.twist.linear.y) < ARRIVE_SPEED_TOL;

        if (circle_done_check.update(hold_ok))
        {
            ROS_INFO("circle_done: 连续 %.2f s 保持终点完成", HOLD_SEC);
            cir_final = true;
        }
        return cir_final;
    }

    /*========================================================================
     *  读当前状态：odom → takeoff 系
     *  odom 有 10~30 ms 估计延迟，这里不做补偿（前馈/线反馈已覆盖，
     *  额外补延迟只会引入新的偏差）。
     *========================================================================*/
    const double x  = local_pos.pose.pose.position.x - ox;
    const double y  = local_pos.pose.pose.position.y - oy;
    const double dx = x - cx;                 // 相对圆心位移（takeoff 系）
    const double dy = y - cy;
    const double dr = std::hypot(dx, dy) - r; // 径向误差：>0 在圆外，<0 在圆内

    /*========================================================================
     *  角速度上限 + 软启动
     *
     *  w_cap：a = w²·r <= A_MAX 且 v = w·r <= V_MAX，两条取小。
     *  软启动：进圆后前馈角速度在 RAMP_T 内从 0 线性加到 w_base。
     *========================================================================*/
    // 绕圈上限取全局 MISSION_V_MAX / MISSION_A_MAX（yaml: max_speed / max_acc）
    const double vmax = static_cast<double>(MISSION_V_MAX);
    const double amax = static_cast<double>(MISSION_A_MAX);
    const double w_cap = std::min(std::sqrt(amax / std::max(r, 1e-3)), vmax / r);
    const double w_base = std::min(w, w_cap);
    const double ramp = std::min(1.0, std::max(0.0, (ros::Time::now() - cir_t0).toSec() / RAMP_T));
    double w_cmd = w_base * ramp;
    // 切向加速度前馈：软启动斜坡段 ω̇ = w_base / RAMP_T，斜坡结束后为 0
    const double w_dot_ff = (ramp < 1.0) ? (w_base / RAMP_T) : 0.0;

    /*========================================================================
     *  相位锁相（外环唯一的“角度修正”）
     *
     *  θ̇ = w + K_TH·(φ − θ)，φ = atan2(dy, dx) 为飞机真实方位角。
     *  稳态 θ 与 φ 同相位 → 参考点始终在飞机当前方向对应的圆环点上，
     *  位置误差自动退化成纯径向（切向≈0），正好由飞控位置环 / k_v 处理。
     *
     *  |dr| < 0.3r 门控：偏太远时不锁相，并避开圆心 atan2 奇异。
     *  dθ 夹 ±0.2 rad：单拍修正量 ~ K_TH·0.2·dt ≈ 0.008 rad，限流防噪声抖动。
     *========================================================================*/
    double dth = 0.0;
    if (std::fabs(dr) < 0.3 * r)
        dth = std::max(-0.2, std::min(0.2, wrapPi(std::atan2(dy, dx) - cir_theta)));

    /*========================================================================
     *  半径守护：偏外就主动降速
     *  amax 设乐观（超过飞机实际能力）时，向心不够 → 往外漂 → 位置环拉回能力
     *  有限（MPC_XY_P≈0.95 很软）→ 越飞越外的正反馈。降速能同时降低 a_ff 与
     *  v_ff，让“转得过来”重新成立。只在圆外方向额外作用；偏内由位置环拉大。
     *========================================================================*/
    if (dr > 0.08)
        w_cmd *= std::max(0.35, 1.0 - K_GUARD * (dr - 0.08));

    /*========================================================================
     *  合成实际角速度，并二次封顶
     *
     *  ⚠ 必须在这里再 min(w_cap, …)：PLL 修正最多 +0.4 rad/s，
     *    不封顶则 a_ff = r·we² 会超过 amax，前面所有安全边界失效。
     *========================================================================*/
    cir_w_eff = std::min(w_cap, std::max(0.0, w_cmd + K_TH * dth));
    cir_theta += cir_w_eff * dt;              // 相位唯一来源（积分）

    // 日志：位置 takeoff 系，偏航折算成相对起飞朝向
    ROS_INFO("circle[to-frame]: pos(%.2f, %.2f) theta=%.0f deg yaw_rel=%.0f deg lap=%.2f/%.0f",
             x, y,
             cir_theta * 180.0 / M_PI,
             wrapPi(yaw - oyaw) * 180.0 / M_PI,
             (cir_theta - theta0) / (2.0 * M_PI), n);

    /*========================================================================
     *  参考轨迹与前馈
     *
     *      p(θ)  = (cx + r cosθ, cy + r sinθ, cz)        ← position
     *      v_ff  = r·we·t̂,  t̂ = (−sinθ, cosθ)           ← velocity 前馈
     *      a_ff  = −(v_t_meas²/r)·r̂ + r·ω̇·t̂
     *              r̂ = (cosθ, sinθ)，v_t_meas 为实测切向速度；
     *              ω̇ 仅在 RAMP_T 斜坡段 = w_base/RAMP_T，之后为 0。
     *  向心方向朝圆心 (−r̂)，大小取实测 v_t²/r（不是参考 r·we²），原因见上方说明。
     *========================================================================*/
    const double ct = std::cos(cir_theta);
    const double st = std::sin(cir_theta);
    const double px = cx + r * ct;
    const double py = cy + r * st;
    const double pz = cz;
    const double we = cir_w_eff;

    const double vxr = -r * we * st;        // 切向速度前馈
    const double vyr =  r * we * ct;

    // ---- 加速度前馈：实测切向速度向心 + 切向加速度前馈 ----
    // 1) local_pos.twist 是机体系(FLU)速度（MAVROS odom 约定），先转到 ENU，
    //    再投影到当前切向 t̂=(-sinθ, cosθ) 得到实际切向速度 v_t：
    const double bx = local_pos.twist.twist.linear.x;
    const double by = local_pos.twist.twist.linear.y;
    const double vx_enu = std::cos(yaw) * bx - std::sin(yaw) * by;
    const double vy_enu = std::sin(yaw) * bx + std::cos(yaw) * by;
    const double v_t_meas = -vx_enu * st + vy_enu * ct;
    const double v_t_pos  = std::max(0.0, v_t_meas);
    // 向心项按实测速度 v_t²/r（不是参考 r·we²）：
    //   起步速度环跟不上时 r·we² 远大于实际需要的 v_t²/r，多出的向内加速度
    //   会把飞机往圆心/柱子吸；按实测速度算则起步≈0，随速度建立自然增大。
    const double a_in_meas = -(v_t_pos * v_t_pos / r);
    // 2) 切向加速度前馈 a_t = r·ω̇（仅软启动斜坡段），减少速度环建速滞后
    const double a_t_ff = r * w_dot_ff;
    const double axr = a_in_meas * ct - a_t_ff * st;   // 向心 + 切向
    const double ayr = a_in_meas * st + a_t_ff * ct;

    /*========================================================================
     *  径向修调（k_v）：vx/vy = v_ff + k_v·(p_ref − p)
     *
     *  锁相把切向误差压到≈0，因此 (p_ref − p) 几乎纯径向，等价于一条独立的
     *  径向 P 环；与飞控位置环输出叠加 → 总位置增益 Kp_pos + k_v。
     *  k_v=0 时退化为“纯位置环 + 前馈”，径向全交给飞控。
     *  想同时调大时注意阻尼：ζ ≈ Kv/(2·sqrt(Kθ·Kv))，Kθ 越大 ζ 越小。
     *========================================================================*/
    const double vx = vxr + k_v * (px - x);
    const double vy = vyr + k_v * (py - y);

    /*========================================================================
     *  写 setpoint_raw：takeoff 系 → odom（加回起飞点偏移）
     *
     *  type_mask 只置 IGNORE_YAW_RATE：position / velocity / acceleration 全有效。
     *  coordinate_frame = FRAME_LOCAL_NED：MAVROS 内部把 ENU 数值转成 FCU 的 NED
     *  （数值仍按 ENU 填：z 向上、yaw 逆时针）。
     *  yaw 用绝对偏航（cir_theta + π/2）；不写 yaw_rate → 不会自转。
     *  acceleration_or_force.z 显式写 0，防残留值被当作有效加速度。
     *========================================================================*/
    setpoint_raw.type_mask       = mavros_msgs::PositionTarget::IGNORE_YAW_RATE;
    setpoint_raw.coordinate_frame = mavros_msgs::PositionTarget::FRAME_LOCAL_NED;
    setpoint_raw.position.x = px + ox;
    setpoint_raw.position.y = py + oy;
    setpoint_raw.position.z = pz + oz;
    setpoint_raw.velocity.x = vx;
    setpoint_raw.velocity.y = vy;
    setpoint_raw.velocity.z = 0.0;
    setpoint_raw.acceleration_or_force.x = axr;
    setpoint_raw.acceleration_or_force.y = ayr;
    setpoint_raw.acceleration_or_force.z = 0.0;
    setpoint_raw.yaw = wrapPi(cir_theta + M_PI / 2);         // 切向朝向（绝对偏航）
    setpoint_raw.header.stamp = ros::Time::now();

    /*========================================================================
     *  圈数统计 + 每圈耗时
     *  |θ − θ0| 是“真实转过的几何角度”（锁相会让 θ 有微调），不是名义时间。
     *========================================================================*/
    const int laps_now = static_cast<int>(std::fabs(cir_theta - theta0) / (2.0 * M_PI));
    if (laps_now > lap_cnt) {
        ROS_INFO("[lap %d] %.2f s", laps_now, (ros::Time::now() - lap_t0).toSec());
        lap_cnt = laps_now;
        lap_t0  = ros::Time::now();
    }

    /*========================================================================
     *  终止判据：转过 n 圈后进入刹停交接
     *  final_x/y 取实际位置（不是参考点）；final_theta 用绝对偏航。
     *  下一次调用会进入顶部 cir_done 分支，由 mission_pos_cruise 接手指停。
     *========================================================================*/
    if (!cir_done && std::fabs(cir_theta - theta0) >= 2.0 * M_PI * n)
    {
        final_x = x;
        final_y = y;
        final_theta = wrapPi(cir_theta + M_PI / 2);   // 绝对偏航（给 mission_pos_cruise）
        cir_done = true;
        circle_done_check.reset();                   // 刹停 1.0 s 计时从进入本阶段开始
    }

    return cir_final;
}
