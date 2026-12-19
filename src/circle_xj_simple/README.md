# circle_xj_simple —— 绕方柱十圈（全位置控制保底版）

> 第一讲 · 绕方柱十圈 · 组内成员 **徐婧 (xj)** 的版本
> 单文件 C++ 节点，**全位置控制**（只发 `/mavros/setpoint_raw/local` 的 position + yaw），
> 作为“能跑就行”的保底方案。

---

## 一、目录结构

```
circle_xj_simple/
├── package.xml
├── CMakeLists.txt
├── README.md
├── config/
│   └── circle.yaml          # 所有参数
├── launch/
│   └── circle.launch        # 启动节点
├── scripts/
│   ├── run_sim.sh           # 仿真一键启动（tmux 两窗格）
│   └── run_flight.sh        # 实飞一键启动（tmux 三窗格）
└── src/
    └── circle_node.cpp      # 节点源码（全位置控制）
```

---

## 二、依赖

- ROS Noetic（`roscpp`、`std_msgs`、`geometry_msgs`、`nav_msgs`、`mavros_msgs`）
- MAVROS 已在运行时

---

## 三、放到工作空间并编译

```bash
cp -r circle_xj_simple ~/circle_group5_ws/src/

chmod +x ~/circle_group5_ws/src/circle_xj_simple/scripts/*.sh

cd ~/circle_group5_ws
catkin_make --pkg circle_xj_simple
```

> ⚠️ 若工作空间里已有别的包也定义 `add_executable(circle_node ...)` 会冲突，
> 删掉/改名那个包即可（之前 `circle_xj` 就已删除）。

---

## 四、运行

### 仿真（自动 OFFBOARD + 解锁）

```bash
roslaunch circle_xj_simple circle.launch if_debug:=1
```

或一键脚本：

```bash
cd ~/circle_group5_ws/src/circle_xj_simple/scripts
./run_sim.sh
```

> 默认仿真 launch 为 `circle_sim circle_sim.launch`，可用 `SIM_LAUNCH=...` 覆盖。

### 实飞（遥控器切 OFFBOARD / 解锁）

```bash
roslaunch circle_xj_simple circle.launch if_debug:=0
```

或：

```bash
./run_flight.sh
```

---

## 五、日志

```
=== circle_xj_simple (position control) ===
center=(1.20, 0.00) R_des=1.00 R_cmd=1.18 alt=0.80 speed=0.60 dir=1 theta0=3.14 laps=10
px4_xy_p=0.95 r_safe=0.85 arrive_tol=0.12 if_debug=1  (预计单圈 12.36 s)
takeoff point (odom): (0.00, 0.00, 0.10) yaw=0.0 deg
OFFBOARD enabled
Vehicle armed
[time] off_ground
takeoff reached z=0.80
go to circle start (0.02, 0.00)
circle start, phi=180.0 deg
[lap 1/10] 12.40 s  (r=1.01)
[lap 2/10] 12.36 s  (r=1.00)
...
[time] circle done, total 123.6 s
brake done -> AUTO.LAND
AUTO.LAND sent
[time] touchdown, total 133.0 s
```

**每圈时间 ≈ `2π·R_cmd / speed`**（默认 ≈ 12.4 s）。

---

## 六、参数（`config/circle.yaml`）

| 参数 | 默认 | 说明 |
|---|---|---|
| `center_x` / `center_y` | 1.2 / 0.0 | 柱心相对起飞点（takeoff 系） |
| `radius` | 1.00 | **期望的实际飞行半径**（不小于 0.90） |
| `altitude` | 0.8 | 绕飞高度 |
| `speed` | 0.60 | 期望切向速度（位置控制下由目标点移动速度决定，建议 0.5~0.8） |
| `laps` | 10 | 圈数 |
| `direction` | 1 | +1 逆时针，-1 顺时针 |
| `theta0` | π | 起始相位（π = 圆心 -x 侧，靠近起飞点） |
| `px4_xy_p` | 0.95 | PX4 位置环增益 `MPC_XY_P`，用于半径补偿 |
| `r_safe` | 0.85 | 内圈保护半径（实际半径小于它 → 目标点改到外侧） |
| `arrive_tol` | 0.12 | 起飞/圆起点到点判定 |
| `if_debug` | 0 | 1 = 自动 OFFBOARD+解锁（仿真）；实飞用 0 |

---

## 七、控制逻辑

| 阶段 | 做什么 |
|---|---|
| TAKEOFF | 位置目标 `(0, 0, altitude)` → 竖直上升 |
| HOLD | 悬停 0.5 s |
| GOTO | 位置目标 = 圆周起点 `(cx + R_cmd·cosθ0, cy + R_cmd·sinθ0)` |
| CIRCLE | 位置目标 = 圆周上的点，角度 `θ = θ0 + dir·ω·t`，`ω = speed / R_cmd`；内圈保护；计圈用实际方位角累计 |
| BRAKE | 位置目标 = 当前点，保持 1 s |
| LAND | 切 `AUTO.LAND`，等触地/上锁 |

**全位置控制**：`type_mask = 3064`（忽略 velocity / acceleration / force / yaw_rate，只用 position + yaw）。

### 半径补偿（重要）

PX4 位置环是 P 控制（`vel_sp = Kp · pos_err`，`Kp = MPC_XY_P ≈ 0.95`）。
跟踪移动点时会有相位滞后 Δ，**实际半径** = `R_cmd · cosΔ`，**切向速度** = `Kp · R_cmd · sinΔ`。

为了让实际半径等于 `radius`、速度等于 `speed`，代码自动算指令半径：

```
R_cmd = sqrt(radius² + (speed / Kp)²)
```

默认 1.0 / 0.6 / 0.95 → `R_cmd ≈ 1.183`，实际半径 ≈ 1.0，速度 ≈ 0.6 m/s。

> 如果改了 `MPC_XY_P`（比如调到 2.0），把 `px4_xy_p` 也跟着改，补偿才准。

---

## 八、常见问题

| 现象 | 处理 |
|---|---|
| 起飞不直 | 检查 `if_debug`（仿真 1 / 实飞 0）与遥控器 OFFBOARD 状态 |
| 绕到柱子反方向 | `center_x` 符号取反（-1.2） |
| 实际半径偏小、离柱子太近 | 加大 `radius`，或提高 `px4_xy_p` 的准确性；看日志 `r=...` |
| 一圈时间不是 ~12 s | 看 `[lap]`；确认 yaml 的 `speed` 没被别的值覆盖 |
| 走得很慢 | 位置控制本身比速度控制慢；想快可提高 `speed`（同时看实际半径） |

---

## 九、和“纯速度版”的区别

| | 纯速度版（旧） | **全位置控制版（当前）** |
|---|---|---|
| 指令 | `type_mask = 2503`（velocity + yaw） | **`type_mask = 3064`（position + yaw）** |
| 姿态漂移 | 速度环无位置保持 | 位置环自己拉回 |
| 速度 | 快，可控 | 慢（受 PX4 位置环增益限制），但稳 |
| 半径 | 由切向/径向速度决定 | 自动补偿，实际 ≈ `radius` |
