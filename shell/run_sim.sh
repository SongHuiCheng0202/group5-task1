#!/usr/bin/env bash
set -e
# =============================================================================
# 仿真一键启动脚本（按你实际能起 PX4 的 zsh 环境重写）
#
# 本脚本 Pane 1 复刻你 ./zsh 里的环境设置：
#   source ~/PX4-Autopilot/Tools/simulation/gazebo/setup_gazebo.bash \
#          ~/PX4-Autopilot ~/PX4-Autopilot/build/px4_sitl_default
#   PX4_DIR / SITL = .../Tools/simulation/gazebo/sitl_gazebo
#   ROS_PACKAGE_PATH 追加 PX4_DIR、SITL、Tools/sitl_gazebo
#   GAZEBO_PLUGIN_PATH / GAZEBO_MODEL_PATH / LD_LIBRARY_PATH 指向 build 目录
#   SVGA_VGPU10=0 / MESA_GL_VERSION_OVERRIDE=3.3 / LIBGL_DRI3_DISABLE=1
#   （VMware 软件渲染）
# 你的 PX4 是旧版 Tools/simulation/gazebo/ 布局，之前脚本找的是
# gazebo-classic 目录，所以 PX4 起不来 —— 这里已按你的路径改。
#
# 前置：
#   1. 工作空间已编译（默认 ~/group5-task1；若没 devel 会自动尝试 ~/air）：
#          cd ~/group5-task1 && catkin_make
#      也可显式指定：GROUP5_WS=~/group5-task1 ./run_sim.sh
#   2. PX4 已编过 SITL，存在 ~/PX4-Autopilot/build/px4_sitl_default/build_gazebo
#      （可 PX4_DIR=... 覆盖）。
#
# 三个窗格：
#   Pane 0 : roscore
#   Pane 1 : 上面那套环境 + roslaunch circle_sim circle_sim.launch
#            （内含 $(find px4)/launch/mavros_posix_sitl.launch：
#              PX4 SITL + Gazebo + MAVROS，世界 circle_sim/worlds/circle.world）
#   Pane 2 : sleep 15 后 source 工作空间 + roslaunch circle_group5 circle.launch if_debug:=1
#            （仿真没有遥控器，if_debug:=1 让节点自动 OFFBOARD、自动解锁）
#
# 退出：Ctrl-b d 暂离界面；tmux kill-session -t ros_sim 结束全部进程。
# =============================================================================

SESSION="${SIM_SESSION:-ros_sim}"
PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
SITL_DIR="$PX4_DIR/Tools/simulation/gazebo/sitl_gazebo"
GAZEBO_BUILD="$PX4_DIR/build/px4_sitl_default/build_gazebo"
SETUP_GAZEBO="$PX4_DIR/Tools/simulation/gazebo/setup_gazebo.bash"

# 工作空间：优先 ~/group5-task1；若没编译过 devel，则回退到 ~/air
if [ -n "${GROUP5_WS:-}" ]; then
  WS_DIR="$GROUP5_WS"
elif [ -f "$HOME/group5-task1/devel/setup.bash" ]; then
  WS_DIR="$HOME/group5-task1"
elif [ -f "$HOME/air/devel/setup.bash" ]; then
  WS_DIR="$HOME/air"
else
  WS_DIR="$HOME/group5-task1"
fi

if [ ! -f "$WS_DIR/devel/setup.bash" ]; then
  echo "[run_sim] 找不到 $WS_DIR/devel/setup.bash"
  echo "[run_sim] 请先在 $WS_DIR 下编译：cd $WS_DIR && catkin_make"
  echo "[run_sim] 或指定工作空间：GROUP5_WS=~/你的ws ./run_sim.sh"
  exit 1
fi

if [ ! -d "$PX4_DIR" ]; then
  echo "[run_sim] 找不到 PX4-Autopilot：$PX4_DIR（可用 PX4_DIR=... 覆盖）"
  exit 1
fi

if [ ! -f "$SETUP_GAZEBO" ]; then
  echo "[run_sim] 找不到 $SETUP_GAZEBO"
  echo "[run_sim] 你的 PX4 不是 Tools/simulation/gazebo/ 布局？请确认 PX4_DIR 再跑"
  exit 1
fi

if [ ! -d "$SITL_DIR/models" ]; then
  echo "[run_sim] 警告：$SITL_DIR/models 不存在，GAZEBO_MODEL_PATH 可能不完整"
fi

if tmux has-session -t "$SESSION" 2>/dev/null; then
  echo "[run_sim] tmux 会话 $SESSION 已存在，请先关闭：tmux kill-session -t $SESSION"
  exit 1
fi

# 创建会话和第一个窗口。
tmux new-session -d -s "$SESSION" -n sim bash
tmux set-window-option -t "$SESSION:sim" pane-base-index 0

# Pane 0：ROS 主服务。
tmux send-keys -t "$SESSION:sim.0" 'roscore' C-m

# Pane 1：按你 zsh 的环境变量来（bash 语法完全一致），然后启动仿真。
tmux split-window -h -t "$SESSION:sim.0" bash
SIM_CMD="sleep 3; \
source $WS_DIR/devel/setup.bash --extend; \
source $SETUP_GAZEBO $PX4_DIR $PX4_DIR/build/px4_sitl_default --extend || source $SETUP_GAZEBO $PX4_DIR $PX4_DIR/build/px4_sitl_default; \
export PX4_DIR=$PX4_DIR; \
export SITL=$SITL_DIR; \
export ROS_PACKAGE_PATH=$PX4_DIR:$SITL_DIR:\$ROS_PACKAGE_PATH; \
export GAZEBO_PLUGIN_PATH=$GAZEBO_BUILD:\$GAZEBO_PLUGIN_PATH; \
export GAZEBO_MODEL_PATH=$SITL_DIR/models:\$GAZEBO_MODEL_PATH; \
export LD_LIBRARY_PATH=$GAZEBO_BUILD:\$LD_LIBRARY_PATH; \
export ROS_PACKAGE_PATH=\$ROS_PACKAGE_PATH:$PX4_DIR; \
export ROS_PACKAGE_PATH=\$ROS_PACKAGE_PATH:$PX4_DIR/Tools/sitl_gazebo; \
export SVGA_VGPU10=0; \
export MESA_GL_VERSION_OVERRIDE=3.3; \
export LIBGL_DRI3_DISABLE=1; \
roslaunch circle_sim circle_sim.launch"
tmux send-keys -t "$SESSION:sim.1" "$SIM_CMD" C-m

# Pane 2：本组绕圆任务；仿真没有遥控器，if_debug:=1 让节点自动 OFFBOARD/解锁。
tmux split-window -h -t "$SESSION:sim.1" bash
tmux send-keys -t "$SESSION:sim.2" "sleep 15; source $WS_DIR/devel/setup.bash --extend; roslaunch circle_group5 circle.launch if_debug:=1" C-m

# 整理分屏并打开会话。
tmux select-layout -t "$SESSION:sim" tiled
tmux attach-session -t "$SESSION"

