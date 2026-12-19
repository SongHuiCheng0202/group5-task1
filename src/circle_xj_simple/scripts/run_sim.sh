#!/bin/zsh
set -e
# ===========================================================================
#  circle_xj_simple 仿真一键启动（tmux 两窗格）
#
#  可用环境变量覆盖：
#    GROUP5_WS   工作空间路径（默认 ~/group5-task1）
#    SIM_LAUNCH  仿真 launch 命令（默认 "circle_sim circle_sim.launch"）
#    SIM_WAIT    等待仿真起来的秒数（默认 12）
#
#  两窗格：
#    Pane 0 : 仿真（PX4 + Gazebo）
#    Pane 1 : sleep SIM_WAIT; roslaunch circle_xj_simple circle.launch if_debug:=1
# ===========================================================================

SESSION="${CIRCLE_SIM_SESSION:-circle_sim_session}"
WS_DIR="${GROUP5_WS:-$HOME/group5-task1}"
SIM_LAUNCH="${SIM_LAUNCH:-circle_sim circle_sim.launch}"
SIM_WAIT="${SIM_WAIT:-12}"

if [ ! -f "$WS_DIR/devel/setup.zsh" ]; then
  echo "[run_sim] 找不到 $WS_DIR/devel/setup.zsh"
  echo "[run_sim] 请先在 $WS_DIR 编译：cd $WS_DIR && catkin_make"
  exit 1
fi

if tmux has-session -t "$SESSION" 2>/dev/null; then
  echo "[run_sim] tmux 会话 $SESSION 已存在，请先关闭：tmux kill-session -t $SESSION"
  exit 1
fi

tmux new-session -d -s "$SESSION" -n sim zsh

# Pane 0：仿真
tmux send-keys -t "$SESSION:sim.0" "source /opt/ros/noetic/setup.zsh; source $WS_DIR/devel/setup.zsh --extend; roslaunch $SIM_LAUNCH" C-m

# Pane 1：等待仿真起来后启动绕圆节点（仿真 if_debug:=1 自动 OFFBOARD+解锁）
tmux split-window -h -t "$SESSION:sim.0" zsh
tmux send-keys -t "$SESSION:sim.1" "sleep $SIM_WAIT; source /opt/ros/noetic/setup.zsh; source $WS_DIR/devel/setup.zsh --extend; roslaunch circle_xj_simple circle.launch if_debug:=1" C-m

tmux select-layout -t "$SESSION:sim" tiled
tmux attach-session -t "$SESSION"
