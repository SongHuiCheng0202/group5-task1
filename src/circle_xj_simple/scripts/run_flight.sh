#!/bin/zsh
set -e
# ===========================================================================
#  circle_xj_simple 实飞一键启动（tmux 三窗格）
#
#  前置：
#    1) 本仓库已放到机载电脑：~/group5-task1（可用 GROUP5_WS 覆盖）
#       且已经编译过（生成 devel/setup.zsh）：cd ~/group5-task1 && catkin_make
#    2) 飞控连接 / 雷达 / 定位 仍由 fly_demo 包的 utils.launch 启动
#
#  三窗格：
#    Pane 0 : roscore
#    Pane 1 : sleep 3; roslaunch fly_demo utils.launch
#    Pane 2 : sleep 8; source 工作空间; roslaunch circle_xj_simple circle.launch if_debug:=0
#             （实飞 if_debug=0：OFFBOARD/解锁由遥控器操作）
#
#  退出：Ctrl-b d detach；结束会话：tmux kill-session -t ros_session
# ===========================================================================

SESSION="${CIRCLE_TMUX_SESSION:-ros_session}"
WS_DIR="${GROUP5_WS:-$HOME/group5-task1}"

if [ ! -f "$WS_DIR/devel/setup.zsh" ]; then
  echo "[run_flight] 找不到 $WS_DIR/devel/setup.zsh"
  echo "[run_flight] 请先在 $WS_DIR 编译：cd $WS_DIR && catkin_make"
  exit 1
fi

if tmux has-session -t "$SESSION" 2>/dev/null; then
  echo "[run_flight] tmux 会话 $SESSION 已存在，请先关闭：tmux kill-session -t $SESSION"
  exit 1
fi

tmux new-session -d -s "$SESSION" -n main_nodes zsh
tmux set-window-option -t "$SESSION:main_nodes" pane-base-index 0

# Pane 0：ROS 主服务
tmux send-keys -t "$SESSION:main_nodes.0" 'roscore' C-m

# Pane 1：飞控连接、雷达和定位（沿用 fly_demo 的 utils.launch）
tmux split-window -h -t "$SESSION:main_nodes.0" zsh
tmux send-keys -t "$SESSION:main_nodes.1" 'sleep 3; roslaunch fly_demo utils.launch' C-m

# Pane 2：本组绕圆任务（实飞由遥控器切 OFFBOARD/解锁）
tmux split-window -h -t "$SESSION:main_nodes.1" zsh
tmux send-keys -t "$SESSION:main_nodes.2" "sleep 8; source /opt/ros/noetic/setup.zsh; source $WS_DIR/devel/setup.zsh --extend; roslaunch circle_xj_simple circle.launch if_debug:=0" C-m

tmux select-layout -t "$SESSION:main_nodes" tiled
tmux attach-session -t "$SESSION"
