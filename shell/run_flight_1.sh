#!/bin/zsh
set -e
# =============================================================================
# 实飞一键启动脚本（仿照原 tmux 三窗格模板）
#
# 前置条件：
#   1. 本仓库（group5-task1）已放到无人机机载电脑的家目录：
#          ~/group5-task1
#      并已编译过（会生成 devel/setup.zsh）：
#          cd ~/group5-task1 && catkin_make
#      如果放在别处，可用环境变量覆盖工作空间路径：
#          GROUP5_WS=/path/to/group5-task1 ./run_flight.sh
#   2. 飞控连接 / 雷达 / 定位仍由原来的 fly_demo 包的 utils.launch 启动，
#      本脚本不改它的目录与启动命令。
#
# 三个窗格：
#   Pane 0 : roscore
#   Pane 1 : sleep 3; roslaunch fly_demo utils.launch       （飞控连接、雷达和定位）
#   Pane 2 : sleep 8; source 工作空间; roslaunch circle_jruui circle.launch
#            （本组绕圆任务：takeoff 系绕方柱十圈 + 精准降落；
#              实飞 circle.yaml 里 if_debug=0，OFFBOARD/解锁由遥控器操作）
#
# 退出：在 tmux 里 detach 用 Ctrl-b d；结束整个会话用
#       tmux kill-session -t ros_session
# =============================================================================

SESSION="ros_session"
WS_DIR="${GROUP5_WS:-$HOME/group5-task1}"   # 总包在家目录下

if [ ! -f "$WS_DIR/devel/setup.zsh" ]; then
  echo "[run_flight] 找不到 $WS_DIR/devel/setup.zsh"
  echo "[run_flight] 请先在 $WS_DIR 下编译：cd $WS_DIR && catkin_make"
  exit 1
fi

if tmux has-session -t "$SESSION" 2>/dev/null; then
  echo "[run_flight] tmux 会话 $SESSION 已存在，请先关闭：tmux kill-session -t $SESSION"
  exit 1
fi

# 创建会话和第一个窗口。
tmux new-session -d -s "$SESSION" -n main_nodes zsh
tmux set-window-option -t "$SESSION:main_nodes" pane-base-index 0

# Pane 0：ROS 主服务。
tmux send-keys -t "$SESSION:main_nodes.0" 'roscore' C-m

# Pane 1：飞控连接、雷达和定位。（不要改：沿用 fly_demo 的 utils.launch）
tmux split-window -h -t "$SESSION:main_nodes.0" zsh
tmux send-keys -t "$SESSION:main_nodes.1" 'sleep 3; roslaunch fly_demo utils.launch' C-m

# Pane 2：本组绕圆任务（实飞由遥控器切 OFFBOARD/解锁，故不加 if_debug:=1）。
tmux split-window -h -t "$SESSION:main_nodes.1" zsh
tmux send-keys -t "$SESSION:main_nodes.2" "sleep 8; source $WS_DIR/devel/setup.zsh --extend; roslaunch circle_xj_simple circle.launch" C-m

# 整理分屏并打开会话。
tmux select-layout -t "$SESSION:main_nodes" tiled
tmux attach-session -t "$SESSION"
