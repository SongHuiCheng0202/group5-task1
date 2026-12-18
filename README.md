# 第一讲 · 绕方柱十圈（group5）

四人各写一版控制策略，同一工作空间、每人一个包。

### 结构
src/circle_<成员名>/ 每人一包

### 第一次任务注意事项
1.	实际飞行的时候记得使用tmux，防止ssh断连

  	**Eg.**
   ```bash
   ssh airhust@192.168.2.10
   Tmux
   source devel/setup.bash
   roslaunch mission_pkg hover.launch
   ```
2.	在代码里记得用时间戳定时，但是学长暂时没确定是从什么时候开始定时，所以大家自己看吧（嗯嗯）
3.	起飞前要在tmux检查位置信息，之后也要检查各种传感器状态。
4.	程序里记得关掉自动offboard
