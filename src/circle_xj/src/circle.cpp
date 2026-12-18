#include <ros/ros.h>

int main(int argc, char** argv)
{
	ros::init(argc, argv, "circle_node");
	ros::NodeHandle nh;
	ROS_INFO("circle_xj 启动");
	ros::spin();
	return 0;
}
