#include <ros/ros.h>
#include <std_msgs/String.h>

void colorCallback(const std_msgs::String::ConstPtr& msg)
{
    ROS_INFO("receive: %s", msg->data.c_str());
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "color_subscriber");
    ros::NodeHandle n;
    ros::Subscriber color_sub = n.subscribe("/color_topic", 10, colorCallback);

    ros::spin(); // 阻塞，持续监听回调
    return 0;
}