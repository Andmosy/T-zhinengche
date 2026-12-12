#include <ros/ros.h>
#include <std_msgs/String.h>

int main(int argc, char **argv)
{
    ros::init(argc, argv, "color_publisher_node");
    ros::NodeHandle nh;

    // 读取参数，默认值0.8，如果launch不设置就用0.8
    double pub_interval;
    nh.param<double>("pub_interval", pub_interval, 0.8);

    ros::Publisher pub = nh.advertise<std_msgs::String>("/color_topic", 10);
    ros::Rate loop_rate(pub_interval);

    int cnt = 0;
    while(ros::ok())
    {
        std_msgs::String msg;
        if(cnt % 2 == 0)
            msg.data = "red";
        else
            msg.data = "green";
        cnt++;

        ROS_INFO("publish: %s", msg.data.c_str());
        pub.publish(msg);
        ros::spinOnce();
        loop_rate.sleep();
    }
    return 0;
}