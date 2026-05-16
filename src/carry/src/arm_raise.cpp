#include <ros/ros.h>
#include "mini2_arm/mini2_arm.h"
#include <apriltags2_ros/AprilTagDetectionArray.h>

Mini2_ARM arm;
int tag_id = 0;
int tag = 1;
bool grab = true;
bool grab_finished = false;

void tag_callback(const apriltags2_ros::AprilTagDetectionArray::ConstPtr& msg)
{
    tag_id = 1;
    
    if (tag_id == tag && grab)
     {
        // Mini2_ARM::cmd_arm_run_parameter_struct arm_para;
        // arm_para.run_speed = 6000;  // 设置速度（单位根据硬件定义，可能是步数/秒）
        // arm_para.run_acc = 3000;     // 设置加速度（单位根据硬件定义）
        // arm.armSetRunPara(&arm_para);  // 应用参数
        // arm.armSetZeroCal();
        // ros::Duration(10.0).sleep();
        ROS_INFO("Move to grab pose!!!!!");
        int init_pos[3] = {0, 5120, 0};
        arm.armSetAbsSteps(init_pos);
        ros::Duration(2.5).sleep(); 
        
        grab = false;
        grab_finished = true;
    }
}

int main(int argc, char** argv) {

    setlocale(LC_ALL, "");
    
    ros::init(argc, argv, "arm_grab_node");
    ros::NodeHandle nh;
   
    // 初始化机械臂
    char portname[20];
    sprintf(portname, "/dev/arm");
     if (!arm.init(portname, 115200)) {
        ROS_ERROR("机械臂初始化失败，退出程序");
        return 1; // 初始化失败，退出程序并返回状态码1
    }

    nh.getParam("arm_grab_node/tag", tag);

    ros::Duration(1.0).sleep(); // 等待初始化完成
    ros::Subscriber tag_sub = nh.subscribe("/tag_detections", 10, tag_callback);

    ros::Duration(1.0).sleep(); // 等待订阅完成
    while (ros::ok() && !grab_finished)
    {
        ros::spinOnce();
        ros::Duration(0.1).sleep(); 
    }
    
    return 0;
}