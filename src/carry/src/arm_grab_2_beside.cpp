#include <ros/ros.h>
#include "mini2_arm/mini2_arm.h"

Mini2_ARM arm;

void try_loose()
{
    Mini2_ARM::cmd_arm_run_parameter_struct arm_para;
    arm_para.run_speed = 6000;
    arm_para.run_acc = 3000;
    arm.armSetRunPara(&arm_para);

    ROS_INFO("Move to front table!!!!!");

    int release_pos[3] = { 0, 5760, -2880 };
    arm.armSetAbsSteps(release_pos);
    ros::Duration(5.0).sleep();

    ROS_INFO("Release Woods!!!!!");

    arm.armSetValve(true);
    arm.armSetPump(false);
}

int main(int argc, char** argv)
{
    setlocale(LC_ALL, "");

    ros::init(argc, argv, "arm_grab_put_node");
    ros::NodeHandle nh;

    // åˆå§‹åŒ–æœºæ¢°è‡‚
    char portname[20];
    sprintf(portname, "/dev/arm");

    if (!arm.init(portname, 115200))
    {
        ROS_ERROR("æœºæ¢°è‡‚åˆå§‹åŒ–å¤±è´¥ï¼Œé€€å‡ºç¨‹åº");
        return 1;
    }

    ros::Duration(0.5).sleep();

    Mini2_ARM::cmd_arm_run_parameter_struct arm_para;
    arm_para.run_speed = 7000;
    arm_para.run_acc = 3000;
    arm.armSetRunPara(&arm_para);

    ROS_INFO("Move to right tray grab pose!!!!!");

    int left_up_pos[3] = {-8640, 5000, -800};
    arm.armSetAbsSteps(left_up_pos);
    ros::Duration(5.0).sleep();

    // å³ä¾§æ‰˜ç›˜æŠ“å–ä½ç½®
    int grab_pos[3] = {-8640, 4060, -1280 };
    arm.armSetAbsSteps(grab_pos);
    ros::Duration(3.0).sleep();

    ROS_INFO("Grab woods!!!!!!");

    arm.armSetPump(true);
    ros::Duration(0.5).sleep();
    arm.armSetValve(false);
    ros::Duration(1.0).sleep();

    ROS_INFO("Move to middle pos!!!!!!");

    int mid_pos[3] = { 0, 6000, 0 };
    arm.armSetAbsSteps(mid_pos);
    ros::Duration(5.0).sleep();

    // æ”¾åˆ°å‰æ–¹æ¡Œå­
    try_loose();

    ROS_INFO("Arm reset!!!!!!");

    int reset_pos[3] = {0, 6000, 0};
    arm.armSetAbsSteps(reset_pos);
    ros::Duration(3.0).sleep();

    arm.armSetZeroCal();

    return 0;
}