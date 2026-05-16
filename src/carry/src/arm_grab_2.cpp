#include <ros/ros.h>
#include "mini2_arm/mini2_arm.h"
#include <apriltags2_ros/AprilTagDetectionArray.h>

Mini2_ARM arm;
int tag_id = 0;
int tag = 1;
bool grab = true;
bool grab_finished = false;


//================ 放zuo侧 =================
void try_loose()
{
    Mini2_ARM::cmd_arm_run_parameter_struct arm_para;
    arm_para.run_speed = 6000;
    arm_para.run_acc = 3000;
    arm.armSetRunPara(&arm_para);

    ROS_INFO("Move to right side!!!!!");

    int left_up_pos[3] = {-8640, 5000, -800};
    arm.armSetAbsSteps(left_up_pos);
    ros::Duration(2.5).sleep();

    ROS_INFO("Lower arm slowly");

    int release_pos[3] = {-8640, 4160, -1280};
    arm.armSetAbsSteps(release_pos);
    ros::Duration(3.5).sleep();

    ROS_INFO("Release Woods!!!!!");

    arm.armSetValve(true);
    ros::Duration(1.5).sleep();
    arm.armSetPump(false);

    int left_up_pos1[3] = {-8640, 5000, -800};
    arm.armSetAbsSteps(left_up_pos1);
    ros::Duration(3.5).sleep();
}


//================ 再抓右侧 =================
void grab_right_tray()
{
    Mini2_ARM::cmd_arm_run_parameter_struct arm_para;
    arm_para.run_speed = 7000;
    arm_para.run_acc = 3000;
    arm.armSetRunPara(&arm_para);

    ROS_INFO("Move to right tray grab pose!!!!!");
    int right_up_pos[3] = {8640, 5000, -800};//8640, 5000, -800
    arm.armSetAbsSteps(right_up_pos);
    ros::Duration(7.0).sleep();

    int grab_pos[3] = {8640, 3950, -1280};//8640, 4160, -1280
    arm.armSetAbsSteps(grab_pos);
    ros::Duration(7.0).sleep();

    arm.armSetValve(false); // 关电磁阀
    ros::Duration(1.5).sleep();
    arm.armSetPump(true);// 开气泵

    int right_up_pos1[3] = {8640, 5000, -800};//8640, 5000, -800
    arm.armSetAbsSteps(right_up_pos1);
    ros::Duration(3.0).sleep();

    ROS_INFO("Grab woods again!!!!!!");
    int reset_pos[3] = {0, 6000, 0};
    arm.armSetAbsSteps(reset_pos);
    ros::Duration(3.0).sleep();
}


//================ 放前桌 =================
void loose_front()
{
    Mini2_ARM::cmd_arm_run_parameter_struct arm_para;
    arm_para.run_speed = 6000;
    arm_para.run_acc = 3000;
    arm.armSetRunPara(&arm_para);

    ROS_INFO("Move to front table!!!!!");

    int release_pos[3] = {1920, 5760, -2880};
    arm.armSetAbsSteps(release_pos);
    ros::Duration(3.0).sleep();

    ROS_INFO("Release Woods!!!!!");

    arm.armSetValve(true);
    arm.armSetPump(false);
}


//================ Tag回调 =================
void tag_callback(const apriltags2_ros::AprilTagDetectionArray::ConstPtr &msg)
{
    tag_id = 1;

    if (tag_id == tag && grab)
    {
        Mini2_ARM::cmd_arm_run_parameter_struct arm_para;
        arm_para.run_speed = 7000;
        arm_para.run_acc = 3000;
        arm.armSetRunPara(&arm_para);

        int init_1_pos[3] ={0, 3700, -1920};
        arm.armSetAbsSteps(init_1_pos);
        ros::Duration(4.0).sleep();

        ROS_INFO("Grab woods!!!!!!");

        arm.armSetPump(true);
        ros::Duration(0.5).sleep();
        arm.armSetValve(false);
        ros::Duration(1.0).sleep();

        ROS_INFO("Move to middle pos!!!!!!");

        int end_pos[3] = {0, 6000, 0};
        arm.armSetAbsSteps(end_pos);
        ros::Duration(2.0).sleep();

        grab = false;

        //================ 第一次放置 =================
        try_loose();

        ros::Duration(1.0).sleep();

        //================ 第二次抓取 =================
        grab_right_tray();

        ROS_INFO("Move to middle again!!!!!!");

        int mid_pos[3] = {0, 6000, 0};
        arm.armSetAbsSteps(mid_pos);
        ros::Duration(5.0).sleep();

        //================ 第二次放置 =================
        loose_front();

        grab_finished = true;
        
    }
}


//================ main =================
int main(int argc, char **argv)
{
    setlocale(LC_ALL, "");

    ros::init(argc, argv, "arm_grab_put_node");
    ros::NodeHandle nh;

    char portname[20];
    sprintf(portname, "/dev/arm");

    if (!arm.init(portname, 115200))
    {
        ROS_ERROR("机械臂初始化失败，退出程序");
        return 1;
    }

    nh.getParam("arm_grab_node/tag", tag);

    ros::Duration(0.4).sleep();

    ros::Subscriber tag_sub = nh.subscribe("/tag_detections", 10, tag_callback);

    while (ros::ok() && !grab_finished)
    {
        ros::spinOnce();
        ros::Duration(0.1).sleep();
    }

    return 0;
}