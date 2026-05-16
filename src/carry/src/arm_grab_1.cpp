#include <ros/ros.h>
#include "mini2_arm/mini2_arm.h"
#include <apriltags2_ros/AprilTagDetectionArray.h>

Mini2_ARM arm;
int tag_id = 0;
int tag = 1;
bool grab = true;
bool grab_finished = false;

// 放置函数
void try_loose()
{
    Mini2_ARM::cmd_arm_run_parameter_struct arm_para;
    arm_para.run_speed = 6000;
    arm_para.run_acc = 3000;
    arm.armSetRunPara(&arm_para);

    ROS_INFO("Move to right side!!!!!");

    // 先旋转到右侧上方
    int right_up_pos[3] = {8640, 5500, -800};
    arm.armSetAbsSteps(right_up_pos);
    ros::Duration(2.5).sleep();

    ROS_INFO("Lower arm slowly");

    // 再缓慢下降
    int release_pos[3] = {8640, 4180, -1280};
    arm.armSetAbsSteps(release_pos);
    ros::Duration(2.5).sleep();

    ROS_INFO("Release Woods!!!!!");

    // 最后再释放
    arm.armSetValve(true);
    ros::Duration(0.5).sleep();
    arm.armSetPump(false);
}

void tag_callback(const apriltags2_ros::AprilTagDetectionArray::ConstPtr &msg)
{
    tag_id = 1;

    if (tag_id == tag && grab)
    {
        Mini2_ARM::cmd_arm_run_parameter_struct arm_para;
        arm_para.run_speed = 7000;
        arm_para.run_acc = 3000;
        arm.armSetRunPara(&arm_para);

        int init_1_pos[3] ={0, 3700, -1920};//
        arm.armSetAbsSteps(init_1_pos);
        ros::Duration(2.5).sleep();

        ROS_INFO("Grab woods!!!!!!");

        arm.armSetPump(true);
        ros::Duration(1.5).sleep();
        arm.armSetValve(false);
        ros::Duration(2.5).sleep();

        ROS_INFO("Move to middle pos!!!!!!");

        int end_pos[3] = {0, 6000, 0};
        arm.armSetAbsSteps(end_pos);
        ros::Duration(2.0).sleep();

        grab = false;

        // 执行放置
        try_loose();

        // 机械臂复位
        //arm.armSetZeroCal();

        grab_finished = true;
    }
}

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