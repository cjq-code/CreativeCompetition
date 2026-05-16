#include <ros/ros.h>
#include <move_base_msgs/MoveBaseAction.h>
#include <actionlib/client/simple_action_client.h>
#include <apriltags2_ros/AprilTagDetectionArray.h>
#include <iostream>
#include <sensor_msgs/LaserScan.h>
#include <geometry_msgs/Quaternion.h>
#include <tf2/LinearMath/Quaternion.h>
#include <nav_msgs/Path.h>
#include <geometry_msgs/Twist.h>
#include "mini2_arm/mini2_arm.h"
#include <thread>
#include <tf/tf.h>
#include <termios.h>
#include <unistd.h>

using namespace std;

typedef actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction> MoveBaseClient;

float g_left_dist = 0.0;
float g_right_dist = 0.0;
float g_right_dist1 = 0.0;
float g_right_dist2 = 0.0;
float g_front_dist = 0.0;
float g_front_dist1 = 0.0;
float g_front_dist2 = 0.0;
float g_back_dist = 0.0;
float g_left_dist1 = 0.0;
float g_left_dist2 = 0.0;

double camera_focal_length = 525.0;
double known_tag_size = 0.16;
int image_width = 640;
double threshold_distance = 0.5;
double lateral_threshold = 0.1;

ros::Publisher pub;

void Move2goal(MoveBaseClient &ac, double x, double y)
{
    move_base_msgs::MoveBaseGoal goal;
    goal.target_pose.pose.position.x = x;
    goal.target_pose.pose.position.y = y;
    goal.target_pose.pose.orientation.z = 0.0;
    goal.target_pose.pose.orientation.w = 1.0;
    goal.target_pose.header.frame_id = "map";
    goal.target_pose.header.stamp = ros::Time::now();
    ac.sendGoal(goal);
    ROS_INFO("Voice command: room2");
    ROS_INFO("MoveBase Send Goal !!!");
    ac.waitForResult();
}

bool Move2goaltime(MoveBaseClient &ac, double x, double y, double yaw, double timeout_sec)
{
    move_base_msgs::MoveBaseGoal goal;
    goal.target_pose.pose.position.x = x;
    goal.target_pose.pose.position.y = y;
    tf::Quaternion q;
    q.setRPY(0, 0, yaw);
    goal.target_pose.pose.orientation.x = q.x();
    goal.target_pose.pose.orientation.y = q.y();
    goal.target_pose.pose.orientation.z = q.z();
    goal.target_pose.pose.orientation.w = q.w();
    goal.target_pose.header.frame_id = "map";
    goal.target_pose.header.stamp = ros::Time::now();
    ac.sendGoal(goal);
    ROS_INFO("MoveBase Send Goal !!!");
    if (ac.waitForResult(ros::Duration(timeout_sec)))
    {
        if (ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED)
        {
            ROS_INFO("Goal reached successfully!");
            return true;
        }
        else
        {
            ROS_WARN("Goal failed: %s", ac.getState().toString().c_str());
            return false;
        }
    }
    else
    {
        ROS_WARN("Timeout! Canceling goal...");
        ac.cancelGoal();
        return false;
    }
}

void Move2goalput(MoveBaseClient &ac, double x, double y)
{
    move_base_msgs::MoveBaseGoal goal;
    goal.target_pose.pose.position.x = x;
    goal.target_pose.pose.position.y = y;
    goal.target_pose.pose.orientation.z = 0.0;
    goal.target_pose.pose.orientation.w = 1.0;
    goal.target_pose.header.frame_id = "map";
    goal.target_pose.header.stamp = ros::Time::now();
    ac.sendGoal(goal);
    ROS_INFO("MoveBase Send Goal !!!");
    ac.waitForResult();
}

void Move2goalend12(MoveBaseClient &ac, double x, double y)
{
    move_base_msgs::MoveBaseGoal goal;
    goal.target_pose.pose.position.x = x;
    goal.target_pose.pose.position.y = y;
    goal.target_pose.pose.orientation.z = -0.707;
    goal.target_pose.pose.orientation.w = 0.707;
    goal.target_pose.header.frame_id = "map";
    goal.target_pose.header.stamp = ros::Time::now();
    ac.sendGoal(goal);
    ROS_INFO("MoveBase Send Goal !!!");
    ac.waitForResult();
}

void Move_safe(ros::Publisher &pub, double linear_x, double linear_y, double distance)
{
    geometry_msgs::Twist vel_msg;
    vel_msg.linear.x = linear_x;
    vel_msg.linear.y = linear_y;
    int count = 0;
    ros::Rate loop_rate(10);
    while (ros::ok() && count < distance)
    {
        pub.publish(vel_msg);
        ros::spinOnce();
        loop_rate.sleep();
        count++;
    }
    vel_msg.linear.x = 0.0;
    vel_msg.linear.y = 0.0;
    pub.publish(vel_msg);
}

void spin_safe(ros::Publisher &pub, double yaw)
{
    geometry_msgs::Twist vel_msg;
    vel_msg.angular.z = yaw;
    int count = 0;
    ros::Rate loop_rate(10);
    while (ros::ok() && count < fabs(yaw))
    {
        pub.publish(vel_msg);
        ros::spinOnce();
        loop_rate.sleep();
        count++;
    }
    vel_msg.angular.z = 0.0;
    pub.publish(vel_msg);
}

int tagid = 0;

void tagDetectionsCallback(const apriltags2_ros::AprilTagDetectionArray::ConstPtr &msg)
{
    for (const auto &detection : msg->detections)
    {
        if (detection.id.size() == 1 && detection.id[0] == 1)
        {
            tagid = 1;
        }
        else if (detection.id.size() == 1 && detection.id[0] == 2)
        {
            tagid = 2;
        }
    }
}

void scanCallback(const sensor_msgs::LaserScan::ConstPtr &msg)
{
    g_left_dist = msg->ranges[msg->ranges.size() - 180];
    g_right_dist = msg->ranges[180];
    g_right_dist1 = msg->ranges[190];
    g_right_dist2 = msg->ranges[170];
    g_front_dist = msg->ranges[359];
    g_front_dist1 = msg->ranges[-354];
    g_front_dist2 = msg->ranges[354];
    g_back_dist = msg->ranges[0];
    g_left_dist1 = msg->ranges[-190];
    g_left_dist2 = msg->ranges[-170];
}

int distance_flag = 0;

void tagpositionCallback(const apriltags2_ros::AprilTagDetectionArray::ConstPtr &msg)
{
    for (const auto &detection : msg->detections)
    {
        int tag_id = detection.id[0];
        ROS_INFO("Detected AprilTag ID: %d", tag_id);
        const geometry_msgs::PoseWithCovarianceStamped &tag_pose_with_cov = detection.pose;
        const geometry_msgs::Pose &tag_pose = tag_pose_with_cov.pose.pose;
        const geometry_msgs::Point &position = tag_pose.position;
        ROS_INFO("Tag %d position: x=%.4f, y=%.4f, z=%.4f",
                 tag_id, position.x, position.y, position.z);
        double distance = position.z;
        if (tag_id == 1 || tag_id == 2)
        {
            if (distance > 0.0935)
            {
                distance_flag = 1;
            }
            else if (distance < 0.0900)
            {
                distance_flag = 2;
            }
            else
            {
                distance_flag = 3;
                ROS_INFO("Tag %d position: x=%.4f, y=%.4f, z=%.4f", tag_id, position.x, position.y, position.z);
            }
        }
    }
}

char getch()
{
    struct termios oldt, newt;
    char ch;
    tcgetattr(STDIN_FILENO, &oldt);
    newt = oldt;
    newt.c_lflag &= ~(ICANON | ECHO);
    tcsetattr(STDIN_FILENO, TCSANOW, &newt);
    ch = getchar();
    tcsetattr(STDIN_FILENO, TCSANOW, &oldt);
    return ch;
}

void adjustPositionRightSide(ros::Publisher &pub, float leftcube_left_max, float leftcube_left_min)
{
    float angle = 0.0;
    int stable_count = 0;
    int state1 = 0;
    int count = 0;
    ros::Rate rate(10);

    while (ros::ok())
    {
        ros::spinOnce();
        angle = g_right_dist1 - g_right_dist2;
        if (state1 == 1)
        {
            count++;
            ROS_INFO_THROTTLE(1.0, "state1: %d", state1);
            ROS_INFO_THROTTLE(1.0, "count: %d", count);
            if (count >= 20)
            {
                ROS_INFO("angle finished");
                break;
            }
        }
        if (angle > 0.001)
        {
            spin_safe(pub, -0.05);
            state1 = 0;
            count = 0;
        }
        else if (angle < -0.001)
        {
            spin_safe(pub, 0.05);
            state1 = 0;
            count = 0;
        }
        else
        {
            spin_safe(pub, 0.0);
            state1 = 1;
        }
        stable_count++;
        if (stable_count++ >= 70)
        {
            break;
        }
        rate.sleep();
    }

    angle = 0.0;
    count = 0;
    state1 = 0;
    stable_count = 0;

    while (ros::ok())
    {
        ros::spinOnce();
        angle = g_right_dist1 - g_right_dist2;
        if (angle > 0.003)
        {
            spin_safe(pub, -0.15);
        }
        else if (angle < -0.003)
        {
            spin_safe(pub, 0.15);
        }
        ROS_INFO("Right: %.2f", g_right_dist);
        if (g_right_dist > leftcube_left_max)
        {
            Move_safe(pub, 0.0, -0.13, 1);
        }
        else if (g_right_dist < leftcube_left_min)
        {
            Move_safe(pub, 0.0, 0.10, 1);
        }
        else
        {
            break;
        }
    }

    while (ros::ok())
    {
        ros::spinOnce();
        angle = g_right_dist1 - g_right_dist2;
        ROS_INFO_THROTTLE(0.1, "Current angles - angle: %.4f", angle);
        ROS_INFO_THROTTLE(1.0, "Right1: %.4f", g_right_dist1);
        ROS_INFO_THROTTLE(1.0, "Right2: %.4f", g_right_dist2);
        if (state1 == 1)
        {
            count++;
            ROS_INFO_THROTTLE(1.0, "state1: %d", state1);
            ROS_INFO_THROTTLE(1.0, "count: %d", count);
            if (count >= 20)
            {
                ROS_INFO("angle finished");
                break;
            }
        }
        if (angle > 0.001)
        {
            spin_safe(pub, -0.02);
            state1 = 0;
            count = 0;
        }
        else if (angle < -0.001)
        {
            spin_safe(pub, 0.02);
            state1 = 0;
            count = 0;
        }
        else
        {
            spin_safe(pub, 0.0);
            state1 = 1;
        }
        stable_count++;
        if (stable_count++ >= 70)
        {
            break;
        }
        rate.sleep();
    }

    angle = 0.0;
    count = 0;
    state1 = 0;
    stable_count = 0;

    while (ros::ok())
    {
        int current_flag = distance_flag;
        ROS_INFO("Current distance_flag: %d", current_flag);
        if (current_flag == 1)
        {
            Move_safe(pub, 0.03, 0.0, 1);
        }
        else if (current_flag == 2)
        {
            Move_safe(pub, -0.02, 0.0, 1);
        }
        else if (current_flag == 3)
        {
            Move_safe(pub, 0.0, 0.0, 1);
            break;
        }
        ros::spinOnce();
        ros::Duration(0.007).sleep();
    }
}

void adjustPositionLeftSide(ros::Publisher &pub, float leftcube_left_max, float leftcube_left_min)
{
    float angle = 0.0;
    int stable_count = 0;
    int state1 = 0;
    int count = 0;
    ros::Rate rate(10);

    while (ros::ok())
    {
        ros::spinOnce();
        angle = g_left_dist1 - g_left_dist2;
        if (state1 == 1)
        {
            count++;
            if (count >= 20)
            {
                ROS_INFO("angle finished");
                break;
            }
        }
        if (angle > 0.001)
        {
            spin_safe(pub, -0.02);
            state1 = 0;
            count = 0;
        }
        else if (angle < -0.001)
        {
            spin_safe(pub, 0.02);
            state1 = 0;
            count = 0;
        }
        else
        {
            spin_safe(pub, 0.0);
            state1 = 1;
        }
        stable_count++;
        if (stable_count++ >= 70)
        {
            break;
        }
        rate.sleep();
    }

    angle = 0.0;
    count = 0;
    state1 = 0;
    stable_count = 0;

    while (ros::ok())
    {
        ros::spinOnce();
        angle = g_left_dist1 - g_left_dist2;
        if (angle > 0.003)
        {
            spin_safe(pub, 0.02);
        }
        else if (angle < -0.003)
        {
            spin_safe(pub, -0.02);
        }
        ROS_INFO("left: %.2f", g_left_dist);
        if (g_left_dist > leftcube_left_max)
        {
            Move_safe(pub, 0.0, 0.13, 1);
        }
        else if (g_left_dist < leftcube_left_min)
        {
            Move_safe(pub, 0.0, -0.1, 1);
        }
        else
        {
            break;
        }
    }

    angle = 0.0;
    count = 0;
    state1 = 0;
    stable_count = 0;

    while (ros::ok())
    {
        int current_flag = distance_flag;
        if (current_flag == 1)
        {
            Move_safe(pub, 0.03, 0.0, 1);
        }
        else if (current_flag == 2)
        {
            Move_safe(pub, -0.02, 0.0, 1);
        }
        else if (current_flag == 3)
        {
            Move_safe(pub, 0.0, 0.0, 1);
            break;
        }
        ros::spinOnce();
        ros::Duration(0.007).sleep();
    }
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "carry_robot_mini2");
    ros::NodeHandle nh;
    ros::Publisher pub = nh.advertise<geometry_msgs::Twist>("/cmd_vel", 10);
    ros::Subscriber tag_sub = nh.subscribe("/tag_detections", 10, tagDetectionsCallback);
    ros::Subscriber sub = nh.subscribe("scan_filtered", 1, scanCallback);
    ros::Subscriber tag_pos_sub = nh.subscribe("/tag_detections", 10, tagpositionCallback);
    geometry_msgs::Twist vel_msg;
    MoveBaseClient ac("move_base", true);
    ac.waitForServer();

    int end_flag = 0;

    double grab_desk_x = 0.0;
    double grab_desk_y = 0.0;
    double grab_desk2_x = 0.0;
    double grab_desk2_y = 0.0;
    double grab_desk3_x = 0.0;
    double grab_desk3_y = 0.0;

    double tag1_put_x = 0.0;
    double tag1_put_y = 0.0;
    double tag2_put_x = 0.0;
    double tag2_put_y = 0.0;
    double tag3_put_x = 0.0;
    double tag3_put_y = 0.0;

    double offset_left = 0.1;
    double offset_right = 0.1;
    float rightcube_right_max = 0.31;
    float rightcube_right_min = 0.28;
    float leftcube_left_max = 0.42;
    float leftcube_left_min = 0.38;
    float front_max = 0.66;
    float front_min = 0.63;
    float front1_max = 0.65;
    float front1_min = 0.63;

    nh.getParam("carry_robot_task_node/grab_desk_x", grab_desk_x);
    nh.getParam("carry_robot_task_node/grab_desk_y", grab_desk_y);
    nh.getParam("carry_robot_task_node/grab_desk2_x", grab_desk2_x);
    nh.getParam("carry_robot_task_node/grab_desk2_y", grab_desk2_y);
    nh.getParam("carry_robot_task_node/grab_desk3_x", grab_desk3_x);
    nh.getParam("carry_robot_task_node/grab_desk3_y", grab_desk3_y);

    nh.getParam("carry_robot_task_node/tag1_put_x", tag1_put_x);
    nh.getParam("carry_robot_task_node/tag1_put_y", tag1_put_y);
    nh.getParam("carry_robot_task_node/tag2_put_x", tag2_put_x);
    nh.getParam("carry_robot_task_node/tag2_put_y", tag2_put_y);
    nh.getParam("carry_robot_task_node/tag3_put_x", tag3_put_x);
    nh.getParam("carry_robot_task_node/tag3_put_y", tag3_put_y);

    nh.getParam("carry_robot_task_node/offset_length", offset_left);
    nh.getParam("carry_robot_task_node/offset_right", offset_right);

    nh.param<double>("camera_focal_length", camera_focal_length, 525.0);
    nh.param<double>("known_tag_size", known_tag_size, 0.16);
    nh.param<int>("image_width", image_width, 640);
    nh.param<double>("threshold_distance", threshold_distance, 0.5);
    nh.param<double>("lateral_threshold", lateral_threshold, 0.1);

    int task_mode = 0;
    while (ros::ok() && task_mode == 0)
    {
        std::cout << "\n========================================" << std::endl;
        std::cout << "请选择任务模式：" << std::endl;
        std::cout << "  按 '1': 情况1 - 1区=tag2(错), 2区右上=tag1(错), 2区左上=tag2(对)" << std::endl;
        std::cout << "         流程: 2区右上→抓tag1, 2区左上→跳过, 1区→抓tag2, 放tag1→1区, 放tag2→2区右上" << std::endl;
        std::cout << "  按 '2': 情况2 - 2区左上=tag1(错), 2区右上=tag2(对), 1区=tag2(错)" << std::endl;
        std::cout << "         流程: 2区右上→跳过, 2区左上→抓tag1, 1区→抓tag2, 放tag1→2区左上, 放tag2→1区" << std::endl;
        std::cout << "  按 '3': 情况3 - 1区=tag2(错), 2区左上=tag1(错), 2区右上=tag2(对)" << std::endl;
        std::cout << "         流程: 1区→抓tag2, 2区右上→跳过, 2区左上→抓tag1, 放tag2→2区左上, 放tag1→1区" << std::endl;
        std::cout << "  按 '4': 情况4 - 1区=tag2(错), 2区右上=tag1(错), 2区左上=tag2(对)" << std::endl;
        std::cout << "         流程: 1区→抓tag2, 2区右上→抓tag1, 2区左上→跳过, 放tag2→2区右上, 放tag1→1区" << std::endl;
        std::cout << "========================================" << std::endl;
        std::cout << "请输入选择 (1, 2, 3 或 4): ";
        
        char choice = getch();
        std::cout << choice << std::endl;
        
        if (choice == '1')
        {
            task_mode = 1;
            ROS_INFO("已选择：情况1");
        }
        else if (choice == '2')
        {
            task_mode = 2;
            ROS_INFO("已选择：情况2");
        }
        else if (choice == '3')
        {
            task_mode = 3;
            ROS_INFO("已选择：情况3");
        }
        else if (choice == '4')
        {
            task_mode = 4;
            ROS_INFO("已选择：情况4");
        }
        else
        {
            ROS_WARN("无效输入，请输入 1, 2, 3 或 4");
        }
    }

    // 任务执行主逻辑
    if (task_mode == 1)
    {
        // ========== 情况1 ==========
        // 1区=tag2(错), 2区右上=tag1(错), 2区左上=tag2(对)
        // 流程: 2区右上→抓tag1(错), 2区左上→跳过, 1区→抓tag2(错), 放tag1→1区, 放tag2→2区右上
        
        std::thread move_thread([&]()
        {
            ROS_INFO("开始移动到2区右上...");
            Move2goal(ac, grab_desk_x, grab_desk_y);
        });

        std::thread system_thread([]()
        {
            ROS_INFO("启动arm_raise_node节点...");
            system("rosrun carry arm_raise_node");
        });

        if (move_thread.joinable()) move_thread.join();
        if (system_thread.joinable()) system_thread.join();

        if (ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED)
        {
            ROS_INFO("到达2区右上，位置调整中...");
            adjustPositionRightSide(pub, leftcube_left_max, leftcube_left_min);

            ros::Rate rate(10);
            while (ros::ok() && tagid == 0)
            {
                ros::spinOnce();
                rate.sleep();
            }

            if (tagid == 1)
            {
                ROS_INFO("2区右上识别到tag1(错)，抓取放托盘A");
                system("rosrun carry arm_grab_1_node");
            }

            Move2goaltime(ac, grab_desk3_x, grab_desk3_y, 0.0, 15.0);
            Move2goaltime(ac, 0.86, 0.77, 3.14, 15.0);
            Move2goaltime(ac, 0.55, 1.0, 1.5, 15.0);
            Move2goaltime(ac, 0.70, 1.70, 1.2, 15.0);

            ROS_INFO("移动到1区...");
            Move2goal(ac, grab_desk2_x, grab_desk2_y);

            if (ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED)
            {
                ROS_INFO("到达1区，位置调整中...");
                adjustPositionLeftSide(pub, leftcube_left_max, leftcube_left_min);

                ros::Rate rate(10);
                while (ros::ok() && tagid == 0)
                {
                    ros::spinOnce();
                    rate.sleep();
                }

                if (tagid == 2)
                {
                    ROS_INFO("1区识别到tag2(错)，抓取放托盘B");
                    system("rosrun carry arm_grab_2_node");
                }

                end_flag = 12;

                Move2goaltime(ac, 0.55, 1.80, 3.14, 15.0);
                Move2goaltime(ac, 0.55, 1.0, -1.5, 15.0);

                ROS_INFO("放置tag1到1区...");
                Move2goalput(ac, tag1_put_x, tag1_put_y);
                if (ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED)
                {
                    system("rosrun carry arm_grab_1_beside_node");
                }

                Move2goaltime(ac, 0.55, 1.0, 1.5, 15.0);
                Move2goaltime(ac, 0.70, 1.70, 1.2, 15.0);
                Move2goaltime(ac, 0.55, 1.0, 1.5, 15.0);

                Move2goaltime(ac, grab_desk_x, grab_desk_y, 3.14, 15.0);

                if (ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED)
                {
                    adjustPositionRightSide(pub, leftcube_left_max, leftcube_left_min);
                }

                ROS_INFO("放置tag2到2区右上...");
                Move2goalput(ac, tag2_put_x, tag2_put_y);
                if (ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED)
                {
                    system("rosrun carry arm_grab_2_beside_node");
                }
            }
        }
    }
    else if (task_mode == 2)
    {
        // ========== 情况2 ==========
        // 2区左上=tag1(错), 2区右上=tag2(对), 1区=tag2(错)
        // 流程: 2区右上→跳过, 2区左上→抓tag1, 1区→抓tag2, 放tag1→2区左上, 放tag2→1区
        
        std::thread move_thread([&]()
        {
            ROS_INFO("开始移动到2区右上...");
            Move2goal(ac, grab_desk_x, grab_desk_y);
        });

        std::thread system_thread([]()
        {
            ROS_INFO("启动arm_raise_node节点...");
            system("rosrun carry arm_raise_node");
        });

        if (move_thread.joinable()) move_thread.join();
        if (system_thread.joinable()) system_thread.join();

        if (ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED)
        {
            ROS_INFO("到达2区右上，位置调整中...");
            adjustPositionRightSide(pub, leftcube_left_max, leftcube_left_min);

            ros::Rate rate(10);
            while (ros::ok() && tagid == 0)
            {
                ros::spinOnce();
                rate.sleep();
            }

            if (tagid == 2)
            {
                ROS_INFO("2区右上识别到tag2(对)，跳过");
            }

            Move2goaltime(ac, grab_desk3_x, grab_desk3_y, 0.0, 15.0);
            Move2goaltime(ac, 0.86, 0.77, 3.14, 15.0);
            Move2goaltime(ac, 0.55, 1.0, 1.5, 15.0);
            Move2goaltime(ac, 0.70, 1.70, 1.2, 15.0);

            Move2goal(ac, grab_desk_x, grab_desk_y);

            if (ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED)
            {
                adjustPositionRightSide(pub, leftcube_left_max, leftcube_left_min);

                ros::Rate rate(10);
                while (ros::ok() && tagid == 0)
                {
                    ros::spinOnce();
                    rate.sleep();
                }

                if (tagid == 1)
                {
                    ROS_INFO("2区左上识别到tag1(错)，抓取放托盘A");
                    system("rosrun carry arm_grab_1_node");
                }
            }

            Move2goaltime(ac, 0.55, 1.80, 3.14, 15.0);
            Move2goaltime(ac, 0.55, 1.0, -1.5, 15.0);

            ROS_INFO("移动到1区...");
            Move2goal(ac, grab_desk2_x, grab_desk2_y);

            if (ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED)
            {
                ROS_INFO("到达1区，位置调整中...");
                adjustPositionLeftSide(pub, leftcube_left_max, leftcube_left_min);

                ros::Rate rate(10);
                while (ros::ok() && tagid == 0)
                {
                    ros::spinOnce();
                    rate.sleep();
                }

                if (tagid == 2)
                {
                    ROS_INFO("1区识别到tag2(错)，抓取放托盘B");
                    system("rosrun carry arm_grab_2_node");
                }

                end_flag = 12;

                Move2goaltime(ac, 0.55, 1.80, 3.14, 15.0);
                Move2goaltime(ac, 0.55, 1.0, -1.5, 15.0);

                ROS_INFO("放置tag1到2区左上...");
                Move2goalput(ac, tag3_put_x, tag3_put_y);
                if (ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED)
                {
                    system("rosrun carry arm_grab_1_beside_node");
                }

                Move2goaltime(ac, 0.55, 1.0, 1.5, 15.0);
                Move2goaltime(ac, 0.70, 1.70, 1.2, 15.0);
                Move2goaltime(ac, 0.55, 1.0, 1.5, 15.0);

                ROS_INFO("放置tag2到1区...");
                Move2goalput(ac, tag1_put_x, tag1_put_y);
                if (ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED)
                {
                    system("rosrun carry arm_grab_2_beside_node");
                }
            }
        }
    }
    else if (task_mode == 3)
    {
        // ========== 情况3 ==========
        // 1区=tag2(错), 2区左上=tag1(错), 2区右上=tag2(对)
        // 流程: 1区→抓tag2, 2区右上→跳过, 2区左上→抓tag1, 放tag2→2区左上, 放tag1→1区
        
        std::thread move_thread([&]()
        {
            ROS_INFO("开始移动到1区...");
            Move2goal(ac, grab_desk2_x, grab_desk2_y);
        });

        std::thread system_thread([]()
        {
            ROS_INFO("启动arm_raise_node节点...");
            system("rosrun carry arm_raise_node");
        });

        if (move_thread.joinable()) move_thread.join();
        if (system_thread.joinable()) system_thread.join();

        if (ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED)
        {
            ROS_INFO("到达1区，位置调整中...");
            adjustPositionLeftSide(pub, leftcube_left_max, leftcube_left_min);

            ros::Rate rate(10);
            while (ros::ok() && tagid == 0)
            {
                ros::spinOnce();
                rate.sleep();
            }

            if (tagid == 2)
            {
                ROS_INFO("1区识别到tag2(错)，抓取放托盘B");
                system("rosrun carry arm_grab_2_node");
            }

            end_flag = 12;

            Move2goaltime(ac, 0.55, 1.80, 3.14, 15.0);
            Move2goaltime(ac, 0.55, 1.0, -1.5, 15.0);

            ROS_INFO("移动到2区右上...");
            Move2goal(ac, grab_desk_x, grab_desk_y);

            if (ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED)
            {
                ROS_INFO("到达2区右上，位置调整中...");
                adjustPositionRightSide(pub, leftcube_left_max, leftcube_left_min);

                ros::Rate rate(10);
                while (ros::ok() && tagid == 0)
                {
                    ros::spinOnce();
                    rate.sleep();
                }

                if (tagid == 2)
                {
                    ROS_INFO("2区右上识别到tag2(对)，跳过");
                }

                Move2goaltime(ac, grab_desk3_x, grab_desk3_y, 0.0, 15.0);
                Move2goaltime(ac, 0.86, 0.77, 3.14, 15.0);
                Move2goaltime(ac, 0.55, 1.0, 1.5, 15.0);
                Move2goaltime(ac, 0.70, 1.70, 1.2, 15.0);

                Move2goal(ac, grab_desk_x, grab_desk_y);

                if (ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED)
                {
                    adjustPositionRightSide(pub, leftcube_left_max, leftcube_left_min);

                    ros::Rate rate(10);
                    while (ros::ok() && tagid == 0)
                    {
                        ros::spinOnce();
                        rate.sleep();
                    }

                    if (tagid == 1)
                    {
                        ROS_INFO("2区左上识别到tag1(错)，抓取放托盘A");
                        system("rosrun carry arm_grab_1_node");
                    }
                }

                Move2goaltime(ac, 0.55, 1.80, 3.14, 15.0);
                Move2goaltime(ac, 0.55, 1.0, -1.5, 15.0);

                ROS_INFO("放置tag2到2区左上...");
                Move2goalput(ac, tag3_put_x, tag3_put_y);
                if (ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED)
                {
                    system("rosrun carry arm_grab_2_beside_node");
                }

                Move2goaltime(ac, 0.55, 1.0, 1.5, 15.0);
                Move2goaltime(ac, 0.70, 1.70, 1.2, 15.0);
                Move2goaltime(ac, 0.55, 1.0, 1.5, 15.0);

                ROS_INFO("放置tag1到1区...");
                Move2goalput(ac, tag1_put_x, tag1_put_y);
                if (ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED)
                {
                    system("rosrun carry arm_grab_1_beside_node");
                }
            }
        }
    }
    else if (task_mode == 4)
    {
        // ========== 情况4 ==========
        // 1区=tag2(错), 2区右上=tag1(错), 2区左上=tag2(对)
        // 流程: 1区→抓tag2, 2区右上→抓tag1, 2区左上→跳过, 放tag2→2区右上, 放tag1→1区
        
        std::thread move_thread([&]()
        {
            ROS_INFO("开始移动到1区...");
            Move2goal(ac, grab_desk2_x, grab_desk2_y);
        });

        std::thread system_thread([]()
        {
            ROS_INFO("启动arm_raise_node节点...");
            system("rosrun carry arm_raise_node");
        });

        if (move_thread.joinable()) move_thread.join();
        if (system_thread.joinable()) system_thread.join();

        if (ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED)
        {
            ROS_INFO("到达1区，位置调整中...");
            adjustPositionLeftSide(pub, leftcube_left_max, leftcube_left_min);

            ros::Rate rate(10);
            while (ros::ok() && tagid == 0)
            {
                ros::spinOnce();
                rate.sleep();
            }

            if (tagid == 2)
            {
                ROS_INFO("1区识别到tag2(错)，抓取放托盘B");
                system("rosrun carry arm_grab_2_node");
            }

            Move2goaltime(ac, 0.55, 1.80, 3.14, 15.0);
            Move2goaltime(ac, 0.55, 1.0, -1.5, 15.0);

            ROS_INFO("移动到2区右上...");
            Move2goal(ac, grab_desk_x, grab_desk_y);

            if (ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED)
            {
                ROS_INFO("到达2区右上，位置调整中...");
                adjustPositionRightSide(pub, leftcube_left_max, leftcube_left_min);

                ros::Rate rate(10);
                while (ros::ok() && tagid == 0)
                {
                    ros::spinOnce();
                    rate.sleep();
                }

                if (tagid == 1)
                {
                    ROS_INFO("2区右上识别到tag1(错)，抓取放托盘A");
                    system("rosrun carry arm_grab_1_node");
                }

                Move2goaltime(ac, grab_desk3_x, grab_desk3_y, 0.0, 15.0);
                Move2goaltime(ac, 0.86, 0.77, 3.14, 15.0);
                Move2goaltime(ac, 0.55, 1.0, 1.5, 15.0);
                Move2goaltime(ac, 0.70, 1.70, 1.2, 15.0);

                Move2goal(ac, grab_desk_x, grab_desk_y);

                if (ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED)
                {
                    adjustPositionRightSide(pub, leftcube_left_max, leftcube_left_min);

                    ros::Rate rate(10);
                    while (ros::ok() && tagid == 0)
                    {
                        ros::spinOnce();
                        rate.sleep();
                    }

                    if (tagid == 2)
                    {
                        ROS_INFO("2区左上识别到tag2(对)，跳过");
                    }
                }

                end_flag = 12;

                Move2goaltime(ac, 0.55, 1.80, 3.14, 15.0);
                Move2goaltime(ac, 0.55, 1.0, -1.5, 15.0);

                ROS_INFO("放置tag2到2区右上...");
                Move2goalput(ac, tag2_put_x, tag2_put_y);
                if (ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED)
                {
                    system("rosrun carry arm_grab_2_beside_node");
                }

                Move2goaltime(ac, 0.55, 1.0, 1.5, 15.0);
                Move2goaltime(ac, 0.70, 1.70, 1.2, 15.0);
                Move2goaltime(ac, 0.55, 1.0, 1.5, 15.0);

                ROS_INFO("放置tag1到1区...");
                Move2goalput(ac, tag1_put_x, tag1_put_y);
                if (ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED)
                {
                    system("rosrun carry arm_grab_1_beside_node");
                }
            }
        }
    }

    // 返回出发点
    if (end_flag == 12)
    {
        Move2goalend12(ac, 0.30, 0.30);
    }

    if (ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED)
    {
        float right_max = 0.35;
        float front_end_max = 0.32;
        while (ros::ok())
        {
            if (end_flag == 12)
            {
                ROS_INFO("Right: %.2f, Front: %.2f", g_right_dist, g_front_dist);
                if (g_right_dist > 0.35 && g_front_dist > 0.32)
                {
                    Move_safe(pub, 0.13, -0.13, 2);
                }
                else if (g_front_dist > front_end_max && g_right_dist <= right_max)
                {
                    Move_safe(pub, 0.13, 0.0, 2);
                }
                else if (std::isnan(g_right_dist) && g_front_dist > front_end_max)
                {
                    Move_safe(pub, 0.13, 0.0, 2);
                }
                else if (std::isnan(g_front_dist) && g_right_dist > right_max)
                {
                    Move_safe(pub, 0.0, -0.13, 2);
                }
                else if (g_front_dist <= front_end_max && g_right_dist > right_max)
                {
                    Move_safe(pub, 0.0, -0.13, 2);
                }
                else
                {
                    break;
                }
            }
        }
    }

    ROS_INFO("任务完成!");
    return 0;
}
