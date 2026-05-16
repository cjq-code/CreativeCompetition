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

double camera_focal_length = 525.0; // 示例焦距值(像素)
double known_tag_size = 0.16;       // Tag的实际物理大小(米)
int image_width = 640;              // 图像宽度(像素)
double threshold_distance = 0.5;    // 认为Tag"足够近"的距离阈值(米)
double lateral_threshold = 0.1;     // 横向偏差阈值(米)

/*
 * @brief 移动到指定位置
 */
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

typedef actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction> MoveBaseClient;

bool Move2goaltime(MoveBaseClient &ac, double x, double y, double yaw, double timeout_sec)
{
    move_base_msgs::MoveBaseGoal goal;

    // 设置目标位置
    goal.target_pose.pose.position.x = x;
    goal.target_pose.pose.position.y = y;

    // 设置固定朝向
    tf::Quaternion q;
    q.setRPY(0, 0, yaw); // roll=0, pitch=0, yaw=目标朝向
    goal.target_pose.pose.orientation.x = q.x();
    goal.target_pose.pose.orientation.y = q.y();
    goal.target_pose.pose.orientation.z = q.z();
    goal.target_pose.pose.orientation.w = q.w();

    // 设置 header
    goal.target_pose.header.frame_id = "map";
    goal.target_pose.header.stamp = ros::Time::now();

    // 发送目标
    ac.sendGoal(goal);
    ROS_INFO("MoveBase Send Goal !!!");

    // 等待结果，超时自动取消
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
    goal.target_pose.pose.orientation.z = 0.0; // sin(π/4) = √2/2 ≈ 0.707
    goal.target_pose.pose.orientation.w = 1.0; // cos(π/4) = √2/2 ≈ 0.707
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

void Move2goalend21(MoveBaseClient &ac, double x, double y)
{
    move_base_msgs::MoveBaseGoal goal;
    goal.target_pose.pose.position.x = x;
    goal.target_pose.pose.position.y = y;
    goal.target_pose.pose.orientation.z = 1.0; // sin(π/4) = √2/2 ≈ 0.707
    goal.target_pose.pose.orientation.w = 0.0; // cos(π/4) = √2/2 ≈ 0.707
    goal.target_pose.header.frame_id = "map";
    goal.target_pose.header.stamp = ros::Time::now();
    ac.sendGoal(goal);
    ROS_INFO("MoveBase Send Goal !!!");
    ac.waitForResult();
}

/*
 * @brief 到达目标后，移动指定距离。完成任务后再移动指定距离。可以避免碰撞。
 * @linear_x x方向速度，向前为正
 * @linear_y y方向速度，向左为正
 * @distance 移动距离
 */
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
    // 停下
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
    // 停下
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
// 全局变量存储最新的距离信息和tag ID
void tagpositionCallback(const apriltags2_ros::AprilTagDetectionArray::ConstPtr &msg) // 处理标签位置信息
{
    for (const auto &detection : msg->detections)
    {
        // 获取Tag ID（apriltags2_ros的id是单个整数）
        int tag_id = detection.id[0];
        ROS_INFO("Detected AprilTag ID: %d", tag_id);

        // 直接获取标签的位姿（无需判断是否存在，因为是具体对象）
        const geometry_msgs::PoseWithCovarianceStamped &tag_pose_with_cov = detection.pose;
        const geometry_msgs::Pose &tag_pose = tag_pose_with_cov.pose.pose;

        // 提取位置信息（相机坐标系下）
        const geometry_msgs::Point &position = tag_pose.position;

        // 打印位置信息
        ROS_INFO("Tag %d position: x=%.4f, y=%.4f, z=%.4f",
                 tag_id, position.x, position.y, position.z);

        // 计算距离（简化为z轴距离，假设z轴朝前）
        double distance = position.z;

        if (tag_id == 1 || tag_id == 2)
        {
            if (distance > 0.0935)//0.0935
            {
                distance_flag = 1; // move forward
            }
            else if (distance < 0.0900)//0.0900
            {
                distance_flag = 2; // move back
            }
            else
            {
                distance_flag = 3; // stop
                ROS_INFO("Tag %d position: x=%.4f, y=%.4f, z=%.4f", tag_id, position.x, position.y, position.z);
            }
        }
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

    double grab_desk_x = 0.0;  // 桌子1x坐标
    double grab_desk_y = 0.0;  // 桌子1y坐标
    double grab_desk2_x = 0.0; // 桌子2x坐标
    double grab_desk2_y = 0.0; // 桌子2y坐标

    double tag1_put_x = 0.0; // 物块1放置区x坐标
    double tag1_put_y = 0.0; // 物块1放置区y坐标
    double tag2_put_x = 0.0; // 物块2放置区x坐标
    double tag2_put_y = 0.0; // 物块2放置区y坐标

    double offset_left = 0.1;  // 左偏移量
    double offset_right = 0.1; // 右偏移量
    float rightcube_right_max = 0.31;
    float rightcube_right_min = 0.28;
    float leftcube_left_max = 0.42;//0.67
    float leftcube_left_min = 0.38;//0.65
    float front_max = 0.66;
    float front_min = 0.63;
    float front1_max = 0.65;
    float front1_min = 0.63;

    nh.getParam("carry_robot_task_node/grab_desk_x", grab_desk_x);
    nh.getParam("carry_robot_task_node/grab_desk_y", grab_desk_y);
    nh.getParam("carry_robot_task_node/grab_desk2_x", grab_desk2_x);
    nh.getParam("carry_robot_task_node/grab_desk2_y", grab_desk2_y);

    nh.getParam("carry_robot_task_node/tag1_put_x", tag1_put_x);
    nh.getParam("carry_robot_task_node/tag1_put_y", tag1_put_y);
    nh.getParam("carry_robot_task_node/tag2_put_x", tag2_put_x);
    nh.getParam("carry_robot_task_node/tag2_put_y", tag2_put_y);

    nh.getParam("carry_robot_task_node/offset_length", offset_left);
    nh.getParam("carry_robot_task_node/offset_right", offset_right);

    nh.param<double>("camera_focal_length", camera_focal_length, 525.0);
    nh.param<double>("known_tag_size", known_tag_size, 0.16);
    nh.param<int>("image_width", image_width, 640);
    nh.param<double>("threshold_distance", threshold_distance, 0.5);
    nh.param<double>("lateral_threshold", lateral_threshold, 0.1);

    float angle = 0.0;
    angle = g_right_dist1 - g_right_dist2;
    int stable_count = 0;
    int state1 = 0;
    int count = 0;
    int current_flag = distance_flag; // 读取全局变量
    std::thread move_thread([&]()
                            {
    ROS_INFO("开始移动到目标点...");
    Move2goal(ac, grab_desk_x, grab_desk_y); });

    // 创建线程2：执行system命令
    std::thread system_thread([]()
                              {
        ROS_INFO("启动arm_raise_node节点...");
        system("rosrun carry arm_raise_node"); });

    // 等待两个线程执行完毕
    if (move_thread.joinable())
    {
        move_thread.join();
    }
    if (system_thread.joinable())
    {
        system_thread.join();
    }
    if (ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED)
    {
        ROS_INFO("The MoveBase Goal Reached Successfully!!!");
        if (ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED) // lidar position
        {
            ros::Rate rate(10);

            while (ros::ok())
            {
                ros::spinOnce(); // 更新传感器数据
                angle = g_right_dist1 - g_right_dist2;
                //ROS_INFO_THROTTLE(0.1, "Current angles - angle: %.4f", angle);
                //ROS_INFO_THROTTLE(1.0, "Right1: %.4f", g_right_dist1);
                //ROS_INFO_THROTTLE(1.0, "Right2: %.4f", g_right_dist2);
                if (state1 == 1)
                {
                    count++;
                    ROS_INFO_THROTTLE(1.0, "state1: %d", state1);
                    ROS_INFO_THROTTLE(1.0, "count: %d", count);
                    if (count >= 20)//20
                    {
                        ROS_INFO("angle finished");
                        break;
                    }
                }

                // 优先修正角度
                if (angle > 0.001)
                {
                    spin_safe(pub, -0.05); // 右转
                    state1 = 0;
                    count = 0;
                }

                else if (angle < -0.001)
                {
                    spin_safe(pub, 0.05); // 左转
                    state1 = 0;
                    count = 0;
                }

                else
                {
                    spin_safe(pub, 0.0);
                    state1 = 1;
                }

                stable_count++;
                if (stable_count++ >= 70)//70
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
                //ROS_INFO_THROTTLE(0.1, "Current angles - angle: %.4f", angle);
                //ROS_INFO_THROTTLE(1.0, "Right1: %.4f", g_right_dist1);
                //ROS_INFO_THROTTLE(1.0, "Right2: %.4f", g_right_dist2);
                if (angle > 0.003)
                {
                    // vel_msg.angular.z =  -0.13;
                    // pub.publish(vel_msg);
                    spin_safe(pub, -0.15); // 右转
                }

                else if (angle < -0.003)
                {
                    // vel_msg.angular.z =  0.13;
                    // pub.publish(vel_msg);
                    spin_safe(pub, 0.15); // 左转
                }

                // 使用修正后的变量名
                ROS_INFO("Right: %.2f", g_right_dist); // right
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
                ros::spinOnce();  // 更新传感器数据
                angle = g_right_dist1 - g_right_dist2;
                ROS_INFO_THROTTLE(0.1, "Current angles - angle: %.4f", angle);
                ROS_INFO_THROTTLE(1.0, "Right1: %.4f",  g_right_dist1);
                ROS_INFO_THROTTLE(1.0, "Right2: %.4f",  g_right_dist2);
                if (state1 == 1 )
                {
                    count++;
                    ROS_INFO_THROTTLE(1.0, "state1: %d",  state1);
                    ROS_INFO_THROTTLE(1.0, "count: %d",  count);
                    if(count >= 20){
                        ROS_INFO("angle finished");
                        break;
                    }

                }

                // 优先修正角度
                if (angle > 0.001){
                    spin_safe(pub, -0.02);  // 右转
                    state1=0;
                    count=0;
                }

                else if (angle < -0.001){
                    spin_safe(pub, 0.02);   // 左转
                    state1=0;
                    count=0;
                }

                else
                {
                    spin_safe(pub, 0.0);
                    state1 = 1;

                }

                stable_count++;
                if (stable_count++ >= 70){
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
                current_flag = distance_flag;
                ROS_INFO("Current distance_flag: %d", current_flag);
                // 根据 distance_flag 执行逻辑
                if (current_flag == 1)
                {
                    Move_safe(pub, 0.03, 0.0, 1);
                    // 前进
                }
                else if (current_flag == 2)
                {
                    Move_safe(pub, -0.02, 0.0, 1);
                    // 后退
                }
                else if (current_flag == 3)
                {
                    Move_safe(pub, 0.0, 0.0, 1);
                    break;
                    // 停止
                }

                ros::spinOnce();
                ros::Duration(0.007).sleep(); // 控制循环频率
            }

            angle = 0.0;
        }

        // 等待tag识别
        ros::Rate rate(10);
        while (ros::ok() && tagid == 0)
        {
            ros::spinOnce();
            rate.sleep();
        }

        if (tagid == 1) // 如果识别到为一号物块
        {
            ROS_INFO("Grab the tag1");
            system("rosrun carry arm_grab_1_node");
            //system("rosrun carry arm_put_1_beside_node");
            end_flag = 12;

            bool ok = Move2goaltime(ac, 2.06, 0.87, 0.0, 15.0);
            if (ok)
                ROS_INFO("Reached goal facing +y");
            else
                ROS_WARN("Failed or timeout");
            
            if(!Move2goaltime(ac, 0.86, 0.77, 3.14, 15.0))
                return 0;

            if(!Move2goaltime(ac,0.55,1.0,1.5,15.0))
                return 0;

            if(!Move2goaltime(ac, 0.70, 1.70, 1.2, 15.0))
                return 0;

            system("rosrun carry arm_raise_node");
            // 导航至二号物块前并抓取
            Move2goal(ac, grab_desk2_x, grab_desk2_y);

            if (ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED) // lidar position
            {
                ROS_INFO("The MoveBase Goal Reached Successfully!!!");

                if (ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED) // lidar position
                {
                    ros::Rate rate(10);
                    state1 = 0;
                    while (ros::ok())
                    {
                        ros::spinOnce(); // 更新传感器数据
                        angle = g_left_dist1 - g_left_dist2;
                        //ROS_INFO_THROTTLE(0.1, "Current angles - angle: %.4f", angle);
                        //ROS_INFO_THROTTLE(0.1, "Right1: %.4f", g_right_dist1);
                        //ROS_INFO_THROTTLE(0.1, "Right2: %.4f", g_right_dist2);
                        if (state1 == 1)
                        {
                            count++;
                            //ROS_INFO_THROTTLE(0.1, "state1: %d", state1);
                            //ROS_INFO_THROTTLE(0.1, "count: %d", count);
                            if (count >= 20)//20
                            {
                                ROS_INFO("angle finished");
                                break;
                            }
                        }

                        //优先修正角度
                        if (angle > 0.001)
                        {
                            spin_safe(pub, -0.02); // 右转
                            state1 = 0;
                            count = 0;
                        }

                        else if (angle < -0.001)
                        {
                            spin_safe(pub, 0.02); // 左转
                            state1 = 0;
                            count = 0;
                        }

                        else
                        {
                            spin_safe(pub, 0.0);
                            state1 = 1;
                        }

                        // 角度正确后，再调整距离

                        stable_count++;
                        if (stable_count++ >= 70)//70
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
                        //ROS_INFO_THROTTLE(0.1, "Current angles - angle: %.4f", angle);
                        //ROS_INFO_THROTTLE(1.0, "Right1: %.4f", g_right_dist1);
                        //ROS_INFO_THROTTLE(1.0, "Right2: %.4f", g_right_dist2);
                        if (angle > 0.003)
                        {
                            // vel_msg.angular.z =  -0.13;
                            // pub.publish(vel_msg);
                            spin_safe(pub, 0.02); // 右转
                        }

                        else if (angle < -0.003)
                        {
                            // vel_msg.angular.z =  0.13;
                            // pub.publish(vel_msg);
                            spin_safe(pub, -0.02); // 左转
                        }
                        // 使用修正后的变量名
                        ROS_INFO("left: %.2f", g_left_dist); // left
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
                    // while (ros::ok())
                    // {
                    //     ros::spinOnce();  // 更新传感器数据
                    //     angle = g_left_dist1 - g_left_dist2;
                    //     //ROS_INFO_THROTTLE(0.1, "Current angles - angle: %.4f", angle);
                    //     //ROS_INFO_THROTTLE(1.0, "Right1: %.4f",  g_right_dist1);
                    //     //ROS_INFO_THROTTLE(1.0, "Right2: %.4f",  g_right_dist2);
                    //     if (state1 == 1 )
                    //     {
                    //         count++;
                    //         //ROS_INFO_THROTTLE(1.0, "state1: %d",  state1);
                    //         //ROS_INFO_THROTTLE(1.0, "count: %d",  count);
                    //         if(count >= 20){
                    //             ROS_INFO("angle finished");
                    //             break;
                    //         }

                    //     }

                    //     // 优先修正角度
                    //     if (angle > 0.001){
                    //         spin_safe(pub, -0.02);  // 右转
                    //         state1=0;
                    //         count=0;
                    //     }

                    //     else if (angle < -0.001){
                    //         spin_safe(pub, 0.02);   // 左转
                    //         state1=0;
                    //         count=0;
                    //     }

                    //     else
                    //     {
                    //         spin_safe(pub, 0.0);
                    //         state1 = 1;

                    //     }

                    //     rate.sleep();

                    // }
                    angle = 0.0;
                    count = 0;
                    state1 = 0;
                    stable_count = 0;

                    while (ros::ok())
                    {
                        current_flag = distance_flag;
                        //ROS_INFO("Current distance_flag: %d", current_flag);
                        // 根据 distance_flag 执行逻辑
                        if (current_flag == 1)
                        {
                            Move_safe(pub, 0.03, 0.0, 1);
                            // 前进
                        }
                        else if (current_flag == 2)
                        {
                            Move_safe(pub, -0.02, 0.0, 1);
                            // 后退
                        }
                        else if (current_flag == 3)
                        {
                            Move_safe(pub, 0.0, 0.0, 1);
                            break;
                            // 停止
                        }

                        ros::spinOnce();
                        ros::Duration(0.007).sleep(); // 控制循环频率
                    }
                    angle = 0.0;
                }
                system("rosrun carry arm_grab_2_node");
                //system("rosrun carry arm_put_2_beside_node");
            }
            else
            {
                ROS_WARN("The Goal Planning Failed for some reason");
            }
            //system("rosrun carry arm_grab_1_beside_node");
            //system("rosrun carry arm_put_1_node");

            Move2goaltime(ac, 0.55, 1.80, 3.14, 15.0);

            Move2goaltime(ac,0.55,1.0,-1.5,15.0);

            //Move2goaltime(ac, 0.86, 0.77, -1.2, 15.0);

            // 导航至二号物块放置区并放置
            Move2goalput(ac, tag2_put_x, tag2_put_y);

            if (ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED)
            {
                ROS_INFO("The MoveBase Goal Reached Successfully!!!");
                // system("roslaunch carry arm_put.launch");
                system("rosrun carry arm_grab_2_beside_node");
                //system("rosrun carry arm_put_2_node");
            }
            else
            {
                ROS_WARN("The Goal Planning Failed for some reason");
            }
        }
    }
    else
    {
        ROS_WARN("The Goal Planning Failed for some reason");
    }
    
    // 返回出发点
    if (end_flag == 12)
    {
        Move2goalend12(ac, 0.30, 0.30);
    }
    

    float left_max = 0.32;
    float right_max = 0.35;
    float front_end_max = 0.32;
    if (ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED)
    {
        angle = 0.0;
        ros::Rate rate(10);
        while (ros::ok())
        {

            if(end_flag == 12){
                ROS_INFO("Right: %.2f, Front: %.2f",  g_right_dist, g_front_dist);
                if (g_right_dist>0.35 && g_front_dist>0.32 )
                {
                    Move_safe(pub, 0.13,-0.13, 2);   // qianyou
                    //Move_safe(pub, 0.0, -0.13, 2);  // 再右
                }
                else if (g_front_dist>front_end_max && g_right_dist<=right_max)
                {
                    Move_safe(pub, 0.13, 0.0, 2);
                }
                else if (std::isnan(g_right_dist) && g_front_dist>front_end_max)
                {
                    Move_safe(pub, 0.13, 0.0, 2);
                }
                else if (std::isnan(g_front_dist) && g_right_dist>right_max)
                {
                    Move_safe(pub, 0.0, -0.13, 2);
                }
                else if (g_front_dist<=front_end_max && g_right_dist>right_max)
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
}