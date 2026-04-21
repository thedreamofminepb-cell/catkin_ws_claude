#ifndef __ AR_POSE_TRACK_H_
#define __ AR_POSE_TRACK_H_

#include <ros/ros.h>
#include <tf/tf.h>
#include <cmath>
#include <vector>
#include <fstream>
#include <iostream>
#include <string.h>
#include <json/json.h>
#include <std_msgs/Int8.h>
#include <nav_msgs/Odometry.h>
#include <angles/angles.h>
#include <geometry_msgs/Pose.h>
#include <geometry_msgs/Pose2D.h>
#include <tf/transform_listener.h>
#include <tf/transform_broadcaster.h>
#include <ar_pose_tracker/set_target_id.h>
#include <ar_pose_tracker/tracker_save.h>
#include <ar_pose_tracker/action1Action.h>
#include <actionlib/server/simple_action_server.h>
#include <boost/thread.hpp>

//costmap
#include <base_local_planner/costmap_model.h>
#include <nav_msgs/OccupancyGrid.h>
#include <map_msgs/OccupancyGridUpdate.h>
#include <costmap_2d/costmap_2d.h>
#include <costmap_2d/costmap_2d_ros.h>
#include <costmap_2d/footprint.h>
#include <mutex>

#define pi 3.141592654
#define v_max 0.1
#define v_min 0.005

typedef char s8;
typedef unsigned char u8;
typedef unsigned short int u16;
typedef short int s16;
typedef unsigned int u32;
typedef int s32;

typedef struct{
    u16 id;
    double x;
    double y;
    double z;
    double w;
}ar_data;

typedef struct{
    double x;
    double y;
    double yaw;
    double r;
    double th_x;
    double th_y;
}pose_data;

typedef actionlib::SimpleActionServer<ar_pose_tracker::action1Action> Server;

struct
{
    struct
    {
        double x;
        double y;
        double yaw;   
    }map_pose; 
}run_con;


class Ar_pose_track
{
    public:
        Ar_pose_track();

        void Ar_tf_sub(std::string parent_frame, std::string child_frame);
        void Ar_tf_pub(double x, double y, double z, double w, std::string parent_frame, std::string child_frame);
        void Tf_sub(std::string parent_frame, std::string child_frame);
        void Cmd_vel_pub(double v, double w);
        void Ar_read_target_pose();
        void Ar_save_target_pose();
        void Back_control();
        void Move_control(pose_data pose);
        void Ar_state_callback(const std_msgs::Int8::ConstPtr & state_msg);
        double Get_yaw(double qz, double qw);
        double Remap(double src, double src_min, double src_max, double dst_min, double dst_max);
        bool Ar_tracker_save_service(ar_pose_tracker::tracker_save::Request &req, ar_pose_tracker::tracker_save::Response &res);
        
        void tracker_start_action_preempted();
        void tracker_start_action_feedback_publish();
        void tracker_start_action_result_publish();
        bool tracker_start_actioncb(const ar_pose_tracker::action1GoalConstPtr &goal);

        void costmap_Callback(const nav_msgs::OccupancyGrid::ConstPtr & msg);
        void costmap_updata_Callback(const map_msgs::OccupancyGridUpdate::ConstPtr & msg);
        void costmap_robot_poseCallback(const geometry_msgs::Pose2D::ConstPtr &msg);
        bool direct_obstacle_avoidance();

        s16 Ar_search_id_list(u16 id, std::vector<ar_data> ar_list);
        s16 Ar_search_num_list(u16 id_num, std::vector<ar_data> ar_list);
        pose_data Ar_get_pose(ar_data base_pose, ar_data tran_pose);

    private:
        ros::Subscriber state_sub;
        ros::Publisher cmd_vel_pub;

        ros::Subscriber costmap_sub;
        ros::Subscriber costmap_updates_sub;
        ros::Subscriber costmap_robot_pose_sub;

        ros::ServiceClient set_id_client;
        ros::ServiceServer tracker_save_service;

        std::string target_save_filename;   //保存路径
        std::string camera_frame;   //相机坐标

        std::vector<geometry_msgs::Point> footprint;    //底盘碰撞
        double Forward_obstacle_dis,Side_obstacle_dis;  //前侧方避障距离

        double base2camera_x, base2camera_y;
        double x, y, z, w; 
        double odom_x, odom_y, odom_r;

        double bias_left, bias_right, bias_threshold, bias_value;  //自转控制系数
        double check_dth;
        int check_count;

        bool if_rotation, if_finish, if_track;
        std::vector<double> th_list;

        Server *tracker_as_;

        std::vector<ar_data> save_list; //保存目标点缓存
        std::vector<ar_data> load_list; //读取目标点缓存
        pose_data bias;
        u16 ar_state, num_state;
        u8 tracker_error, tracker_step;

        boost::shared_ptr<base_local_planner::CostmapModel> costmap_model_= nullptr;
        std::shared_ptr<costmap_2d::Costmap2D> costmap_ = nullptr;
        std::mutex map_update_mutex_;
        uint8_t* cost_translation_ = nullptr;
        bool costmap_init = false;
        std::string Footprint;

        ar_pose_tracker::action1Result tracker_ac_result;
        ar_pose_tracker::action1Feedback tracker_ac_feed;
};

#endif
