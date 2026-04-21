#ifndef __ PATH_RECORD_AND_TRACK_H_
#define __ PATH_RECORD_AND_TRACK_H_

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
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <tf/transform_listener.h>
#include <tf/transform_broadcaster.h>
#include <path_record_and_track/start_record.h>
#include <path_record_and_track/finish_record.h>
#include <path_record_and_track/action1Action.h>
#include <actionlib/server/simple_action_server.h>
#include <boost/thread.hpp>
#include <actionlib_msgs/GoalID.h>
#include <move_base_msgs/MoveBaseActionResult.h>


typedef char s8;
typedef unsigned char u8;
typedef unsigned short int u16;
typedef short int s16;
typedef unsigned int u32;
typedef int s32;

typedef struct{
    u16 id;
    u16 delay;
    double x;
    double y;
    double z;
    double w;
}target_data;


typedef actionlib::SimpleActionServer<path_record_and_track::action1Action> Server;


class Path_record_and_track
{
    public:
        Path_record_and_track();

        void Tf_sub(std::string parent_frame, std::string child_frame);
        void Tf_pub(double x, double y, double z, double w, std::string parent_frame, std::string child_frame);
        void Read_target_pose();
        void Save_target_pose();
        // void Movebase_result_callback();
        void Move_base_cancel();
        void Set_goal(std::string frame,double x,double y,double z,double w);
        double Get_yaw(double qz, double qw);
        bool Start_record_response(path_record_and_track::start_record::Request &req, path_record_and_track::start_record::Response &res);
        bool Finish_record_response(path_record_and_track::finish_record::Request &req, path_record_and_track::finish_record::Response &res);
        void tracker_start_action_feedback_publish(s16 step);
        void tracker_start_action_result_publish(s16 result, s16 error, s16 target_id);
        bool tracker_start_actioncb(const path_record_and_track::action1GoalConstPtr &goal);

        s16 Search_id_list(u16 id, std::vector<target_data> target_list);

    private:
        ros::ServiceServer start_record_service, finish_record_service;
        ros::Publisher goal_pub, movebase_cancel_pub;
        ros::Subscriber movebase_result_sub;

        std::string save_target_filename;   //保存路径
        double threshold;
        bool record, arrive;
        u16 delay;

        double x, y, z, w; 

        std::vector<target_data> save_list; //保存目标点缓存
        std::vector<target_data> load_list; //读取目标点缓存
        u8 tracker_error, tracker_step;

        Server *tracker_as_;
        path_record_and_track::action1Result tracker_ac_result;
        path_record_and_track::action1Feedback tracker_ac_feed;
};

#endif
