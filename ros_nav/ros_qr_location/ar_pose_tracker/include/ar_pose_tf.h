#ifndef __ AR_POSE_TF_H_
#define __ AR_POSE_TF_H_

#include <ros/ros.h>
#include <cmath>
#include <vector>
#include <fstream>
#include <iostream>
#include <string.h>
#include <unistd.h>
#include <std_msgs/Int8.h>
#include <nav_msgs/Odometry.h>
#include <tf/transform_broadcaster.h>
#include <ar_track_alvar_msgs/AlvarMarker.h>
#include <ar_track_alvar_msgs/AlvarMarkers.h>
#include <ar_pose_tracker/set_target_id.h>

typedef char s8;
typedef unsigned char u8;
typedef unsigned short int u16;
typedef short int s16;
typedef unsigned int u32;
typedef int s32;

const double odom_pose_covariance[36] = {
                                        1e-3, 0, 0, 0, 0, 0, 
										0, 1e-3, 0, 0, 0, 0,
										0, 0, 1e6, 0, 0, 0,
										0, 0, 0, 1e6, 0, 0,
										0, 0, 0, 0, 1e6, 0,
										0, 0, 0, 0, 0, 1e3};

const double odom_pose_covariance2[36] = {
                                        1e-9, 0, 0, 0, 0, 0, 
										0, 1e-3, 1e-9, 0, 0, 0,
										0, 0, 1e6, 0, 0, 0,
										0, 0, 0, 1e6, 0, 0,
										0, 0, 0, 0, 1e6, 0,
										0, 0, 0, 0, 0, 1e-9};
 
const double odom_twist_covariance[36] = {
                                        1e-3, 0, 0, 0, 0, 0, 
										0, 1e-3, 0, 0, 0, 0,
										0, 0, 1e6, 0, 0, 0,
										0, 0, 0, 1e6, 0, 0,
										0, 0, 0, 0, 1e6, 0,
										0, 0, 0, 0, 0, 1e3};

const double odom_twist_covariance2[36] = {
                                        1e-9, 0, 0, 0, 0, 0, 
										0, 1e-3, 1e-9, 0, 0, 0,
										0, 0, 1e6, 0, 0, 0,
										0, 0, 0, 1e6, 0, 0,
										0, 0, 0, 0, 1e6, 0,
										0, 0, 0, 0, 0, 1e-9};

class Ar_pose_tf
{
    public:
        Ar_pose_tf();

        void Ar_callback(const ar_track_alvar_msgs::AlvarMarkers::ConstPtr & ar_msg);
        void Ar_find_id(u16 target);
        void Ar_stare_pub(u16 id);
        void Ar_tf_pub();
        void Ar_odom_pub();

        bool Ar_set_id_service(ar_pose_tracker::set_target_id::Request &req, ar_pose_tracker::set_target_id::Response &res);

    private:
        std::string camera_frame;

        ros::NodeHandle n;
        ros::Subscriber ar_sub;
        ros::Publisher state_pub;
        ros::Publisher odom_pub;

        ros::ServiceServer set_id_service;
        ros::Time current_time, last_time;

        double last_x, last_y, last_th;
        bool find_id, id_correct;
        bool first_flag = true;
        u16 target_id;

        std::vector<double> x_window, z_window, th_window;
        geometry_msgs::PoseStamped first_pose, second_pose, clear_pose;
        nav_msgs::Odometry odom;
        std::vector<ar_track_alvar_msgs::AlvarMarker> ar_pose_list;
};

#endif
