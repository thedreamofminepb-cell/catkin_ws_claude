#ifndef __ROA_ROBOT_CONTROL_H_
#define __ROA_ROBOT_CONTROL_H_

// 标准C头文件
#include <pthread.h>
#include <pwd.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

// 标准C++头文件
#include <fstream>
#include <iostream>
#include <queue>
#include <sstream>

// 外部库头文件
#include <Eigen/Core>
#include <json/json.h>
#include <mongoose.h>
#include <plog/Appenders/ColorConsoleAppender.h>
#include <plog/Initializers/RollingFileInitializer.h>
#include <plog/Log.h>
#include <yaml-cpp/yaml.h>

// ROS核心头文件
#include <actionlib_msgs/GoalID.h>
#include <geometry_msgs/Pose.h>
#include <geometry_msgs/PoseArray.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <move_base_msgs/MoveBaseActionResult.h>
#include <nav_msgs/OccupancyGrid.h>
#include <nav_msgs/Path.h>
#include <ros/ros.h>
#include <ros/timer.h>
#include <rosgraph_msgs/Log.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/LaserScan.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Float32.h>
#include <std_msgs/Float64.h>
#include <std_msgs/Int8.h>
#include <std_msgs/String.h>
#include <std_msgs/UInt8.h>
#include <std_srvs/Empty.h>
#include <tf/transform_broadcaster.h>
#include <tf/transform_datatypes.h>
#include <tf/transform_listener.h>
#include <tf2/utils.h>
#include <tf2_ros/buffer.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>

// 自定义头文件
#include "CException.h"
#include <agv_msgs/agv.h>
#include <ar_pose_tracker/tracker_save.h>
#include <four_wheel_msgs/four_wheel.h>
#include <move_base_virtual_wall_server/CreateWall.h>
#include <move_base_virtual_wall_server/DeleteAll.h>
#include <move_base_virtual_wall_server/DeleteWall.h>
#include <ros_agv3_msg/agv1.h>
#include <ros_agv3_msg/agv2.h>
#include <ros_bms_msg/bms.h>
#include <ros_dt_msg/dt1.h>
#include <ros_four1_msg/four1.h>
#include <ros_pt_msg/error.h>
#include <ros_pt_msg/pt1.h>

//激光回充启动
#define SCAN_ICP_MATCH 0

typedef unsigned char u8;
/*************************************************************************/
using namespace std;
/*************************************************************************/

struct Point {
    double x;
    double y;
};

enum track_dir {
    Forward_Direction = 2,
    Reverse_Direction = 3,
};

enum mode {
    MODE_FREE,                   // 空闲
    MODE_SIGLE_POINT_NAV,        // 单点巡航
    MODE_MAPPING,                // SLAM建图
    MODE_ORDER_POINTS_NAV,       // 顺序点巡航
    MODE_RANDOM_POINTS_NAV,      // 随机点巡航
    MODE_GO_BACK_AND_CHARGING,   // 回到充电电并充电
    MODE_TRACKING,               // 跟踪（根据预设的路径进行跟踪）
    MODE_MULTI_TASK,             // 多任务状态（按照顺序执行预设的任务，类型包括：建图、顺序点导航、随机点导航、...)
    MODE_MULTI_TASK_PAUSE,       // 多任务暂停
    MODE_ERROR,                  // 错误
    MODE_SLAM_LOC,               // SLAM定位
    MODE_QR_LOC,                 // 二维码定位
    MODE_ORDER_TASK_POINTS_NAV,  // 顺序任务点巡航
    MODE_RANDOM_TASK_POINTS_NAV, // 随机任务点巡航
};                               // 定义模式的类型

enum cmd_type {
    CMD_MOVE                         = 0,  // 移动指令
    CMD_INTEREST_POINT_CONTROL       = 1,  // 兴趣点控制
    CMD_INTEREST_POINT_ADD           = 2,  // 兴趣点添加
    CMD_CHARGE_POINT_CONTROL         = 3,  // 充电点控制
    CMD_CHARGE_POINT_ADD             = 4,  // 充电点添加
    CMD_TRAJECTORY_POINT_CONTROL     = 5,  // 轨迹点控制
    CMD_TRAJECTORY_POINT_CREATE      = 6,  // 轨迹点创建
    CMD_SLAM_MAP_CONTROL             = 7,  // 建图控制
    CMD_RESET                        = 8,  // 重定位
    CMD_VIRTUAL_WALL_CONTROL         = 9,  // 虚拟墙控制
    CMD_VIRTUAL_WALL_CREATE          = 10, // 虚拟墙创建
    CMD_GOAL_POINT_SET               = 11, // 目标点设置
    CMD_INIT_POSE_SET                = 12, // 初始位姿设置
    CMD_SETTINGS                     = 13, // 系统设置
    CMD_MULTI_TASK_CONTROL           = 14, // 多任务控制
    CMD_MULTI_TASK_SAVE              = 15, // 多任务保存
    CMD_UPDATE                       = 16, // 系统更新
    CMD_ERROR_RESET                  = 17, // 错误清除
    CMD_LOCATION_POINT_ADD           = 18, // 定位点添加
    CMD_LOCATION_POINT_CONTROL       = 19, // 定位点控制
    CMD_SAVE_START_POINT             = 20, // 起始点保存
    CMD_PATH_POINT_CREATE            = 21, // 路径点创建
    CMD_PATH_POINT_CONTROL           = 22, // 路径点控制
    CMD_GET_SLAM_MAP                 = 23, // 地图分包读取
    CMD_SOFTWARE_STOP                = 24, // 软件急停
    CMD_MAGNETIC_NAV                 = 25, // 磁导航
    CMD_QR_LOCATION_POINT_CONTROL    = 26, // 二维码定位点控制
    CMD_QR_LOCATION_POINT_ADD        = 27, // 二维码定位点添加
    CMD_CLASS_INTEREST_POINT_ADD     = 28, // 分类兴趣点添加
    CMD_CLASS_INTEREST_POINT_CONTROL = 29, // 分类兴趣点控制
    CMD_VEHICLE_DETAILS_CONTROL      = 30  // 车辆详情检测控制（颜色/异常）
};

enum json_data_type {
    JSON_BASE_STATUS       = 0,
    JSON_SCAN              = 1,
    JSON_INS_POINTS        = 2,
    JSON_CHARGE_POINT      = 3,
    JSON_LOCATION_POINT    = 4,
    JSON_GLOBA_PATH        = 5,
    JSON_LOCAL_PATH        = 6,
    JSON_QR_POSE           = 7,
    JSON_FEEDBACK          = 8,
    JSON_MAP               = 9,
    JSON_TASK_FEEDBACK     = 10,
    JSON_INVENT_WALL_POINT = 11,
    JSON_MORE_TASK         = 12,
    JSON_TRACK_POINT       = 13,
    JSON_PATH_POINT        = 14,
};

enum scan_icp_result {
    ac_Cancel,          //取消
    ac_Success,         //成功
    ac_Back_Success,    //后退成功
    ac_Loss_Icp,        //信号丢失
    ac_Not_Start,       //信号丢失
    ac_Not_Align,       //信号丢失   not Align
    ac_Too_Nearl,       //信号丢失   not Align
    ac_Pcd_Fail,        // pcd 特征加载失败
    ac_Server_Fail,     //服务call失败
    ac_Excessive_Error, //误差过大

}; // 定义枚举类型

#endif
