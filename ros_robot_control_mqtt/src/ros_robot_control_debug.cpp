#include "ros_robot_control.h"
#include "plog/Log.h"
#include "ros/duration.h"

#include <actionlib/client/simple_action_client.h>
#include <actionlib_msgs/GoalStatus.h>
#include <ar_pose_tracker/action1Action.h>
#include <arpa/inet.h>
#include <ctime>
#include <cstring>
#include <geometry_msgs/Pose2D.h>
#include <net/if.h>
#include <netdb.h>
#include <netinet/in.h>
#include <ros/package.h>
#include <ros_magnetic_nav_service/action1Action.h>
#include <scan_icp_matcher/action1Action.h>
#include <string>
#include <sys/ioctl.h>
#include <sys/socket.h>

// ==================== typedef 类型声明 ====================

// #define LASER_CHARGE //开启则使用激光回冲,不开启为红外红外回冲

typedef struct CPUPACKED {
    char         name[20];
    unsigned int user;
    unsigned int nice;
    unsigned int system;
    unsigned int idle;
    unsigned int lowait;
    unsigned int irq;
    unsigned int softirq;
} CPU_OCCUPY;

typedef actionlib::SimpleActionClient<scan_icp_matcher::action1Action>         ScanIcpActionClient;
typedef actionlib::SimpleActionClient<ros_magnetic_nav_service::action1Action> MagneticNavActionClient;
typedef actionlib::SimpleActionClient<ar_pose_tracker::action1Action>          PoseTrackerActionClient;

// ==================== 全局变量声明和定义 ====================

// 客户端指针声明
ScanIcpActionClient *    client_scan_icp_ptr;
MagneticNavActionClient *client_magnetic_nav_ptr;
PoseTrackerActionClient *client_tracker_start_ptr;

// MQTT服务器配置参数
std::string mqtt_server_ip   = "127.0.0.1";
int         mqtt_server_port = 1883;

// 存储正在运行的ROS节点名称的缓冲区
static char ros_node_list_buff[2048];

// 线程和互斥锁
pthread_t thread_main_control;          // 主控制线程
pthread_t thread_rosbridge;             // rosbridge线程
pthread_t thread_mqtt_poll;             // MQTT轮询线程
pthread_t thread_move_base;             // 运动线程
pthread_t thread_mapping;               // 建图线程
pthread_t thread_save_map;              // 地图保存线程
pthread_t thread_backup_map;            // 地图备份线程
pthread_t thread_restore_map;           // 地图恢复线程
pthread_t thread_record_location_point; // 定位点记录线程
pthread_t thread_process_map_scan_data; // 地图、激光雷达数据处理线程
pthread_t thread_capture_image;         // 图像采集线程
pthread_t thread_process_plate_spot;    // 车牌检测和车位绑定线程
pthread_t thread_process_vehicle_details; // 车辆详情检测线程（颜色/异常）
pthread_t thread_update_system;         // 系统更新线程

pthread_mutex_t mqtt_data_mutex; // MQTT数据互斥锁

// ROS订阅者
ros::Subscriber sub_scan;                          // 激光雷达数据, 订阅/scan话题
ros::Subscriber sub_imu;                           // IMU惯性测量单元数据, 订阅/sensor_imu话题
ros::Subscriber sub_bms;                           // 电池管理系统信息, 订阅/kuma_bms_info话题
ros::Subscriber sub_map;                           // 地图数据, 订阅/map话题
ros::Subscriber sub_icp_status;                    // ICP定位状态, 订阅/icp_status话题
ros::Subscriber sub_icp_score;                     // ICP匹配适应度分数, 订阅/icp_fitness_score话题
ros::Subscriber sub_move_base_result;              // 导航结果状态, 订阅/move_base/result话题
ros::Subscriber sub_move_base_status;              // 导航任务状态, 订阅/move_base/status话题
ros::Subscriber sub_global_path;                   // 全局导航路径, 订阅/move_base/GlobalPlanner/plan话题
ros::Subscriber sub_local_path;                    // 局部路径规划结果, 订阅/move_base/TebLocalPlannerROS/local_plan话题
ros::Subscriber sub_trajectory_stop;               // 轨迹停止信息, 订阅/move_base/TebLocalPlannerROS/trajectory_stop_pub话题
ros::Subscriber sub_global_planner_feedback;       // 全局规划器反馈, 订阅/move_base/GlobalPlanner/feedback话题
ros::Subscriber sub_half_traffic_path;             // 半场规划器交通路径, 订阅/ros_half_planner/traffic_path话题
ros::Subscriber sub_half_traffic_planner_feedback; // 半场规划器反馈, 订阅/ros_half_planner/feedback话题
ros::Subscriber zkwl_robot_sub;                    // /agv_info - AGV主状态信息
ros::Subscriber zkwl_robot1_sub;                   // /four_info - 四轮驱动状态信息
ros::Subscriber zkwl_robot2_sub;                   // /PT_Robot_info - PT机器人状态信息
ros::Subscriber zkwl_robot3_sub;                   // /DT_Robot_agv1 - DT机器人状态信息
ros::Subscriber zkwl_robot4_sub;                   // /agv_info_dt - DT AGV状态信息
ros::Subscriber zkwl_robot5_sub;                   // /four_wheel_info - 四轮PT状态信息
ros::Subscriber sub_rosout;                        // ROS系统日志输出, 订阅/rosout话题
ros::Subscriber sub_contraint;                     // 约束列表信息, 订阅/constraint_list话题

// ROS发布者
ros::Publisher pub_imu;                                    // 发布IMU传感器数据,发布robot_imu话题
ros::Publisher pub_trajectory_point;                       // 发布轨迹规划点,发布move_base/GlobalPlanner/trajectory_points话题
ros::Publisher pub_next_navigation_point;                  // 发布下一个导航目标点,发布move_base_simple/goal话题
ros::Publisher pub_next_navigation_point_in_tracking_mode; // 发布跟踪模式下的下一个导航目标点,发布move_base_simple/goal1话题
ros::Publisher pub_move_base_cancel;                       // 取消导航任务,发布move_base/cancel话题
ros::Publisher pub_cmd_vel;                                // 发布速度控制指令,发布cmd_vel话题
ros::Publisher pub_initial_pose;                           // 发布初始位姿估计,发布initialpose1话题
ros::Publisher pub_relocation;                             // 发布重置位姿指令,发布reset_pose话题
ros::Publisher pub_go_charge;                              // 发布充电控制指令,发布go_charge话题
ros::Publisher pub_agv_go_charge;                          // 发布AGV充电控制指令,发布agv_go_charge话题
ros::Publisher pub_four_wheel_go_charge;                   // 发布四轮充电控制指令,发布four_wheel_go_charge话题
ros::Publisher pub_cross_intersection;                      // 发布过路口状态,发布/cross_intersection话题
ros::Publisher pub_return_charge;                           // 发布回充状态,发布/return_charge话题
ros::Publisher pub_pt_clear_error;                         // 发布碰撞释放指令,发布collision_release话题
ros::Publisher pub_agv_clear_error;                        // 发布AGV故障清除指令,发布agv_fault_clean话题
ros::Publisher pub_four_wheel_clear_error;                 // 发布四轮故障清除指令,发布four_wheel_fault_clean话题
ros::Publisher pub_stop_software;                          // 发布软件停止指令,发布go_stop话题
ros::Publisher pub_pt_software_stop;                       // 发布四轮软件停止控制指令,发布four_wheel_stop_ctrl话题

// ROS服务客户端
ros::ServiceClient client_create_virtual_wall;
ros::ServiceClient client_delete_all_virtual_wall;
ros::ServiceClient client_delete_virtual_wall;
ros::ServiceClient client_clear_costmap;
ros::ServiceClient client_tracker_save;

// TF监听器
tf::TransformListener *tf_listener_scan          = NULL; // 用于激光雷达数据的坐标变换和定位
tf::TransformListener *tf_listener_local_planner = NULL; // 用于局部路径规划的坐标变换和定位
tf::TransformListener *tf_listener_robot         = NULL; // 用于机器人位姿的坐标变换和定位

// ROS定时器
ros::Timer timer_move_base;  // 导航定时器
ros::Timer timer_nav_to_traj_watchdog; // 导航到（子）轨迹起点的停滞判定定时器
geometry_msgs::Pose last_pose_for_traj_watchdog; // 上一次用于停滞判定的位姿
ros::Time nav_to_traj_last_move_time; // 最近一次检测到位置移动的时间
ros::Time nav_to_traj_last_angle_move_time; // 最近一次检测到角度移动的时间
ros::Time nav_to_sub_traj_start_time; // 开始导航到子轨迹起点的时间（用于耗时统计）
ros::Timer timer_relocation; // 重置位姿定时器
ros::Timer timer_track_stop; // 轨迹停止定时器
ros::Timer timer_obstacle_pause; // 障碍物停车等待定时器

// 与上位机交互的命令变量
// 实时数据 (-> host computer: 仅发送给上位机)
Json::Value json_base_status;   // 机器人基础状态 (状态、位姿、传感器、电池等)
Json::Value json_scan;          // 激光扫描数据
Json::Value json_map;           // 地图数据
Json::Value json_gloab_path;    // 全局路径规划
Json::Value json_local_path;    // 局部路径规划
Json::Value json_feedback;      // 操作反馈消息
Json::Value json_task_feedback; // 任务执行反馈

// 配置数据 (<-> host computer: 双向,接收配置、存储、查询返回)
Json::Value json_charge_point;           // 充电点配置
Json::Value json_location_point;         // 定位点配置
Json::Value json_interesting_point_list; // 兴趣点配置
Json::Value json_task_ins_points;        // 任务兴趣点配置
Json::Value json_trajectory_point_list;  // 轨迹点配置
Json::Value json_path_point;             // 路径点配置
Json::Value json_invent_wall;            // 虚拟墙配置
Json::Value json_more_task;              // 多任务配置
Json::Value json_qr_pose;                // 二维码位姿配置

// 文件名字符串
std::string filename_of_interesting_point;       // 兴趣点配置文件路径,用于存储巡航点信息
std::string task_ins_points_filename;            // 分类兴趣点配置文件路径,用于存储任务巡航兴趣点信息
std::string charge_point_filename;               // 充电点配置文件路径,用于存储充电桩位置
std::string location_point_filename;             // 定位点配置文件路径,用于存储SLAM定位点
std::string invent_wall_filename;                // 虚拟墙配置文件路径,用于存储禁行区域
std::string mapping_launch_filename;             // 建图启动脚本路径,用于启动建图功能
std::string save_map_sh_filename;                // 地图保存脚本路径,用于保存构建的地图
std::string incremental_mapping_launch_filename; // 增量建图启动脚本路径,用于启动增量建图
std::string path_point_filename;                 // 路径点配置文件路径,用于存储预设路径
std::string filename_of_system_update_sh;        // 系统更新脚本路径,用于系统升级
std::string move_base_filename;                  // 导航参数配置文件路径
std::string setting_filename;                    // 系统设置配置文件路径
std::string trajectory_point_filename;           // 轨迹点配置文件路径,用于轨迹跟踪
std::string temp_trajectory_filename;            // 临时轨迹文件路径,用于避障重启时保存子轨迹
std::string trajectory_point1_filename;         // 避障重启专用轨迹文件路径
std::string more_task_filename;                  // 多任务配置文件路径,用于任务编排
std::string save_pose_filename;                  // 位姿保存文件路径
std::string save_pose_filename1;                 // 备用位姿保存文件路径
std::string backup_map_sh_filename;              // 地图备份脚本路径
std::string restore_map_sh_filename;             // 地图恢复脚本路径
std::string map_pgm_filename;                    // 地图PGM格式文件路径
std::string golab_path_topic_name;               // 全局路径话题名称
std::string local_path_topic_name;               // 局部路径话题名称
std::string qr_location_point_filename;          // 二维码定位点配置文件路径
std::string launch_filename_capture_image;       // 图像采集启动脚本路径
std::string launch_filename_process_plate_spot;           // 车牌检测和车位绑定融合节点启动脚本路径
std::string launch_filename_process_vehicle_details;      // 车辆详情检测节点启动脚本路径

// 基础状态结构体
struct {
    struct {
        double x;   // 机器人当前位置的X坐标（米）,相对于地图坐标系原点
        double y;   // 机器人当前位置的Y坐标（米）,相对于地图坐标系原点
        double yaw; // 机器人当前朝向角度（弧度）,相对于地图坐标系X轴,逆时针为正
    } pose;         // 机器人位姿信息结构体

    struct {
        double icp_socre; // ICP（迭代最近点）算法的匹配得分,数值越接近1表示定位精度越高
    } reflector;

    struct {
        bool laser;   // 激光雷达传感器工作状态：true=正常工作,false=传感器故障或未连接
        bool imu;     // IMU惯性测量单元状态：true=正常工作,false=传感器故障或未连接
        bool chassis; // 机器人底盘状态：true=正常工作,false=底盘故障或未连接
    } sensor;         // 传感器状态信息结构体

    struct {
        int mode;                               // 当前机器人工作模式,对应mode枚举值（如MODE_FREE=0,
                                                // MODE_MAPPING=2等）
        int       last_mode;                    // 上一次的工作模式,用于模式切换时的状态恢复
        int       main_task_in_mulit_tast_mode; // 多任务模式中的主任务索引,表示当前正在执行的第几个主任务
        int       sub_task_in_multi_tast_mode;  // 多任务模式中的子任务索引,表示主任务下的第几个子任务
        int       main_error;                   // 主错误代码,表示哪个工作模式发生了错误（对应mode枚举值）
        int       sub_error;                    // 子错误代码,具体错误编号,用于详细错误诊断
        double    power;                        // 当前电池电量百分比,取值范围0.0-100.0
        int       charge_status;                // 充电状态：0=未充电,4=正在充电,7=充电完成退出
        int       robot_status;                 //  机器人底层硬件状态码,由运动控制板提供
        double    vx;                           // 机器人X方向线速度（米/秒）,相对于机器人本体坐标系
        double    vy;                           // 机器人Y方向线速度（米/秒）,相对于机器人本体坐标系
        double    omega;                        // 机器人角速度（弧度/秒）,逆时针为正
        bool      is_relocating;                // 机器人是否正在执行重定位：true=重定位中,false=正常状态
        u_int16_t light12;                      // 12路光电传感器的状态位掩码,每位表示一个传感器的触发状态
    } robot;                                    // 机器人核心状态信息结构体

    struct {
        double amcl;         // AMCL自适应蒙特卡洛定位算法的置信度得分,0.0-1.0之间
        bool   carto_status; // Cartographer
                             // SLAM系统运行状态：true=正在运行,false=未运行
    } slam_loc_info;         // 本地化（定位）相关信息结构体

    struct {
        double voltage;            // 电池总电压（伏特）,通常为多节电池串联电压
        double current;            // 电池充电/放电电流（安培）,正值表示充电,负值表示放电
        int    status;             // BMS电池管理系统状态码
        int    tem;                // 电池温度（摄氏度）,用于过热保护
        int    remaining_capacity; // 电池剩余容量（毫安时）,用于估算续航时间
        int    error;              // BMS错误码,0=正常,非0表示各种电池故障
        int    soc;                // 电池荷电状态（State of Charge）百分比,0-100
    } bms;                         // 电池管理系统信息结构体
} base_status;

// 设置结构体
struct {
    double power_max;
    double power_min;
    int    go_power;
    int    exit_power;
    bool   go_power_check;
    bool   exit_power_check;
    bool   show_scan_data_in_host_computer;
    bool   path_check;
    bool   re_locating_init;
    double move_base_pause_time_between_interesting_points;
    int    go_charge_error_time;
} setting_of_system;

struct {
    int         port       = 20202;
    std::string ip_address = "127.0.0.1";
} setting_of_rosbridge;

struct {
    bool enable_process_plate_spot_in_navigation = true;
} setting_of_process_plate_spot;

struct {
    bool enable_process_vehicle_details_in_navigation = true;
} setting_of_process_vehicle_details;

struct {
    int    start_interesting_point_index;
    double pause_time_between_interesting_points;
    bool   is_circular_navigation;
    bool   is_tracking_mode;
    double half_path_pause_time;
} setting_of_navigation;

struct {
    int          start_trajectory_point_index;
    bool         is_circular_navigation;
    bool         is_positive_dir;
    int          finish_goal;
    int          track_pause_step;
    int          half_path_pause_time;
    struct Point first_point;
    struct Point second_point;
} setting_of_navigation_tracking_mode;

struct {
    int start_id;
} setting_of_location;

struct {
    int  main_task;
    int  sub_task;
    bool main_loop;
    bool sub_loop;
    bool pause_flag;
    bool low_power_flag;
} setting_of_multi_task;

struct {
    unsigned char aim_id;
    unsigned char aim_dir;
    unsigned char aim_action;
} setting_of_magnetic_navigation;

// 处理ROS callback的标志位结构体,如果flag等于True,就要处理对应的数据
struct {
    bool map_data_flag;
    bool scan_data_flag;
} process_ros_callback_flag;

// 巡航兴趣点信息
int order_interesting_point_index  = 0; // 顺序巡航兴趣点索引
int random_interesting_point_index = 0; // 随机巡航兴趣点索引

geometry_msgs::PoseArray   insteresting_point_list; // 兴趣点数组
geometry_msgs::PoseStamped next_nav_point;          // 下一个正在前往的目标点
geometry_msgs::PoseArray   pending_sub_trajectory;  // 待发布的子轨迹
bool                       need_nav_to_trajectory_start = false; // 是否需要导航到轨迹起点
int                        nav_to_trajectory_start_retry_count = 0; // 导航到轨迹起点重试次数
// 区分"主轨迹起点"与"子轨迹起点"：true 表示正在前往主轨迹起点（过程一）,防止误触发子轨迹重启逻辑
bool                       need_nav_to_main_trajectory_start = false;

int Go_Charge_Flag = 0; // 充电变量

// 向上位机发送的信息队列
queue<int> mqtt_send_que;

u_int8_t robot_stop_time        = 0; // 机器人静止的时间,如果超过一定阈值,则自动启动重定位
bool     is_incremental_mapping = false;

// 地图相关变量
int                     map_send_index = 0; // 向上位机发送地图数据时,采用分包发送时的地图索引
nav_msgs::OccupancyGrid map_msg;

// UDP相关变量
char               msg[128] = "zkwl";
struct sockaddr_in saddr, caddr;
socklen_t          slen, clen;
int                lfd, ret;

// ==================== 函数前向声明 (Forward Declarations) ====================
// 主函数
int   main(int argc, char *argv[]);
int   ros_init(int argc, char *argv[]);
void *run_set_location(void *arg);
void  publish_relocation_cmd(bool cmd);

// ==================== 工具函数 =========================
void *       run_update_system(void *arg);
void         get_wifi_device_name(char *name);
bool         connect_wifi(char *name, char *password);
int          get_local_ip_address(char *ifname, char *ip, char *hostname);
unsigned int get_file_size(const char *fileName);
void         read_json_file(std::string filename, Json::Value *root);
void         get_running_nodes(void);
bool         is_node_running(const char *proc_name);
void         kill_all_nodes_except_special_nodes(void);
void         kill_specific_node(const char *proc_name);
int          system_return_value_check(int result);
double       get_cpu_usage(CPU_OCCUPY *o, CPU_OCCUPY *n);
int          get_cpu_usage_percentage(void);
void         judege_pose_jumping(void);
double       round_to_three_decimals(double value);
double       calculate_distance(double x, double y, double cx, double cy);

// ==================== 回调函数 ====================
void callback_move_base_status(const actionlib_msgs::GoalStatusArray::ConstPtr &status);
void callback_move_base_result(const move_base_msgs::MoveBaseActionResult::ConstPtr &result);

void reset_pose_timer_callback(const ros::TimerEvent &e);
void icp_status_callback(const std_msgs::Float32 &status);
void rosout_callback(const rosgraph_msgs::LogConstPtr &msg);
void icp_fitness_score_callback(const std_msgs::Float64 &score);
void imu_data_callback(const sensor_msgs::Imu::ConstPtr &imu_msg);
void constraint_list_callback(const visualization_msgs::MarkerArray::ConstPtr &constraints);
void laser_scan_callback(const sensor_msgs::LaserScan::ConstPtr &scan);
void agv_command_callback(const ros_agv3_msg::agv1::ConstPtr &agv_msg);
void four_wheel_callback(const ros_four1_msg::four1::ConstPtr &four1_msg);
void pt_command_callback(const ros_pt_msg::pt1::ConstPtr &pt_msg);
void four_wheel_pt_callback(const four_wheel_msgs::four_wheel::ConstPtr &pt_msg);
void dt_command_callback(const ros_dt_msg::dt1::ConstPtr &dt1_msg);
void agv_dt_callback(const agv_msgs::agv &agv_msg);
void navigation_timer_callback(const ros::TimerEvent &e);

void global_path_callback(const nav_msgs::Path::ConstPtr &path);
void local_path_callback(const nav_msgs::Path::ConstPtr &path);
void half_traffic_path_callback(const nav_msgs::Path &path);
void half_feedback_callback(const std_msgs::String::ConstPtr &msg);
void global_feedback_callback(const std_msgs::Int8::ConstPtr &msg);
void map_data_callback(const nav_msgs::OccupancyGrid::ConstPtr &map);

// ==================== 加载、保存文件函数 ====================
void load_virtual_wall_setting(void);
void load_system_setting(void);
void load_robot_pose(void);
void save_robot_pose(double x, double y, double yaw);
// ==================== 数据更新函数 =====================
void update_base_status(void);
void update_scan_data();
void update_robot_pose(void);
void update_job_number(void);
void update_robot_location_when_long_time_static(void);
// ==================== 传感器函数 ========================
void  start_capture_image(void);
void *run_capture_image(void *arg);

// ==================== 功能函数 =========================
// ============== 移动功能 ==============
void  start_move_base(void);
void *run_move_base(void *arg);
// ============== 建图功能 ==============
void  start_mapping(void);
void *run_mapping(void *arg);
void *run_save_map(void *arg);
void *run_backup_map(void *arg);
void *run_restore_map(void *arg);
// ============== 巡航功能 ==============
void set_speed(double speed);
void start_order_interesting_point_navigation(double pause_time_between_interesting_points, int start_interesting_point_index);
void start_random_interesting_point_navigation(double time);
void set_next_navigation_point(std::string frame, double x, double y, double z, double w);
void cancel_navigation();
// ============= 轨迹跟踪功能 ============
void start_track_first(int id, bool dir);
void start_track(int id, int dir);
void start_track_from_file(std::string filename, int id, int dir);
void stop_track(void);
void set_trajectory_goal(void);
void trajectory_stop_callback(const std_msgs::UInt8 &status);
void track_stop_timer_callback(const ros::TimerEvent &e);
void nav_to_traj_watchdog_cb(const ros::TimerEvent &e);
void obstacle_pause_timer_callback(const ros::TimerEvent &e);
// ============= 回充功能 ============
void        monitoring_power(void);
static void control_charging_system(u8 mode);
static void publish_cross_intersection_state(int target_interest_point_index);
static void check_cross_intersection_by_distance();
static void publish_return_charge_state();
void        go_to_charge_point(void);
void        start_charging_task(int time);
void        exit_charge_mode();
void        bms_info_callback(const ros_bms_msg::bms::ConstPtr &status);
// ============= 多任务功能 ============
void start_more_task(void);
void start_more_task_interest_point(int point_index);
void start_more_task_track_first(int id, int dir);
void start_more_task_track(int id, int dir);
void start_more_task_Location(int task_mode, int id);
void start_multi_task_qr_location(int id);
void pause_multi_task(void);
void stop_multi_task(void);
// ============= 定位点功能 ============
void start_location_task(int id);
void stop_Location(void);
void scan_icp_active_callback();
void scan_icp_done_callback(const actionlib::SimpleClientGoalState &state, const scan_icp_matcher::action1ResultConstPtr &result);
void scan_icp_feedback_callback(const scan_icp_matcher::action1FeedbackConstPtr &feedback);
void set_client_scan_icp_goal(unsigned char task_mode, unsigned int id);
// ============= 二维码定位点功能 ============
void run_qr_location_setup(int id);
void start_qr_location(int id);
void stop_qr_location(void);
void tracker_active_callback();
void tracker_done_callback(const actionlib::SimpleClientGoalState &state, const ar_pose_tracker::action1ResultConstPtr &result);
void tracker_feedback_callback(const ar_pose_tracker::action1FeedbackConstPtr &feedback);
void set_client_tracker_start_goal(int target_id, int mode);
void handle_qr_command(Json::Value value);
void handle_qr_add(Json::Value value);
// ============= 磁导航功能 ============
void magnetic_nav_active_callback();
void magnetic_nav_done_callback(const actionlib::SimpleClientGoalState &state, const ros_magnetic_nav_service::action1ResultConstPtr &result);
void magnetic_nav_feedback_callback(const ros_magnetic_nav_service::action1FeedbackConstPtr &feedback);
void set_client_magnetic_nav_goal(unsigned char aim_id, unsigned char aim_dir, unsigned char aim_action);
// ============== 车牌识别和车位绑定功能 ==============
void  start_process_plate_spot(void);
void *run_process_plate_spot(void *arg);
void  stop_process_plate_spot(void);
// ============== 车辆详情检测功能（颜色/异常） ==============
void  start_process_vehicle_details(void);
void *run_process_vehicle_details(void *arg);
void  stop_process_vehicle_details(void);
void  handle_control_vehicle_details_cmd(Json::Value value);

// ==================== rosbridge 通信函数 ===========================
void  start_rosbridge(void);
void *run_rosbridge(void *arg);

// ==================== MQTT通信函数 ===========================
// ============== 底层通信及其配置 ==============
void        udp_send_init(void);
void        udp_send(void);
void *      run_mqtt_poll(void *arg);
static void fn(struct mg_connection *c, int ev, void *ev_data, void *fn_data);
// ============== 发送数据至上位机 ==============
void  pub_msg_to_mqtt(struct mg_connection *c);
void  publish_json_to_mqtt(struct mg_connection *c, char *topic, Json::Value root, int s_qos);
void *run_process_ros_callback(void *arg);
void  update_and_push_map_data_to_mqtt_send_que();
void  push_scheduled_data_to_mqtt_send_que(struct mg_connection *c);
void  push_task_feedback_data_to_mqtt_send_que(std::string type, int id, std::string dir, std::string status, double gx, double gy, double gyaw, double nx, double ny, double nyaw);
// ============== 接收上位机命令 ================
void sub_msg_from_mqtt(std::string str);
void handle_cmd(int cmd, Json::Value value);
void handle_move_cmd(Json::Value value);
void handle_map_cmd(Json::Value value);
void handle_relocation_cmd(Json::Value value);
void handle_add_interesting_point_cmd(Json::Value value);
void handle_control_interesting_point_cmd(Json::Value value);
void handle_create_trajectory_point_cmd(Json::Value value);
void handle_control_trajectory_point_cmd(Json::Value value);
void handle_create_path_point_create_cmd(Json::Value value);
void handle_control_path_point_cmd(Json::Value value);
void handle_control_charge_point_cmd(Json::Value value);
void handle_add_charge_point_cmd(Json::Value value);
void handle_update_system_cmd(Json::Value value);
void handle_reset_error_cmd(Json::Value value);
void handle_save_start_point_cmd(Json::Value value);
void handle_control_virtual_wall_cmd(Json::Value value);
void handle_create_virtual_wall_cmd(Json::Value value);
void handle_set_goal_point_set_cmd(Json::Value value);
void handle_set_init_pose_cmd(Json::Value value);
void handle_update_system_setting_cmd(Json::Value value);
void handle_stop_software_cmd(Json::Value value);
void handle_get_map_realtime(Json::Value value);
void handle_control_multi_task_cmd(Json::Value value);
void handle_save_multi_task_cmd(Json::Value value);
void handle_control_location_point_cmd(Json::Value value);
void handle_add_location_point_cmd(Json::Value value);
void handle_control_magnetic_navigation_cmd(Json::Value value);
// ==================== 函数实现 (Function Implementations) ====================
/**
 * @brief 获取运行中的ROS节点列表
 *
 * 执行"rosnode list"命令获取当前运行的所有ROS节点,并将结果存储在全局缓冲区中。
 * 此函数主要用于后续的节点状态检查。
 */
void get_running_nodes() {
    FILE *fp;
    if ((fp = popen("rosnode list", "r")) != NULL) {
        // 将之前的缓冲结果置零
        memset(ros_node_list_buff, '\0', sizeof(ros_node_list_buff));
        // 重新赋值
        fread(ros_node_list_buff, sizeof(char), sizeof(ros_node_list_buff), fp);
    }
    pclose(fp);
}

/**
 * @brief 检查指定ROS节点是否正在运行
 *
 * 在之前获取的节点列表中查找指定的节点名称。
 *
 * @param proc_name 要检查的ROS节点名称
 * @return true 如果节点正在运行,false 否则
 */
bool is_node_running(const char *proc_name) { return strstr(ros_node_list_buff, proc_name) != NULL; }

/**
 * @brief 关闭除特定节点外的所有ROS节点
 *
 * 执行rosnode kill命令关闭除特定节点外的所有ROS节点。
 */
void kill_all_nodes_except_special_nodes(void) {
    FILE *fp;
    char  cmd[1024] = {'\0'};
    //关闭除某些特定节点
    sprintf(
        cmd,
        "rosnode kill $(rosnode list | "
        "grep -v /ros_robot_control_node |"
        "grep -v /rosbridge_websocket |"
        "grep -v /cam_flask |"
        "grep -v /image_publisher |"
        "grep -v /right_camera |"
        "grep -v /yolov8_ros)");

    if ((fp = popen(cmd, "r")) != NULL) {
    }
    pclose(fp);
}

/**
 * @brief 关闭指定的ROS节点
 *
 * @param proc_name 要关闭的ROS节点名称
 */
void kill_specific_node(const char *proc_name) {
    FILE *fp;
    char  cmd[200] = {'\0'};
    sprintf(cmd, "rosnode kill %s", proc_name);
    if ((fp = popen(cmd, "r")) != NULL) {
    }
    pclose(fp);
}

/**
 * @brief 通过进程名获取进程ID
 *
 * @param proc_name 进程名称
 * @return 进程ID,失败返回-1
 */
pid_t get_process_pid_by_name(const char *proc_name) {
    FILE *fp;
    char  buf[256];
    char  cmd[200] = {'\0'};
    pid_t pid      = -1;
    sprintf(cmd, "pidof %s", proc_name);
    if ((fp = popen(cmd, "r")) != NULL) {
        if (fgets(buf, 255, fp) != NULL) {
            pid = atoi(buf);
        }
    }
    // printf("pid = %d\n", pid);
    pclose(fp);
    return pid;
}

/**
 * @brief 获取WiFi设备名称
 *
 * 通过nmcli命令获取系统中WiFi设备的名称。
 *
 * @param name 输出参数,用于存储WiFi设备名称
 */
void get_wifi_device_name(char *name) {
    FILE *fp;
    char  buf[200];
    char *dev;
    if ((fp = popen("nmcli device status", "r")) != NULL) {
        while (fgets(buf, sizeof(buf), fp) != NULL) {
            if (strstr(buf, "wifi") != NULL) {
                dev = strtok(buf, " ");
                memcpy(name, dev, strlen(dev));
                // printf("%s",name);
            }
        }
    }
    pclose(fp);
}

/**
 * @brief 连接WiFi网络
 *
 * 使用nmcli命令连接指定的WiFi网络。
 *
 * @param name WiFi网络名称
 * @param password WiFi网络密码
 * @return true 连接成功,false 连接失败
 */
bool connect_wifi(char *name, char *password) {
    FILE *fp;
    char  buf[200];
    char  cmd[200] = {'\0'};
    //断开连接
    // get_wifi_device_name();
    sleep(1);
    //连接wifi
    sprintf(cmd, "nmcli dev wifi connect '%s' password '%s'", name, password);
    if ((fp = popen(cmd, "r")) != NULL) {
        while (fgets(buf, sizeof(buf), fp) != NULL) {
            if (strstr(buf, "激活了") != NULL) {
                printf("%s connect successful\n", name);
                return true;
            }
        }
    }
    printf("%s connect false\n", name);
    return false;
}

/**
 * @brief 获取本地IP地址
 *
 * 通过网卡名称获取本机的IP地址和主机名。
 *
 * @param ifname 网卡名称
 * @param ip 输出参数,用于存储获得的IP地址
 * @param hostname 输出参数,用于存储主机名
 * @return 0 成功,-1 失败
 */
int get_local_ip_address(char *ifname, char *ip, char *hostname) {
    char *       temp = NULL;
    int          inet_sock;
    struct ifreq ifr;
    char         name[25];
    gethostname(name, sizeof(name));
    memcpy(hostname, name, strlen(name));

    inet_sock = socket(AF_INET, SOCK_DGRAM, 0);

    memset(ifr.ifr_name, 0, sizeof(ifr.ifr_name));
    memcpy(ifr.ifr_name, ifname, strlen(ifname));
    //获得IP
    if (0 != ioctl(inet_sock, SIOCGIFADDR, &ifr)) {
        perror("get ip error");
        return -1;
    }

    temp = inet_ntoa(((struct sockaddr_in *)&(ifr.ifr_addr))->sin_addr);
    memcpy(ip, temp, strlen(temp));

    //获得广播IP
    if (0 != ioctl(inet_sock, SIOCGIFBRDADDR, &ifr)) {
        perror("get board ip error");
        return -1;
    }
    temp = inet_ntoa(((struct sockaddr_in *)&(ifr.ifr_addr))->sin_addr);
    memcpy(ip, temp, strlen(temp));
    close(inet_sock);

    return 0;
}

/**
 * @brief 初始化UDP发送器
 *
 * 创建UDP套接字并配置广播地址,用于后续的UDP广播发送。
 */
void udp_send_init(void) {
    // 获取wifi无线网卡名
    char wifi_interface_card_name[20] = {'\0'};
    get_wifi_device_name(wifi_interface_card_name);
    PLOG_INFO << "wifi device name is " << wifi_interface_card_name;
    // 获取广播IP地址和主机名
    char ip[32] = {'\0'}, hostname[32] = {'\0'};
    get_local_ip_address(wifi_interface_card_name, ip, hostname);
    if (0 != strcmp(ip, "")) {
        // printf("%s ip is %s  name:%s\n", wifi_interface_card_name, ip,
        // hostname);
        PLOG_INFO << wifi_interface_card_name << " ip is " << ip << " name:" << hostname;
    }
    lfd = socket(AF_INET, SOCK_DGRAM, 0);
    if (lfd < 0) {
        perror("socket create error");
        // exit(1);
    }

    //创建连接
    int flag = 1;
    setsockopt(lfd, SOL_SOCKET, SO_BROADCAST | SO_REUSEADDR, &flag, sizeof(flag));
    caddr.sin_family = AF_INET;
    caddr.sin_port   = htons(4343);
    // caddr.sin_addr.s_addr = inet_addr(ip);
    caddr.sin_addr.s_addr = inet_addr("192.168.1.255");
    clen                  = sizeof(caddr);
}

/**
 * @brief 发送UDP广播数据包
 *
 * 通过预先配置的UDP套接字发送广播消息。
 */
void udp_send(void) {
    int n = sendto(lfd, msg, strlen(msg), 0, (struct sockaddr *)&caddr, clen);
    if (n < 0) {
        perror("sendto Error:");
        // exit(1);
    }
}

/**
 * @brief 获取CPU使用率
 *
 * 计算两段时间之间的CPU占用率。
 *
 * @param o 上一采样时刻的CPU信息
 * @param n 当前时刻的CPU信息
 * @return CPU使用率（0.0-1.0之间的浮点数）
 */
double get_cpu_usage(CPU_OCCUPY *o, CPU_OCCUPY *n) {
    unsigned long od, nd;
    od          = (unsigned long)(o->user + o->nice + o->system + o->idle + o->lowait + o->irq + o->softirq); //第一次(用户+优先级+系统+空闲)的时间再赋给od
    nd          = (unsigned long)(n->user + n->nice + n->system + n->idle + n->lowait + n->irq + n->softirq); //第二次(用户+优先级+系统+空闲)的时间再赋给od
    double sum  = nd - od;
    double idle = n->idle - o->idle;
    return (sum - idle) / sum;
}

/**
 * @brief 获取CPU使用率百分比
 *
 * 从/proc/stat文件读取CPU信息并计算当前CPU使用率百分比。
 *
 * @return CPU使用率百分比（0-100）
 */
int get_cpu_usage_percentage(void) {
    static CPU_OCCUPY old_cpu_occupy;
    CPU_OCCUPY        cpu_occupy;
    FILE *            fd;        // 定义打开文件的指针
    char              buff[256]; // 定义个数组,用来存放从文件中读取CPU的信息
    int               cpu_use = 0.0;
    fd                        = fopen("/proc/stat", "r");

    if (fd != NULL) {
        // 读取第一行的信息,cpu整体信息
        fgets(buff, sizeof(buff), fd);
        if (strstr(buff, "cpu") != NULL) // 返回与"cpu"在buff中的地址,如果没有,返回空指针
        {
            // 从字符串格式化输出
            sscanf(
                buff, "%s %u %u %u %u %u %u %u", cpu_occupy.name, &cpu_occupy.user, &cpu_occupy.nice, &cpu_occupy.system, &cpu_occupy.idle, &cpu_occupy.lowait, &cpu_occupy.irq, &cpu_occupy.softirq);
            // cpu的占用率 =
            // （当前时刻的任务占用cpu总时间-前一时刻的任务占用cpu总时间）/
            // （当前时刻 - 前一时刻的总时间）
            cpu_use        = get_cpu_usage(&old_cpu_occupy, &cpu_occupy) * 100;
            old_cpu_occupy = cpu_occupy;
        }
        fclose(fd);
    }
    // std::cout << cpu_use << std::endl; // 打印cpu的占用率
    return cpu_use;
}

/**
 * @brief 执行系统状态检查
 *
 * 检查system()函数的返回值,判断命令执行是否成功。
 *
 * @param result system()函数的返回值
 * @return 0 成功,-1 失败
 */
int system_return_value_check(int result) {
    if ((-1 != result) && (WIFEXITED(result)) && (!(WEXITSTATUS(result))))
        return 0;
    else
        return -1;
}

/**
 * @brief 启动move_base导航包
 *
 * 在新线程中启动ROS的move_base导航功能包,处理导航相关的进程和日志记录。
 *
 * @param arg 线程参数（未使用）
 * @return 线程返回值
 */
void *run_move_base(void *arg) {
    std::string str = "roslaunch " + move_base_filename;
    const char *p   = str.c_str();

    int status = system(p);
    if (status < 0) {
        PLOG_ERROR << "roslaunch启动move_base出错:" << strerror(errno);
        pthread_detach(thread_move_base); // 线程分离,结束时自动回收资源
    }
    return NULL;
}

/**
 * @brief 启动SLAM建图
 *
 * 初始化SLAM建图系统,设置机器人状态并启动建图线程。
 */
void start_mapping(void) {
    base_status.robot.mode = MODE_MAPPING;
    kill_all_nodes_except_special_nodes();
    base_status.slam_loc_info.carto_status = false;
    ros::Duration(2.5).sleep();
    //创建SLAM建图线程
    int ret = pthread_create(&thread_mapping, NULL, run_mapping, NULL);
    if (ret != 0) {
        PLOG_ERROR << "创建SLAM建图线程失败";
    }
    pthread_detach(thread_mapping); // 线程分离,结束时自动回收资源
}

/**
 * @brief 通过launch启动SLAM建图线程
 *
 * 根据当前模式启动相应的SLAM建图功能包,支持普通建图和增量建图两种模式。
 *
 * @param arg 线程参数（未使用）
 * @return 线程返回值
 */
void *run_mapping(void *arg) {
    std::string str;
    if (is_incremental_mapping) {
        str = "roslaunch " + incremental_mapping_launch_filename;
    } else {
        str = "roslaunch " + mapping_launch_filename;
    }
    const char *p      = str.c_str();
    int         status = system(p);
    if (status < 0) {
        // ROS_ERROR("zkwl robot error: %s", strerror(errno));
        if (is_incremental_mapping) {
            PLOG_ERROR << "增量建图失败:" << strerror(errno);
        } else {
            PLOG_ERROR << "建图失败:" << strerror(errno);
        }

        pthread_detach(thread_mapping);
    }
    return NULL;
}

/**
 * @brief 保存地图数据
 *
 * 运行地图保存脚本,将当前建图结果保存到文件。
 *
 * @param arg 线程参数（未使用）
 * @return 线程返回值
 */
void *run_save_map(void *arg) {
    std::string str = "bash " + save_map_sh_filename;
    const char *p   = str.c_str();

    int status = system(p);
    //判断执行完成
    if (!system_return_value_check(status)) {
        //保存成功
        json_feedback["cmd_type"] = Json::Value("feedback");
        json_feedback["cmd"]      = Json::Value("save_map_sucess");
        mqtt_send_que.push(JSON_FEEDBACK);
        PLOG_INFO << "保存地图成功";
    } else {
        //保存失败
        json_feedback["cmd_type"] = Json::Value("feedback");
        json_feedback["cmd"]      = Json::Value("save_map_error");
        mqtt_send_que.push(JSON_FEEDBACK);
        PLOG_ERROR << "保存地图失败" << strerror(errno);
        pthread_detach(thread_save_map);
    }
    return NULL;
}

/**
 * @brief 备份地图数据（未使用）
 *
 * 运行地图备份脚本,将地图数据备份到指定位置。
 *
 * @param arg 线程参数（未使用）
 * @return 线程返回值
 */
void *run_backup_map(void *arg) {
    std::string str = "bash " + backup_map_sh_filename;
    const char *p   = str.c_str();

    int status = system(p);
    //判断执行完成
    if (!system_return_value_check(status)) {
        PLOG_ERROR << "备份地图成功";
    } else {
        PLOG_ERROR << "备份地图失败";
        pthread_detach(thread_backup_map); // 线程分离,结束时自动回收资源
    }
    return NULL;
}

/**
 * @brief 恢复地图数据（未使用）
 *
 * 运行地图恢复脚本,从备份中恢复地图数据。
 *
 * @param arg 线程参数（未使用）
 * @return 线程返回值
 */
void *run_restore_map(void *arg) {
    std::string str = "bash " + restore_map_sh_filename;
    const char *p   = str.c_str();

    int status = system(p);
    //判断执行完成
    if (!system_return_value_check(status)) {
        PLOG_ERROR << "恢复地图数据成功";
    } else {
        PLOG_ERROR << "恢复地图数据失败";
        pthread_detach(thread_restore_map);
    }
    return NULL;
}

/**
 * @brief 设置机器人位置
 *
 * 运行位置设置脚本,初始化或更新机器人的当前位置信息。
 *
 * @param arg 线程参数（未使用）
 * @return 线程返回值
 */
void *run_set_location(void *arg) {
    int id = *(int *)arg;
    if (id < 0) {
        id = 0;
    }
    std::string str_id = std::to_string(id);
    std::string str    = "rosrun scan_icp_matcher pattern_recorder "
                      "_output_file:=${HOME}/catkin_ws/src/scan_icp_matcher/pcd/pattern_" +
                      str_id + ".pcd ";
    const char *p = str.c_str(); //同上,要加const或者等号右边用char*

    int status = system(p);
    //判断执行完成
    if (!system_return_value_check(status)) {
        //保存成功
        json_feedback["cmd_type"] = Json::Value("feedback");
        json_feedback["cmd"]      = Json::Value("set_location_sucess");
        // send
        mqtt_send_que.push(JSON_FEEDBACK);
    } else {
        // ROS_ERROR("save map error: %s", strerror(errno));
        PLOG_ERROR << "set location error:" << strerror(errno);
        //保存失败
        json_feedback["cmd_type"] = Json::Value("feedback");
        json_feedback["cmd"]      = Json::Value("set_location_error");
        // send
        mqtt_send_que.push(JSON_FEEDBACK);
        pthread_detach(thread_record_location_point); // 线程分离,结束时自动回收资源
    }
    return NULL;
}

/**
 * @brief 运行二维码定位设置
 *
 * 调用二维码跟踪器服务保存指定ID的二维码位置信息。
 *
 * @param id 二维码ID标识符
 */
void run_qr_location_setup(int id) {
    ar_pose_tracker::tracker_save tracker_save_srv;
    tracker_save_srv.request.save_id = id;
    if (client_tracker_save.call(tracker_save_srv)) //服务调用
    {
        if (tracker_save_srv.response.result > 0) {
            PLOG_INFO << "save id finish";
            //保存成功
            json_feedback["cmd_type"] = Json::Value("feedback");
            json_feedback["cmd"]      = Json::Value("set_qr_location_sucess");
            // send
            mqtt_send_que.push(JSON_FEEDBACK);
        } else {
            PLOG_ERROR << "save id error";
            //保存失败
            json_feedback["cmd_type"] = Json::Value("feedback");
            json_feedback["cmd"]      = Json::Value("set_qr_location_error");
            // send
            mqtt_send_que.push(JSON_FEEDBACK);
        }
    } else {
        PLOG_ERROR << "save id error";
        //保存失败
        json_feedback["cmd_type"] = Json::Value("feedback");
        json_feedback["cmd"]      = Json::Value("set_qt_location_error");
        // send
        mqtt_send_que.push(JSON_FEEDBACK);
    }
}

/**
 * @brief 开始二维码定位
 *
 * 启动指定ID的二维码定位任务。
 *
 * @param id 二维码ID标识符
 */
void start_qr_location(int id) {
    push_task_feedback_data_to_mqtt_send_que("qr_location", id, "", "start", 0, 0, 0, 0, 0, 0);
    set_client_tracker_start_goal(id, 0);

    base_status.robot.last_mode = base_status.robot.mode;
    base_status.robot.mode      = MODE_QR_LOC;
}

/**
 * @brief 开始多任务二维码定位
 *
 * 启动多任务模式下的二维码定位任务。
 *
 * @param id 二维码ID标识符
 */
void start_multi_task_qr_location(int id) {
    Json::Reader reader;
    // clear
    // json_qr_pose.clear();
    std::ifstream ifs(qr_location_point_filename.c_str(),
                      std::ifstream::in); // only read
    if (ifs.is_open()) {
        std::cout << "file is already open" << endl;
    }

    if (!reader.parse(ifs, json_qr_pose)) {
        PLOG_ERROR << "start qr_location error";
        ifs.close();

        base_status.robot.main_error = MODE_MULTI_TASK;
        base_status.robot.sub_error  = 0;
        base_status.robot.mode       = MODE_ERROR;
        return;
    }
    ifs.close();

    if (json_qr_pose["point"].size() == 0) {
        // ROS_ERROR("error have no location point");
        PLOG_ERROR << "error have no qr_location point";
        base_status.robot.main_error = MODE_MULTI_TASK;
        base_status.robot.sub_error  = 0;
        base_status.robot.mode       = MODE_ERROR;
        return;
    }
    start_qr_location(id);
    base_status.robot.last_mode = base_status.robot.mode;
    base_status.robot.mode      = MODE_MULTI_TASK;
}

/**
 * @brief 停止二维码定位
 *
 * 取消当前二维码定位任务。
 */
void stop_qr_location(void) {
    client_tracker_start_ptr->cancelGoal();
    set_client_tracker_start_goal(-1, 1);
}

/**
 * @brief 执行系统更新重启
 *
 * 运行系统更新脚本并在完成后分离线程,避免阻塞主程序。
 *
 * @param arg 线程参数（未使用）
 * @return 线程返回值
 */
void *run_update_system(void *arg) {
    std::string str = "bash " + filename_of_system_update_sh;
    const char *p   = str.c_str(); //同上,要加const或者等号右边用char*

    int status = system(p);
    if (status < 0) {
        // ROS_ERROR("updata error: %s", strerror(errno));
        PLOG_ERROR << "updata error:" << strerror(errno);
        pthread_detach(thread_update_system); // 线程分离,结束时自动回收资源
    }
    return NULL;
}

/**
 * @brief 将double值保留三位小数
 *
 * 对double值进行四舍五入,保留三位小数精度。
 *
 * @param value 输入的double值
 * @return 保留三位小数的结果
 */
double round_to_three_decimals(double value) {
    int temp = (value + 0.0005) * 1000;
    return temp / 1000.0;
}

/**
 * @brief 取消导航目标
 *
 * 取消当前的导航任务,将机器人状态设置为自由模式。
 * 停止导航定时器并关闭轨迹模式。
 */
void cancel_navigation() {
    if (setting_of_process_plate_spot.enable_process_plate_spot_in_navigation) {
        PLOG_INFO << "取消导航时,停止车牌识别与车位绑定功能";
        stop_process_plate_spot();
    }
    if (setting_of_process_vehicle_details.enable_process_vehicle_details_in_navigation) {
        PLOG_INFO << "取消导航时,停止车辆详情检测功能";
        stop_process_vehicle_details();
    }

    setting_of_navigation.is_tracking_mode = false;
    actionlib_msgs::GoalID cancel_goal;
    pub_move_base_cancel.publish(cancel_goal);
    base_status.robot.mode = MODE_FREE;
    //关闭定时器,防止关闭任务前在定时器开启了下一个任务
    timer_move_base.stop();
    //设置轨迹模式false
    ros::param::set("/move_base/TebLocalPlannerROS/trajectory_mode", false);
}

/**
 * @brief 设置导航目标点
 *
 * 发布导航目标点信息到move_base,包括坐标变换和参数设置。
 *
 * @param frame_id 坐标系框架
 * @param x X坐标
 * @param y Y坐标
 * @param z Z坐标（对于2D平面机器人而言,通常是偏航角的cos值）
 * @param w W坐标（对于2D平面机器人而言,通常是偏航角的sin值）
 */
void set_next_navigation_point(std::string frame_id, double x, double y, double z, double w) {
    // 轨道模式：机器人沿预定义或规划好的轨迹路径移动
    // 非轨道模式：机器人自主选择路径到达目标点

    //非轨道模式
    if (setting_of_navigation.is_tracking_mode == false) {
        //设置轨道模式false
        ros::param::set("/move_base/TebLocalPlannerROS/trajectory_mode", false);
    }

    // 仅在"去子轨迹起点"阶段加速失败判定,普通单点导航不受影响。
    if (base_status.robot.mode == MODE_SIGLE_POINT_NAV && need_nav_to_trajectory_start) {
        ros::param::set("/move_base/controller_patience", 0.8);
        ros::param::set("/move_base/planner_patience", 0.8);
        ros::param::set("/move_base/oscillation_timeout", 1.0);
        ros::param::set("/move_base/max_planning_retries", 0);
        ros::param::set("/move_base/recovery_behavior_enabled", false);
        // 放弃子轨迹起点阶段的终点朝向收敛：将 yaw_goal_tolerance 放大
        ros::param::set("/move_base/TebLocalPlannerROS/yaw_goal_tolerance", 3.2);
        ros::param::set("/move_base/TebLocalPlannerROS/xy_goal_tolerance", 2.0);   //扩大收敛范围
        
    }

    // 过程一（去主轨迹起点）也适用更快失败,以降低 t1->t2
    if (base_status.robot.mode == MODE_TRACKING && need_nav_to_main_trajectory_start) {
        ros::param::set("/move_base/controller_patience", 0.8);
        ros::param::set("/move_base/planner_patience", 0.8);
        ros::param::set("/move_base/oscillation_timeout", 1.0);
        ros::param::set("/move_base/max_planning_retries", 0);
        ros::param::set("/move_base/recovery_behavior_enabled", false);
    }

    // 如果是"去子轨迹起点"或"去主轨迹起点"阶段,启动停滞判定看门狗
    if (need_nav_to_trajectory_start || need_nav_to_main_trajectory_start) {
        last_pose_for_traj_watchdog.position.x = base_status.pose.x;
        last_pose_for_traj_watchdog.position.y = base_status.pose.y;
        last_pose_for_traj_watchdog.orientation = tf::createQuaternionMsgFromYaw(base_status.pose.yaw);
        nav_to_traj_last_move_time = ros::Time::now();
        nav_to_traj_last_angle_move_time = ros::Time::now();
        timer_nav_to_traj_watchdog.setPeriod(ros::Duration(0.5), true);
        timer_nav_to_traj_watchdog.start();
    }

    // 清理代价地图
    std_srvs::Empty srv;
    if (client_clear_costmap.call(srv)) {
        PLOG_INFO << "清理代价函数";
    }
    //加1S延时,保证代价地图完全删除
    ros::Duration(1.0).sleep();

    geometry_msgs::PoseStamped next_navigation_point_msg;

    next_navigation_point_msg.header.frame_id    = frame_id;
    next_navigation_point_msg.header.stamp       = ros::Time::now();
    next_navigation_point_msg.pose.position.x    = x;
    next_navigation_point_msg.pose.position.y    = y;
    next_navigation_point_msg.pose.position.z    = 0;
    next_navigation_point_msg.pose.orientation.z = z;
    next_navigation_point_msg.pose.orientation.w = w;

    //轨道模式
    if (setting_of_navigation.is_tracking_mode == true) {
        pub_next_navigation_point_in_tracking_mode.publish(next_navigation_point_msg);
        next_nav_point.pose.position.x    = next_navigation_point_msg.pose.position.x;
        next_nav_point.pose.position.y    = next_navigation_point_msg.pose.position.y;
        next_nav_point.pose.orientation.z = next_navigation_point_msg.pose.orientation.z;
        next_nav_point.pose.orientation.w = next_navigation_point_msg.pose.orientation.w;
    }
    //巡航模式
    else {
        pub_next_navigation_point.publish(next_navigation_point_msg);
        next_nav_point.pose.position.x    = next_navigation_point_msg.pose.position.x;
        next_nav_point.pose.position.y    = next_navigation_point_msg.pose.position.y;
        next_nav_point.pose.orientation.z = next_navigation_point_msg.pose.orientation.z;
        next_nav_point.pose.orientation.w = next_navigation_point_msg.pose.orientation.w;
    }
    ros::spinOnce();
}

/**
 * @brief 设置轨迹导航目标
 *
 * 配置轨迹规划模式,清理代价地图并发布导航目标点。
 */
void set_trajectory_goal(void) {
    //设置轨迹模式true
    ros::param::set("/move_base/TebLocalPlannerROS/trajectory_mode", true);

    // clear costmap
    std_srvs::Empty srv;
    if (client_clear_costmap.call(srv)) //服务调用
    {
        // ROS_INFO("clear costmap");
        PLOG_INFO << "clear costmap";
    } else {
        PLOG_ERROR << "call clear costmap error";
    }
    //加1S延时,解决刚清理代价地图,导师为空的情况。
    sleep(1);

    geometry_msgs::PoseStamped goal;
    //设置frame
    goal.header.frame_id = "map";
    //设置时刻
    goal.header.stamp       = ros::Time::now();
    goal.pose.position.x    = next_nav_point.pose.position.x;
    goal.pose.position.y    = next_nav_point.pose.position.y;
    goal.pose.position.z    = 0;
    goal.pose.orientation.z = next_nav_point.pose.orientation.z;
    goal.pose.orientation.w = next_nav_point.pose.orientation.w;
    pub_next_navigation_point.publish(goal);

    PLOG_INFO << "plan the zero goal";

    ros::spinOnce();
}

/**
 * @brief 控制充电模式
 *
 * 根据模式参数控制机器人的充电行为,包括进入和退出充电状态,并处理激光充电相关功能。
 *
 * @param mode 充电模式,0表示退出充电,1表示进入充电
 */

/**
 * @brief 充电系统控制
 *
 * 控制充电系统的启动和停止。
 *
 * @param mode 控制模式 (0=停止充电, 其他=开始充电)
 */
static void control_charging_system(u8 mode) {
    std_msgs::UInt8 status;
    status.data = mode;
    if (mode == 0) {
        pub_agv_go_charge.publish(status);
        pub_go_charge.publish(status);
        pub_four_wheel_go_charge.publish(status);
#ifdef LASER_CHARGE
        set_client_scan_icp_goal(1, 8081); //退出激光回充
#endif
        PLOG_WARNING << "exit charge !";
        cout << "--------------------------------------------------------------"
                "------"
             << endl;
    } else {
#ifdef LASER_CHARGE
        status.data = 2;
        set_client_scan_icp_goal(0, 8081); //开启激光回充
#endif
    }
    pub_agv_go_charge.publish(status);
    pub_go_charge.publish(status);
    pub_four_wheel_go_charge.publish(status);
}

static void publish_cross_intersection_state(int target_interest_point_index) {
    if (target_interest_point_index == 1) {
        std_msgs::UInt8 msg;
        msg.data = 1;
        pub_cross_intersection.publish(msg);
        PLOG_INFO << "publish /cross_intersection = 1 when navigating to interest point 1";
    }
}

static void check_cross_intersection_by_distance() {
    if (base_status.robot.mode != MODE_TRACKING &&
        base_status.robot.mode != MODE_ORDER_POINTS_NAV &&
        base_status.robot.mode != MODE_RANDOM_POINTS_NAV &&
        base_status.robot.mode != MODE_MULTI_TASK) {
        return;
    }

    double current_x = base_status.pose.x;
    double current_y = base_status.pose.y;

    const double cross_point1_x = 42.27258761;
    const double cross_point1_y = 18.94152529;
    const double cross_point2_x = 49.10376488;
    const double cross_point2_y = 25.71660975;
    const double distance_threshold = 0.7;

    double dist1 = calculate_distance(current_x, current_y, cross_point1_x, cross_point1_y);
    double dist2 = calculate_distance(current_x, current_y, cross_point2_x, cross_point2_y);

    if (dist1 <= distance_threshold) {
        std_msgs::UInt8 msg;
        msg.data = 1;
        pub_cross_intersection.publish(msg);
        PLOG_INFO << "publish /cross_intersection = 1, pos(" << current_x << ", " << current_y
                  << "), dist1=" << dist1 << ", dist2=" << dist2;
    }
    if (dist2 <= distance_threshold) {
        std_msgs::UInt8 msg;
        msg.data = 0;
        pub_cross_intersection.publish(msg);
        //PLOG_INFO << "publish /cross_intersection = 1, pos(" << current_x << ", " << current_y
        //          << "), dist1=" << dist1 << ", dist2=" << dist2;
    }
}

static void publish_return_charge_state() {
    std_msgs::UInt8 msg;
    msg.data = 1;
    pub_return_charge.publish(msg);
    PLOG_INFO << "publish /return_charge = 1 when navigating to charge point";
}

/**
 * @brief 前往充电点
 *
 * 导航至充电点进行自动充电。
 */
void go_to_charge_point(void) {
    // ROS_WARN("go to power!");
    PLOG_WARNING << "go to power!";
    cout << "------------------------------------------------------------------"
            "--"
         << endl;
}

// 导航至（主/子）轨迹起点阶段的停滞判定：在1.5m内且停滞>5s,等价触发status==4处理
void nav_to_traj_watchdog_cb(const ros::TimerEvent &e) {
    if (!(need_nav_to_trajectory_start || need_nav_to_main_trajectory_start)) {
        timer_nav_to_traj_watchdog.stop();
        return;
    }
    double gx = next_nav_point.pose.position.x;
    double gy = next_nav_point.pose.position.y;
    double rx = base_status.pose.x;
    double ry = base_status.pose.y;
    ros::Time now = ros::Time::now();

    double dxg = rx - gx, dyg = ry - gy;
    double dist_to_goal = sqrt(dxg * dxg + dyg * dyg);

    double dx = rx - last_pose_for_traj_watchdog.position.x;
    double dy = ry - last_pose_for_traj_watchdog.position.y;
    double moved = sqrt(dx * dx + dy * dy);

    // 计算角度变化量（归一化到 [-PI, PI]）
    double dyaw_raw = base_status.pose.yaw - tf2::getYaw(last_pose_for_traj_watchdog.orientation);
    double dyaw = atan2(sin(dyaw_raw), cos(dyaw_raw));

    // 位置停滞判定：位置或角度任一变化即重置
    if (moved > 0.05) {
        last_pose_for_traj_watchdog.position.x = rx;
        last_pose_for_traj_watchdog.position.y = ry;
        nav_to_traj_last_move_time             = now;
    }
    // 角度停滞判定：仅当角度显著变化时重置（独立于位置停滞）
    if (fabs(dyaw) > 0.1) {
        last_pose_for_traj_watchdog.orientation = tf::createQuaternionMsgFromYaw(base_status.pose.yaw);
        nav_to_traj_last_angle_move_time        = now;
    }

    // 记录看门狗状态日志（用于调试绕障和轨迹起点导航问题）
    if (need_nav_to_trajectory_start || need_nav_to_main_trajectory_start) {
        double stagnant_time = (now - nav_to_traj_last_move_time).toSec();
        double stagnant_angle_time = (now - nav_to_traj_last_angle_move_time).toSec();
        PLOG_INFO << "[Watchdog] robot_pos=(" << rx << ", " << ry << ") "
                 << " target_pos=(" << gx << ", " << gy << ") "
                 << " dist_to_goal=" << dist_to_goal << "m [阈值0.3-1.5m] "
                 << " stagnant_pos_time=" << stagnant_time << "s [阈值5s] "
                 << " stagnant_angle_time=" << stagnant_angle_time << "s [阈值5s] "
                 << " moved_since_last=" << moved << "m [阈值0.05m] "
                 << " dyaw_since_last=" << fabs(dyaw) << "rad [阈值0.1rad] "
                 << " need_nav_to_trajectory_start=" << (need_nav_to_trajectory_start ? "true" : "false")
                 << " need_nav_to_main_trajectory_start=" << (need_nav_to_main_trajectory_start ? "true" : "false");
    }

    // 看门狗判断逻辑（优化后）：
    // 条件A：距目标 0.3m~1.5m 范围内，位置停滞超过 5s → 判定失败
    // 条件B：距目标 <= 0.3m 范围内，位置停滞 AND 角度停滞都超过 5s → 判定失败
    bool stagnant_pos_05    = (now - nav_to_traj_last_move_time).toSec() > 1.0;      //5.0
    bool stagnant_angle_05  = (now - nav_to_traj_last_angle_move_time).toSec() > 1.0;    //5.0
    bool condA = (dist_to_goal > 0.3 && dist_to_goal <= 1.5 && stagnant_pos_05);
    bool condB = (dist_to_goal <= 0.3 && stagnant_pos_05 && stagnant_angle_05);

    if (condA || condB) {
        PLOG_WARNING << "Watchdog: ABORTED (dist_to_goal=" << dist_to_goal << "m, stagnant>5s, condA=" << condA << ", condB=" << condB << ")";
        if (need_nav_to_trajectory_start) {
            nav_to_trajectory_start_retry_count++;
            if (nav_to_trajectory_start_retry_count > 5) {
                need_nav_to_trajectory_start = false;
                pending_sub_trajectory.poses.clear();
                nav_to_trajectory_start_retry_count = 0;
                timer_nav_to_traj_watchdog.stop();
                base_status.robot.main_error = MODE_TRACKING;
                base_status.robot.sub_error  = 0;
                base_status.robot.mode       = MODE_ERROR;
                if (setting_of_navigation_tracking_mode.is_positive_dir == false) {
                    push_task_feedback_data_to_mqtt_send_que(
                        "track",
                        setting_of_navigation_tracking_mode.start_trajectory_point_index,
                        "forward",
                        "timeout",
                        next_nav_point.pose.position.x,
                        next_nav_point.pose.position.y,
                        tf2::getYaw(next_nav_point.pose.orientation),
                        base_status.pose.x,
                        base_status.pose.y,
                        base_status.pose.yaw);
                } else {
                    push_task_feedback_data_to_mqtt_send_que(
                        "track",
                        setting_of_navigation_tracking_mode.start_trajectory_point_index,
                        "back",
                        "timeout",
                        next_nav_point.pose.position.x,
                        next_nav_point.pose.position.y,
                        tf2::getYaw(next_nav_point.pose.orientation),
                        base_status.pose.x,
                        base_status.pose.y,
                        base_status.pose.yaw);
                }
                return;
            } else {
                bool        found_new_point          = false;
                const double min_next_start_distance = 2.0;
                const double failed_x                = next_nav_point.pose.position.x;
                const double failed_y                = next_nav_point.pose.position.y;
                if (pending_sub_trajectory.poses.size() > 1) {
                    pending_sub_trajectory.poses.erase(pending_sub_trajectory.poses.begin());
                    while (!pending_sub_trajectory.poses.empty()) {
                        geometry_msgs::Pose candidate_pose = pending_sub_trajectory.poses[0];
                        double               cdx           = candidate_pose.position.x - failed_x;
                        double               cdy           = candidate_pose.position.y - failed_y;
                        double               cdist         = sqrt(cdx * cdx + cdy * cdy);
                        if (cdist >= min_next_start_distance) {
                            geometry_msgs::Pose new_start_pose = candidate_pose;
                            int                 dir             = (setting_of_navigation_tracking_mode.is_positive_dir == false) ? Forward_Direction : Reverse_Direction;
                            if (dir == Reverse_Direction && pending_sub_trajectory.poses.size() > 1) {
                                new_start_pose.orientation = pending_sub_trajectory.poses[1].orientation;
                            }
                            ros::param::set("/move_base/TebLocalPlannerROS/trajectory_mode", false);
                            set_next_navigation_point("map",
                                                      new_start_pose.position.x,
                                                      new_start_pose.position.y,
                                                      new_start_pose.orientation.z,
                                                      new_start_pose.orientation.w);
                            found_new_point                        = true;
                            last_pose_for_traj_watchdog.position.x = base_status.pose.x;
                            last_pose_for_traj_watchdog.position.y = base_status.pose.y;
                            last_pose_for_traj_watchdog.orientation = tf::createQuaternionMsgFromYaw(base_status.pose.yaw);
                            nav_to_traj_last_move_time             = ros::Time::now();
                            nav_to_traj_last_angle_move_time       = ros::Time::now();
                            break;
                        }
                        pending_sub_trajectory.poses.erase(pending_sub_trajectory.poses.begin());
                    }
                }
                if (!found_new_point) {
                    need_nav_to_trajectory_start        = false;
                    pending_sub_trajectory.poses.clear();
                    nav_to_trajectory_start_retry_count = 0;
                    timer_nav_to_traj_watchdog.stop();
                    base_status.robot.main_error = MODE_TRACKING;
                    base_status.robot.sub_error  = 0;
                    base_status.robot.mode       = MODE_ERROR;
                    if (setting_of_navigation_tracking_mode.is_positive_dir == false) {
                        push_task_feedback_data_to_mqtt_send_que(
                            "track",
                            setting_of_navigation_tracking_mode.start_trajectory_point_index,
                            "forward",
                            "timeout",
                            next_nav_point.pose.position.x,
                            next_nav_point.pose.position.y,
                            tf2::getYaw(next_nav_point.pose.orientation),
                            base_status.pose.x,
                            base_status.pose.y,
                            base_status.pose.yaw);
                    } else {
                        push_task_feedback_data_to_mqtt_send_que(
                            "track",
                            setting_of_navigation_tracking_mode.start_trajectory_point_index,
                            "back",
                            "timeout",
                            next_nav_point.pose.position.x,
                            next_nav_point.pose.position.y,
                            tf2::getYaw(next_nav_point.pose.orientation),
                            base_status.pose.x,
                            base_status.pose.y,
                            base_status.pose.yaw);
                    }
                }
            }
        }
        // 对于主轨迹起点阶段,仅依赖move_base快速失败参数,不做子轨迹切换
    }
}
/**
 * @brief 导航定时器回调函数
 *
 * 处理导航相关的定时器事件,包括顺序巡航、随机巡航等任务的定时控制。
 *
 * @param e ROS定时器事件
 */
void navigation_timer_callback(const ros::TimerEvent &e) {
    switch (base_status.robot.mode) {
    case MODE_ORDER_POINTS_NAV: //顺序巡航模式
    {
        // 如果没有兴趣点
        if (json_interesting_point_list["point"].size() == 0) {
            // ROS_ERROR("error have no interest point");
            PLOG_ERROR << "error have no interest point";
            base_status.robot.main_error = MODE_ORDER_POINTS_NAV;
            base_status.robot.sub_error  = 2;
            base_status.robot.mode       = MODE_ERROR;
            return;
        }
        // 进入下一个目标点的导航规划
        order_interesting_point_index += 1;
        //循环
        if (order_interesting_point_index >= json_interesting_point_list["point"].size()) {
            order_interesting_point_index = 0;
        }

        geometry_msgs::Quaternion goal_quat = tf::createQuaternionMsgFromYaw(json_interesting_point_list["point"][order_interesting_point_index]["z"].asDouble());
        set_next_navigation_point(
            "map",
            json_interesting_point_list["point"][order_interesting_point_index]["x"].asDouble(),
            json_interesting_point_list["point"][order_interesting_point_index]["y"].asDouble(),
            goal_quat.z,
            goal_quat.w);
        publish_cross_intersection_state(order_interesting_point_index);

        push_task_feedback_data_to_mqtt_send_que(
            "nav",
            order_interesting_point_index,
            "",
            "start",
            next_nav_point.pose.position.x,
            next_nav_point.pose.position.y,
            tf2::getYaw(next_nav_point.pose.orientation),
            base_status.pose.x,
            base_status.pose.y,
            base_status.pose.yaw);

        break;
    }
    case MODE_RANDOM_POINTS_NAV: //随机巡航模式
    {
        if (json_interesting_point_list["point"].size() == 0) {
            // ROS_ERROR("error have no interest point");
            PLOG_ERROR << "error have no interest point";
            base_status.robot.main_error = MODE_ORDER_POINTS_NAV;
            base_status.robot.sub_error  = 2;
            base_status.robot.mode       = MODE_ERROR;
            return;
        }

        random_interesting_point_index      = rand() % json_interesting_point_list["point"].size();
        geometry_msgs::Quaternion goal_quat = tf::createQuaternionMsgFromYaw(json_interesting_point_list["point"][random_interesting_point_index]["z"].asDouble());
        set_next_navigation_point(
            "map",
            json_interesting_point_list["point"][random_interesting_point_index]["x"].asDouble(),
            json_interesting_point_list["point"][random_interesting_point_index]["y"].asDouble(),
            goal_quat.z,
            goal_quat.w);
        publish_cross_intersection_state(random_interesting_point_index);
        push_task_feedback_data_to_mqtt_send_que(
            "nav",
            random_interesting_point_index,
            "",
            "start",
            next_nav_point.pose.position.x,
            next_nav_point.pose.position.y,
            tf2::getYaw(next_nav_point.pose.orientation),
            base_status.pose.x,
            base_status.pose.y,
            base_status.pose.yaw);
        break;
    }
    case MODE_TRACKING: //循轨迹
    {
        switch (setting_of_navigation_tracking_mode.finish_goal) {
        case 0: //错误,没有路径点
        {
            break;
        }
        case 1: //取消
        {
            break;
        }
        case Forward_Direction: //正向运行
        {
            setting_of_navigation_tracking_mode.is_positive_dir = true;
            start_track_first(setting_of_navigation_tracking_mode.start_trajectory_point_index, setting_of_navigation_tracking_mode.is_positive_dir);
            break;
        }
        case Reverse_Direction: //逆向运行
        {
            setting_of_navigation_tracking_mode.is_positive_dir = false;
            start_track_first(setting_of_navigation_tracking_mode.start_trajectory_point_index, setting_of_navigation_tracking_mode.is_positive_dir);
            break;
        }
        case 4: //超时
        {
            break;
        }
        case 5: //到达起始路径点
        {
            // 已到主轨迹起点,清除此阶段标记
            need_nav_to_main_trajectory_start = false;
            if (setting_of_navigation_tracking_mode.is_positive_dir == false) {
                setting_of_navigation_tracking_mode.finish_goal = 2;
                start_track(setting_of_navigation_tracking_mode.start_trajectory_point_index, Forward_Direction);

            } else {
                setting_of_navigation_tracking_mode.finish_goal = 3;
                start_track(setting_of_navigation_tracking_mode.start_trajectory_point_index, Reverse_Direction);
            }

            break;
        }
        }
        break;
    }
    case MODE_MULTI_TASK: //多任务模式
    {
        if (json_more_task["task"].size() == 0) {
            // ROS_ERROR("error have no task point");
            PLOG_ERROR << "error have no task point";
            base_status.robot.main_error = MODE_MULTI_TASK;
            base_status.robot.sub_error  = 7;
            base_status.robot.mode       = MODE_ERROR;
            return;
        }

        //循迹到达起始点
        if (setting_of_navigation_tracking_mode.finish_goal == 5) {
            int id  = json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["id"].asInt();
            int dir = 0;
            if (json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["dir"] == "forward") {
                dir = 2;
            } else // back
            {
                dir = 3;
            }
            start_more_task_track(id, dir);
            setting_of_navigation_tracking_mode.finish_goal = 0;
        }
        //完成一个子任务
        else {
            //如果子任务循环
            if (setting_of_multi_task.sub_loop == true) {
                setting_of_multi_task.sub_task++;
                //循环
                if (setting_of_multi_task.sub_task >= json_more_task["task"][setting_of_multi_task.main_task].size()) {
                    setting_of_multi_task.sub_task = 0;
                }
                // nav point
                if (json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["type"] == "nav") {
                    //低电量回充
                    if (setting_of_multi_task.low_power_flag) {
                        start_charging_task(setting_of_system.go_charge_error_time);
                    } else {
                        start_more_task_interest_point(json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["id"].asInt());
                    }
                }
                // track point
                else if (json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["type"] == "track") {
                    int id  = json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["id"].asInt();
                    int dir = 0;
                    if (json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["dir"] == "forward") {
                        dir = 2;
                    } else // back
                    {
                        dir = 3;
                    }
                    //低电量回充
                    if (setting_of_multi_task.low_power_flag) {
                        start_charging_task(setting_of_system.go_charge_error_time);
                    } else {
                        start_more_task_track_first(id, dir);
                    }
                }
                // location point
                else if (json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["type"] == "loc") {
                    //低电量回充
                    if (setting_of_multi_task.low_power_flag) {
                        start_charging_task(setting_of_system.go_charge_error_time);
                    } else {
                        if (json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["dir"] == "forward") {
                            start_more_task_Location(0, json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["id"].asInt());
                        } else // back
                        {
                            start_more_task_Location(1, json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["id"].asInt());
                        }
                    }
                }
                // qr_location point
                else if (json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["type"] == "qr") {
                    //低电量回充
                    if (setting_of_multi_task.low_power_flag) {
                        start_charging_task(setting_of_system.go_charge_error_time);
                    } else {
                        if (json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["dir"] == "forward") {
                            start_multi_task_qr_location(json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["id"].asInt());
                        } else // back
                        {
                            stop_qr_location();
                        }
                    }
                }
            }
            //如果主任务循环
            else if (setting_of_multi_task.main_loop == true) {
                PLOG_WARNING << "main loop";
                setting_of_multi_task.sub_task++;
                //循环
                if (setting_of_multi_task.sub_task >= json_more_task["task"][setting_of_multi_task.main_task].size()) {
                    setting_of_multi_task.sub_task = 0;
                    setting_of_multi_task.main_task++;
                    ////循环
                    if (setting_of_multi_task.main_task >= json_more_task["task"].size()) {
                        setting_of_multi_task.main_task = 0;
                    }
                }
                // nav point
                if (json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["type"] == "nav") {
                    //低电量回充
                    if (setting_of_multi_task.low_power_flag) {
                        start_charging_task(setting_of_system.go_charge_error_time);
                    } else {
                        start_more_task_interest_point(json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["id"].asInt());
                    }
                }
                // track point
                else if (json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["type"] == "track") {
                    int id  = json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["id"].asInt();
                    int dir = 0;
                    if (json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["dir"] == "forward") {
                        dir = 2;
                    } else // back
                    {
                        dir = 3;
                    }
                    //低电量回充
                    if (setting_of_multi_task.low_power_flag) {
                        start_charging_task(setting_of_system.go_charge_error_time);
                    } else {
                        start_more_task_track_first(id, dir);
                    }
                }
                // location point
                else if (json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["type"] == "loc") {
                    //低电量回充
                    if (setting_of_multi_task.low_power_flag) {
                        start_charging_task(setting_of_system.go_charge_error_time);
                    } else {
                        if (json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["dir"] == "forward") {
                            start_more_task_Location(0, json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["id"].asInt());
                        } else // back
                        {
                            start_more_task_Location(1, json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["id"].asInt());
                        }
                    }
                }
                // qr_location point
                else if (json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["type"] == "qr") {
                    //低电量回充
                    if (setting_of_multi_task.low_power_flag) {
                        start_charging_task(setting_of_system.go_charge_error_time);
                    } else {
                        PLOG_WARNING << "main loop1";
                        if (json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["dir"] == "forward") {
                            start_multi_task_qr_location(json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["id"].asInt());
                        } else // back
                        {
                            stop_qr_location();
                        }
                    }
                }
            }
            //不循环
            else {
                setting_of_multi_task.sub_task++;
                //不循环
                if (setting_of_multi_task.sub_task >= json_more_task["task"][setting_of_multi_task.main_task].size()) {
                    stop_multi_task();
                    base_status.robot.mode = MODE_FREE;
                    return;
                }
                // nav point
                if (json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["type"] == "nav") {
                    //低电量回充
                    if (setting_of_multi_task.low_power_flag) {
                        start_charging_task(setting_of_system.go_charge_error_time);
                    } else {
                        start_more_task_interest_point(json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["id"].asInt());
                    }
                }
                // track point
                else if (json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["type"] == "track") {
                    int id  = json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["id"].asInt();
                    int dir = 0;
                    if (json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["dir"] == "forward") {
                        dir = 2;
                    } else // back
                    {
                        dir = 3;
                    }

                    //低电量回充
                    if (setting_of_multi_task.low_power_flag) {
                        start_charging_task(setting_of_system.go_charge_error_time);
                    } else {
                        start_more_task_track_first(id, dir);
                    }
                }
                // location point
                else if (json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["type"] == "loc") {
                    //低电量回充
                    if (setting_of_multi_task.low_power_flag) {
                        start_charging_task(setting_of_system.go_charge_error_time);
                    } else {
                        if (json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["dir"] == "forward") {
                            start_more_task_Location(0, json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["id"].asInt());
                        } else // back
                        {
                            start_more_task_Location(1, json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["id"].asInt());
                        }
                    }
                }
                // qr_location point
                else if (json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["type"] == "qr") {
                    //低电量回充
                    if (setting_of_multi_task.low_power_flag) {
                        start_charging_task(setting_of_system.go_charge_error_time);
                    } else {
                        if (json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["dir"] == "forward") {
                            start_multi_task_qr_location(json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["id"].asInt());
                        } else // back
                        {
                            stop_qr_location();
                        }
                    }
                }
            }
        }
        break;
    }
    case MODE_MULTI_TASK_PAUSE: //多任务暂停模式
    {
        break;
    }
    }
    timer_move_base.stop();
    // ROS_WARN("go  timer !");
    PLOG_WARNING << "go  timer !";
    cout << "------------------------------------------------------------------"
            "--"
         << endl;
}

/**
 * @brief 重置位姿定时器回调函数
 *
 * 处理定位超时的回调,停止重定位过程并发送失败反馈。
 *
 * @param e 定时器事件
 */
void reset_pose_timer_callback(const ros::TimerEvent &e) {
    // cannecl reset pose
    publish_relocation_cmd(false);
    timer_relocation.stop();
    base_status.robot.is_relocating = false;

    json_feedback["cmd_type"] = Json::Value("feedback");
    json_feedback["cmd"]      = Json::Value("reset_failure");
    // send
    mqtt_send_que.push(JSON_FEEDBACK);
}

/**
 * @brief 障碍物停车等待定时器回调函数
 *
 * 障碍物避障后，机器人停车等待一段时间，然后从 trajectory_point1.json 启动新轨迹循迹。
 *
 * @param e 定时器事件
 */
void obstacle_pause_timer_callback(const ros::TimerEvent &e)
{
    PLOG_WARNING << "[绕障-停车等待超时] 停车等待超时，开始启动新轨迹循迹";

    // 停止停车等待定时器
    timer_obstacle_pause.stop();

    // 检查轨迹文件是否存在
    std::ifstream check_file(trajectory_point1_filename.c_str());
    if(check_file.is_open())
    {
        check_file.close();

        // 检查文件是否有数据
        Json::Reader reader;
        Json::Value json_check;
        std::ifstream ifs(trajectory_point1_filename.c_str());
        if(reader.parse(ifs, json_check) && json_check.isMember("track_dis") && json_check["track_dis"].size() > 0)
        {
            ifs.close();

            int track_size = json_check["track_dis"][0].size();
            double start_x = json_check["track_dis"][0][0]["x"].asDouble();
            double start_y = json_check["track_dis"][0][0]["y"].asDouble();
            double end_x = json_check["track_dis"][0][track_size-1]["x"].asDouble();
            double end_y = json_check["track_dis"][0][track_size-1]["y"].asDouble();

            PLOG_WARNING << "[绕障-启动新轨迹] 从文件启动: " << trajectory_point1_filename
                        << ", 点数=" << track_size
                        << ", 起点=(" << start_x << "," << start_y << ")"
                        << ", 终点=(" << end_x << "," << end_y << ")";

            // 使用 start_track_from_file 启动轨迹循迹（与上位机发开始循迹指令的流程一致）
            start_track_from_file(trajectory_point1_filename, 0, Forward_Direction);

            // 启动循迹定时器
            timer_move_base.setPeriod(ros::Duration(2.0), true);
            timer_move_base.start();

            // 重新启动轨迹停止定时器
            timer_track_stop.setPeriod(ros::Duration(60.0), true);
            timer_track_stop.start();

            PLOG_WARNING << "[绕障-启动新轨迹] 轨迹模式已启动";
        }
        else
        {
            ifs.close();
            PLOG_ERROR << "[绕障-启动新轨迹错误] 轨迹文件为空或格式错误: " << trajectory_point1_filename;
        }
    }
    else
    {
        PLOG_ERROR << "[绕障-启动新轨迹错误] 轨迹文件不存在: " << trajectory_point1_filename;
    }
}

/**
 * @brief 跟踪停止定时器回调函数
 *
 * 处理轨迹避障停车超时的回调,根据不同工作模式发送相应的超时反馈。
 *
 * @param e 定时器事件
 */
void track_stop_timer_callback(const ros::TimerEvent &e) {
    switch (base_status.robot.mode) {
    case MODE_FREE: //空闲模式下
    {
        break;
    }
    case MODE_SIGLE_POINT_NAV: //导航模式下
    {
        //避障停车超时反馈
        push_task_feedback_data_to_mqtt_send_que(
            "point",
            0,
            "",
            "timeout",
            next_nav_point.pose.position.x,
            next_nav_point.pose.position.y,
            tf2::getYaw(next_nav_point.pose.orientation),
            base_status.pose.x,
            base_status.pose.y,
            base_status.pose.yaw);
        break;
    }
    case MODE_ORDER_POINTS_NAV: //顺序巡航模式
    {
        //避障停车超时反馈
        push_task_feedback_data_to_mqtt_send_que(
            "nav",
            order_interesting_point_index,
            "",
            "timeout",
            next_nav_point.pose.position.x,
            next_nav_point.pose.position.y,
            tf2::getYaw(next_nav_point.pose.orientation),
            base_status.pose.x,
            base_status.pose.y,
            base_status.pose.yaw);
        break;
    }
    case MODE_RANDOM_POINTS_NAV: //随机巡航模式
    {
        push_task_feedback_data_to_mqtt_send_que(
            "nav",
            random_interesting_point_index,
            "",
            "timeout",
            next_nav_point.pose.position.x,
            next_nav_point.pose.position.y,
            tf2::getYaw(next_nav_point.pose.orientation),
            base_status.pose.x,
            base_status.pose.y,
            base_status.pose.yaw);
        break;
    }
    case MODE_GO_BACK_AND_CHARGING: //回冲模式
    {
        push_task_feedback_data_to_mqtt_send_que(
            "charge",
            0,
            "",
            "timeout",
            next_nav_point.pose.position.x,
            next_nav_point.pose.position.y,
            tf2::getYaw(next_nav_point.pose.orientation),
            base_status.pose.x,
            base_status.pose.y,
            base_status.pose.yaw);
        break;
    }
    case MODE_TRACKING: //轨迹模式
    {
        // 绕障超时日志：记录机器人当前位置和轨迹起点信息
        {
            double dist_to_traj_start = sqrt(
                pow(base_status.pose.x - next_nav_point.pose.position.x, 2) +
                pow(base_status.pose.y - next_nav_point.pose.position.y, 2));
            PLOG_WARNING << "[绕障超时-轨迹模式] robot_pos=(" << base_status.pose.x << ", " << base_status.pose.y
                        << ") yaw=" << base_status.pose.yaw
                        << " 距当前目标点距离=" << dist_to_traj_start << "m [判断阈值1.5m]"
                        << " 避障重启阈值=" << 5.0 << "m"
                        << " next_traj_point=(" << next_nav_point.pose.position.x << ", " << next_nav_point.pose.position.y << ")"
                        << " 子轨迹待发布点数=" << pending_sub_trajectory.poses.size();
        }

        // 仅当不处于"前往主轨迹起点"的阶段,才执行子轨迹重启逻辑
        if(need_nav_to_main_trajectory_start)
        {
            // 过程一遇到障碍物：不切换子轨迹起点,保持原起点,等待上层/参数判定失败
            PLOG_WARNING << "[绕障超时-轨迹模式] need_nav_to_main_trajectory_start=true,保持原主轨迹起点";
            break;
        }

        // 轨迹模式下,避障停车超时后,从轨迹上选择新起始点重启循迹
        // 选择在避障范围外（0.5m）的点作为起点

        // 避障范围阈值（米）
        const double obstacle_avoidance_range = 5.0;
        
        // 尝试从当前位姿附近的轨迹点重新启动循迹
        bool restart_ok = false;
        try
        {
            // 重新读取轨迹文件,保证 json_trajectory_point_list 为最新
            Json::Reader reader;
            std::ifstream ifs(trajectory_point_filename.c_str(), std::ifstream::in);
            if(ifs.is_open())
            {
                Json::Value tmp_json_trajectory_point;
                if(reader.parse(ifs, tmp_json_trajectory_point))
                {
                    // 防御性检查：轨迹数组是否存在
                    if(tmp_json_trajectory_point.isMember("track_dis") &&
                       setting_of_navigation_tracking_mode.start_trajectory_point_index >= 0 &&
                       setting_of_navigation_tracking_mode.start_trajectory_point_index < tmp_json_trajectory_point["track_dis"].size() &&
                       tmp_json_trajectory_point["track_dis"][setting_of_navigation_tracking_mode.start_trajectory_point_index].size() > 0)
                    {
                        int index = setting_of_navigation_tracking_mode.start_trajectory_point_index;
                        int size  = tmp_json_trajectory_point["track_dis"][index].size();

                        double rx = base_status.pose.x;
                        double ry = base_status.pose.y;
                        double ryaw = base_status.pose.yaw;

                        // 根据当前运行方向确定搜索范围
                        int dir = (setting_of_navigation_tracking_mode.is_positive_dir == false) ? Forward_Direction : Reverse_Direction;
                        
                        int    best_i    = -1;
                        double best_dist = 1e9;
                        double min_required_dist = obstacle_avoidance_range * obstacle_avoidance_range; // 平方距离,避免开方运算

                        // 第一步：找到距离当前位姿最近的点（作为参考点）
                        int nearest_i = -1;
                        double nearest_dist = 1e9;
                        for(int i = 0; i < size; i++)
                        {
                            double px = tmp_json_trajectory_point["track_dis"][index][i]["x"].asDouble();
                            double py = tmp_json_trajectory_point["track_dis"][index][i]["y"].asDouble();
                            double dx = px - rx;
                            double dy = py - ry;
                            double d_squared = dx*dx + dy*dy;
                            if(d_squared < nearest_dist)
                            {
                                nearest_dist = d_squared;
                                nearest_i = i;
                            }
                        }

                        // 记录最近轨迹点信息（用于调试绕障时机器人位于轨迹的位置）
                        if (nearest_i >= 0)
                        {
                            double nearest_px = tmp_json_trajectory_point["track_dis"][index][nearest_i]["x"].asDouble();
                            double nearest_py = tmp_json_trajectory_point["track_dis"][index][nearest_i]["y"].asDouble();
                            double nearest_dist_to_traj = sqrt(nearest_dist);
                            PLOG_WARNING << "[绕障-最近轨迹点] track_id=" << index
                                        << " nearest_index=" << nearest_i
                                        << " nearest_pos=(" << nearest_px << "," << nearest_py << ")"
                                        << " robot_pos=(" << rx << "," << ry << ")"
                                        << " 距最近点距离=" << nearest_dist_to_traj << "m"
                                        << " 运行方向=" << (dir == Forward_Direction ? "正向" : "逆向");

                            // 记录主轨迹起点坐标（第一条轨迹的起点,即 start_track 导航的目标点）
                            if (tmp_json_trajectory_point["track_dis"][index].size() > 0)
                            {
                                int main_start_idx = (dir == Forward_Direction ? 0 : (int)tmp_json_trajectory_point["track_dis"][index].size() - 1);
                                double main_start_x = tmp_json_trajectory_point["track_dis"][index][main_start_idx]["x"].asDouble();
                                double main_start_y = tmp_json_trajectory_point["track_dis"][index][main_start_idx]["y"].asDouble();
                                double dist_to_main_start = sqrt(pow(rx - main_start_x, 2) + pow(ry - main_start_y, 2));
                                PLOG_WARNING << "[绕障-主轨迹起点] track_id=" << index
                                            << " main_start_idx=" << main_start_idx
                                            << " main_start_pos=(" << main_start_x << "," << main_start_y << ")"
                                            << " 距主轨迹起点距离=" << dist_to_main_start << "m";
                            }
                        }

                        // 第二步：计算绕障目标点
                        // 基于最近点，根据运行方向寻找避障范围外的安全点
                        if(nearest_i >= 0)
                        {
                            if(dir == Forward_Direction)
                            {
                                // 正向运行：从参考点之后开始搜索
                                for(int i = nearest_i; i < size; i++)
                                {
                                    double px = tmp_json_trajectory_point["track_dis"][index][i]["x"].asDouble();
                                    double py = tmp_json_trajectory_point["track_dis"][index][i]["y"].asDouble();
                                    double dx = px - rx;
                                    double dy = py - ry;
                                    double d_squared = dx*dx + dy*dy;
                                    
                                    // 检查距离是否在避障范围外（至少5m）
                                    if(d_squared >= min_required_dist && d_squared < best_dist)
                                    {
                                        best_dist = d_squared;
                                        best_i = i;
                                        break;    //选择第一个符合条件的点作为绕障目标点
                                    }
                                }
                            }
                            else // Reverse_Direction
                            {
                                // 逆向运行：从参考点之前开始搜索
                                for(int i = nearest_i; i >= 0; i--)
                                {
                                    double px = tmp_json_trajectory_point["track_dis"][index][i]["x"].asDouble();
                                    double py = tmp_json_trajectory_point["track_dis"][index][i]["y"].asDouble();
                                    double dx = px - rx;
                                    double dy = py - ry;
                                    double d_squared = dx*dx + dy*dy;
                                    
                                    // 检查距离是否在避障范围外（至少5m）
                                    if(d_squared >= min_required_dist && d_squared < best_dist)
                                    {
                                        best_dist = d_squared;
                                        best_i = i;
                                        break;
                                    }
                                }
                            }
                        }
                        
                        // 如果没找到符合要求的点,放宽条件：在整个轨迹上搜索避障范围外的点
                        if(best_i < 0)
                        {
                            PLOG_WARNING << "No reachable point found in forward direction, searching all points beyond obstacle range";
                            for(int i = 0; i < size; i++)
                            {
                                double px = tmp_json_trajectory_point["track_dis"][index][i]["x"].asDouble();
                                double py = tmp_json_trajectory_point["track_dis"][index][i]["y"].asDouble();
                                double dx = px - rx;
                                double dy = py - ry;
                                double d_squared = dx*dx + dy*dy;
                                
                                // 只检查距离是否在避障范围外
                                if(d_squared >= min_required_dist && d_squared < best_dist)
                                {
                                    best_dist = d_squared;
                                    best_i = i;
                                    break;
                                }
                            }
                        }

                        if(best_i >= 0)
                        {
                            // 记录选中的绕障目标点,便于调试
                            double best_x = tmp_json_trajectory_point["track_dis"][index][best_i]["x"].asDouble();
                            double best_y = tmp_json_trajectory_point["track_dis"][index][best_i]["y"].asDouble();
                            double best_distance = sqrt(best_dist);
                            PLOG_WARNING << "[绕障-目标点计算] 计算得到绕障目标点 index:" << best_i 
                                        << ", position:(" << best_x << "," << best_y 
                                        << "), distance from current pose:" << best_distance << "m";

                            geometry_msgs::PoseArray track_point;
                            geometry_msgs::Pose pose;
                            geometry_msgs::Quaternion goal_quat;

                            // 根据当前运行方向,从绕障目标点开始构造子轨迹
                            int dir = (setting_of_navigation_tracking_mode.is_positive_dir == false) ? Forward_Direction : Reverse_Direction;

                            // 子轨迹起点方向改为通过起点和下一个点计算，不再依赖轨迹文件中的theta字段
                            if(dir == Forward_Direction)
                            {
                                for(int i = best_i; i < size; i++)
                                {
                                    pose.position.x = tmp_json_trajectory_point["track_dis"][index][i]["x"].asDouble();
                                    pose.position.y = tmp_json_trajectory_point["track_dis"][index][i]["y"].asDouble();
                                    // 正向：通过当前点和下一个点计算方向
                                    if(i + 1 < size)
                                    {
                                        double dx = tmp_json_trajectory_point["track_dis"][index][i+1]["x"].asDouble() - pose.position.x;
                                        double dy = tmp_json_trajectory_point["track_dis"][index][i+1]["y"].asDouble() - pose.position.y;
                                        double theta = atan2(dy, dx);
                                        goal_quat = tf::createQuaternionMsgFromYaw(theta);
                                    }
                                    else
                                    {
                                        // 最后一个点：使用倒数第二个点方向
                                        double dx = pose.position.x - tmp_json_trajectory_point["track_dis"][index][i-1]["x"].asDouble();
                                        double dy = pose.position.y - tmp_json_trajectory_point["track_dis"][index][i-1]["y"].asDouble();
                                        double theta = atan2(dy, dx);
                                        goal_quat = tf::createQuaternionMsgFromYaw(theta);
                                    }
                                    pose.orientation = goal_quat;
                                    track_point.poses.push_back(pose);
                                }
                            }
                            else // Reverse_Direction
                            {
                                for(int i = best_i; i >= 0; i--)
                                {
                                    pose.position.x = tmp_json_trajectory_point["track_dis"][index][i]["x"].asDouble();
                                    pose.position.y = tmp_json_trajectory_point["track_dis"][index][i]["y"].asDouble();
                                    // 逆向：通过当前点和下一个点（前一个索引）计算方向，偏移PI使朝向与前进方向一致
                                    if(i - 1 >= 0)
                                    {
                                        double dx = tmp_json_trajectory_point["track_dis"][index][i-1]["x"].asDouble() - pose.position.x;
                                        double dy = tmp_json_trajectory_point["track_dis"][index][i-1]["y"].asDouble() - pose.position.y;
                                        double theta = atan2(dy, dx);
                                        goal_quat = tf::createQuaternionMsgFromYaw(theta);
                                    }
                                    else
                                    {
                                        // 第一个点：使用第二个点方向
                                        double dx = pose.position.x - tmp_json_trajectory_point["track_dis"][index][i+1]["x"].asDouble();
                                        double dy = pose.position.y - tmp_json_trajectory_point["track_dis"][index][i+1]["y"].asDouble();
                                        double theta = atan2(dy, dx);
                                        goal_quat = tf::createQuaternionMsgFromYaw(theta);
                                    }
                                    pose.orientation = goal_quat;
                                    track_point.poses.push_back(pose);
                                }
                            }

                            if(track_point.poses.size() > 0)
                            {
                                // 保存子轨迹到全局变量,待到达新起点后发布
                                pending_sub_trajectory = track_point;

                                // ===== 保存子轨迹到避障重启专用轨迹文件 =====
                                {
                                    Json::Value root;
                                    root["cmd"] = Json::Value::nullRef;
                                    root["cmd_type"] = Json::Value("trajectory_point_creat");

                                    // 构建 track_dis（所有轨迹点）
                                    Json::Value track_dis_array;
                                    for(size_t i = 0; i < track_point.poses.size(); i++)
                                    {
                                        Json::Value point;
                                        point["x"] = Json::Value(track_point.poses[i].position.x);
                                        point["y"] = Json::Value(track_point.poses[i].position.y);
                                        // 计算朝向：使用当前点和下一个点的方向
                                        if(i + 1 < track_point.poses.size())
                                        {
                                            double dx = track_point.poses[i+1].position.x - track_point.poses[i].position.x;
                                            double dy = track_point.poses[i+1].position.y - track_point.poses[i].position.y;
                                            point["theta"] = Json::Value(atan2(dy, dx));
                                        }
                                        else
                                        {
                                            // 最后一个点：使用倒数第二个点的方向
                                            double dx = track_point.poses[i].position.x - track_point.poses[i-1].position.x;
                                            double dy = track_point.poses[i].position.y - track_point.poses[i-1].position.y;
                                            point["theta"] = Json::Value(atan2(dy, dx));
                                        }
                                        track_dis_array.append(point);
                                    }
                                    root["track_dis"].append(track_dis_array);

                                    // 构建 track（每隔约4个坐标距离采集一个点）
                                    const double DISTANCE_INTERVAL = 4.0;  // 每隔4个坐标距离
                                    Json::Value track_array;
                                    if(track_point.poses.size() > 0)
                                    {
                                        // 第一个点必须加入
                                        Json::Value first_point;
                                        first_point["x"] = Json::Value(track_point.poses[0].position.x);
                                        first_point["y"] = Json::Value(track_point.poses[0].position.y);
                                        track_array.append(first_point);

                                        double accumulated_dist = 0.0;
                                        for(size_t i = 1; i < track_point.poses.size(); i++)
                                        {
                                            // 计算与上一个被采集点的距离
                                            double dx = track_point.poses[i].position.x - track_point.poses[i-1].position.x;
                                            double dy = track_point.poses[i].position.y - track_point.poses[i-1].position.y;
                                            double dist = sqrt(dx*dx + dy*dy);
                                            accumulated_dist += dist;

                                            // 当累积距离达到阈值时，采集该点
                                            if(accumulated_dist >= DISTANCE_INTERVAL)
                                            {
                                                Json::Value point;
                                                point["x"] = Json::Value(track_point.poses[i].position.x);
                                                point["y"] = Json::Value(track_point.poses[i].position.y);
                                                track_array.append(point);
                                                accumulated_dist = 0.0;  // 重置累积距离
                                            }
                                        }

                                        // 确保最后一个点被加入
                                        if(track_point.poses.size() > 0)
                                        {
                                            double last_x = track_point.poses[track_point.poses.size()-1].position.x;
                                            double last_y = track_point.poses[track_point.poses.size()-1].position.y;
                                            // 检查最后一个点是否已经在 track_array 中
                                            if(track_array.size() == 0 ||
                                               fabs(track_array[track_array.size()-1]["x"].asDouble() - last_x) > 0.01 ||
                                               fabs(track_array[track_array.size()-1]["y"].asDouble() - last_y) > 0.01)
                                            {
                                                Json::Value point;
                                                point["x"] = Json::Value(last_x);
                                                point["y"] = Json::Value(last_y);
                                                track_array.append(point);
                                            }
                                        }
                                    }
                                    root["track"].append(track_array);

                                    // 保存到避障重启专用轨迹文件
                                    Json::FastWriter writer;
                                    std::ofstream ofs(trajectory_point1_filename.c_str());
                                    if(ofs.is_open())
                                    {
                                        ofs << writer.write(root);
                                        ofs.close();
                                        PLOG_WARNING << "[绕障-保存轨迹文件] 子轨迹已保存到: " << trajectory_point1_filename
                                                    << ", track_dis点数=" << track_dis_array.size()
                                                    << ", track点数=" << track_array.size()
                                                    << ", 起点=(" << track_point.poses[0].position.x << "," << track_point.poses[0].position.y << ")"
                                                    << ", 终点=(" << track_point.poses[track_point.poses.size()-1].position.x << "," << track_point.poses[track_point.poses.size()-1].position.y << ")";
                                    }
                                    else
                                    {
                                        PLOG_ERROR << "[绕障-保存轨迹文件] 无法打开文件: " << trajectory_point1_filename;
                                    }
                                }
                                // ===== 保存轨迹文件结束 =====

                                // 记录子轨迹起点坐标（使用绕障目标点作为子轨迹起点）
                                PLOG_WARNING << "[绕障-子轨迹起点] 绕障目标点已设置为子轨迹起点: sub_traj_start_index=" << best_i
                                            << " sub_traj_start_pos=(" << track_point.poses[0].position.x << "," << track_point.poses[0].position.y << ")"
                                            << " sub_traj_points_count=" << track_point.poses.size();

                                // 获取新起点的位置和姿态（绕障目标点）
                                geometry_msgs::Pose start_pose = track_point.poses[0];

                                // 设置新轨迹的终点为目标点
                                int sub_size = pending_sub_trajectory.poses.size();
                                next_nav_point.pose = pending_sub_trajectory.poses[sub_size-1];

                                // 取消当前导航，让机器人停车
                                cancel_navigation();

                                // 停止循迹定时器
                                timer_track_stop.stop();
                                timer_move_base.stop();
                                timer_nav_to_traj_watchdog.stop();

                                // ===== 直接启动第二程循迹（模拟上位机发送开始循迹指令） =====
                                PLOG_WARNING << "[绕障-第二程] 检查文件是否存在: " << trajectory_point1_filename;

                                // 检查 trajectory_point1.json 是否存在
                                std::ifstream check_file(trajectory_point1_filename.c_str());
                                if(check_file.is_open()) {
                                    check_file.close();
                                    PLOG_WARNING << "[绕障-第二程] 文件存在，开始读取并启动循迹";

                                    // 先进入空闲模式（两段循迹切换）
                                    base_status.robot.mode = MODE_FREE;

                                    PLOG_WARNING << "[绕障-第二程] trajectory_point1.json 已保存，直接启动第二程循迹";

                                    // 模拟上位机发送开始循迹指令
                                    // 设置轨迹参数
                                    setting_of_navigation_tracking_mode.start_trajectory_point_index = 0;
                                    setting_of_navigation_tracking_mode.is_positive_dir = Forward_Direction;

                                    // 直接从 trajectory_point1.json 启动循迹
                                    start_track_from_file(trajectory_point1_filename, 0, Forward_Direction);

                                    // 启动循迹定时器
                                    timer_move_base.setPeriod(ros::Duration(2.0), true);
                                    timer_move_base.start();

                                    // 重新启动轨迹停止定时器
                                    timer_track_stop.setPeriod(ros::Duration(60.0), true);
                                    timer_track_stop.start();

                                    // 发送轨迹启动反馈
                                    push_task_feedback_data_to_mqtt_send_que("track", 0, "", "start", 0, 0, 0, 0, 0, 0);

                                    PLOG_WARNING << "[绕障-第二程] 第二程循迹已启动，从 trajectory_point1.json 读取轨迹";
                                } else {
                                    PLOG_ERROR << "[绕障-第二程] trajectory_point1.json 文件不存在: " << trajectory_point1_filename;
                                    // 回退到空闲模式
                                    base_status.robot.mode = MODE_FREE;
                                }
                                // ===== 直接启动第二程循迹结束 =====

                                restart_ok = true;
                            }
                        }
                    }
                }
                ifs.close();
            }
        }
        catch(const std::exception &e)
        {
            PLOG_ERROR << "trajectory restart from sub path exception:" << e.what();
        }

        if(!restart_ok)
        {
            // 如果无法重启子轨迹,则回退为原来的超时反馈逻辑
            if(setting_of_navigation_tracking_mode.is_positive_dir == false)
            {
                push_task_feedback_data_to_mqtt_send_que(
                    "track",
                    setting_of_navigation_tracking_mode.start_trajectory_point_index,
                    "forward",
                    "timeout",
                    next_nav_point.pose.position.x,
                    next_nav_point.pose.position.y,
                    tf2::getYaw(next_nav_point.pose.orientation),
                    base_status.pose.x,
                    base_status.pose.y,
                    base_status.pose.yaw);
            }
            else
            {
                push_task_feedback_data_to_mqtt_send_que(
                    "track",
                    setting_of_navigation_tracking_mode.start_trajectory_point_index,
                    "back",
                    "timeout",
                    next_nav_point.pose.position.x,
                    next_nav_point.pose.position.y,
                    tf2::getYaw(next_nav_point.pose.orientation),
                    base_status.pose.x,
                    base_status.pose.y,
                    base_status.pose.yaw);
            }
        }
        break;
    }
    case MODE_MULTI_TASK: //多任务模式 到定时处理
    {
        //读取任务
        if (json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["type"] == "nav") {
            push_task_feedback_data_to_mqtt_send_que(
                "nav",
                json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["id"].asInt(),
                "",
                "timeout",
                next_nav_point.pose.position.x,
                next_nav_point.pose.position.y,
                tf2::getYaw(next_nav_point.pose.orientation),
                base_status.pose.x,
                base_status.pose.y,
                base_status.pose.yaw);
        } else {
            push_task_feedback_data_to_mqtt_send_que(
                "track",
                json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["id"].asInt(),
                "",
                "timeout",
                next_nav_point.pose.position.x,
                next_nav_point.pose.position.y,
                tf2::getYaw(next_nav_point.pose.orientation),
                base_status.pose.x,
                base_status.pose.y,
                base_status.pose.yaw);
        }
        break;
    }
    default:
        break;
    }
    timer_track_stop.stop();
    PLOG_WARNING << "track stop time out!";
}

/**
 * @brief ICP状态信息回调函数
 *
 * 处理ICP匹配状态信息,更新本地化状态。
 *
 * @param status ICP状态数据
 */
void icp_status_callback(const std_msgs::Float32 &status) { base_status.slam_loc_info.amcl = status.data; }

/**
 * @brief ROS日志输出回调函数
 *
 * 主要订阅cartographer的定位匹配结果,处理定位成功、失败等状态信息。
 *
 * @param msg ROS日志消息
 */
void rosout_callback(const rosgraph_msgs::LogConstPtr &msg) {
    switch (msg->level) {
    case 1: // DEBUG
    {
        break;
    }
    case 2: // INFO
    {
        break;
    }
    case 4: // WARN
    {
        //查找到matches表示匹配成功
        if (msg->name == "/cartographer_node" && msg->msg.find("matches") != -1) {
            if (base_status.slam_loc_info.carto_status == false) {
                sleep(1);
                // cannecl reset pose
                publish_relocation_cmd(false);

                //关闭超时定时
                timer_relocation.stop();
                base_status.robot.is_relocating = false;

                //重定位成功标志
                json_feedback["cmd_type"] = Json::Value("feedback");
                json_feedback["cmd"]      = Json::Value("reset_successful");
                // send
                mqtt_send_que.push(JSON_FEEDBACK);
            }

            //标记carto定位成功
            base_status.slam_loc_info.carto_status = true;

        }
        /*
        //查找到matches表示匹配成功
        if(msg->name == "/cartographer_node" &&
        msg->msg.find("localization_true") != -1)
        {

            //cannecl reset pose
            publish_reset_pose_command(false);

            //关闭超时定时
            reset_pose_timer.stop();
            base_status.robot.doing_reset = false;

            //重定位成功标志
            json_feedback["cmd_type"] = Json::Value("feedback");
            json_feedback["cmd"] = Json::Value("reset_successful");
            //send
            send_que.push(Json_Feedback);

            //标记carto定位成功
            base_status.local.carto = true;

        }*/
        else if (msg->name == "/cartographer_node" && msg->msg.find("global_localization_false") != -1) {
            //之前为定位准确,现在定位丢失,则反馈定位丢失 不在建图模式下
            if (base_status.slam_loc_info.carto_status == true && base_status.robot.mode != MODE_MAPPING) {
                //重定位成功标志
                json_feedback["cmd_type"] = Json::Value("feedback");
                json_feedback["cmd"]      = Json::Value("location_false");
                // send
                mqtt_send_que.push(JSON_FEEDBACK);
            }

            //标记carto定位false 不在建图模式下
            if (base_status.robot.mode != MODE_MAPPING) {
                base_status.slam_loc_info.carto_status = false;
            }

        } else if (msg->name == "/move_base" && msg->msg.find("track") != -1) {
            //轨迹模式避障停车
            base_status.robot.main_error = base_status.robot.mode;
            base_status.robot.sub_error  = 10;
        }
        break;
    }
    case 8: // ERROR
    {
        break;
    }
    case 16: // FATAL
    {
        break;
    }
    }
}

/**
 * @brief ICP适应度评分回调函数
 *
 * 处理ICP匹配的适应度评分数据,用于评估定位精度。
 *
 * @param score ICP适应度评分数据
 */
void icp_fitness_score_callback(const std_msgs::Float64 &score) { base_status.reflector.icp_socre = score.data; }

/**
 * @brief IMU数据回调函数
 *
 * 处理IMU传感器数据,包括姿态、角速度和线性加速度信息。
 * 同时进行零飘补偿和数据发布。
 *
 * @param imu_msg IMU传感器消息
 */
void imu_data_callback(const sensor_msgs::Imu::ConstPtr &imu_msg) {
    sensor_msgs::Imu temp_imu;
    if (imu_msg->linear_acceleration.z) {
        base_status.sensor.imu = true;
    }

    temp_imu.header                      = imu_msg->header;
    temp_imu.orientation                 = imu_msg->orientation;
    temp_imu.orientation_covariance      = imu_msg->orientation_covariance;
    temp_imu.angular_velocity.z          = imu_msg->angular_velocity.z;
    temp_imu.angular_velocity_covariance = imu_msg->angular_velocity_covariance;
    // temp_imu.linear_acceleration              = imu_msg->linear_acceleration;
    temp_imu.linear_acceleration.z          = 9.8;
    temp_imu.linear_acceleration_covariance = imu_msg->linear_acceleration_covariance;

    temp_imu.header.stamp = ros::Time::now();
    //去除IUM零飘
    if (abs(base_status.robot.vx) < 10 && abs(base_status.robot.omega) < 0.01) {
        temp_imu.angular_velocity.z = base_status.robot.omega;
    }
    pub_imu.publish(temp_imu);
}
/**
 * @brief 约束列表回调函数
 *
 * 处理路径规划中的约束信息,用于判断定位是否成功。
 * 通过监控约束点数量的变化来评估定位状态。
 *
 * @param constraints 约束标记数组
 */
void constraint_list_callback(const visualization_msgs::MarkerArray::ConstPtr &constraints) {
    static int diff_constraint = 0;
    if (constraints->markers.size() > 5) {
        // printf("diff trac constraint size1:%d size3:%d
        // size5:%d\n\n",constraints->markers[1].points.size(),constraints->markers[3].points.size(),constraints->markers[5].points.size());
        //不同轨迹的约束增长,且大于2,则可以判断为定位成功
        if (base_status.slam_loc_info.carto_status == false) {
            if (diff_constraint < constraints->markers[5].points.size() && constraints->markers[5].points.size() >= 4) {
                //关闭超时定时
                timer_relocation.stop();
                base_status.robot.is_relocating = false;

                //重定位成功标志
                json_feedback["cmd_type"] = Json::Value("feedback");
                json_feedback["cmd"]      = Json::Value("reset_successful");
                // send
                mqtt_send_que.push(JSON_FEEDBACK);
                base_status.slam_loc_info.carto_status = true;
            }
        } else {
        }
        diff_constraint = constraints->markers[5].points.size();
    }
}

/**
 * @brief 轨迹停止回调函数
 *
 * 处理轨迹规划中的停止状态,根据状态值控制避障定时器和错误状态。
 *
 * @param status 轨迹停止状态
 */
void trajectory_stop_callback(const std_msgs::UInt8 &status) {
    static bool track_stop_time_flag = false;
    if (status.data == 0) {
        if (base_status.robot.sub_error == 10 &&
            (base_status.robot.mode == MODE_TRACKING || base_status.robot.mode == MODE_MULTI_TASK || base_status.robot.mode == MODE_ORDER_POINTS_NAV ||
             base_status.robot.mode == MODE_RANDOM_POINTS_NAV || base_status.robot.mode == MODE_ORDER_TASK_POINTS_NAV || base_status.robot.mode == MODE_RANDOM_TASK_POINTS_NAV)) {
            //轨迹模式避障停车
            base_status.robot.main_error = base_status.robot.mode;
            base_status.robot.sub_error  = 0;
            // 绕障恢复：记录机器人当前位置和轨迹起点信息
            PLOG_INFO << "[绕障恢复] robot_pos=(" << base_status.pose.x << ", " << base_status.pose.y
                      << ") yaw=" << base_status.pose.yaw
                      << " next_traj_point=(" << next_nav_point.pose.position.x << ", " << next_nav_point.pose.position.y << ")"
                      << " pending_sub_traj_size=" << pending_sub_trajectory.poses.size();
        }
        timer_track_stop.stop();
        track_stop_time_flag = false;
    } else {
        //不等于0开启避障定时
        if (setting_of_navigation_tracking_mode.half_path_pause_time != 0 && track_stop_time_flag == false) {
            timer_track_stop.setPeriod(ros::Duration(setting_of_navigation_tracking_mode.half_path_pause_time), true);
            timer_track_stop.start();
            track_stop_time_flag = true;
            // ROS_WARN("track time start:%d",track.track_stop_time);
            PLOG_WARNING << "track time start:" << setting_of_navigation_tracking_mode.half_path_pause_time;
        }
        if (base_status.robot.mode == MODE_TRACKING || base_status.robot.mode == MODE_MULTI_TASK || base_status.robot.mode == MODE_ORDER_POINTS_NAV ||
            base_status.robot.mode == MODE_RANDOM_POINTS_NAV || base_status.robot.mode == MODE_ORDER_TASK_POINTS_NAV || base_status.robot.mode == MODE_RANDOM_TASK_POINTS_NAV) {
            //轨迹模式避障停车
            base_status.robot.main_error = base_status.robot.mode;
            base_status.robot.sub_error  = 10;
            // 绕障开始：记录机器人当前位置、轨迹起点坐标及子轨迹信息
            double dist_to_traj_start = sqrt(
                pow(base_status.pose.x - next_nav_point.pose.position.x, 2) +
                pow(base_status.pose.y - next_nav_point.pose.position.y, 2));

            // 查找轨迹上距离机器人最近的点（用于调试绕障时判断自身位于轨迹的位置和下标索引）
            {
                Json::Reader reader;
                std::ifstream ifs(trajectory_point_filename.c_str(), std::ifstream::in);
                if (ifs.is_open() && reader.parse(ifs, json_trajectory_point_list)) {
                    ifs.close();
                    int traj_id = setting_of_navigation_tracking_mode.start_trajectory_point_index;
                    if (json_trajectory_point_list.isMember("track_dis") &&
                        traj_id >= 0 && traj_id < (int)json_trajectory_point_list["track_dis"].size() &&
                        json_trajectory_point_list["track_dis"][traj_id].size() > 0) {
                        int traj_size = json_trajectory_point_list["track_dis"][traj_id].size();
                        int nearest_i = -1;
                        double nearest_dist = 1e9;
                        for (int i = 0; i < traj_size; i++) {
                            double px = json_trajectory_point_list["track_dis"][traj_id][i]["x"].asDouble();
                            double py = json_trajectory_point_list["track_dis"][traj_id][i]["y"].asDouble();
                            double d2 = pow(px - base_status.pose.x, 2) + pow(py - base_status.pose.y, 2);
                            if (d2 < nearest_dist) {
                                nearest_dist = d2;
                                nearest_i = i;
                            }
                        }
                        if (nearest_i >= 0) {
                            double nearest_px = json_trajectory_point_list["track_dis"][traj_id][nearest_i]["x"].asDouble();
                            double nearest_py = json_trajectory_point_list["track_dis"][traj_id][nearest_i]["y"].asDouble();
                            PLOG_WARNING << "[绕障开始-轨迹最近点] track_id=" << traj_id
                                        << " nearest_index=" << nearest_i
                                        << " nearest_pos=(" << nearest_px << "," << nearest_py << ")"
                                        << " 距最近点距离=" << sqrt(nearest_dist) << "m";
                        }
                    }
                }
            }

            std::string sub_traj_start_info = "无子轨迹";
            if (pending_sub_trajectory.poses.size() > 0) {
                char buf[256];
                snprintf(buf, sizeof(buf), "子轨迹起点=(%.3f, %.3f)",
                         pending_sub_trajectory.poses[0].position.x,
                         pending_sub_trajectory.poses[0].position.y);
                sub_traj_start_info = std::string(buf);
            }
            PLOG_WARNING << "[绕障开始] robot_pos=(" << base_status.pose.x << ", " << base_status.pose.y
                        << ") yaw=" << base_status.pose.yaw
                        << " 距轨迹起点距离=" << dist_to_traj_start << "m [阈值1.5m判断]"
                        << " next_traj_point=(" << next_nav_point.pose.position.x << ", " << next_nav_point.pose.position.y << ")"
                        << " " << sub_traj_start_info;
        }
    }
}

/**
 * @brief 电池管理系统信息回调函数
 *
 * 处理电池管理系统的数据,包括电压、电流、温度、容量等信息。
 *
 * @param status BMS状态数据
 */
void bms_info_callback(const ros_bms_msg::bms::ConstPtr &status) {
    base_status.bms.voltage            = status->voltage / 10.0;
    base_status.bms.current            = status->current / 10.0;
    base_status.bms.status             = status->status;
    base_status.bms.tem                = status->tem;
    base_status.bms.remaining_capacity = status->remaining_capacity;
    base_status.bms.error              = status->error;
    base_status.bms.soc                = status->soc;
}

/**
 * @brief 半交通路径回调函数
 *
 * 处理半交通路径规划结果,将路径点转换为PoseArray格式并发布。
 *
 * @param path 路径规划结果
 */
void half_traffic_path_callback(const nav_msgs::Path &path) {
    geometry_msgs::PoseArray track_point;
    for (int i = 0; i < path.poses.size(); i++) {
        track_point.poses.push_back(path.poses[i].pose);
    }
    pub_trajectory_point.publish(track_point);

    /*
    if(path.poses.size() && nav.path_mode_flag )
    {
         //设置轨迹模式
        //set_trajectory_goal();
         //设置轨迹模式true
        ros::param::set("/move_base/TebLocalPlannerROS/trajectory_mode",true);

        geometry_msgs::PoseStamped goal;
        //设置frame
        goal.header.frame_id= "map";
        //设置时刻
        goal.header.stamp=ros::Time::now();
        goal.pose.position.x= 0;
        goal.pose.position.y= 0;
        goal.pose.position.z= 0;
        goal.pose.orientation.z= 0;
        goal.pose.orientation.w= 1;
        goal_pub.publish(goal);
        PLOG_INFO<<"half traffic plan the zero goal "<<nav.path_mode_flag;
    }
    else
    {
        //ROS_ERROR(" half_traffic_path is empty! will not goto");
        PLOG_ERROR<<" half_traffic_path is empty! will not goto";
    }*/
    if (path.poses.size() && setting_of_navigation.is_tracking_mode) {
    } else {
        // ROS_ERROR(" half_traffic_path is empty! will not goto");
        PLOG_ERROR << " half_traffic_path is empty! will not goto";
    }
}
/**
 * @brief 半反馈回调函数
 *
 * 处理半交通规划的反馈信息,当规划失败时设置错误状态。
 *
 * @param msg 反馈消息
 */
void half_feedback_callback(const std_msgs::String::ConstPtr &msg) {
    //轨道规划失败
    if (msg->data == "false") {
        base_status.robot.main_error = base_status.robot.mode;
        base_status.robot.sub_error  = 12;
        base_status.robot.mode       = MODE_ERROR;
        //失败尝试反馈
        push_task_feedback_data_to_mqtt_send_que(
            "nav",
            0,
            "",
            "failure",
            next_nav_point.pose.position.x,
            next_nav_point.pose.position.y,
            tf2::getYaw(next_nav_point.pose.orientation),
            base_status.pose.x,
            base_status.pose.y,
            base_status.pose.yaw);
    }
}

/**
 * @brief 全局反馈回调函数
 *
 * 处理全局路径规划的反馈信息,设置轨迹模式并发布目标点。
 *
 * @param msg 全局反馈消息
 */
void global_feedback_callback(const std_msgs::Int8::ConstPtr &msg) {
    if (setting_of_navigation.is_tracking_mode) {
        //设置轨迹模式
        // set_trajectory_goal();
        //设置轨迹模式true
        ros::param::set("/move_base/TebLocalPlannerROS/trajectory_mode", true);

        geometry_msgs::PoseStamped goal;
        //设置frame
        goal.header.frame_id = "map";
        //设置时刻
        goal.header.stamp       = ros::Time::now();
        goal.pose.position.x    = next_nav_point.pose.position.x;
        goal.pose.position.y    = next_nav_point.pose.position.y;
        goal.pose.position.z    = 0;
        goal.pose.orientation.z = next_nav_point.pose.orientation.z;
        goal.pose.orientation.w = next_nav_point.pose.orientation.w;

        pub_next_navigation_point.publish(goal);
        PLOG_INFO << "half traffic plan the zero goal " << setting_of_navigation.is_tracking_mode;
    }
}

/**
 * @brief move_base/status 回调函数
 *
 * 监控move_base/status的状态,在空闲模式下确保能正确取消正在进行的导航任务。
 *
 * @param status move_base/status状态数组
 */
void callback_move_base_status(const actionlib_msgs::GoalStatusArray::ConstPtr &status) {
    if (base_status.robot.mode == MODE_FREE) {
        for (int i = 0; i < status->status_list.size(); i++) {
            if (status->status_list[i].status == 1) {
                cancel_navigation();
                break;
            }
        }
        if (base_status.robot.sub_error == 10) {
            base_status.robot.sub_error = 0;
        }
    }
}

/**
 * @brief move_base结果回调函数
 *
 * 处理move_base导航任务的执行结果,根据不同状态设置相应的错误处理和任务反馈。
 *
 * @param result move_base执行结果
 */
void callback_move_base_result(const move_base_msgs::MoveBaseActionResult::ConstPtr &result) {
    // 记录不同模式下连续失败的次数,实现重试机制（用char内存占用更小)
    static unsigned char error_time_order_interestring_point_navigation = 0;
    static unsigned char error_time_random_interesting_point_navigation = 0;
    static unsigned char error_time_charge                              = 0;
    static unsigned char error_time_multi_task_navigation               = 0;

    if (result->status.status == actionlib_msgs::GoalStatus::SUCCEEDED) {
        PLOG_WARNING << "the goal err X:" << fabs(next_nav_point.pose.position.x - base_status.pose.x) << "    Y:" << fabs(next_nav_point.pose.position.y - base_status.pose.y)
                     << "    Yaw:" << fabs(tf2::getYaw(next_nav_point.pose.orientation) - base_status.pose.yaw);
        // 静态变量,重新赋值
        error_time_order_interestring_point_navigation = 0;
        error_time_random_interesting_point_navigation = 0;
        error_time_charge                              = 0;
        switch (base_status.robot.mode) {
        case MODE_FREE: {
            break;
        }
        case MODE_SIGLE_POINT_NAV: //单次导航模式下（一个目标点）
        {
            // 检查是否需要导航到轨迹起点
            if(need_nav_to_trajectory_start && pending_sub_trajectory.poses.size() > 0)
            {
                // 记录时间戳：导航到子轨迹起点成功
                ros::Time nav_success_time = ros::Time::now();
                char time_str_success[64];
                time_t raw_time_s = nav_success_time.sec;
                struct tm* time_info_s = localtime(&raw_time_s);
                strftime(time_str_success, sizeof(time_str_success), "%Y-%m-%d %H:%M:%S", time_info_s);
                PLOG_WARNING << "[绕障时间戳] 导航到子轨迹起点成功: " << time_str_success
                            << "." << (int)(nav_success_time.toNSec() / 1000000) % 1000
                            << " robot_pos=(" << base_status.pose.x << "," << base_status.pose.y << ")"
                            << " target_pos=(" << next_nav_point.pose.position.x << "," << next_nav_point.pose.position.y << ")";

                // 到达新起点,切换到轨迹模式并发布子轨迹

                // 记录时间戳：发布子轨迹
                ros::Time publish_time = ros::Time::now();
                char time_str_pub[64];
                time_t raw_time_p = publish_time.sec;
                struct tm* time_info_p = localtime(&raw_time_p);
                strftime(time_str_pub, sizeof(time_str_pub), "%Y-%m-%d %H:%M:%S", time_info_p);

                // 发布子轨迹
                pub_trajectory_point.publish(pending_sub_trajectory);
                ros::param::set("/move_base/TebLocalPlannerROS/plan_need_clear", true);

                // 设置子轨迹的终点为目标
                int sub_size = pending_sub_trajectory.poses.size();
                next_nav_point.pose = pending_sub_trajectory.poses[sub_size-1];

                // 切换到轨迹模式
                set_trajectory_goal();
                base_status.robot.mode = MODE_TRACKING;

                // 记录时间戳：控制器启动
                ros::Time controller_start_time = ros::Time::now();
                char time_str_controller[64];
                time_t raw_time_c = controller_start_time.sec;
                struct tm* time_info_c = localtime(&raw_time_c);
                strftime(time_str_controller, sizeof(time_str_controller), "%Y-%m-%d %H:%M:%S", time_info_c);
                PLOG_WARNING << "[绕障时间戳] 控制器启动: " << time_str_controller
                            << "." << (int)(controller_start_time.toNSec() / 1000000) % 1000;

                // 记录时间戳：轨迹模式恢复/启动
                ros::Time traj_mode_time = ros::Time::now();
                char time_str_traj[64];
                time_t raw_time_t = traj_mode_time.sec;
                struct tm* time_info_t = localtime(&raw_time_t);
                strftime(time_str_traj, sizeof(time_str_traj), "%Y-%m-%d %H:%M:%S", time_info_t);
                PLOG_WARNING << "[绕障时间戳] 轨迹模式恢复/启动: " << time_str_traj
                            << "." << (int)(traj_mode_time.toNSec() / 1000000) % 1000;

                // 计算各阶段耗时（以开始导航为起点）
                double nav_duration = (nav_success_time - nav_to_sub_traj_start_time).toSec();
                double publish_duration = (publish_time - nav_to_sub_traj_start_time).toSec();
                double controller_start_duration = (controller_start_time - nav_success_time).toSec();
                double traj_duration = (traj_mode_time - nav_to_sub_traj_start_time).toSec();
                PLOG_WARNING << "[绕障耗时统计] 导航到子轨迹起点: " << nav_duration << "s"
                            << " | 发布子轨迹(累计): " << publish_duration << "s"
                            << " | 到达起点到控制器启动: " << controller_start_duration << "s"
                            << " | 轨迹模式恢复(累计): " << traj_duration << "s";
                
                // 清除标志和重试计数器
                need_nav_to_trajectory_start = false;
                nav_to_trajectory_start_retry_count = 0;
                pending_sub_trajectory.poses.clear();
                // 停止停滞看门狗
                timer_nav_to_traj_watchdog.stop();
                
                PLOG_WARNING << "Switched to trajectory mode, sub trajectory published with " << sub_size << " points";
            }
            else
            {
                base_status.robot.mode = MODE_FREE;
                push_task_feedback_data_to_mqtt_send_que(
                    "point",
                    0,
                    "",
                    "success",
                    next_nav_point.pose.position.x,
                    next_nav_point.pose.position.y,
                    tf2::getYaw(next_nav_point.pose.orientation),
                    base_status.pose.x,
                    base_status.pose.y,
                    base_status.pose.yaw);
            }
            break;
        }
        case MODE_ORDER_POINTS_NAV: //顺序巡航模式
        {
            error_time_order_interestring_point_navigation = 0;
            // 低电量优先回充：到点/准备前往下一点时检查电量
            if (setting_of_system.go_power_check && base_status.sensor.chassis == true) {
                double power = (base_status.robot.power - setting_of_system.power_min) / (setting_of_system.power_max - setting_of_system.power_min) * 100;
                if (power < setting_of_system.go_power && base_status.robot.charge_status != 4) {
                    PLOG_WARNING << "power is low at order nav, go charge first. power:" << power;
                    start_charging_task(setting_of_system.go_charge_error_time);
                    break;
                }
            }
            // 非轨道模式下,默认走完最后一个顺序巡航点后回充
            if (setting_of_navigation.is_tracking_mode == false && json_interesting_point_list["point"].size() > 0) {
                if (order_interesting_point_index >= json_interesting_point_list["point"].size() - 1) {
                    PLOG_WARNING << "order nav finished last point, go charge.";
                    start_charging_task(setting_of_system.go_charge_error_time);
                    break;
                }
            }
            // 轨道模式下
            // 如果设置循环导航
            // TODO:
            // 这里代码写得跟屎一样,都不知道他为什么这样搞,人才代码。看下后面能不能修吧
            if (setting_of_navigation.is_circular_navigation) {
                // 开启定时器,停留在这个位置 move_base_timer中预先设置的时间
                timer_move_base.start();
                // ROS_WARN("will order go to next cruise
                // point:%.1f",setting.move_base_timer);
                PLOG_WARNING << "will order go to next cruise point:" << order_interesting_point_index;
                cout << "准备顺序前往下一个巡航点:" << order_interesting_point_index << endl;
                cout << "------------------------------------------------------"
                        "-----"
                        "---------"
                     << endl;
            } else {
                base_status.robot.mode = MODE_FREE;
                // ROS_WARN("arrive the point,the task is
                // done:%.1f",setting.move_base_timer);
                PLOG_WARNING << "arrive the point,the task is done:" << order_interesting_point_index;
                cout << "-----------------------------------------------------"
                        "---------------"
                     << endl;
            }

            // 向mqtt反馈
            push_task_feedback_data_to_mqtt_send_que(
                "nav",
                order_interesting_point_index,
                "",
                "success",
                next_nav_point.pose.position.x,
                next_nav_point.pose.position.y,
                tf2::getYaw(next_nav_point.pose.orientation),
                base_status.pose.x,
                base_status.pose.y,
                base_status.pose.yaw);
            break;
        }
        case MODE_RANDOM_POINTS_NAV: //随机巡航模式
        {
            error_time_random_interesting_point_navigation = 0;
            // alarm(move_base_timer);
            if (setting_of_navigation.is_circular_navigation) {
                timer_move_base.start();

                // ROS_WARN("will random go to next cruise
                // point:%.1f",setting.move_base_timer);
                PLOG_WARNING << "will random go to next cruise point:" << random_interesting_point_index;
                cout << "准备随机前往下一个巡航点:" << random_interesting_point_index << endl;
                cout << "-------------------------------------------------------"
                        "-------------"
                     << endl;
            } else {
                base_status.robot.mode = MODE_FREE;
                // ROS_WARN("arrive the point,the task is
                // done:%.1f",setting.move_base_timer);
                PLOG_WARNING << "arrive the point,the task is done:" << random_interesting_point_index;
                cout << "-----------------------------------------------------"
                        "---------------"
                     << endl;
            }

            //成功反馈
            push_task_feedback_data_to_mqtt_send_que(
                "nav",
                random_interesting_point_index,
                "",
                "success",
                next_nav_point.pose.position.x,
                next_nav_point.pose.position.y,
                tf2::getYaw(next_nav_point.pose.orientation),
                base_status.pose.x,
                base_status.pose.y,
                base_status.pose.yaw);
            break;
        }
        case MODE_TRACKING: //轨迹模式
        {
            bool trajectory_mode;
            ros::param::get("/move_base/TebLocalPlannerROS/trajectory_mode", trajectory_mode);

            //到达起点
            if (trajectory_mode == false) {
                timer_move_base.setPeriod(ros::Duration(2.0), true);
                timer_move_base.start();

                // 记录时间戳：到达主轨迹起点
                ros::Time main_traj_start_time = ros::Time::now();
                char time_str_main_traj[64];
                time_t raw_time_m = main_traj_start_time.sec;
                struct tm* time_info_m = localtime(&raw_time_m);
                strftime(time_str_main_traj, sizeof(time_str_main_traj), "%Y-%m-%d %H:%M:%S", time_info_m);
                PLOG_WARNING << "[主轨迹时间戳] 到达主轨迹起点: " << time_str_main_traj
                            << "." << (int)(main_traj_start_time.toNSec() / 1000000) % 1000
                            << " robot_pos=(" << base_status.pose.x << "," << base_status.pose.y << ")";

                // ROS_WARN("will do Trajectory task");
                PLOG_WARNING << "will do Trajectory task";
                cout << "到达起点准备循迹:" << endl;
                cout << "------------------------------------------------------"
                        "-----"
                        "---------"
                     << endl;

                //到达轨迹起点
                if (setting_of_navigation_tracking_mode.is_positive_dir == false) {
                    push_task_feedback_data_to_mqtt_send_que(
                        "track",
                        setting_of_navigation_tracking_mode.start_trajectory_point_index,
                        "forward",
                        "process",
                        next_nav_point.pose.position.x,
                        next_nav_point.pose.position.y,
                        tf2::getYaw(next_nav_point.pose.orientation),
                        base_status.pose.x,
                        base_status.pose.y,
                        base_status.pose.yaw);
                } else {
                    push_task_feedback_data_to_mqtt_send_que(
                        "track",
                        setting_of_navigation_tracking_mode.start_trajectory_point_index,
                        "back",
                        "process",
                        next_nav_point.pose.position.x,
                        next_nav_point.pose.position.y,
                        tf2::getYaw(next_nav_point.pose.orientation),
                        base_status.pose.x,
                        base_status.pose.y,
                        base_status.pose.yaw);
                }
            }
            //循迹结束
            else {
                //轨迹模式 到定时处理
                if (base_status.robot.mode == MODE_TRACKING) {
                    //轨迹循环
                    if (setting_of_navigation_tracking_mode.is_circular_navigation == true) {
                        int id = setting_of_navigation_tracking_mode.start_trajectory_point_index;
                        bool dir = setting_of_navigation_tracking_mode.is_positive_dir;  
                        start_track_first(id, dir);
                        //timer_move_base.setPeriod(ros::Duration(2.0), true);
                        //timer_move_base.start();
                    } else {
                        stop_track();
                    }
                }

                // ROS_WARN("Trajectory task is success");
                PLOG_WARNING << "Trajectory task is success";
                //成功反馈,轨迹运行完成
                push_task_feedback_data_to_mqtt_send_que(
                    "track",
                    setting_of_navigation_tracking_mode.start_trajectory_point_index,
                    "forward",
                    "success",
                    next_nav_point.pose.position.x,
                    next_nav_point.pose.position.y,
                    tf2::getYaw(next_nav_point.pose.orientation),
                    base_status.pose.x,
                    base_status.pose.y,
                    base_status.pose.yaw);
            }

            break;
        }
        case MODE_MULTI_TASK: //多任务模式 到定时处理
        {
            error_time_multi_task_navigation = 0;
            timer_move_base.setPeriod(ros::Duration(2.0), true);
            timer_move_base.start();
            // ROS_WARN("will order go to next task");
            PLOG_WARNING << "will order go to next task";
            cout << "准备随机前往下一个任务:" << endl;
            cout << "---------------------------------------------------------"
                    "-----------"
                 << endl;
            PLOG_WARNING << "will order go to next task";
            if (json_more_task["task"].size() == 0) {
                // ROS_ERROR("error have no task point");
                PLOG_ERROR << "error have no task point";
                base_status.robot.main_error = MODE_MULTI_TASK;
                base_status.robot.sub_error  = 7;
                base_status.robot.mode       = MODE_ERROR;
                return;
            }

            //读取任务
            if (json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["type"] == "nav") {
                push_task_feedback_data_to_mqtt_send_que(
                    "nav",
                    json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["id"].asInt(),
                    "",
                    "success",
                    next_nav_point.pose.position.x,
                    next_nav_point.pose.position.y,
                    tf2::getYaw(next_nav_point.pose.orientation),
                    base_status.pose.x,
                    base_status.pose.y,
                    base_status.pose.yaw);
            } else {
                push_task_feedback_data_to_mqtt_send_que(
                    "track",
                    json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["id"].asInt(),
                    "",
                    "process",
                    next_nav_point.pose.position.x,
                    next_nav_point.pose.position.y,
                    tf2::getYaw(next_nav_point.pose.orientation),
                    base_status.pose.x,
                    base_status.pose.y,
                    base_status.pose.yaw);
            }
            break;
        }
        case MODE_MULTI_TASK_PAUSE: //多任务暂停模式
        {
            break;
        }
        }
    }
    //失败
    else if (result->status.status == 4) {
        switch (base_status.robot.mode) {
        case MODE_FREE: //空闲模式下
        {
            base_status.robot.main_error = 0;
            base_status.robot.sub_error  = 0;
            break;
        }
        case MODE_SIGLE_POINT_NAV: //导航模式下
        {
            // 检查是否是导航到轨迹起点失败
            if(need_nav_to_trajectory_start)
            {
                nav_to_trajectory_start_retry_count++;
                PLOG_ERROR << "Failed to navigate to trajectory start point, retry count:" << nav_to_trajectory_start_retry_count;
                
                // 检查重试次数,如果超过限制则放弃
                if(nav_to_trajectory_start_retry_count > 5)
                {
                    PLOG_ERROR << "Exceeded max retry count for navigating to trajectory start point, giving up";
                    // 清除标志和待发布的子轨迹
                    need_nav_to_trajectory_start = false;
                    pending_sub_trajectory.poses.clear();
                    nav_to_trajectory_start_retry_count = 0;
                    // 回退到轨迹模式超时反馈逻辑
                    base_status.robot.main_error = MODE_TRACKING;
                    base_status.robot.sub_error = 0;
                    base_status.robot.mode = MODE_ERROR;
                    if(setting_of_navigation_tracking_mode.is_positive_dir == false)
                    {
                        push_task_feedback_data_to_mqtt_send_que(
                            "track", 
                            setting_of_navigation_tracking_mode.start_trajectory_point_index, 
                            "forward", 
                            "timeout",
                            next_nav_point.pose.position.x, 
                            next_nav_point.pose.position.y, 
                            tf2::getYaw(next_nav_point.pose.orientation), 
                            base_status.pose.x, 
                            base_status.pose.y, 
                            base_status.pose.yaw);
                    }
                    else
                    {
                        push_task_feedback_data_to_mqtt_send_que(
                            "track", 
                            setting_of_navigation_tracking_mode.start_trajectory_point_index, 
                            "back", 
                            "timeout",
                            next_nav_point.pose.position.x, 
                            next_nav_point.pose.position.y, 
                            tf2::getYaw(next_nav_point.pose.orientation), 
                            base_status.pose.x, 
                            base_status.pose.y, 
                            base_status.pose.yaw);
                    }
                }
                else
                {
                    // 当导航到子轨迹起点被障碍物遮挡时,尝试子轨迹中的下一个点
                    // 新增约束：下一个尝试点需要与当前失败点至少相距2m
                    bool found_new_point = false;
                    const double min_next_start_distance = 2.0;
                    const double failed_x = next_nav_point.pose.position.x;
                    const double failed_y = next_nav_point.pose.position.y;
                    
                    // 检查子轨迹是否还有足够的点
                    if(pending_sub_trajectory.poses.size() > 1)
                    {
                        // 移除当前失败的点（第一个点）
                        pending_sub_trajectory.poses.erase(pending_sub_trajectory.poses.begin());

                        // 找到与失败点至少相距2m的候选点,不满足条件的点直接跳过
                        while(!pending_sub_trajectory.poses.empty())
                        {
                            geometry_msgs::Pose candidate_pose = pending_sub_trajectory.poses[0];
                            double dx = candidate_pose.position.x - failed_x;
                            double dy = candidate_pose.position.y - failed_y;
                            double dist = sqrt(dx * dx + dy * dy);
                            if(dist >= min_next_start_distance)
                            {
                                geometry_msgs::Pose new_start_pose = candidate_pose;

                                // 确保方向与路径前进方向一致
                                int dir = (setting_of_navigation_tracking_mode.is_positive_dir == false) ? Forward_Direction : Reverse_Direction;
                                if(dir == Reverse_Direction && pending_sub_trajectory.poses.size() > 1)
                                {
                                    // 逆向运行时,使用第二个点的方向作为前进方向
                                    new_start_pose.orientation = pending_sub_trajectory.poses[1].orientation;
                                    PLOG_WARNING << "Adjusted start pose orientation to match reverse direction";
                                }

                                PLOG_WARNING << "Navigation to current start point failed, trying next point in sub-trajectory: ("
                                             << new_start_pose.position.x << "," << new_start_pose.position.y << "), distance from failed point:"
                                             << dist << "m";

                                // 使用非轨迹模式导航到新起点
                                ros::param::set("/move_base/TebLocalPlannerROS/trajectory_mode", false);

                                // 使用set_next_navigation_point函数导航到新起点（非轨迹模式）
                                set_next_navigation_point("map",
                                        new_start_pose.position.x,
                                        new_start_pose.position.y,
                                        new_start_pose.orientation.z,
                                        new_start_pose.orientation.w);

                                found_new_point = true;
                                // 重置看门狗基准
                                last_pose_for_traj_watchdog.position.x = base_status.pose.x;
                                last_pose_for_traj_watchdog.position.y = base_status.pose.y;
                                last_pose_for_traj_watchdog.orientation = tf::createQuaternionMsgFromYaw(base_status.pose.yaw);
                                nav_to_traj_last_move_time = ros::Time::now();
                                nav_to_traj_last_angle_move_time = ros::Time::now();
                                break;
                            }

                            pending_sub_trajectory.poses.erase(pending_sub_trajectory.poses.begin());
                        }
                    }
                    
                    if(!found_new_point)
                    {
                        PLOG_ERROR << "No more points in sub trajectory, giving up";
                        // 清除标志和待发布的子轨迹
                        need_nav_to_trajectory_start = false;
                        pending_sub_trajectory.poses.clear();
                        nav_to_trajectory_start_retry_count = 0;
                        // 停止停滞看门狗
                        timer_nav_to_traj_watchdog.stop();
                        // 回退到轨迹模式超时反馈逻辑
                        base_status.robot.main_error = MODE_TRACKING;
                        base_status.robot.sub_error = 0;
                        base_status.robot.mode = MODE_ERROR;
                        if(setting_of_navigation_tracking_mode.is_positive_dir == false)
                        {
                            push_task_feedback_data_to_mqtt_send_que(
                                "track", 
                                setting_of_navigation_tracking_mode.start_trajectory_point_index, 
                                "forward", 
                                "timeout",
                                next_nav_point.pose.position.x, 
                                next_nav_point.pose.position.y, 
                                tf2::getYaw(next_nav_point.pose.orientation), 
                                base_status.pose.x, 
                                base_status.pose.y, 
                                base_status.pose.yaw);
                        }
                        else
                        {
                            push_task_feedback_data_to_mqtt_send_que(
                                "track", 
                                setting_of_navigation_tracking_mode.start_trajectory_point_index, 
                                "back", 
                                "timeout",
                                next_nav_point.pose.position.x, 
                                next_nav_point.pose.position.y, 
                                tf2::getYaw(next_nav_point.pose.orientation), 
                                base_status.pose.x, 
                                base_status.pose.y, 
                                base_status.pose.yaw);
                        }
                    }
                }
            }
            else
            {
                base_status.robot.main_error = base_status.robot.mode;
                base_status.robot.sub_error  = 0;
                base_status.robot.mode       = MODE_FREE;
                //失败反馈
                push_task_feedback_data_to_mqtt_send_que(
                    "point",
                    0,
                    "",
                    "failure",
                    next_nav_point.pose.position.x,
                    next_nav_point.pose.position.y,
                    tf2::getYaw(next_nav_point.pose.orientation),
                    base_status.pose.x,
                    base_status.pose.y,
                    base_status.pose.yaw);
                PLOG_ERROR << "go to the point failure";
            }
            break;
        }
        case MODE_ORDER_POINTS_NAV: //顺序巡航模式
        {
            if (json_interesting_point_list["point"].size() == 0) {
                // ROS_ERROR("error have no interest point");
                PLOG_ERROR << "error have no interest point";
                base_status.robot.main_error = MODE_ORDER_POINTS_NAV;
                base_status.robot.sub_error  = 2;
                base_status.robot.mode       = MODE_ERROR;
                return;
            }

            //轨道模式下再次设置目标
            if (setting_of_navigation.is_tracking_mode == true) {
                bool trajectory_mode;
                ros::param::get("/move_base/TebLocalPlannerROS/trajectory_mode", trajectory_mode);

                if (trajectory_mode == true) {
                    set_trajectory_goal();
                }
                return;
            }

            error_time_order_interestring_point_navigation++;
            if (error_time_order_interestring_point_navigation < 2) {
                geometry_msgs::Quaternion goal_quat = tf::createQuaternionMsgFromYaw(json_interesting_point_list["point"][order_interesting_point_index]["z"].asDouble());
                set_next_navigation_point(
                    "map",
                    json_interesting_point_list["point"][order_interesting_point_index]["x"].asDouble(),
                    json_interesting_point_list["point"][order_interesting_point_index]["y"].asDouble(),
                    goal_quat.z,
                    goal_quat.w);
                // ROS_WARN("order error will again order go to cruise
                // point:%.1f",setting.move_base_timer);
                PLOG_WARNING << "order error will again order go to cruise point:" << order_interesting_point_index;
                cout << "导航错误准备再次前往巡航点:" << setting_of_system.move_base_pause_time_between_interesting_points << endl;
                cout << "-----------------------------------------------------"
                        "---------------"
                     << endl;

                //失败尝试反馈
                push_task_feedback_data_to_mqtt_send_que(
                    "nav",
                    order_interesting_point_index,
                    "",
                    "try",
                    next_nav_point.pose.position.x,
                    next_nav_point.pose.position.y,
                    tf2::getYaw(next_nav_point.pose.orientation),
                    base_status.pose.x,
                    base_status.pose.y,
                    base_status.pose.yaw);
            } else if (error_time_order_interestring_point_navigation == 2) {
                if (setting_of_navigation.is_circular_navigation) {
                    order_interesting_point_index += 1;
                }
                //循环
                if (order_interesting_point_index >= json_interesting_point_list["point"].size()) {
                    order_interesting_point_index = 0;
                }
                geometry_msgs::Quaternion goal_quat = tf::createQuaternionMsgFromYaw(json_interesting_point_list["point"][order_interesting_point_index]["z"].asDouble());
                set_next_navigation_point(
                    "map",
                    json_interesting_point_list["point"][order_interesting_point_index]["x"].asDouble(),
                    json_interesting_point_list["point"][order_interesting_point_index]["y"].asDouble(),
                    goal_quat.z,
                    goal_quat.w);
                // ROS_WARN("order error will  order go to next cruise
                // point:%.1f",setting.move_base_timer);
                PLOG_WARNING << "order error will  order go to next cruise point:" << order_interesting_point_index;
                cout << "导航错误准备前往下一个巡航点:" << setting_of_system.move_base_pause_time_between_interesting_points << endl;
                cout << "-----------------------------------------------------"
                        "---------------"
                     << endl;

                //失败尝试反馈
                push_task_feedback_data_to_mqtt_send_que(
                    "nav",
                    order_interesting_point_index,
                    "",
                    "try",
                    next_nav_point.pose.position.x,
                    next_nav_point.pose.position.y,
                    tf2::getYaw(next_nav_point.pose.orientation),
                    base_status.pose.x,
                    base_status.pose.y,
                    base_status.pose.yaw);
            } else {
                // ROS_WARN("order error three:%.1f",setting.move_base_timer);
                PLOG_ERROR << "order error three:" << setting_of_system.move_base_pause_time_between_interesting_points;
                cout << "导航第三次错误:" << setting_of_system.move_base_pause_time_between_interesting_points << endl;
                cout << "-----------------------------------------------------"
                        "---------------"
                     << endl;
                error_time_order_interestring_point_navigation = 0;

                base_status.robot.main_error = base_status.robot.mode;
                base_status.robot.sub_error  = 0;
                base_status.robot.mode       = MODE_ERROR;

                //失败尝试反馈
                push_task_feedback_data_to_mqtt_send_que(
                    "nav",
                    order_interesting_point_index,
                    "",
                    "failure",
                    next_nav_point.pose.position.x,
                    next_nav_point.pose.position.y,
                    tf2::getYaw(next_nav_point.pose.orientation),
                    base_status.pose.x,
                    base_status.pose.y,
                    base_status.pose.yaw);
            }

            break;
        }
        case MODE_RANDOM_POINTS_NAV: //随机巡航模式
        {
            if (json_interesting_point_list["point"].size() == 0) {
                // ROS_ERROR("error have no interest point");
                PLOG_ERROR << "error have no interest point";
                base_status.robot.main_error = MODE_RANDOM_POINTS_NAV;
                base_status.robot.sub_error  = 2;
                base_status.robot.mode       = MODE_ERROR;
                return;
            }

            //轨道模式下再次设置目标
            if (setting_of_navigation.is_tracking_mode == true) {
                bool trajectory_mode;
                ros::param::get("/move_base/TebLocalPlannerROS/trajectory_mode", trajectory_mode);

                if (trajectory_mode == true) {
                    set_trajectory_goal();
                }
                return;
            }

            error_time_random_interesting_point_navigation++;

            if (error_time_random_interesting_point_navigation < 2) {
                geometry_msgs::Quaternion goal_quat = tf::createQuaternionMsgFromYaw(json_interesting_point_list["point"][random_interesting_point_index]["z"].asDouble());
                set_next_navigation_point(
                    "map",
                    json_interesting_point_list["point"][random_interesting_point_index]["x"].asDouble(),
                    json_interesting_point_list["point"][random_interesting_point_index]["y"].asDouble(),
                    goal_quat.z,
                    goal_quat.w);
                // ROS_WARN("random error will again go to cruise
                // point:%.1f",setting.move_base_timer);
                PLOG_WARNING << "random error will again go to cruise point:" << random_interesting_point_index;
                cout << "导航错误准备再次前往巡航点:" << setting_of_system.move_base_pause_time_between_interesting_points << endl;
                cout << "-----------------------------------------------------"
                        "---------------"
                     << endl;

                //失败尝试反馈
                push_task_feedback_data_to_mqtt_send_que(
                    "nav",
                    random_interesting_point_index,
                    "",
                    "try",
                    next_nav_point.pose.position.x,
                    next_nav_point.pose.position.y,
                    tf2::getYaw(next_nav_point.pose.orientation),
                    base_status.pose.x,
                    base_status.pose.y,
                    base_status.pose.yaw);
            } else if (error_time_random_interesting_point_navigation == 2) {
                //失败尝试反馈
                push_task_feedback_data_to_mqtt_send_que(
                    "nav",
                    random_interesting_point_index,
                    "",
                    "try",
                    next_nav_point.pose.position.x,
                    next_nav_point.pose.position.y,
                    tf2::getYaw(next_nav_point.pose.orientation),
                    base_status.pose.x,
                    base_status.pose.y,
                    base_status.pose.yaw);

                int index = rand() % json_interesting_point_list["point"].size();
                if (setting_of_navigation.is_circular_navigation) {
                    random_interesting_point_index = index;
                }

                geometry_msgs::Quaternion goal_quat = tf::createQuaternionMsgFromYaw(json_interesting_point_list["point"][index]["z"].asDouble());
                set_next_navigation_point("map", json_interesting_point_list["point"][index]["x"].asDouble(), json_interesting_point_list["point"][index]["y"].asDouble(), goal_quat.z, goal_quat.w);
                // ROS_WARN("random error will go to next cruise
                // point:%.1f",setting.move_base_timer);
                PLOG_WARNING << "random error will go to next cruise point:" << index;
                cout << "导航错误准备随机前往下一个巡航点:" << setting_of_system.move_base_pause_time_between_interesting_points << endl;
                cout << "-----------------------------------------------------"
                        "---------------"
                     << endl;
            } else {
                // ROS_WARN("random error three:%.1f",setting.move_base_timer);
                PLOG_ERROR << "random error three" << setting_of_system.move_base_pause_time_between_interesting_points;
                cout << "导航第三次错误:" << setting_of_system.move_base_pause_time_between_interesting_points << endl;
                cout << "-----------------------------------------------------"
                        "---------------"
                     << endl;
                error_time_random_interesting_point_navigation = 0;
                base_status.robot.main_error                   = base_status.robot.mode;
                base_status.robot.sub_error                    = 0;
                base_status.robot.mode                         = MODE_ERROR;

                //失败尝试反馈
                push_task_feedback_data_to_mqtt_send_que(
                    "nav",
                    random_interesting_point_index,
                    "",
                    "failure",
                    next_nav_point.pose.position.x,
                    next_nav_point.pose.position.y,
                    tf2::getYaw(next_nav_point.pose.orientation),
                    base_status.pose.x,
                    base_status.pose.y,
                    base_status.pose.yaw);
            }

            break;
        }
        case MODE_GO_BACK_AND_CHARGING: //回冲模式
        {
            if (json_charge_point["point"].size() == 0) {
                // ROS_ERROR("error have no charge point");
                PLOG_ERROR << "error have no charge point";
                base_status.robot.main_error = MODE_GO_BACK_AND_CHARGING;
                base_status.robot.sub_error  = 2;
                base_status.robot.mode       = MODE_ERROR;
                return;
            }

            //轨道模式下再次设置目标
            if (setting_of_navigation.is_tracking_mode == true) {
                bool trajectory_mode;
                ros::param::get("/move_base/TebLocalPlannerROS/trajectory_mode", trajectory_mode);

                if (trajectory_mode == true) {
                    set_trajectory_goal();
                }
                return;
            }

            error_time_charge++;

            if (error_time_charge < setting_of_system.go_charge_error_time) {
                int                       index     = 0;
                geometry_msgs::Quaternion goal_quat = tf::createQuaternionMsgFromYaw(json_charge_point["point"][index]["z"].asDouble());
                set_next_navigation_point("map", json_charge_point["point"][index]["x"].asDouble(), json_charge_point["point"][index]["y"].asDouble(), goal_quat.z, goal_quat.w);

                // ROS_WARN("going charge error will again!");
                PLOG_WARNING << "going charge error will again!";
                cout << "回充错误将再次回充！" << endl;
                cout << "-----------------------------------------------------"
                        "---------------"
                     << endl;

                //失败尝试反馈
                push_task_feedback_data_to_mqtt_send_que(
                    "charge",
                    0,
                    "",
                    "try",
                    next_nav_point.pose.position.x,
                    next_nav_point.pose.position.y,
                    tf2::getYaw(next_nav_point.pose.orientation),
                    base_status.pose.x,
                    base_status.pose.y,
                    base_status.pose.yaw);
            } else {
                // ROS_WARN("going charge error!:%d",charge_error);
                PLOG_ERROR << "going charge error!:" << error_time_charge;
                cout << "回充错误" << error_time_charge << endl;
                cout << "-----------------------------------------------------"
                        "---------------"
                     << endl;
                error_time_charge            = 0;
                base_status.robot.main_error = base_status.robot.mode;
                base_status.robot.sub_error  = 0;
                base_status.robot.mode       = MODE_ERROR;

                //失败尝试反馈
                push_task_feedback_data_to_mqtt_send_que(
                    "charge",
                    0,
                    "",
                    "failure",
                    next_nav_point.pose.position.x,
                    next_nav_point.pose.position.y,
                    tf2::getYaw(next_nav_point.pose.orientation),
                    base_status.pose.x,
                    base_status.pose.y,
                    base_status.pose.yaw);
            }

            break;
        }
        case MODE_TRACKING: //轨迹模式
        {
            bool trajectory_mode;
            ros::param::get("/move_base/TebLocalPlannerROS/trajectory_mode", trajectory_mode);

            if (trajectory_mode == true) {
                set_trajectory_goal();
            } else {
                base_status.robot.main_error = base_status.robot.mode;
                base_status.robot.sub_error  = 3;
                base_status.robot.mode       = MODE_ERROR;

                //到达轨迹起点失败
                if (setting_of_navigation_tracking_mode.is_positive_dir == false) {
                    push_task_feedback_data_to_mqtt_send_que(
                        "track",
                        setting_of_navigation_tracking_mode.start_trajectory_point_index,
                        "forward",
                        "failure",
                        next_nav_point.pose.position.x,
                        next_nav_point.pose.position.y,
                        tf2::getYaw(next_nav_point.pose.orientation),
                        base_status.pose.x,
                        base_status.pose.y,
                        base_status.pose.yaw);
                } else {
                    push_task_feedback_data_to_mqtt_send_que(
                        "track",
                        setting_of_navigation_tracking_mode.start_trajectory_point_index,
                        "back",
                        "failure",
                        next_nav_point.pose.position.x,
                        next_nav_point.pose.position.y,
                        tf2::getYaw(next_nav_point.pose.orientation),
                        base_status.pose.x,
                        base_status.pose.y,
                        base_status.pose.yaw);
                }
                PLOG_WARNING << "goto trajectory failure";
            }
            break;
        }
        case MODE_MULTI_TASK: //多任务模式 到定时处理
        {
            bool trajectory_mode;
            ros::param::get("/move_base/TebLocalPlannerROS/trajectory_mode", trajectory_mode);

            if (trajectory_mode == true) {
                set_trajectory_goal();
            } else {
                error_time_multi_task_navigation++;
                if (error_time_multi_task_navigation < 2) {
                    set_next_navigation_point("map", next_nav_point.pose.position.x, next_nav_point.pose.position.y, next_nav_point.pose.orientation.z, next_nav_point.pose.orientation.w);
                    // ROS_WARN("more task go cruise point error will again go
                    // to cruise point:%d",more_error);
                    PLOG_WARNING << "more task go cruise point error will "
                                    "again go to cruise point:"
                                 << error_time_multi_task_navigation;
                    cout << "多任务前往目标点错误准备再次前往巡航点:" << setting_of_system.move_base_pause_time_between_interesting_points << endl;
                    cout << "--------------------------------------------------"
                            "------------------"
                         << endl;
                } else {
                    error_time_multi_task_navigation = 0;
                    // ROS_WARN("more task error
                    // :%.1f",setting.move_base_timer);
                    PLOG_ERROR << "more task error :" << setting_of_system.move_base_pause_time_between_interesting_points;
                    cout << "多任务导航错误:" << setting_of_system.move_base_pause_time_between_interesting_points << endl;
                    cout << "--------------------------------------------------"
                            "------------------"
                         << endl;
                    base_status.robot.main_error = base_status.robot.mode;
                    base_status.robot.sub_error  = 0;
                    base_status.robot.mode       = MODE_ERROR;
                }
            }
            break;
        }
        }
    }
    //取消
    else if (result->status.status == 6) {
        error_time_order_interestring_point_navigation = 0;
        error_time_random_interesting_point_navigation = 0;
        error_time_charge                              = 0;
        error_time_multi_task_navigation               = 0;
    }
}

// map信息反馈
/**
 * @brief 地图数据回调函数
 *
 * 处理地图数据,更新全局地图信息并设置处理标志。
 *
 * @param map 占据栅格地图数据
 */
void map_data_callback(const nav_msgs::OccupancyGrid::ConstPtr &map) {
    map_msg.info                            = map->info;
    map_msg.data                            = map->data;
    process_ros_callback_flag.map_data_flag = true;
    map_send_index                          = 0;
}

/**
 * @brief 处理地图数据并准备发布
 *
 * 将地图数据转换为JSON格式,支持建图模式下的数据压缩和导航模式下的分包发送。
 */
void update_and_push_map_data_to_mqtt_send_que() {
    Json::Value pose_of_map_origin;
    Json::Value data;

    // 获取地图原点位姿信息
    double         yaw_of_map_origin = 0.0;
    tf::Quaternion q;
    tf::quaternionMsgToTF(map_msg.info.origin.orientation, q);
    yaw_of_map_origin         = tf::getYaw(q);
    pose_of_map_origin["yaw"] = Json::Value(round_to_three_decimals(yaw_of_map_origin));
    pose_of_map_origin["x"]   = Json::Value(map_msg.info.origin.position.x);
    pose_of_map_origin["y"]   = Json::Value(map_msg.info.origin.position.y);

    // 获取地图数据
    if (base_status.robot.mode == MODE_MAPPING) {
        //建图模式下,数据压缩
        json_map["mode"] = Json::Value(1); // 建图模式设置为1,其他模式设置为0
        // 将8个地图格子的状态用1个字节的8个位表示
        for (int i = 0; i < map_msg.data.size(); i += 8) {
            unsigned char num      = 0;
            unsigned char tem_data = 0;
            for (int j = 0; j < 8; j++) {
                if (map_msg.data[i + j] == -1 || map_msg.data[i + j] == 0) {
                } else {
                    num = 0x01;
                    num <<= j;
                    tem_data |= num;
                }
            }
            data.append(Json::Value(tem_data));
        }
    } else {
        // 分包存储,每次最多发送10w数据 100000/1024=100kb
        json_map["mode"] = Json::Value(0);
        for (int i = map_send_index; i < map_send_index + 100000 && i < map_msg.data.size(); i++) {
            data.append(Json::Value(map_msg.data[i]));
        }
    }

    // 更新json_map,准备向上位机发送数据
    json_map["cmd_type"]   = Json::Value("map");
    json_map["resolution"] = Json::Value(map_msg.info.resolution);
    json_map["width"]      = Json::Value(map_msg.info.width);
    json_map["height"]     = Json::Value(map_msg.info.height);
    json_map["pose"]       = pose_of_map_origin;
    json_map["data"]       = data;

    bool have_map_flag = false;
    // 遍历队列,判断队列中是否还有没有处理的JSON_MAP数据,如果有,则这次不再进行传输
    // TODO: 但是这里遍历判断的逻辑感觉有点不安全,所以暂时注释处理。
    int send_que_size = mqtt_send_que.size();
    for (int i = 0; i < send_que_size; i++) {
        if (mqtt_send_que.front() == JSON_MAP) {
            //队列中还有未发送的map
            have_map_flag = true;
        }
        mqtt_send_que.push(mqtt_send_que.front());
        mqtt_send_que.pop();
    }

    if (have_map_flag == false) {
        mqtt_send_que.push(JSON_MAP);
    }
}

//激光扫描数据
sensor_msgs::LaserScan scan_msg;
/**
 * @brief 激光扫描数据回调函数
 *
 * 处理激光雷达扫描数据,复制扫描参数并设置处理标志。
 *
 * @param scan 激光扫描数据
 */
void laser_scan_callback(const sensor_msgs::LaserScan::ConstPtr &scan) {
    scan_msg.angle_min       = scan->angle_min;
    scan_msg.angle_max       = scan->angle_max;
    scan_msg.angle_increment = scan->angle_increment;
    scan_msg.time_increment  = scan->time_increment;
    scan_msg.scan_time       = scan->scan_time;
    scan_msg.range_min       = scan->range_min;
    scan_msg.range_max       = scan->range_max;
    scan_msg.ranges.clear();
    for (int i = 0; i < scan->ranges.size(); i++) {
        scan_msg.ranges.push_back(scan->ranges[i]);
    }

    process_ros_callback_flag.scan_data_flag = true;
}

/**
 * @brief 处理激光扫描数据
 *
 * 将激光雷达扫描数据转换为JSON格式,支持雷达正装和倒装两种安装方式。
 */
void update_scan_data() {
    Json::Value hed;
    Json::Value ranges;
    Json::Value pose;

    base_status.sensor.laser = true;

    // 获取hed数据
    hed.append(Json::Value(scan_msg.angle_min));
    hed.append(Json::Value(scan_msg.angle_max));
    hed.append(Json::Value(scan_msg.angle_increment));
    hed.append(Json::Value(scan_msg.time_increment));
    hed.append(Json::Value(scan_msg.scan_time));
    hed.append(Json::Value(scan_msg.range_min));
    hed.append(Json::Value(scan_msg.range_max));

    // 获取pose数据
    tf::StampedTransform transform;
    tf::Quaternion       q;
    geometry_msgs::Pose  current_pose_ros;
    double               roll = 0.0, pitch = 0.0, yaw = 0.0;

    try {
        //得到坐标map和坐标laser之间的关系 多线雷达为laser1
        tf_listener_scan->waitForTransform("map", "laser", ros::Time(0), ros::Duration(0.2));
        tf_listener_scan->lookupTransform("map", "laser", ros::Time(0), transform);

        geometry_msgs::TransformStamped transform_pose;
        tf::transformStampedTFToMsg(transform, transform_pose);
        current_pose_ros.position.x  = transform.getOrigin().x();
        current_pose_ros.position.y  = transform.getOrigin().y();
        current_pose_ros.position.z  = 0.0;
        current_pose_ros.orientation = transform_pose.transform.rotation;

        tf::quaternionMsgToTF(current_pose_ros.orientation, q);

        tf::Matrix3x3(q).getRPY(roll, pitch, yaw);
        //有时候为-3.14原因还未找到可能是TF变换时候3.1415926大了一点点
        roll = fabs(roll);
        // printf("roll:%.2f pitch:%.2f yaw:%.2f\n",roll,pitch,yaw);

        pose["x"]   = Json::Value((current_pose_ros.position.x));
        pose["y"]   = Json::Value((current_pose_ros.position.y));
        pose["yaw"] = Json::Value(round_to_three_decimals(yaw));
    } catch (std::exception e) {
        pose["x"]   = Json::Value(0.0);
        pose["y"]   = Json::Value(0.0);
        pose["yaw"] = Json::Value(0.0);
        // ROS_WARN("cannot get laser pose!");
        PLOG_WARNING << "无法获取雷达坐标";
    }

    // 获取range数据
    // 判断翻滚角接近于3.14则为雷达倒装
    if (fabs(roll - 3.14) < 0.5) {
        // range  雷达倒装
        for (int i = scan_msg.ranges.size() - 1; i > 0; i -= 2) {
            if (scan_msg.ranges[i] > scan_msg.range_max) {
                ranges.append(0.0);
            } else {
                ranges.append(round_to_three_decimals(scan_msg.ranges[i]));
            }
        }
    } else {
        // ranges  雷达正装
        for (int i = 0; i < scan_msg.ranges.size(); i += 2) {
            if (scan_msg.ranges[i] > scan_msg.range_max) {
                ranges.append(Json::Value(0.0));
            } else {
                ranges.append(Json::Value(round_to_three_decimals(scan_msg.ranges[i])));
            }
        }
    }

    json_scan["cmd_type"] = Json::Value("scan");
    json_scan["hed"]      = hed;
    json_scan["pose"]     = pose;
    json_scan["ranges"]   = ranges;

    // 雷达数据定时传送,所以这里不进行推入,后续自动进行
}

/**
 * @brief AGV命令回调函数
 *
 * 处理AGV底盘状态信息,包括IMU状态、电源电压、运动状态、充电状态等。
 *
 * @param agv_msg AGV状态消息
 */
void agv_command_callback(const ros_agv3_msg::agv1::ConstPtr &agv_msg) {
    //获得状态
    if (agv_msg->AccZ) {
        base_status.sensor.imu = true;
    }
    base_status.sensor.chassis = true;
    base_status.robot.power    = agv_msg->Voltage / 10.0;
    base_status.robot.vx       = agv_msg->Vx;
    base_status.robot.vy       = 0.0;
    base_status.robot.omega    = agv_msg->Vz;
    if (SCAN_ICP_MATCH == 0) {
        base_status.robot.charge_status = (agv_msg->State >> 8) & 0xff;
    }
    base_status.robot.robot_status = agv_msg->State;
    switch (base_status.robot.charge_status) {
    case 0: {
        break;
    }
    case 1: {
        break;
    }
    // error
    case 2: {
        break;
    }
    case 3: {
        break;
    }
    //回充成功,正常接触
    case 4: {
        /*
           if(base_status.robot.status == Mod_Free)
           {
              base_status.robot.status = Mod_Charge;
           }*/
        break;
    }
    // error
    case 5: {
        break;
    }
    // error
    case 6: {
        break;
    }
    case 7: //退出
    {
        break;
    }
    }
}

#define Base_Width 1100 //轴距
/**
 * @brief 四轮车命令回调函数
 *
 * 处理四轮车底盘信息,更新机器人状态。
 *
 * @param four1_msg 四轮车消息指针
 */
void four_wheel_callback(const ros_four1_msg::four1::ConstPtr &four1_msg) {
    base_status.sensor.chassis      = true;
    base_status.robot.power         = four1_msg->Voltage / 10.0;
    base_status.robot.vx            = (four1_msg->FLSpeed + four1_msg->FRSpeed + four1_msg->BLSpeed + four1_msg->BRSpeed) / 4.0 / 1.0;
    base_status.robot.vy            = 0.0;
    base_status.robot.omega         = ((four1_msg->FRSpeed + four1_msg->BRSpeed) - (four1_msg->FLSpeed + four1_msg->BLSpeed)) / 2.0 / Base_Width;
    base_status.robot.charge_status = 0;
    base_status.robot.robot_status  = four1_msg->State;
}

/**
 * @brief PT命令回调函数
 *
 * 处理PT底盘信息,更新机器人状态。
 *
 * @param pt_msg PT消息指针
 */
void pt_command_callback(const ros_pt_msg::pt1::ConstPtr &pt_msg) {
    base_status.sensor.chassis = true;
    base_status.robot.power    = pt_msg->voltage;
    base_status.robot.vx       = (pt_msg->flwspeed + pt_msg->frwspeed + pt_msg->blwspeed + pt_msg->brwspeed) / 4.0 / 1.0;
    base_status.robot.vy       = 0.0;
    base_status.robot.omega    = ((pt_msg->frwspeed + pt_msg->brwspeed) - (pt_msg->flwspeed + pt_msg->blwspeed)) / 2.0 / Base_Width;
    // base_status.robot.charge = 0;
    if (SCAN_ICP_MATCH == 0) {
        base_status.robot.charge_status = (pt_msg->status >> 8) & 0xff;
    }
    base_status.robot.robot_status = pt_msg->status;
    //防撞杆促发,进入错误模式
    if (pt_msg->status & 0x1800) {
        base_status.robot.main_error = base_status.robot.mode;
        base_status.robot.sub_error  = 13;
        base_status.robot.mode       = MODE_ERROR;
    }
}

/**
 * @brief 四轮PT命令回调函数
 *
 * 处理四轮车PT底盘信息,更新机器人状态。
 *
 * @param pt_msg 四轮PT消息指针
 */
void four_wheel_pt_callback(const four_wheel_msgs::four_wheel::ConstPtr &pt_msg) {
    base_status.sensor.chassis = true;
    base_status.robot.power    = pt_msg->voltage;
    base_status.robot.vx       = pt_msg->linear_velocity * 1000;
    base_status.robot.omega    = pt_msg->angular_velocity;
    // base_status.robot.charge = 0;
    if (SCAN_ICP_MATCH == 0) {
        base_status.robot.charge_status = pt_msg->charge_state;
    }
    //防撞杆促发,进入错误模式
    if (pt_msg->front_collision) {
        base_status.robot.main_error = 0;
        base_status.robot.sub_error  = 13;
        base_status.robot.mode       = MODE_ERROR;
    }
}

/**
 * @brief DT命令回调函数
 *
 * 处理DT底盘信息,更新机器人状态。
 *
 * @param dt1_msg DT消息指针
 */
void dt_command_callback(const ros_dt_msg::dt1::ConstPtr &dt1_msg) {
    base_status.sensor.chassis = true;
    base_status.robot.power    = dt1_msg->Voltage / 10.0;
    base_status.robot.vx       = dt1_msg->Vx;
    base_status.robot.vy       = 0.0;
    base_status.robot.omega    = dt1_msg->Vz;
    base_status.robot.light12  = dt1_msg->Light12;
    // base_status.robot.charge = 0;
    if (SCAN_ICP_MATCH == 0) {
        base_status.robot.charge_status = (dt1_msg->State >> 8) & 0xff;
    }
    base_status.robot.robot_status = dt1_msg->State;
    //防撞杆促发,进入错误模式
    if (dt1_msg->State & 0x000c) {
        base_status.robot.main_error = base_status.robot.mode;
        base_status.robot.sub_error  = 13;
        base_status.robot.mode       = MODE_ERROR;
    }
}

/**
 * @brief AGV DT命令回调函数
 *
 * 处理AGV DT底盘信息,更新机器人状态。
 *
 * @param agv_msg AGV消息指针
 */
void agv_dt_callback(const agv_msgs::agv &agv_msg) {
    base_status.sensor.chassis = true;
    base_status.robot.power    = agv_msg.voltage;
    base_status.robot.vx       = agv_msg.linear_velocity * 1000;
    base_status.robot.vy       = 0.0;
    base_status.robot.omega    = agv_msg.angular_velocity;
#ifdef LASER_CHARGE
#else
    base_status.robot.charge_status = agv_msg.charge_state;
#endif
    base_status.robot.robot_status = agv_msg.charge_state;
    //防撞杆促发,进入错误模式
    if (agv_msg.front_collision || agv_msg.back_collision || agv_msg.drive_error || agv_msg.voltage_error) {
        base_status.robot.main_error = base_status.robot.mode;
        base_status.robot.sub_error  = 13;
        base_status.robot.mode       = MODE_ERROR;
    }
}

/**
 * @brief 全局路径回调函数
 *
 * 处理全局路径规划结果,将路径点转换为JSON格式并准备发布。
 *
 * @param path 全局路径规划结果
 */
void global_path_callback(const nav_msgs::Path::ConstPtr &path) {
    // Json::Value json_gloab_path;
    Json::Value point;
    Json::Value array;

    json_gloab_path["cmd_type"] = Json::Value("gloab_path");
    for (int i = 0; i < path->poses.size();) {
        point["x"] = Json::Value(round_to_three_decimals(path->poses[i].pose.position.x));
        point["y"] = Json::Value(round_to_three_decimals(path->poses[i].pose.position.y));
        array.append(point);

        if (setting_of_navigation.is_tracking_mode == true) {
            i += 1;
        } else {
            i += 16;
        }
    }
    json_gloab_path["point"] = array;
    // pub
    // send_que.push(5);
}

/**
 * @brief 局部路径回调函数
 *
 * 处理局部路径规划结果,进行坐标变换并转换为JSON格式。
 *
 * @param path 局部路径规划结果
 */
void local_path_callback(const nav_msgs::Path::ConstPtr &path) {
    geometry_msgs::PoseStamped Pose;

    // Json::Value json_local_path;
    Json::Value point;
    Json::Value array;

    json_local_path["cmd_type"] = Json::Value("local_path");
    for (int i = 0; i < path->poses.size(); i += 1) {
        try {
            tf_listener_local_planner->transformPose("map", path->poses[i], Pose);
        } catch (tf::TransformException ex) {
            // ROS_INFO("local path error!");
            PLOG_INFO << "local path error!";
            return;
        }

        point["x"] = Json::Value(round_to_three_decimals(Pose.pose.position.x));
        point["y"] = Json::Value(round_to_three_decimals(Pose.pose.position.y));
        array.append(point);
    }
    json_local_path["point"] = array;
    // pub
    // send_que.push(6);
}

/***********************************************************************************************************/

// ==================== 10. 网络和UDP函数 (Network and UDP Functions)
// ====================

/**
 * @brief 计算两点间的距离
 *
 * 使用欧几里德距离公式计算平面上两点之间的距离。
 *
 * @param x 第一个点的x坐标
 * @param y 第一个点的y坐标
 * @param cx 第二个点的x坐标
 * @param cy 第二个点的y坐标
 * @return 两点间的距离
 */
double calculate_distance(double x, double y, double cx, double cy) {
    double distance = sqrt((cx - x) * (cx - x) + (cy - y) * (cy - y));
    return distance;
}

/**
 * @brief 判断位姿跳跃
 *
 * 检测机器人位姿是否发生异常跳跃,如果检测到跳跃则重置定位状态（但是目前代码并没有进行定位重置）
 * 通过计算前后两帧位姿的距离来判断是否发生跳跃。
 */
void judege_pose_jumping(void) {
    tf::Quaternion             q;
    static geometry_msgs::Pose last_pose;
    static double              last_yaw          = 0.0;
    static int                 time_cnt          = 0;
    static bool                last_carto_status = false;

    if (base_status.robot.mode != MODE_MAPPING && base_status.slam_loc_info.carto_status == true) {
        double distance = calculate_distance(last_pose.position.x, last_pose.position.y, base_status.pose.x, base_status.pose.y);

        if (((abs(distance) > abs(base_status.robot.vx * 3.0 * 0.1) / 1000.0 + 0.1)) && time_cnt == 0) {
            LOG_WARNING << "位置发生跳跃:" << distance;

            // 这里已经写了重定位的数据,但是没有进行发送,之前的代码注释了
            geometry_msgs::PoseWithCovarianceStamped pose;
            pose.header.frame_id      = "map";
            pose.pose.pose.position.x = last_pose.position.x;
            pose.pose.pose.position.y = last_pose.position.y;

            geometry_msgs::Quaternion pose_quat = tf::createQuaternionMsgFromYaw(last_yaw);

            pose.pose.pose.orientation.z = pose_quat.z;
            pose.pose.pose.orientation.w = pose_quat.w;

            float factorPos                 = 0.03;
            float factorRot                 = 0.1;
            pose.pose.covariance[6 * 0 + 0] = (0.5 * 0.5) * factorPos;
            pose.pose.covariance[6 * 1 + 1] = (0.5 * 0.5) * factorPos;
            pose.pose.covariance[6 * 3 + 3] = (M_PI / 12.0 * M_PI / 12.0) * factorRot;

        } else {
            if (time_cnt) {
                time_cnt--;
            }
        }
        //记录carto的定位状态
        last_carto_status    = base_status.slam_loc_info.carto_status;
        last_pose.position.x = base_status.pose.x;
        last_pose.position.y = base_status.pose.y;
        last_yaw             = base_status.pose.yaw;
    }
}

//----------------------------------------------------json------------------------------------------------------------------

/**
 * @brief 设置任务反馈信息并通过MQTT发送给上位机
 *
 * 构造JSON格式的任务反馈数据,包含任务状态、目标位姿和当前位姿信息,
 * 并将反馈信息推送到MQTT发送队列中,用于上位机实时监控任务执行状态。
 *
 * @param type 任务类型,可选值：
 *             - "nav": 导航任务
 *             - "charge": 充电任务
 *             - "track": 轨迹跟随任务
 *             - "location": 定位任务
 *             - "qr_location": 二维码定位任务
 *             - "qr_tracker": 二维码跟踪任务
 *             - "magnetic_nav": 磁导航任务
 *             - "go_charge": 前往充电任务
 *             - "exit_charge": 退出充电任务
 *             - "point": 兴趣点任务
 *             - "task_feedback": 任务反馈任务
 * @param id 任务ID,用于标识具体的任务实例
 * @param dir 任务方向,可选值：
 *            - "": 无方向（默认）
 *            - "forward": 前进方向
 *            - "back": 后退方向
 * @param status 任务状态,可选值：
 *              - "start": 任务开始
 *              - "process": 任务进行中
 *              - "success": 任务成功完成
 *              - "failure": 任务执行失败
 *              - "timeout": 任务执行超时
 *              - "try": 任务重试中
 *              - "stop": 任务被停止
 * @param gx 目标位姿X坐标
 * @param gy 目标位姿Y坐标
 * @param gyaw 目标位姿偏航角（弧度）
 * @param nx 当前位姿X坐标
 * @param ny 当前位姿Y坐标
 * @param nyaw 当前位姿偏航角（弧度）
 */
void push_task_feedback_data_to_mqtt_send_que(std::string type, int id, std::string dir, std::string status, double gx, double gy, double gyaw, double nx, double ny, double nyaw) {
    Json::Value g_pose;
    Json::Value n_pose;
    json_task_feedback["cmd_type"] = Json::Value("task_feedback");
    json_task_feedback["type"]     = Json::Value(type);
    json_task_feedback["id"]       = Json::Value(id);
    json_task_feedback["dir"]      = Json::Value(dir);
    json_task_feedback["status"]   = Json::Value(status);

    g_pose["x"]                     = gx;
    g_pose["y"]                     = gy;
    g_pose["yaw"]                   = round_to_three_decimals(gyaw);
    json_task_feedback["goal_pose"] = g_pose;

    n_pose["x"]                    = round_to_three_decimals(nx);
    n_pose["y"]                    = round_to_three_decimals(ny);
    n_pose["yaw"]                  = round_to_three_decimals(nyaw);
    json_task_feedback["now_pose"] = n_pose;

    mqtt_send_que.push(JSON_TASK_FEEDBACK); // 这里只存储标识符,比较轻量,读取的时候直接就是从json_task_feedback读即可。
}

#define Wait_Time 10
/**
 * @brief 本地更新控制循环(1Hz)
 *
 * 以1Hz频率执行的本地更新控制逻辑,主要处理重定位相关的控制。
 * 当机器人静止一段时间后,会触发重定位重置。
 */
void update_robot_location_when_long_time_static(void) {
    std_msgs::UInt8 msg;

    if (base_status.robot.is_relocating == false && abs(base_status.robot.vx) < 50 && abs(base_status.robot.omega) < 0.1) {
        // 未在重定位,且静止
        robot_stop_time++;
        if (robot_stop_time > Wait_Time) {
            robot_stop_time = Wait_Time;
        }
        if (robot_stop_time == Wait_Time) {
            msg.data = 2;
            pub_relocation.publish(msg);
        }

    } else if (base_status.robot.is_relocating == false) {
        // 未在重定位,且运动
        robot_stop_time = 0;
        msg.data        = 0;
        pub_relocation.publish(msg);
    } else {
        robot_stop_time = 0;
    }
}

/**
 * @brief 更新基础的状态信息
 *
 * 更新机器人的基础状态信息,包括位姿、传感器状态、机器人状态、电池信息、本地化状态等,方便后续发送到上位机
 */
void update_base_status() {
    // 更新机器的位置
    update_robot_pose();

    check_cross_intersection_by_distance();

    // 保存当前机器人位姿到硬盘中
    if (base_status.sensor.laser == true && base_status.sensor.imu == true && base_status.sensor.chassis == true && base_status.robot.mode != MODE_MAPPING &&
        setting_of_system.re_locating_init == false) {
        save_robot_pose(base_status.pose.x, base_status.pose.y, base_status.pose.yaw);
    }
    // 更新机器的工作编号
    update_job_number();
    // 判断机器人位姿跳变（TODO：如果突变,则恢复到上一时刻的位置）
    judege_pose_jumping();

    // json数据更新位姿
    Json::Value json_pose;
    json_pose["x"]   = Json::Value(round_to_three_decimals(base_status.pose.x));
    json_pose["y"]   = Json::Value(round_to_three_decimals(base_status.pose.y));
    json_pose["yaw"] = Json::Value(round_to_three_decimals(base_status.pose.yaw));

    // json数据更新icp分数
    Json::Value json_reflector;
    json_reflector["icp_socre"] = Json::Value(base_status.reflector.icp_socre);

    // json数据更新传感器状态
    Json::Value json_sensor;
    json_sensor["laser"] = Json::Value(base_status.sensor.laser);
    json_sensor["imu"]   = Json::Value(base_status.sensor.imu);
    json_sensor["robot"] = Json::Value(base_status.sensor.chassis);

    // json数据更新机器人其他状态
    Json::Value json_robot;
    json_robot["status"]       = Json::Value(base_status.robot.mode);
    json_robot["maintask"]     = Json::Value(base_status.robot.main_task_in_mulit_tast_mode);
    json_robot["subtask"]      = Json::Value(base_status.robot.sub_task_in_multi_tast_mode);
    json_robot["mainerror"]    = Json::Value(base_status.robot.main_error);
    json_robot["suberror"]     = Json::Value(base_status.robot.sub_error);
    json_robot["power"]        = Json::Value(base_status.robot.power);
    json_robot["charge"]       = Json::Value(base_status.robot.charge_status);
    json_robot["robot_status"] = Json::Value(base_status.robot.robot_status);
    json_robot["vx"]           = Json::Value(base_status.robot.vx);
    json_robot["vy"]           = Json::Value(base_status.robot.vy);
    json_robot["vz"]           = Json::Value(base_status.robot.omega);

    // json数据更新光传感器
    json_robot["light12"] = Json::Value(base_status.robot.light12);

    // json数据更新电池信息
    Json::Value json_bms;
    json_bms["voltage"]            = Json::Value(base_status.bms.voltage);
    json_bms["current"]            = Json::Value(base_status.bms.current);
    json_bms["status"]             = Json::Value(base_status.bms.status);
    json_bms["tem"]                = Json::Value(base_status.bms.tem);
    json_bms["remaining_capacity"] = Json::Value(base_status.bms.remaining_capacity);
    json_bms["error"]              = Json::Value(base_status.bms.error);
    json_bms["soc"]                = Json::Value(base_status.bms.soc);

    // json数据更新定位信息
    Json::Value json_loac;
    json_loac["amcl"]     = Json::Value(round_to_three_decimals(base_status.slam_loc_info.amcl));
    json_loac["location"] = Json::Value(base_status.slam_loc_info.carto_status);

    json_base_status["cmd_type"]  = Json::Value("base_status");
    json_base_status["pose"]      = json_pose;
    json_base_status["reflector"] = json_reflector;
    json_base_status["sensor"]    = json_sensor;
    json_base_status["robot"]     = json_robot;
    json_base_status["local"]     = json_loac;
    json_base_status["bms"]       = json_bms;
    json_base_status["version"]   = Json::Value("V3.25.1");

    // 恢复三个传感器状态为false
    base_status.sensor.laser   = false;
    base_status.sensor.imu     = false;
    base_status.sensor.chassis = false;
}

/**
 * @brief 更新机器当前位姿位姿
 *
 * 通过TF变换获取机器人从map坐标系到base_link坐标系的位姿信息,
 * 并更新全局状态中的机器人位姿数据。
 */
void update_robot_pose() {
    tf::StampedTransform transform;
    tf::Quaternion       q;
    geometry_msgs::Pose  current_pose_ros;
    double               yaw = 0.0;

    try {
        tf_listener_robot->waitForTransform("map", "base_link", ros::Time(0), ros::Duration(0.2));
        tf_listener_robot->lookupTransform("map", "base_link", ros::Time(0), transform);

        geometry_msgs::TransformStamped transform_pose;
        tf::transformStampedTFToMsg(transform, transform_pose);
        current_pose_ros.position.x  = transform.getOrigin().x();
        current_pose_ros.position.y  = transform.getOrigin().y();
        current_pose_ros.position.z  = 0.0;
        current_pose_ros.orientation = transform_pose.transform.rotation;

        tf::quaternionMsgToTF(current_pose_ros.orientation, q);
        yaw = tf::getYaw(q);

        base_status.pose.x   = current_pose_ros.position.x;
        base_status.pose.y   = current_pose_ros.position.y;
        base_status.pose.yaw = yaw;
    } catch (std::exception e) {
        base_status.pose.x   = 0;
        base_status.pose.y   = 0;
        base_status.pose.yaw = 0;
        // PLOG_WARNING << "无法更新机器坐标";
    }
}

/**
 * @brief 更新机器人的作业编号
 *
 * 根据机器人当前的工作状态设置相应的主任务和子任务编号。
 * 不同工作模式（如导航、建图、巡航、充电等）有不同的编号规则。
 */
void update_job_number(void) {
    switch (base_status.robot.mode) {
    case MODE_FREE: {
        base_status.robot.main_task_in_mulit_tast_mode = 0;
        base_status.robot.sub_task_in_multi_tast_mode  = 0;
        break;
    }
    case MODE_SIGLE_POINT_NAV: {
        base_status.robot.main_task_in_mulit_tast_mode = 0;
        base_status.robot.sub_task_in_multi_tast_mode  = 0;
        break;
    }
    case MODE_MAPPING: {
        base_status.robot.main_task_in_mulit_tast_mode = 0;
        base_status.robot.sub_task_in_multi_tast_mode  = 0;
        break;
    }
    case MODE_ORDER_POINTS_NAV: {
        base_status.robot.main_task_in_mulit_tast_mode = order_interesting_point_index;
        base_status.robot.sub_task_in_multi_tast_mode  = 0;
        break;
    }
    case MODE_RANDOM_POINTS_NAV: {
        base_status.robot.main_task_in_mulit_tast_mode = random_interesting_point_index;
        base_status.robot.sub_task_in_multi_tast_mode  = 0;
        break;
    }
    case MODE_ORDER_TASK_POINTS_NAV: {
        base_status.robot.main_task_in_mulit_tast_mode = order_interesting_point_index;
        base_status.robot.sub_task_in_multi_tast_mode  = 0;
        break;
    }
    case MODE_RANDOM_TASK_POINTS_NAV: {
        base_status.robot.main_task_in_mulit_tast_mode = random_interesting_point_index;
        base_status.robot.sub_task_in_multi_tast_mode  = 0;
        break;
    }
    case MODE_GO_BACK_AND_CHARGING: {
        base_status.robot.main_task_in_mulit_tast_mode = 0;
        base_status.robot.sub_task_in_multi_tast_mode  = 0;
        break;
    }
    case MODE_TRACKING: {
        base_status.robot.main_task_in_mulit_tast_mode = setting_of_navigation_tracking_mode.start_trajectory_point_index;
        base_status.robot.sub_task_in_multi_tast_mode  = 0;
        break;
    }
    case MODE_MULTI_TASK: {
        base_status.robot.main_task_in_mulit_tast_mode = setting_of_multi_task.main_task;
        base_status.robot.sub_task_in_multi_tast_mode  = setting_of_multi_task.sub_task;
        break;
    }
    case MODE_MULTI_TASK_PAUSE: {
        base_status.robot.main_task_in_mulit_tast_mode = setting_of_multi_task.main_task;
        base_status.robot.sub_task_in_multi_tast_mode  = setting_of_multi_task.sub_task;
        break;
    }
    case MODE_ERROR: {
        base_status.robot.main_task_in_mulit_tast_mode = 0;
        base_status.robot.sub_task_in_multi_tast_mode  = 0;
        break;
    }
    }
}

/********************************************************************************************************/
// ==================== 9. 文件和JSON处理函数 (File and JSON Processing
// Functions) ====================

/**
 * @brief 加载虚拟墙配置文件
 *
 * 从JSON文件中读取虚拟墙配置信息,并通过ROS服务创建虚拟墙。
 */
void load_virtual_wall_setting(void) {
    Json::Value      root;
    Json::Reader     reader;
    Json::FastWriter swriter;

    std::ifstream ifs(invent_wall_filename.c_str(),
                      std::ifstream::in); // only read
    if (ifs.is_open()) {
        std::cout << "vitual wall is already open" << endl;
    }

    if (!reader.parse(ifs, root)) {
        // ROS_ERROR("json_analysis error");
        PLOG_ERROR << "json_analysis error";
        ifs.close();
    }
    ifs.close();
    if (root["cmd_type"] == "invent_wall_add") {
        // deal all vitual wall
        move_base_virtual_wall_server::DeleteAll srv;
        //先清除所有虚拟墙再创建
        if (client_delete_all_virtual_wall.call(srv)) //服务调用
        {
            // ROS_INFO("clear vitual wall");
            PLOG_INFO << "local path error!";
        }

        for (int i = 0; i < root["point"].size(); i++) {
            move_base_virtual_wall_server::CreateWall srv;
            srv.request.start_point.x = root["point"][i]["start_x"].asDouble();
            srv.request.start_point.y = root["point"][i]["start_y"].asDouble();
            srv.request.end_point.x   = root["point"][i]["end_x"].asDouble();
            srv.request.end_point.y   = root["point"][i]["end_y"].asDouble();
            srv.request.id            = i;
            client_create_virtual_wall.call(srv);
        }

    } else {
        // ROS_ERROR("invent_wall json_analysis  error");
        PLOG_ERROR << "invent_wall json_analysis  error";
    }

    //
}

/********************************************************************************************************/
/**
 * @brief 加载设置配置文件
 *
 * 从JSON文件中读取系统设置参数
 */
void load_system_setting(void) {
    Json::Value      root;
    Json::Reader     reader;
    Json::FastWriter swriter;

    std::ifstream ifs(setting_filename.c_str(), std::ifstream::in);

    // if (ifs.is_open()) {
    //   std::cout << "setting is already open" << endl;
    // }

    if (!reader.parse(ifs, root)) {
        // ROS_ERROR("json_analysis error");
        PLOG_ERROR << "加载JSON配置文件出错,json格式解析错误";
        ifs.close();

        base_status.robot.main_error = 11;
        base_status.robot.sub_error  = 1;
        base_status.robot.mode       = MODE_ERROR;
    }
    ifs.close();

    if (root["cmd_type"] == "setting") {
        setting_of_system.power_max = root["power_max"].asDouble();
        setting_of_system.power_min = root["power_min"].asDouble();

        setting_of_system.go_power   = root["go_power"].asInt();
        setting_of_system.exit_power = root["exit_power"].asInt();

        setting_of_system.go_power_check   = root["go_power_check"].asBool();
        setting_of_system.exit_power_check = root["exit_power_check"].asBool();

        setting_of_system.show_scan_data_in_host_computer = root["radra_check"].asBool();
        setting_of_system.path_check                      = root["path_check"].asBool();

        setting_of_system.move_base_pause_time_between_interesting_points = root["nav_time"].asDouble();
        setting_of_system.go_charge_error_time                            = root["go_power_error"].asInt();

        setting_of_system.re_locating_init = root["start_point"].asBool();
    } else {
        // ROS_ERROR("setting json_analysis  error");
        PLOG_ERROR << "加载JSON配置文件出错,json文件 cmd_type 字段错误";
    }
}

/********************************************************************************************************/

/**
 * @brief 保存当前机器人位姿
 *
 * 将机器人的当前位置和姿态信息保存到JSON配置文件中,采取双备份的方式,保证至少有一个文件有效
 *
 * @param x X坐标
 * @param y Y坐标
 * @param yaw 偏航角
 */
void save_robot_pose(double x, double y, double yaw) {
    static char        cnt = 0;
    std::string        str;
    Json::StyledWriter swriter;
    std::ofstream      ofs;
    Json::Value        root;

    root["cmd_type"] = Json::Value("save_pose");
    root["x"]        = Json::Value(x);
    root["y"]        = Json::Value(y);
    root["z"]        = Json::Value(yaw);

    str = swriter.write(root);
    // 为了防止在写入文件的时候程序中断导致保存的文件失效,因此采用双备份的方案,可以保证至少
    // 有一个位姿保存文件是有效的（可能不是最新的）
    cnt++;
    if (cnt % 2) {
        ofs.open(save_pose_filename);
        if (ofs.is_open()) {
            ofs << str;
            ofs.close();
        } else {
            // ROS_ERROR("save_pose_filename open  error");
            PLOG_ERROR << "保存位姿文件1打开失败";
        }

    } else {
        ofs.open(save_pose_filename1);
        if (ofs.is_open()) {
            ofs << str;
            ofs.close();
        } else {
            // ROS_ERROR("save_pose_filename1 open  error");
            PLOG_ERROR << "保存位姿文件2打开失败r";
        }
    }
}

/********************************************************************************************************/
/**
 * @brief 加载保存的位姿配置
 *
 * 从JSON文件中读取保存的机器人位姿信息,并通过ROS发布器发布初始位姿。
 */
void load_robot_pose(void) {
    Json::Value      root;
    Json::Reader     reader;
    Json::FastWriter swriter;

    std::ifstream ifs(save_pose_filename.c_str(),
                      std::ifstream::in); // only read
    if (ifs.is_open()) {
        std::cout << "save pose is already open" << endl;
    }

    if (!reader.parse(ifs, root)) {
        // ROS_ERROR("json_analysis error");
        PLOG_ERROR << "json_analysis error";

        // load sve_pose1
        std::ifstream ifs1(save_pose_filename1.c_str(),
                           std::ifstream::in); // only read
        if (!reader.parse(ifs1, root)) {
            // ROS_ERROR("json_analysis1 error");
            PLOG_ERROR << "json_analysis1 error";
            ifs1.close();
            base_status.robot.main_error = 10;
            base_status.robot.sub_error  = 1;
            base_status.robot.mode       = MODE_ERROR;
        } else {
            ifs1.close();
        }
    }
    ifs.close();
    if (root["cmd_type"] == "save_pose") {
        geometry_msgs::PoseWithCovarianceStamped pose;
        pose.header.frame_id      = "map";
        pose.pose.pose.position.x = root["x"].asDouble();
        pose.pose.pose.position.y = root["y"].asDouble();

        geometry_msgs::Quaternion pose_quat = tf::createQuaternionMsgFromYaw(root["z"].asDouble());

        pose.pose.pose.orientation.z = pose_quat.z;
        pose.pose.pose.orientation.w = pose_quat.w;

        float factorPos                 = 0.03;
        float factorRot                 = 0.1;
        pose.pose.covariance[6 * 0 + 0] = (0.5 * 0.5) * factorPos;
        pose.pose.covariance[6 * 1 + 1] = (0.5 * 0.5) * factorPos;
        pose.pose.covariance[6 * 3 + 3] = (M_PI / 12.0 * M_PI / 12.0) * factorRot;

        pub_initial_pose.publish(pose);
    } else {
        // ROS_ERROR("save_pose json_analysis  error");
        PLOG_ERROR << "save_pose json_analysis  error";
    }

    //
}

/**************************************************************location*****************************************************************************************/
/**
 * @brief ICP扫描Action激活回调
 *
 * ICP扫描Action被激活时的回调函数。
 */
void scan_icp_active_callback() {
    // ROS_WARN("autocharge action Active!");
    PLOG_WARNING << "scan_icp_matcher action Active!";
}

/**
 * @brief ICP扫描Action完成回调
 *
 * ICP扫描Action完成时的回调函数,处理扫描结果。
 *
 * @param state Action执行状态
 * @param result ICP扫描结果
 */
void scan_icp_done_callback(const actionlib::SimpleClientGoalState &state, const scan_icp_matcher::action1ResultConstPtr &result) {
    switch (result->result) {
    case ac_Cancel: //取消
    {
        base_status.robot.mode = MODE_FREE;
        break;
    }
    case ac_Success: {
        //回充
        if (result->id == 8081) {
            base_status.robot.charge_status = 4;
            push_task_feedback_data_to_mqtt_send_que("go_charge", result->id, "", "process", 0, 0, 0, result->pose.x, result->pose.y, result->pose.theta);
        } else {
            if (base_status.robot.mode == MODE_SLAM_LOC) {
                // base_status.robot.status = Mod_Free;
            }
            //多任务到定时器去处理
            else if (base_status.robot.mode == MODE_MULTI_TASK) {
                timer_move_base.setPeriod(ros::Duration(2.0), true);
                timer_move_base.start();
                // ROS_WARN("will go to next task");
                PLOG_WARNING << "will go to next task";
                cout << "准备随机前往下一个任务:" << endl;
                cout << "----------------------------------------------------"
                        "----------------"
                     << endl;
            }
            push_task_feedback_data_to_mqtt_send_que("location", result->id, "", "process", 0, 0, 0, result->pose.x, result->pose.y, result->pose.theta);
        }
        break;
    }
    case ac_Back_Success: {
        //回充
        if (result->id == 8081) {
            base_status.robot.charge_status = 7;
            push_task_feedback_data_to_mqtt_send_que("go_charge", result->id, "", "success", 0, 0, 0, result->pose.x, result->pose.y, result->pose.theta);
        } else {
            if (base_status.robot.mode == MODE_SLAM_LOC) {
                base_status.robot.mode = MODE_FREE;
            }
            //多任务到定时器去处理
            else if (base_status.robot.mode == MODE_MULTI_TASK) {
                timer_move_base.setPeriod(ros::Duration(2.0), true);
                timer_move_base.start();
                // ROS_WARN("will go to next task");
                PLOG_WARNING << "will go to next task";
                cout << "准备随机前往下一个任务:" << endl;
                cout << "----------------------------------------------------"
                        "----------------"
                     << endl;
            }
            push_task_feedback_data_to_mqtt_send_que("location", result->id, "", "success", 0, 0, 0, result->pose.x, result->pose.y, result->pose.theta);
        }

        break;
    }
    case ac_Loss_Icp: {
        //回充
        if (result->id == 8081) {
            base_status.robot.charge_status = 7;
            push_task_feedback_data_to_mqtt_send_que("go_charge", result->id, "", "failure", 0, 0, 0, result->pose.x, result->pose.y, result->pose.theta);
        } else {
            push_task_feedback_data_to_mqtt_send_que("location", result->id, "", "failure", 0, 0, 0, result->pose.x, result->pose.y, result->pose.theta);
        }
        base_status.robot.main_error = MODE_SLAM_LOC;
        base_status.robot.sub_error  = 1 + ac_Loss_Icp - ac_Loss_Icp;
        base_status.robot.mode       = MODE_ERROR;
        break;
    }
    case ac_Not_Start: {
        //回充
        if (result->id == 8081) {
            base_status.robot.charge_status = 7;
            push_task_feedback_data_to_mqtt_send_que("go_charge", result->id, "", "failure", 0, 0, 0, result->pose.x, result->pose.y, result->pose.theta);
        } else {
            push_task_feedback_data_to_mqtt_send_que("location", result->id, "", "failure", 0, 0, 0, result->pose.x, result->pose.y, result->pose.theta);
        }
        base_status.robot.main_error = MODE_SLAM_LOC;
        base_status.robot.sub_error  = 1 + ac_Not_Start - ac_Loss_Icp;
        base_status.robot.mode       = MODE_ERROR;
        break;
    }
    case ac_Not_Align: {
        //回充
        if (result->id == 8081) {
            base_status.robot.charge_status = 7;
            push_task_feedback_data_to_mqtt_send_que("go_charge", result->id, "", "failure", 0, 0, 0, result->pose.x, result->pose.y, result->pose.theta);
        } else {
            push_task_feedback_data_to_mqtt_send_que("location", result->id, "", "failure", 0, 0, 0, result->pose.x, result->pose.y, result->pose.theta);
        }
        base_status.robot.main_error = MODE_SLAM_LOC;
        base_status.robot.sub_error  = 1 + ac_Not_Align - ac_Loss_Icp;
        base_status.robot.mode       = MODE_ERROR;
        break;
    }
    case ac_Too_Nearl: {
        //回充
        if (result->id == 8081) {
            base_status.robot.charge_status = 7;
            push_task_feedback_data_to_mqtt_send_que("go_charge", result->id, "", "failure", 0, 0, 0, result->pose.x, result->pose.y, result->pose.theta);
        } else {
            push_task_feedback_data_to_mqtt_send_que("location", result->id, "", "failure", 0, 0, 0, result->pose.x, result->pose.y, result->pose.theta);
        }
        base_status.robot.main_error = MODE_SLAM_LOC;
        base_status.robot.sub_error  = 1 + ac_Too_Nearl - ac_Loss_Icp;
        base_status.robot.mode       = MODE_ERROR;
        break;
    }
    case ac_Pcd_Fail: {
        //回充
        if (result->id == 8081) {
            base_status.robot.charge_status = 7;
            push_task_feedback_data_to_mqtt_send_que("go_charge", result->id, "", "failure", 0, 0, 0, result->pose.x, result->pose.y, result->pose.theta);
        } else {
            push_task_feedback_data_to_mqtt_send_que("location", result->id, "", "failure", 0, 0, 0, result->pose.x, result->pose.y, result->pose.theta);
        }
        base_status.robot.main_error = MODE_SLAM_LOC;
        base_status.robot.sub_error  = 1 + ac_Pcd_Fail - ac_Loss_Icp;
        base_status.robot.mode       = MODE_ERROR;
        break;
    }
    case ac_Server_Fail: {
        //回充
        if (result->id == 8081) {
            base_status.robot.charge_status = 7;
            push_task_feedback_data_to_mqtt_send_que("go_charge", result->id, "", "failure", 0, 0, 0, result->pose.x, result->pose.y, result->pose.theta);
        } else {
            push_task_feedback_data_to_mqtt_send_que("location", result->id, "", "failure", 0, 0, 0, result->pose.x, result->pose.y, result->pose.theta);
        }
        base_status.robot.main_error = MODE_SLAM_LOC;
        base_status.robot.sub_error  = 1 + ac_Server_Fail - ac_Loss_Icp;
        base_status.robot.mode       = MODE_ERROR;
        break;
    }
    case ac_Excessive_Error: {
        //回充
        if (result->id == 8081) {
            base_status.robot.charge_status = 7;
            push_task_feedback_data_to_mqtt_send_que("go_charge", result->id, "", "failure", 0, 0, 0, result->pose.x, result->pose.y, result->pose.theta);
        } else {
            push_task_feedback_data_to_mqtt_send_que("location", result->id, "", "failure", 0, 0, 0, result->pose.x, result->pose.y, result->pose.theta);
        }
        base_status.robot.main_error = MODE_SLAM_LOC;
        base_status.robot.sub_error  = 1 + ac_Excessive_Error - ac_Loss_Icp;
        base_status.robot.mode       = MODE_ERROR;
        break;
    }
    default:
        break;
    }

    PLOG_WARNING << "result:" << result->result << "  id:" << result->id;

    /*
     //失败
     if(state == actionlib::SimpleClientGoalState::ABORTED)
     {
        base_status.robot.main_error = Mod_Location;
         base_status.robot.sub_error  = 1 + result->error_code;
         base_status.robot.status = Mod_Error;
     }
     //取消
     else if(state == actionlib::SimpleClientGoalState::PREEMPTED )
     {
          base_status.robot.status = Mod_Free;
     }
     //成功
      else if(state == actionlib::SimpleClientGoalState::SUCCEEDED )
     {
         if(base_status.robot.status == Mod_Location )
         {
             base_status.robot.status = Mod_Free;
         }
         //多任务到定时器去处理
         else if(base_status.robot.status == Mod_More_Task )
         {
              move_base_timer.setPeriod(ros::Duration(2.0),true);
              move_base_timer.start();
             //ROS_WARN("will go to next task");
             PLOG_WARNING<<"will go to next task";
             cout <<"准备随机前往下一个任务:"<<endl;
             cout <<
     "--------------------------------------------------------------------" <<
     endl;
         }

     }
     //ROS_WARN("Action finished: %s",state.toString().c_str());
     PLOG_WARNING<<"Action finished:"<<state.toString();
     //ROS_WARN("Result: %d", result->error_code);
     PLOG_WARNING<<"Result:"<<result->error_code;
     */
}

/**
 * @brief ICP扫描Action反馈回调
 *
 * 处理ICP扫描Action的反馈信息,包括障碍物检测等。
 *
 * @param feedback ICP扫描反馈信息
 */
void scan_icp_feedback_callback(const scan_icp_matcher::action1FeedbackConstPtr &feedback) {
    if (feedback->obstacle) {
        //轨迹模式避障停车
        base_status.robot.main_error = base_status.robot.mode;
        base_status.robot.sub_error  = 10;
    } else {
        //轨迹模式避障停车
        if (base_status.robot.mode != MODE_ERROR) {
            base_status.robot.main_error = base_status.robot.mode;
            base_status.robot.sub_error  = 0;
        }
    }
}

//************************************************************************************************************************
/**
 * @brief 磁导航Action激活回调
 *
 * 磁导航Action被激活时的回调函数。
 */
void magnetic_nav_active_callback() {
    // ROS_WARN("autocharge action Active!");
    PLOG_WARNING << "ros_magnetic_nav_service action Active!";
    push_task_feedback_data_to_mqtt_send_que(
        "magnetic_nav", setting_of_magnetic_navigation.aim_id, "", "start", setting_of_magnetic_navigation.aim_dir, setting_of_magnetic_navigation.aim_action, 0, 0, 0, 0);
}

/**
 * @brief 磁导航Action完成回调
 *
 * 磁导航Action完成时的回调函数,处理导航结果。
 *
 * @param state Action执行状态
 * @param result 磁导航结果
 */
void magnetic_nav_done_callback(const actionlib::SimpleClientGoalState &state, const ros_magnetic_nav_service::action1ResultConstPtr &result) {
    if (result->result == 0) {
        push_task_feedback_data_to_mqtt_send_que("magnetic_nav", result->now_rfid, "", "success", 0, 0, 0, 0, 0, 0);
    } else {
        push_task_feedback_data_to_mqtt_send_que("magnetic_nav", result->now_rfid, "", "failure", result->result, 0, 0, 0, 0, 0);
    }
}
/**
 * @brief 磁导航Action反馈回调
 *
 * 处理磁导航Action的反馈信息。
 *
 * @param feedback 磁导航反馈信息
 */
void magnetic_nav_feedback_callback(const ros_magnetic_nav_service::action1FeedbackConstPtr &feedback) {}
//************************************************************************************************************************
/**
 * @brief 跟踪器Action激活回调
 *
 * 跟踪器Action被激活时的回调函数。
 */
void tracker_active_callback() {
    // ROS_WARN("autocharge action Active!");
    PLOG_WARNING << "ros_qr_tracker_service action Active!";
    // set_task_feedback_for_mqtt("qr_tracker",0,"","start",0,0,0,0,0,0);
}

/**
 * @brief 跟踪器Action完成回调
 *
 * 跟踪器Action完成时的回调函数,处理跟踪结果。
 *
 * @param state Action执行状态
 * @param result 跟踪器结果
 */
void tracker_done_callback(const actionlib::SimpleClientGoalState &state, const ar_pose_tracker::action1ResultConstPtr &result) {
    if (result->result > 0) {
        push_task_feedback_data_to_mqtt_send_que("qr_tracker", result->target_id, "", "success", 0, 0, 0, 0, 0, 0);
        if (base_status.robot.mode == MODE_QR_LOC) {
            base_status.robot.mode = MODE_FREE;
        }
        //多任务到定时器去处理
        else if (base_status.robot.mode == MODE_MULTI_TASK) {
            timer_move_base.setPeriod(ros::Duration(2.0), true);
            timer_move_base.start();
            // ROS_WARN("will go to next task");
            PLOG_WARNING << "will go to next task";
            cout << "准备随机前往下一个任务:" << endl;
            cout << "----------------------------------------------------------"
                    "----"
                    "------"
                 << endl;
        }
    } else if (result->result < 0) {
        push_task_feedback_data_to_mqtt_send_que("qr_tracker", result->target_id, "", "failure", 0, 0, 0, 0, 0, 0);
        push_task_feedback_data_to_mqtt_send_que("task_feedback", 1, "", "process", 0, 0, 0, 0, 0, 0);
        base_status.robot.main_error = base_status.robot.mode;
        ;
        base_status.robot.sub_error = result->error;
        base_status.robot.mode      = MODE_ERROR;
    }
}
/**
 * @brief 跟踪器Action反馈回调
 *
 * 处理跟踪器Action的反馈信息。
 *
 * @param feedback 跟踪器反馈信息
 */
void tracker_feedback_callback(const ar_pose_tracker::action1FeedbackConstPtr &feedback) {
    if (feedback->step == 2) {
        //多任务到定时器去处理
        if (base_status.robot.mode == MODE_MULTI_TASK) {
            timer_move_base.setPeriod(ros::Duration(2.0), true);
            timer_move_base.start();
            // ROS_WARN("will go to next task");
            PLOG_WARNING << "will go to next task";
            cout << "准备随机前往下一个任务:" << endl;
            cout << "----------------------------------------------------------"
                    "--"
                    "--------"
                 << endl;
        }
        push_task_feedback_data_to_mqtt_send_que("task_feedback", feedback->target_id, "", "process", 0, 0, 0, 0, 0, 0);
    } else if (feedback->step == 4)
        push_task_feedback_data_to_mqtt_send_que("task_feedback", feedback->target_id, "", "success", 0, 0, 0, 0, 0, 0);
}

/***********************************************action*********************************************************/
// task_mode 0对准 1退后 2取消  id 对应特征
void set_client_scan_icp_goal(unsigned char task_mode, unsigned int id) {
    scan_icp_matcher::action1Goal goal;
    goal.task_mode = task_mode;
    goal.id        = id;
    client_scan_icp_ptr->sendGoal(goal, &scan_icp_done_callback, &scan_icp_active_callback, &scan_icp_feedback_callback);
    setting_of_location.start_id = id;
}

void set_client_magnetic_nav_goal(unsigned char aim_id, unsigned char aim_dir, unsigned char aim_action) {
    ros_magnetic_nav_service::action1Goal goal;
    goal.aim_id                               = aim_id;
    goal.aim_dir                              = aim_dir;
    goal.aim_action                           = aim_action;
    setting_of_magnetic_navigation.aim_id     = aim_id;
    setting_of_magnetic_navigation.aim_dir    = aim_dir;
    setting_of_magnetic_navigation.aim_action = aim_action;
    if (aim_action == 0) // cancelGoal
    {
        client_magnetic_nav_ptr->cancelGoal();
    } else {
        client_magnetic_nav_ptr->sendGoal(goal, &magnetic_nav_done_callback, &magnetic_nav_active_callback, &magnetic_nav_feedback_callback);
    }
}

void set_client_tracker_start_goal(int target_id, int mode) {
    ar_pose_tracker::action1Goal goal;
    goal.target_id = target_id;
    goal.mode      = mode;
    client_tracker_start_ptr->sendGoal(goal, &tracker_done_callback, &tracker_active_callback, &tracker_feedback_callback);
}

/*******************************************************************************************************************************************************/
//===============================================================

/**
 * @brief 读取JSON配置文件
 *
 * 从指定文件路径读取JSON文件内容并解析到Json::Value对象中。
 *
 * @param filename JSON文件路径
 * @param root 指向Json::Value对象的指针,用于存储解析结果
 */
void read_json_file(std::string filename, Json::Value *root) {
    Json::Reader     reader;
    Json::FastWriter swriter;

    std::ifstream ifs(filename.c_str(), std::ifstream::in); // only read
    if (ifs.is_open()) {
        std::cout << "file is already open" << endl;
        PLOG_INFO << filename << "file is already open";
    }

    if (!reader.parse(ifs, *root)) {
        // ROS_ERROR("json_analysis error");
        PLOG_ERROR << "json_analysis error";
        ifs.close();
    } else {
        ifs.close();
    }
}

/**
 * @brief 启动移动系统
 *
 * 初始化移动,包括杀死现有ROS节点、重置定位状态、
 * 启动move_base线程并加载虚拟墙配置。
 */
void start_move_base(void) {
    base_status.robot.mode = MODE_FREE;
    kill_all_nodes_except_special_nodes();
    // 设置初始定位状态的false
    base_status.slam_loc_info.carto_status = false;
    ros::Duration(2.5).sleep();
    // 创建move_base线程
    int ret = pthread_create(&thread_move_base, NULL, run_move_base, NULL);
    pthread_detach(thread_move_base);
    if (ret) {
        PLOG_ERROR << "move base线程启动失败";
    }
    // 等待虚拟墙服务启动
    ros::Duration(2.5).sleep();
    load_virtual_wall_setting();
}

// ==================== 5. SLAM和地图处理函数 (SLAM and Map Processing
// Functions) ====================

/**
 * @brief 开始顺序导航任务
 *
 * 启动顺序巡航任务,按照预设的兴趣点顺序进行导航。
 *
 * @param pause_time_between_interesting_points 兴趣点之间的暂停时间
 * @param start_interesting_point_index 起始兴趣点索引
 */
void start_order_interesting_point_navigation(double pause_time_between_interesting_points, int start_interesting_point_index) {
    if (setting_of_process_plate_spot.enable_process_plate_spot_in_navigation) {
        PLOG_INFO << "启动车牌检测和车位绑定功能";
        start_process_plate_spot();
    }
    if (setting_of_process_vehicle_details.enable_process_vehicle_details_in_navigation) {
        PLOG_INFO << "启动车辆详情检测功能（颜色/异常）";
        start_process_vehicle_details();
    }

    Json::Reader  reader;
    std::ifstream ifs(filename_of_interesting_point.c_str(), std::ifstream::in);
    if (ifs.is_open()) {
        PLOG_INFO << filename_of_interesting_point << " 兴趣点文件已打开";
    }
    if (!reader.parse(ifs, json_interesting_point_list)) {
        PLOG_ERROR << "兴趣点文件解析错误";
        ifs.close();
        base_status.robot.main_error = MODE_ORDER_POINTS_NAV;
        base_status.robot.sub_error  = 1;
        base_status.robot.mode       = MODE_ERROR;
        return;
    }
    ifs.close();
    if (json_interesting_point_list["point"].size() == 0) {
        PLOG_ERROR << "兴趣点文件中没有兴趣点";
        base_status.robot.main_error = MODE_ORDER_POINTS_NAV;
        base_status.robot.sub_error  = 2;
        base_status.robot.mode       = MODE_ERROR;
        return;
    }
    if (start_interesting_point_index > json_interesting_point_list["point"].size()) {
        PLOG_ERROR << "起始兴趣点索引超过兴趣点列表大小";
        base_status.robot.main_error = MODE_ORDER_POINTS_NAV;
        base_status.robot.sub_error  = 3;
        base_status.robot.mode       = MODE_ERROR;
        return;
    }

    order_interesting_point_index = start_interesting_point_index;

    // 智控未来那个傻逼公司的那个源码里面那个json文件中z代表的就是偏航角（这里不太好改过来了,因为上位机那边没源码,改了的话上位机就不能用了）
    geometry_msgs::Quaternion next_nav_point_quat = tf::createQuaternionMsgFromYaw(json_interesting_point_list["point"][order_interesting_point_index]["z"].asDouble());

    // 设置下一个导航点信息
    set_next_navigation_point(
        "map",
        json_interesting_point_list["point"][order_interesting_point_index]["x"].asDouble(),
        json_interesting_point_list["point"][order_interesting_point_index]["y"].asDouble(),
        next_nav_point_quat.z,
        next_nav_point_quat.w);
    publish_cross_intersection_state(order_interesting_point_index);

    // 向上位机反馈信息
    push_task_feedback_data_to_mqtt_send_que(
        "nav",
        order_interesting_point_index,
        "",
        "start",
        next_nav_point.pose.position.x,
        next_nav_point.pose.position.y,
        tf2::getYaw(next_nav_point.pose.orientation),
        base_status.pose.x,
        base_status.pose.y,
        base_status.pose.yaw);

    // 设置定时器
    timer_move_base.setPeriod(ros::Duration(pause_time_between_interesting_points), true);
    base_status.robot.mode = MODE_ORDER_POINTS_NAV;
}

/**
 * @brief 开始随机导航任务
 *
 * 启动随机巡航任务,在兴趣点中随机选择导航目标。
 *
 * @param time 导航时间参数
 */
void start_random_interesting_point_navigation(double time) {
    Json::Reader reader;
    // clear
    // json_interest_point.clear();
    std::ifstream ifs(filename_of_interesting_point.c_str(),
                      std::ifstream::in); // only read
    if (ifs.is_open()) {
        std::cout << "file is already open" << endl;
    }

    if (!reader.parse(ifs, json_interesting_point_list)) {
        // ROS_ERROR("start_Order_Nav error");
        PLOG_ERROR << "start_Order_Nav error";
        ifs.close();

        base_status.robot.main_error = MODE_RANDOM_POINTS_NAV;
        base_status.robot.sub_error  = 1;
        base_status.robot.mode       = MODE_ERROR;
        return;
    }
    ifs.close();

    if (json_interesting_point_list["point"].size() == 0) {
        // ROS_ERROR("error have no interest point");
        PLOG_ERROR << "error have no interest point";
        base_status.robot.main_error = MODE_RANDOM_POINTS_NAV;
        base_status.robot.sub_error  = 2;
        base_status.robot.mode       = MODE_ERROR;
        return;
    }

    int index                           = rand() % json_interesting_point_list["point"].size();
    random_interesting_point_index      = index;
    geometry_msgs::Quaternion goal_quat = tf::createQuaternionMsgFromYaw(json_interesting_point_list["point"][index]["z"].asDouble());
    set_next_navigation_point("map", json_interesting_point_list["point"][index]["x"].asDouble(), json_interesting_point_list["point"][index]["y"].asDouble(), goal_quat.z, goal_quat.w);
    publish_cross_intersection_state(random_interesting_point_index);

    //导航启动反馈反馈
    push_task_feedback_data_to_mqtt_send_que(
        "nav",
        random_interesting_point_index,
        "",
        "start",
        next_nav_point.pose.position.x,
        next_nav_point.pose.position.y,
        tf2::getYaw(next_nav_point.pose.orientation),
        base_status.pose.x,
        base_status.pose.y,
        base_status.pose.yaw);

    // set timer
    timer_move_base.setPeriod(ros::Duration(time), true);

    base_status.robot.mode = MODE_RANDOM_POINTS_NAV;
}

/**
 * @brief 开始充电任务
 *
 * 启动充电任务,导航到充电点并开始充电过程。
 *
 * @param time 充电超时时间
 */
void start_charging_task(int time) {
    //取消之前的目标
    actionlib_msgs::GoalID cancel_goal;
    pub_move_base_cancel.publish(cancel_goal);

    Json::Reader reader;
    // clear
    // json_charge_point.clear();
    std::ifstream ifs(charge_point_filename.c_str(),
                      std::ifstream::in); // only read
    if (ifs.is_open()) {
        std::cout << "file is already open" << endl;
    }

    if (!reader.parse(ifs, json_charge_point)) {
        // ROS_ERROR("start_GoCharge error");
        PLOG_ERROR << "start_GoCharge error";
        ifs.close();

        base_status.robot.main_error = MODE_GO_BACK_AND_CHARGING;
        base_status.robot.sub_error  = 1;
        base_status.robot.mode       = MODE_ERROR;
        return;
    }
    ifs.close();

    if (json_charge_point["point"].size() == 0) {
        // ROS_ERROR("error have no charge point");
        PLOG_ERROR << "error have no charge point";
        base_status.robot.main_error = MODE_GO_BACK_AND_CHARGING;
        base_status.robot.sub_error  = 2;
        base_status.robot.mode       = MODE_ERROR;
        return;
    }

    int                       index     = 0;
    geometry_msgs::Quaternion goal_quat = tf::createQuaternionMsgFromYaw(json_charge_point["point"][index]["z"].asDouble());
    set_next_navigation_point("map", json_charge_point["point"][index]["x"].asDouble(), json_charge_point["point"][index]["y"].asDouble(), goal_quat.z, goal_quat.w);
    publish_return_charge_state();

    //导航启动反馈反馈
    push_task_feedback_data_to_mqtt_send_que(
        "charge",
        0,
        "",
        "start",
        next_nav_point.pose.position.x,
        next_nav_point.pose.position.y,
        tf2::getYaw(next_nav_point.pose.orientation),
        base_status.pose.x,
        base_status.pose.y,
        base_status.pose.yaw);

    base_status.robot.last_mode = base_status.robot.mode;
    base_status.robot.mode      = MODE_GO_BACK_AND_CHARGING;
}

/**
 * @brief 退出充电模式
 *
 * 取消当前导航任务并停止充电控制,退出充电状态。
 */
void exit_charge_mode() {
    //取消导航
    cancel_navigation();
    control_charging_system(0);
}

/**
 * @brief 开始定位任务
 *
 * 启动定位任务,导航到指定的定位点。
 *
 * @param id 定位点ID
 */
void start_location_task(int id) {
    Json::Reader reader;
    // clear
    // json_location_point.clear();
    std::ifstream ifs(location_point_filename.c_str(),
                      std::ifstream::in); // only read
    if (ifs.is_open()) {
        std::cout << "file is already open" << endl;
    }

    if (!reader.parse(ifs, json_location_point)) {
        // ROS_ERROR("start_GoCharge error");
        PLOG_ERROR << "start location error";
        ifs.close();

        base_status.robot.main_error = MODE_SLAM_LOC;
        base_status.robot.sub_error  = 0;
        base_status.robot.mode       = MODE_ERROR;
        return;
    }
    ifs.close();

    if (json_location_point["point"].size() == 0) {
        // ROS_ERROR("error have no location point");
        PLOG_ERROR << "error have no location point";
        base_status.robot.main_error = MODE_SLAM_LOC;
        base_status.robot.sub_error  = 0;
        base_status.robot.mode       = MODE_ERROR;
        return;
    }

    set_client_scan_icp_goal(0, id);
    push_task_feedback_data_to_mqtt_send_que("location", id, "", "start", 0, 0, 0, 0, 0, 0);

    base_status.robot.last_mode = base_status.robot.mode;
    base_status.robot.mode      = MODE_SLAM_LOC;
}

// start location
// task_mode 0:对准, 1:退后
void start_more_task_Location(int task_mode, int id) {
    Json::Reader reader;
    // clear
    // json_location_point.clear();
    std::ifstream ifs(location_point_filename.c_str(),
                      std::ifstream::in); // only read
    if (ifs.is_open()) {
        std::cout << "file is already open" << endl;
    }

    if (!reader.parse(ifs, json_location_point)) {
        // ROS_ERROR("start_GoCharge error");
        PLOG_ERROR << "start_GoCharge error";
        ifs.close();

        base_status.robot.main_error = MODE_SLAM_LOC;
        base_status.robot.sub_error  = 0;
        base_status.robot.mode       = MODE_ERROR;
        return;
    }
    ifs.close();

    if (json_location_point["point"].size() == 0) {
        // ROS_ERROR("error have no location point");
        PLOG_ERROR << "error have no location point";
        base_status.robot.main_error = MODE_SLAM_LOC;
        base_status.robot.sub_error  = 0;
        base_status.robot.mode       = MODE_ERROR;
        return;
    }

    int index = id;
    set_client_scan_icp_goal(task_mode, id);

    base_status.robot.last_mode = base_status.robot.mode;
}

void stop_Location(void) { set_client_scan_icp_goal(1, setting_of_location.start_id); }

//启动特定巡航点
void start_more_task_interest_point(int point_index) {
    Json::Reader reader;
    // clear
    // json_interest_point.clear();
    std::ifstream ifs(filename_of_interesting_point.c_str(),
                      std::ifstream::in); // only read
    if (ifs.is_open()) {
        std::cout << "file is already open" << endl;
    }

    if (!reader.parse(ifs, json_interesting_point_list)) {
        // ROS_ERROR("start_more_task_interest_point error");
        PLOG_ERROR << "start_more_task_interest_point error";
        ifs.close();
        base_status.robot.main_error = MODE_MULTI_TASK;
        base_status.robot.sub_error  = 1;
        base_status.robot.mode       = MODE_ERROR;
        return;
    }
    ifs.close();

    if (json_interesting_point_list["point"].size() == 0) {
        // ROS_ERROR("error have no interest point");
        PLOG_ERROR << "error have no interest point";
        base_status.robot.main_error = MODE_MULTI_TASK;
        base_status.robot.sub_error  = 2;
        base_status.robot.mode       = MODE_ERROR;
        return;
    }

    geometry_msgs::Quaternion goal_quat = tf::createQuaternionMsgFromYaw(json_interesting_point_list["point"][point_index]["z"].asDouble());
    set_next_navigation_point("map", json_interesting_point_list["point"][point_index]["x"].asDouble(), json_interesting_point_list["point"][point_index]["y"].asDouble(), goal_quat.z, goal_quat.w);
}

void start_more_task_track_first(int id, int dir) {
    Json::Reader reader;
    // clear
    // json_track_point.clear();
    std::ifstream ifs(trajectory_point_filename.c_str(),
                      std::ifstream::in); // only read
    if (ifs.is_open()) {
        std::cout << "file is already open" << endl;
    }

    if (!reader.parse(ifs, json_trajectory_point_list)) {
        // ROS_ERROR("start_track error");
        PLOG_ERROR << "start_track error";
        ifs.close();

        base_status.robot.main_error = MODE_MULTI_TASK;
        base_status.robot.sub_error  = 3;
        base_status.robot.mode       = MODE_ERROR;
        return;
    }
    ifs.close();

    if (json_trajectory_point_list["track_dis"].size() < 1) {
        // ROS_ERROR("error have no trajectory point");
        PLOG_ERROR << "error have no trajectory point";
        base_status.robot.main_error = MODE_MULTI_TASK;
        base_status.robot.sub_error  = 4;
        base_status.robot.mode       = MODE_ERROR;
        return;
    }

    if (dir == 2) {
        int size = json_trajectory_point_list["track_dis"][id].size();
        if (size <= 2) {
            // ROS_ERROR("error trajectory point nide mroe two");
            PLOG_ERROR << "error trajectory point nide mroe two";
            base_status.robot.main_error = MODE_MULTI_TASK;
            base_status.robot.sub_error  = 5;
            base_status.robot.mode       = MODE_ERROR;
            return;
        }

        setting_of_navigation_tracking_mode.first_point.x = json_trajectory_point_list["track_dis"][id][(int)0]["x"].asDouble();
        setting_of_navigation_tracking_mode.first_point.y = json_trajectory_point_list["track_dis"][id][(int)0]["y"].asDouble();

        setting_of_navigation_tracking_mode.second_point.x = json_trajectory_point_list["track_dis"][id][1]["x"].asDouble();
        setting_of_navigation_tracking_mode.second_point.y = json_trajectory_point_list["track_dis"][id][1]["y"].asDouble();
    } else {
        int size = json_trajectory_point_list["track_dis"][id].size();
        if (size < 3) {
            // ROS_ERROR("error trajectory point nide mroe three");
            PLOG_ERROR << "error trajectory point nide mroe three";
            base_status.robot.main_error = MODE_MULTI_TASK;
            base_status.robot.sub_error  = 5;
            base_status.robot.mode       = MODE_ERROR;
            return;
        }

        setting_of_navigation_tracking_mode.first_point.x = json_trajectory_point_list["track_dis"][id][size - 1]["x"].asDouble();
        setting_of_navigation_tracking_mode.first_point.y = json_trajectory_point_list["track_dis"][id][size - 1]["y"].asDouble();

        setting_of_navigation_tracking_mode.second_point.x = json_trajectory_point_list["track_dis"][id][size - 2]["x"].asDouble();
        setting_of_navigation_tracking_mode.second_point.y = json_trajectory_point_list["track_dis"][id][size - 2]["y"].asDouble();
    }

    double theta = atan2(
        (setting_of_navigation_tracking_mode.second_point.y - setting_of_navigation_tracking_mode.first_point.y),
        (setting_of_navigation_tracking_mode.second_point.x - setting_of_navigation_tracking_mode.first_point.x)); //

    geometry_msgs::Quaternion goal_quat = tf::createQuaternionMsgFromYaw(theta);
    set_next_navigation_point("map", setting_of_navigation_tracking_mode.first_point.x, setting_of_navigation_tracking_mode.first_point.y, goal_quat.z, goal_quat.w);

    setting_of_navigation_tracking_mode.finish_goal = 5;
    //启动了为步骤0
    setting_of_navigation_tracking_mode.track_pause_step = 0;
    // base_status.robot.status = Mod_Trajectory;
}

// start  2:正向运行 3:逆向运行
void start_more_task_track(int id, int dir) {
    Json::Reader reader;
    // clear
    // json_track_point.clear();
    std::ifstream ifs(trajectory_point_filename.c_str(),
                      std::ifstream::in); // only read
    if (ifs.is_open()) {
        std::cout << "file is already open" << endl;
    }

    if (!reader.parse(ifs, json_trajectory_point_list)) {
        // ROS_ERROR("start_track error");
        PLOG_ERROR << "start_track error";
        ifs.close();
        base_status.robot.main_error = MODE_MULTI_TASK;
        base_status.robot.sub_error  = 3;
        base_status.robot.mode       = MODE_ERROR;
        return;
    }
    ifs.close();

    if (json_trajectory_point_list["track_dis"].size() == 0) {
        // ROS_ERROR("error have no trajectory point");
        PLOG_ERROR << "error have no trajectory point";
        base_status.robot.main_error = MODE_MULTI_TASK;
        base_status.robot.sub_error  = 4;
        base_status.robot.mode       = MODE_ERROR;
        return;
    }

    geometry_msgs::PoseArray  track_point;
    geometry_msgs::Pose       pose;
    geometry_msgs::Quaternion goal_quat;

    int index = id;

    if (dir == Forward_Direction) {
        //防止越界
        int min_i = 0;
        if (json_trajectory_point_list["track_dis"][index].size() == 1) {
            min_i = 0;
        }

        for (int i = 0; i < json_trajectory_point_list["track_dis"][index].size(); i++) {
            pose.position.x  = json_trajectory_point_list["track_dis"][index][i]["x"].asDouble();
            pose.position.y  = json_trajectory_point_list["track_dis"][index][i]["y"].asDouble();
            goal_quat        = tf::createQuaternionMsgFromYaw(json_trajectory_point_list["track_dis"][index][i]["theta"].asDouble());
            pose.orientation = goal_quat;
            track_point.poses.push_back(pose);
        }
    } else if (dir == Reverse_Direction) {
        //倒数第二个点可能离终点很近+1  防止越界
        int min_i = json_trajectory_point_list["track_dis"][index].size() - 1;
        if (min_i < 0) {
            min_i = 0;
        }

        for (int i = min_i; i >= 0; i--) {
            pose.position.x = json_trajectory_point_list["track_dis"][index][i]["x"].asDouble();
            pose.position.y = json_trajectory_point_list["track_dis"][index][i]["y"].asDouble();
            if (i != 0) {
                goal_quat = tf::createQuaternionMsgFromYaw(json_trajectory_point_list["track_dis"][index][i]["theta"].asDouble() - 3.141592);
            } else {
                goal_quat = tf::createQuaternionMsgFromYaw(json_trajectory_point_list["track_dis"][index][i]["theta"].asDouble());
            }
            pose.orientation = goal_quat;
            track_point.poses.push_back(pose);
        }
    }

    int size = track_point.poses.size();
    if (size) {
        next_nav_point.pose = track_point.poses[size - 1];
    }
    pub_trajectory_point.publish(track_point);
    ros::param::set("/move_base/TebLocalPlannerROS/plan_need_clear", true);

    //设置轨迹模式
    set_trajectory_goal();
    //启动了为步骤1
    setting_of_navigation_tracking_mode.track_pause_step = 1;
}

//多任务启动
void start_more_task(void) {
    //暂停解除
    if (setting_of_multi_task.pause_flag == true) {
        setting_of_multi_task.pause_flag = false;
        if (setting_of_navigation_tracking_mode.track_pause_step == 2) {
            setting_of_navigation_tracking_mode.track_pause_step = 3;
        }
    } else {
        setting_of_navigation_tracking_mode.track_pause_step = 0;
    }
    // else
    {
        Json::Reader reader;
        // clear
        // json_more_task.clear();
        std::ifstream ifs(more_task_filename.c_str(),
                          std::ifstream::in); // only read
        if (ifs.is_open()) {
            std::cout << "file is already open" << endl;
        }

        if (!reader.parse(ifs, json_more_task)) {
            // ROS_ERROR("start_more_task error");
            PLOG_ERROR << "start_more_task error";
            ifs.close();

            base_status.robot.main_error = MODE_MULTI_TASK;
            base_status.robot.sub_error  = 6;
            base_status.robot.mode       = MODE_ERROR;
            return;
        }
        ifs.close();

        if (json_more_task["task"].size() == 0) {
            // ROS_ERROR("error have no task point");
            PLOG_ERROR << "error have no task point";
            base_status.robot.main_error = MODE_MULTI_TASK;
            base_status.robot.sub_error  = 7;
            base_status.robot.mode       = MODE_ERROR;
            return;
        }

        // nav point
        if (json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["type"] == "nav") {
            start_more_task_interest_point(json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["id"].asInt());
        }
        // track point
        else if (json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["type"] == "track") {
            int id  = json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["id"].asInt();
            int dir = 0;
            if (json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["dir"] == "forward") {
                dir = 2;
            } else // back
            {
                dir = 3;
            }

            // track.track_pause_step 循迹启动了为步骤1 取消了为步骤2
            // 在暂停标志下再启动为步骤3
            if (setting_of_navigation_tracking_mode.track_pause_step == 3) {
                start_more_task_track(id, dir);
            } else {
                start_more_task_track_first(id, dir);
            }
        } else if (json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["type"] == "loc") {
            if (json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["dir"] == "forward") {
                start_more_task_Location(0, json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["id"].asInt());
            } else // back
            {
                start_more_task_Location(1, json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["id"].asInt());
            }
        }
        // qr_location point
        else if (json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["type"] == "qr") {
            if (json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["dir"] == "forward") {
                start_multi_task_qr_location(json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["id"].asInt());
            } else // back
            {
                stop_qr_location();
            }
        }
    }
}

/**
 * @brief 暂停多任务执行
 *
 * 设置多任务暂停标志,停止当前跟踪任务。
 */
void pause_multi_task(void) {
    setting_of_multi_task.pause_flag = true;
    stop_track();

    //如果循迹启动了则标记为取消
    if (setting_of_navigation_tracking_mode.track_pause_step == 1) {
        setting_of_navigation_tracking_mode.track_pause_step = 2;
    } else {
        setting_of_navigation_tracking_mode.track_pause_step = 0;
    }
    base_status.robot.sub_error = -1;
}

/**
 * @brief 停止多任务执行
 *
 * 终止当前的多任务执行,重置任务状态。
 */
void stop_multi_task(void) {
    setting_of_multi_task.main_task  = 0;
    setting_of_multi_task.sub_task   = 0;
    setting_of_multi_task.pause_flag = false;
    stop_track();
}

/**
 * @brief 设置运行速度
 *
 * 设置机器人的运行速度,通过动态参数服务器修改move_base的TebLocalPlannerROS参数。
 *
 * @param speed 期望设置的速度值
 */
void set_speed(double speed) {
    double max_speed = 1.5;
    double min_speed = 0.1;
    speed            = max(min_speed, min(speed, max_speed));
    //动态参赛服务器设置才行
    // ros::param::set("/move_base/TebLocalPlannerROS/max_vel_x",set_speed);
    std::string str = "rosrun dynamic_reconfigure dynparam set "
                      "/move_base/TebLocalPlannerROS max_vel_x  " +
                      std::to_string(speed);
    const char *p      = str.c_str(); //同上,要加const或者等号右边用char*
    int         status = system(p);
    // ROS_WARN("set run speed %.2f",set_speed);
    // PLOG_WARNING << "set run speed:" << speed;
    PLOG_INFO << "设置速度:" << speed;
}

/*****************************************deal***************************************************************/

// ==================== 12. 命令处理函数 (Command Processing Functions)
// ====================

/**
 * @brief 处理移动命令
 *
 * 处理机器人移动控制命令,设置线速度和角速度。
 *
 * @param value 包含移动参数的JSON对象,包含线速度和角速度
 */
void handle_move_cmd(Json::Value value) {
    double               vx = 0.0, vy = 0.0, vz = 0.0;
    geometry_msgs::Twist cmd_vel;

    // 在空闲或者建图模式下才能执行移动命令
    if (base_status.robot.mode == MODE_FREE || base_status.robot.mode == MODE_MAPPING) {
        vx = value["vx"].asDouble();
        vy = value["vy"].asDouble();
        vz = value["vz"].asDouble();

        cmd_vel.linear.x  = vx;
        cmd_vel.linear.y  = vy;
        cmd_vel.angular.z = vz;

        // pub
        pub_cmd_vel.publish(cmd_vel);

        PLOG_INFO << "vx：" << vx << " "
                  << "vy:" << vy << " "
                  << "vz:" << vz;
    }
}
//
/**
 * @brief 处理兴趣点控制命令
 *
 * 处理关于兴趣点的控制命令
 *
 * @param value 包含兴趣点控制参数的JSON对象
 */
void handle_control_interesting_point_cmd(Json::Value value) {
    if (value["cmd"] == "delete") {
        std::ofstream ofs;
        ofs.open(filename_of_interesting_point);
        ofs.close();
    } else if (value["cmd"] == "start") {
        if (base_status.robot.mode == MODE_FREE) {
            setting_of_system.move_base_pause_time_between_interesting_points = value["time"].asDouble();
            setting_of_navigation.pause_time_between_interesting_points       = value["time"].asDouble();
            setting_of_navigation.start_interesting_point_index               = value["id"].asInt();
            setting_of_navigation.is_circular_navigation                      = value["circulates"].asBool();
            setting_of_navigation.is_tracking_mode                            = value["path_mode"].asBool();
            setting_of_navigation.half_path_pause_time                        = value["path_stop_time"].asDouble();
            setting_of_navigation_tracking_mode.half_path_pause_time          = setting_of_navigation.half_path_pause_time;
            PLOG_INFO << "设置顺序兴趣点巡航参数完成";
            PLOG_INFO << "起始点ID：" << setting_of_navigation.start_interesting_point_index;
            PLOG_INFO << "巡航间隔时间：" << setting_of_navigation.pause_time_between_interesting_points;
            PLOG_INFO << "是否循环巡航：" << setting_of_navigation.is_circular_navigation;
            PLOG_INFO << "是否轨道模式：" << setting_of_navigation.is_tracking_mode;
            PLOG_INFO << "half_path停留时间：" << setting_of_navigation.half_path_pause_time;
            set_speed(value["run_speed"].asDouble());
            start_order_interesting_point_navigation(setting_of_navigation.pause_time_between_interesting_points, setting_of_navigation.start_interesting_point_index);
        } else {
            json_feedback["cmd_type"] = Json::Value("feedback");
            json_feedback["cmd"]      = Json::Value("interest_point_error");
            mqtt_send_que.push(JSON_FEEDBACK);
        }
    } else if (value["cmd"] == "random") {
        if (base_status.robot.mode == MODE_FREE) {
            setting_of_system.move_base_pause_time_between_interesting_points = value["time"].asDouble();
            setting_of_navigation.pause_time_between_interesting_points       = value["time"].asDouble();
            setting_of_navigation.start_interesting_point_index               = value["id"].asInt();
            setting_of_navigation.is_circular_navigation                      = value["circulates"].asBool();
            setting_of_navigation.is_tracking_mode                            = value["path_mode"].asBool();
            setting_of_navigation.half_path_pause_time                        = value["path_stop_time"].asDouble();
            setting_of_navigation_tracking_mode.half_path_pause_time          = setting_of_navigation.half_path_pause_time;
            PLOG_INFO << "设置随机兴趣点巡航参数完成";
            PLOG_INFO << "起始点ID：" << setting_of_navigation.start_interesting_point_index;
            PLOG_INFO << "巡航间隔时间：" << setting_of_navigation.pause_time_between_interesting_points;
            PLOG_INFO << "是否循环巡航：" << setting_of_navigation.is_circular_navigation;
            PLOG_INFO << "是否轨道模式：" << setting_of_navigation.is_tracking_mode;
            PLOG_INFO << "half_path停留时间：" << setting_of_navigation.half_path_pause_time;
            set_speed(value["run_speed"].asDouble());
            start_random_interesting_point_navigation(setting_of_navigation.pause_time_between_interesting_points);
        } else {
            json_feedback["cmd_type"] = Json::Value("feedback");
            json_feedback["cmd"]      = Json::Value("interest_point_error");
            mqtt_send_que.push(JSON_FEEDBACK);
        }
    } else if (value["cmd"] == "stop") {
        cancel_navigation();
        base_status.robot.last_mode = MODE_FREE;
        push_task_feedback_data_to_mqtt_send_que("nav", 0, "", "stop", 0, 0, 0, 0, 0, 0);
    } else if (value["cmd"] == "get") {
        read_json_file(filename_of_interesting_point, &json_interesting_point_list);
        PLOG_INFO << "读取兴趣点文件完成";
        mqtt_send_que.push(JSON_INS_POINTS);
    }
}

/**
 * @brief 处理添加兴趣点命令
 *
 * 将新的兴趣点信息保存到配置文件中。
 *
 * @param value 包含兴趣点信息的JSON对象
 */
void handle_add_interesting_point_cmd(Json::Value value) {
    std::string        str;
    Json::StyledWriter swriter;
    std::ofstream      ofs;

    str = swriter.write(value);
    ofs.open(filename_of_interesting_point);
    ofs << str;
    ofs.close();

    if (base_status.robot.mode != MODE_MAPPING) {
        json_feedback["cmd_type"] = Json::Value("feedback");
        json_feedback["cmd"]      = Json::Value("interest_point_sucess");
        mqtt_send_que.push(JSON_FEEDBACK);
    }

    PLOG_INFO << "写入兴趣点文件完成";
}

/**
 * @brief 处理充电点控制命令
 *
 * 处理充电点的控制命令,如开始充电、停止充电等操作。
 *
 * @param value 包含充电点控制参数的JSON对象
 */
void handle_control_charge_point_cmd(Json::Value value) {
    if (value["cmd"] == "set") {
        Json::Value        value;
        Json::Value        point;
        Json::StyledWriter swriter;
        std::ofstream      ofs;
        std::string        str;

        value["cmd_type"] = Json::Value("charge_point");
        value["cmd"]      = Json::Value("set");

        point["x"]     = Json::Value(0.0);
        point["y"]     = Json::Value(0.0);
        point["yaw"]   = Json::Value(0.0);
        value["point"] = point;

        str = swriter.write(value);
        ofs.open(charge_point_filename);
        ofs << str;
        ofs.close();
        printf("set charge point sucess!\n");
    }

    else if (value["cmd"] == "get") {
        read_json_file(charge_point_filename, &json_charge_point);
        // std::cout << json_charge_point << std::endl;
        // send
        mqtt_send_que.push(JSON_CHARGE_POINT);
    }

    else if (value["cmd"] == "goto") {
        //不在建图模式下和循迹模式下
        if (base_status.robot.mode != MODE_MAPPING && base_status.robot.mode != MODE_TRACKING) {
            setting_of_system.go_charge_error_time = value["time"].asInt();
            setting_of_navigation.is_tracking_mode = value["path_mode"].asBool();
            set_speed(value["run_speed"].asDouble());
            start_charging_task(setting_of_system.go_charge_error_time);
        } else {
            json_feedback["cmd_type"] = Json::Value("feedback");
            json_feedback["cmd"]      = Json::Value("goto_charge_error");
            // send
            mqtt_send_que.push(JSON_FEEDBACK);
        }

    } else if (value["cmd"] == "stop") {
        exit_charge_mode();
        push_task_feedback_data_to_mqtt_send_que("charge", 0, "", "stop", 0, 0, 0, 0, 0, 0);
    }
}

/**
 * @brief 处理添加充电点命令
 *
 * 将新的充电点信息保存到配置文件中。
 *
 * @param value 包含充电点信息的JSON对象
 */
void handle_add_charge_point_cmd(Json::Value value) {
    std::string        str;
    Json::StyledWriter swriter;
    std::ofstream      ofs;

    str = swriter.write(value);
    ofs.open(charge_point_filename);
    ofs << str;
    ofs.close();

    if (base_status.robot.mode != MODE_MAPPING) {
        json_feedback["cmd_type"] = Json::Value("feedback");
        json_feedback["cmd"]      = Json::Value("charge_point_sucess");
        // send
        mqtt_send_que.push(JSON_FEEDBACK);
    }

    printf("writer charge point sucess!\n");
}

/**
 * @brief 处理定位点控制命令
 *
 * 处理定位点的控制命令,如开始定位、停止定位等操作。
 *
 * @param value 包含定位点控制参数的JSON对象
 */
void handle_control_location_point_cmd(Json::Value value) {
    if (value["cmd"] == "set") {
        int id = value["id"].asInt();
        //由于同一个进程内的所有线程共享内存和变量,因此在传递参数时需作特殊处理,值传递。
        int ret = pthread_create(&thread_record_location_point, NULL, run_set_location,
                                 &id);                //创建位置记录线程
        pthread_detach(thread_record_location_point); // 线程分离,结束时自动回收资源
        PLOG_INFO << "set location id:" << id;
    }

    else if (value["cmd"] == "get") {
        read_json_file(location_point_filename, &json_location_point);
        // std::cout << json_location_point << std::endl;
        // send
        mqtt_send_que.push(JSON_LOCATION_POINT);
    }

    else if (value["cmd"] == "start") {
        //空闲模式下
        if (base_status.robot.mode == MODE_FREE) {
            base_status.robot.mode = MODE_SLAM_LOC;
            start_location_task(value["id"].asInt());
        } else {
            json_feedback["cmd_type"] = Json::Value("feedback");
            json_feedback["cmd"]      = Json::Value("location_start_error");
            // send
            mqtt_send_que.push(JSON_FEEDBACK);
        }

    } else if (value["cmd"] == "stop") {
        //定位模式下
        if (base_status.robot.mode == MODE_SLAM_LOC) {
            stop_Location();
            push_task_feedback_data_to_mqtt_send_que("location", 0, "", "stop", 0, 0, 0, 0, 0, 0);
        } else if (base_status.robot.mode == MODE_ERROR) {
            base_status.robot.mode = MODE_FREE;
        }
    }
}

/**
 * @brief 处理添加定位点命令
 *
 * 将新的定位点信息保存到配置文件中。
 *
 * @param value 包含定位点信息的JSON对象
 */
void handle_add_location_point_cmd(Json::Value value) {
    std::string        str;
    Json::StyledWriter swriter;
    std::ofstream      ofs;

    str = swriter.write(value);
    ofs.open(location_point_filename);
    ofs << str;
    ofs.close();

    if (base_status.robot.mode != MODE_MAPPING) {
        json_feedback["cmd_type"] = Json::Value("feedback");
        json_feedback["cmd"]      = Json::Value("location_point_sucess");
        // send
        mqtt_send_que.push(JSON_FEEDBACK);
    }

    printf("writer location point sucess!\n");
}

//二维码
/**
 * @brief 处理二维码命令
 *
 * 处理二维码相关的控制命令。
 *
 * @param value 包含二维码控制参数的JSON对象
 */
void handle_qr_command(Json::Value value) {
    if (value["cmd"] == "set") {
        if (value["cmd_type"] == "qr_location_point_control") {
            int id = value["id"].asInt();
            PLOG_INFO << "set location id:" << id;
            run_qr_location_setup(id);
        }
    }

    else if (value["cmd"] == "get") {
        if (value["cmd_type"] == "qr_location_point_control") {
            read_json_file(qr_location_point_filename, &json_qr_pose);
            mqtt_send_que.push(JSON_QR_POSE);
        }
    }

    else if (value["cmd"] == "start") {
        //空闲模式下
        if (base_status.robot.mode == MODE_FREE) {
            base_status.robot.mode = MODE_QR_LOC;
            start_qr_location(value["id"].asInt());
        } else {
            json_feedback["cmd_type"] = Json::Value("feedback");
            json_feedback["cmd"]      = Json::Value("qr_location_start_error");
            // send
            mqtt_send_que.push(JSON_FEEDBACK);
        }
    }

    else if (value["cmd"] == "stop") {
        stop_qr_location();
        push_task_feedback_data_to_mqtt_send_que("qr_tracker", 0, "", "stop", 0, 0, 0, 0, 0, 0);
    }
}

//二维码
/**
 * @brief 处理添加二维码命令
 *
 * 将新的二维码信息保存到配置文件中。
 *
 * @param value 包含二维码信息的JSON对象
 */
void handle_qr_add(Json::Value value) {
    std::string        str;
    Json::StyledWriter swriter;
    std::ofstream      ofs;

    str = swriter.write(value);
    ofs.open(qr_location_point_filename);
    ofs << str;
    ofs.close();

    if (base_status.robot.mode != MODE_MAPPING) {
        json_feedback["cmd_type"] = Json::Value("feedback");
        json_feedback["cmd"]      = Json::Value("qr_location_point_sucess");
        // send
        mqtt_send_que.push(JSON_FEEDBACK);
    }

    printf("writer qr location point sucess!\n");
}

/**
 * @brief 开始轨迹跟踪
 *
 * @param id 轨迹点索引
 * @param dir 方向 true:正向 false:逆向
 */
void start_track_first(int id, bool dir) {
    Json::Reader  reader;
    std::ifstream ifs(trajectory_point_filename.c_str(), std::ifstream::in);
    if (ifs.is_open()) {
        std::cout << "file is already open" << endl;
    }

    if (!reader.parse(ifs, json_trajectory_point_list)) {
        // ROS_ERROR("start_track error");
        PLOG_ERROR << "start_track error";
        ifs.close();
        base_status.robot.main_error = MODE_TRACKING;
        base_status.robot.sub_error  = 1;
        base_status.robot.mode       = MODE_ERROR;
        return;
    }
    ifs.close();

    if (json_trajectory_point_list["track_dis"].size() < 1) {
        // ROS_ERROR("error have no trajectory point");
        PLOG_ERROR << "error have no trajectory point";
        base_status.robot.main_error = MODE_TRACKING;
        base_status.robot.sub_error  = 2;
        base_status.robot.mode       = MODE_ERROR;
        return;
    }

    if (dir == false) {
        int size = json_trajectory_point_list["track_dis"][id].size();
        if (size <= 2) {
            // ROS_ERROR("error trajectory point nide mroe two");
            PLOG_ERROR << "error trajectory point nide mroe two";
            base_status.robot.main_error = MODE_MULTI_TASK;
            base_status.robot.sub_error  = 5;
            base_status.robot.mode       = MODE_ERROR;
            return;
        }

        setting_of_navigation_tracking_mode.first_point.x = json_trajectory_point_list["track_dis"][id][(int)0]["x"].asDouble();
        setting_of_navigation_tracking_mode.first_point.y = json_trajectory_point_list["track_dis"][id][(int)0]["y"].asDouble();

        setting_of_navigation_tracking_mode.second_point.x = json_trajectory_point_list["track_dis"][id][1]["x"].asDouble();
        setting_of_navigation_tracking_mode.second_point.y = json_trajectory_point_list["track_dis"][id][1]["y"].asDouble();
    } else {
        int size = json_trajectory_point_list["track_dis"][id].size();
        if (size < 3) {
            // ROS_ERROR("error trajectory point nide mroe three");
            PLOG_ERROR << "error trajectory point nide mroe three";
            base_status.robot.main_error = MODE_MULTI_TASK;
            base_status.robot.sub_error  = 5;
            base_status.robot.mode       = MODE_ERROR;
            return;
        }

        setting_of_navigation_tracking_mode.first_point.x = json_trajectory_point_list["track_dis"][id][size - 1]["x"].asDouble();
        setting_of_navigation_tracking_mode.first_point.y = json_trajectory_point_list["track_dis"][id][size - 1]["y"].asDouble();
        //防止最后一个点与倒数第二个点太近
        setting_of_navigation_tracking_mode.second_point.x = json_trajectory_point_list["track_dis"][id][size - 2]["x"].asDouble();
        setting_of_navigation_tracking_mode.second_point.y = json_trajectory_point_list["track_dis"][id][size - 2]["y"].asDouble();
    }

    /*
    track.first_point.x =
    json_track_point["track_dis"][id][(int)0]["x"].asDouble();
    track.first_point.y =
    json_track_point["track_dis"][id][(int)0]["y"].asDouble();

    track.second_point.x = json_track_point["track_dis"][id][1]["x"].asDouble();
    track.second_point.y = json_track_point["track_dis"][id][1]["y"].asDouble();
    */

    double theta = atan2(
        (setting_of_navigation_tracking_mode.second_point.y - setting_of_navigation_tracking_mode.first_point.y),
        (setting_of_navigation_tracking_mode.second_point.x - setting_of_navigation_tracking_mode.first_point.x)); //

    geometry_msgs::Quaternion goal_quat = tf::createQuaternionMsgFromYaw(theta);
    // 标记：当前为"前往主轨迹起点"的阶段（过程一）
    need_nav_to_main_trajectory_start = true;
    set_next_navigation_point("map", setting_of_navigation_tracking_mode.first_point.x, setting_of_navigation_tracking_mode.first_point.y, goal_quat.z, goal_quat.w);

    setting_of_navigation_tracking_mode.finish_goal = 5;
    base_status.robot.mode                          = MODE_TRACKING;
}

// start  id 第几条轨迹 //dir 2:正向运行 3:逆向运行
void start_track(int id, int dir) {
    // 记录时间戳：执行到 start_track
    ros::Time start_track_time = ros::Time::now();
    char time_str_track[64];
    time_t raw_time_track = start_track_time.sec;
    struct tm* time_info_track = localtime(&raw_time_track);
    strftime(time_str_track, sizeof(time_str_track), "%Y-%m-%d %H:%M:%S", time_info_track);
    PLOG_WARNING << "[轨迹时间戳] 执行start_track: " << time_str_track
                << "." << (int)(start_track_time.toNSec() / 1000000) % 1000
                << " traj_id=" << id << " dir=" << (dir == 0 ? "forward" : "reverse");

    if (setting_of_process_plate_spot.enable_process_plate_spot_in_navigation) {
        PLOG_INFO << "启动车牌检测和车位绑定功能";
        start_process_plate_spot();
    }
    if (setting_of_process_vehicle_details.enable_process_vehicle_details_in_navigation) {
        PLOG_INFO << "启动车辆详情检测功能（颜色/异常）";
        start_process_vehicle_details();
    }
    Json::Reader reader;
    // clear
    // json_track_point.clear();
    std::ifstream ifs(trajectory_point_filename.c_str(),
                      std::ifstream::in); // only read
    if (ifs.is_open()) {
        std::cout << "file is already open" << endl;
    }

    if (!reader.parse(ifs, json_trajectory_point_list)) {
        // ROS_ERROR("start_track error");
        PLOG_ERROR << "start_track error";
        ifs.close();
        base_status.robot.main_error = MODE_TRACKING;
        base_status.robot.sub_error  = 1;
        base_status.robot.mode       = MODE_ERROR;
        return;
    }
    ifs.close();

    if (json_trajectory_point_list["track_dis"].size() == 0) {
        // ROS_ERROR("error have no trajectory point");
        PLOG_ERROR << "error have no trajectory point";
        base_status.robot.main_error = MODE_TRACKING;
        base_status.robot.sub_error  = 2;
        base_status.robot.mode       = MODE_ERROR;
        return;
    }

    geometry_msgs::PoseArray  track_point;
    geometry_msgs::Pose       pose;
    geometry_msgs::Quaternion goal_quat;

    int index = id;

    if (dir == Forward_Direction) {
        //防止越界
        int min_i = 0;
        if (json_trajectory_point_list["track_dis"][index].size() == 1) {
            min_i = 0;
        }

        for (int i = 0; i < json_trajectory_point_list["track_dis"][index].size(); i++) {
            pose.position.x  = json_trajectory_point_list["track_dis"][index][i]["x"].asDouble();
            pose.position.y  = json_trajectory_point_list["track_dis"][index][i]["y"].asDouble();
            goal_quat        = tf::createQuaternionMsgFromYaw(json_trajectory_point_list["track_dis"][index][i]["theta"].asDouble());
            pose.orientation = goal_quat;
            track_point.poses.push_back(pose);
        }
    } else if (dir == Reverse_Direction) {
        //倒数第二个点可能离终点很近+1  防止越界
        int min_i = json_trajectory_point_list["track_dis"][index].size() - 1;
        if (min_i < 0) {
            min_i = 0;
        }

        for (int i = min_i; i >= 0; i--) {
            pose.position.x = json_trajectory_point_list["track_dis"][index][i]["x"].asDouble();
            pose.position.y = json_trajectory_point_list["track_dis"][index][i]["y"].asDouble();
            //秒和纳秒逆转,最后一个不逆转
            if (i != 0) {
                goal_quat = tf::createQuaternionMsgFromYaw(json_trajectory_point_list["track_dis"][index][i]["theta"].asDouble() - 3.141592);
            } else {
                goal_quat = tf::createQuaternionMsgFromYaw(json_trajectory_point_list["track_dis"][index][i]["theta"].asDouble());
            }
            pose.orientation = goal_quat;
            track_point.poses.push_back(pose);
        }
    }

    pub_trajectory_point.publish(track_point);
    ros::param::set("/move_base/TebLocalPlannerROS/plan_need_clear", true);

    int size = track_point.poses.size();
    if (size) {
        next_nav_point.pose = track_point.poses[size - 1];
    }

    // 记录时间戳：控制器启动
    ros::Time controller_start_time = ros::Time::now();
    char time_str_controller[64];
    time_t raw_time_c = controller_start_time.sec;
    struct tm* time_info_c = localtime(&raw_time_c);
    strftime(time_str_controller, sizeof(time_str_controller), "%Y-%m-%d %H:%M:%S", time_info_c);
    PLOG_WARNING << "[主轨迹时间戳] 控制器启动: " << time_str_controller
                << "." << (int)(controller_start_time.toNSec() / 1000000) % 1000
                << " traj_id=" << id << " dir=" << (dir == 0 ? "forward" : "reverse");

    //设置轨迹模式
    set_trajectory_goal();
    base_status.robot.mode = MODE_TRACKING;
}

/**
 * @brief 从指定文件启动轨迹跟踪
 *
 * 从指定的轨迹文件读取轨迹点，发布轨迹并启动导航。
 * 用于避障重启时从 trajectory_point1.json 启动循迹。
 *
 * @param filename 轨迹文件路径
 * @param id 轨迹ID（第几条轨迹）
 * @param dir 运行方向（0=正向，1=逆向）
 */
void start_track_from_file(std::string filename, int id, int dir) {
    Json::Reader  reader;
    Json::Value   json_track_data;
    PLOG_WARNING << "[start_track_from_file] 开始读取轨迹文件: " << filename;

    std::ifstream ifs(filename.c_str(), std::ifstream::in);

    if(!ifs.is_open()) {
        PLOG_ERROR << "[start_track_from_file] 无法打开轨迹文件: " << filename;
        base_status.robot.main_error = MODE_TRACKING;
        base_status.robot.sub_error  = 1;
        base_status.robot.mode       = MODE_ERROR;
        return;
    }
    PLOG_WARNING << "[start_track_from_file] 文件已打开";

    if(!reader.parse(ifs, json_track_data)) {
        PLOG_ERROR << "[start_track_from_file] 解析轨迹文件失败: " << filename;
        ifs.close();
        base_status.robot.main_error = MODE_TRACKING;
        base_status.robot.sub_error  = 2;
        base_status.robot.mode       = MODE_ERROR;
        return;
    }
    ifs.close();
    PLOG_WARNING << "[start_track_from_file] JSON解析成功";

    if(!json_track_data.isMember("track_dis") || json_track_data["track_dis"].size() == 0) {
        PLOG_ERROR << "[start_track_from_file] 轨迹文件中没有 track_dis 数据";
        base_status.robot.main_error = MODE_TRACKING;
        base_status.robot.sub_error  = 3;
        base_status.robot.mode       = MODE_ERROR;
        return;
    }
    PLOG_WARNING << "[start_track_from_file] track_dis 包含 " << json_track_data["track_dis"].size() << " 条轨迹";

    // 构建轨迹点
    geometry_msgs::PoseArray  track_point;
    geometry_msgs::Pose       pose;
    geometry_msgs::Quaternion goal_quat;

    int index = id;
    if(dir == Forward_Direction) {
        // 正向运行：从起点到终点
        int min_i = 0;
        if(json_track_data["track_dis"][index].size() == 1) {
            min_i = 0;
        }

        for(int i = 0; i < json_track_data["track_dis"][index].size(); i++) {
            pose.position.x  = json_track_data["track_dis"][index][i]["x"].asDouble();
            pose.position.y  = json_track_data["track_dis"][index][i]["y"].asDouble();
            // 使用文件中的theta字段，如果不存在则计算
            if(json_track_data["track_dis"][index][i].isMember("theta")) {
                goal_quat = tf::createQuaternionMsgFromYaw(json_track_data["track_dis"][index][i]["theta"].asDouble());
            } else {
                // 计算朝向：通过当前点和下一个点
                if(i + 1 < json_track_data["track_dis"][index].size()) {
                    double dx = json_track_data["track_dis"][index][i+1]["x"].asDouble() - pose.position.x;
                    double dy = json_track_data["track_dis"][index][i+1]["y"].asDouble() - pose.position.y;
                    goal_quat = tf::createQuaternionMsgFromYaw(atan2(dy, dx));
                } else if(i > 0) {
                    double dx = pose.position.x - json_track_data["track_dis"][index][i-1]["x"].asDouble();
                    double dy = pose.position.y - json_track_data["track_dis"][index][i-1]["y"].asDouble();
                    goal_quat = tf::createQuaternionMsgFromYaw(atan2(dy, dx));
                } else {
                    goal_quat.w = 1.0;
                }
            }
            pose.orientation = goal_quat;
            track_point.poses.push_back(pose);
        }
    } else if(dir == Reverse_Direction) {
        // 逆向运行：从终点到起点
        int min_i = json_track_data["track_dis"][index].size() - 1;
        if(min_i < 0) {
            min_i = 0;
        }

        for(int i = min_i; i >= 0; i--) {
            pose.position.x = json_track_data["track_dis"][index][i]["x"].asDouble();
            pose.position.y = json_track_data["track_dis"][index][i]["y"].asDouble();
            // 使用文件中的theta字段，如果不存在则计算
            if(json_track_data["track_dis"][index][i].isMember("theta")) {
                goal_quat = tf::createQuaternionMsgFromYaw(json_track_data["track_dis"][index][i]["theta"].asDouble() - 3.141592);
            } else {
                // 计算朝向：逆向偏移PI
                if(i - 1 >= 0) {
                    double dx = json_track_data["track_dis"][index][i-1]["x"].asDouble() - pose.position.x;
                    double dy = json_track_data["track_dis"][index][i-1]["y"].asDouble() - pose.position.y;
                    goal_quat = tf::createQuaternionMsgFromYaw(atan2(dy, dx) - 3.141592);
                } else if(i < json_track_data["track_dis"][index].size() - 1) {
                    double dx = pose.position.x - json_track_data["track_dis"][index][i+1]["x"].asDouble();
                    double dy = pose.position.y - json_track_data["track_dis"][index][i+1]["y"].asDouble();
                    goal_quat = tf::createQuaternionMsgFromYaw(atan2(dy, dx) - 3.141592);
                } else {
                    goal_quat.w = 1.0;
                }
            }
            pose.orientation = goal_quat;
            track_point.poses.push_back(pose);
        }
    }

    if(track_point.poses.size() == 0) {
        PLOG_ERROR << "[start_track_from_file] 轨迹点数量为0";
        base_status.robot.main_error = MODE_TRACKING;
        base_status.robot.sub_error  = 4;
        base_status.robot.mode       = MODE_ERROR;
        return;
    }

    // 发布轨迹点
    pub_trajectory_point.publish(track_point);
    ros::param::set("/move_base/TebLocalPlannerROS/plan_need_clear", true);

    // 设置导航目标为轨迹终点
    int size = track_point.poses.size();
    next_nav_point.pose = track_point.poses[size - 1];

    PLOG_WARNING << "[start_track_from_file] 启动轨迹跟踪: 文件=" << filename
                << ", 点数=" << size
                << ", 起点=(" << track_point.poses[0].position.x << "," << track_point.poses[0].position.y << ")"
                << ", 终点=(" << track_point.poses[size-1].position.x << "," << track_point.poses[size-1].position.y << ")"
                << ", 方向=" << (dir == 0 ? "正向" : "逆向");

    // 启动轨迹跟踪
    set_trajectory_goal();
    base_status.robot.mode = MODE_TRACKING;
}

// stop
void stop_track(void) {
    if (setting_of_process_plate_spot.enable_process_plate_spot_in_navigation) {
        PLOG_INFO << "取消导航时,停止车牌识别与车位绑定功能";
        stop_process_plate_spot();
    }
    if (setting_of_process_vehicle_details.enable_process_vehicle_details_in_navigation) {
        PLOG_INFO << "取消导航时,停止车辆详情检测功能";
        stop_process_vehicle_details();
    }
    try {
        //取消导航
        cancel_navigation();
        //取消末端定位
        stop_Location();
    } catch (std::exception e) {
    }
    timer_track_stop.stop();
    base_status.robot.mode = MODE_FREE;
    //轨迹模式避障停车
    base_status.robot.main_error = MODE_FREE;
    base_status.robot.sub_error  = 0;

    // 删除临时轨迹文件（如果存在）
    if(!temp_trajectory_filename.empty())
    {
        if(std::remove(temp_trajectory_filename.c_str()) == 0)
        {
            PLOG_WARNING << "[stop_track] 删除临时轨迹文件: " << temp_trajectory_filename;
        }
        // 清除内存中的子轨迹
        pending_sub_trajectory.poses.clear();
    }

    // 删除避障重启专用轨迹文件（如果存在）
    if(!trajectory_point1_filename.empty())
    {
        if(std::remove(trajectory_point1_filename.c_str()) == 0)
        {
            PLOG_WARNING << "[stop_track] 删除避障重启轨迹文件: " << trajectory_point1_filename;
        }
    }
}

/**
 * @brief 处理轨迹点控制命令
 *
 * 处理轨迹点的控制命令,如开始轨迹跟踪、停止轨迹等操作。
 *
 * @param value 包含轨迹点控制参数的JSON对象
 */
void handle_control_trajectory_point_cmd(Json::Value value) {
    if (value["cmd"] == "get") {
        read_json_file(trajectory_point_filename, &json_trajectory_point_list);
        mqtt_send_que.push(JSON_TRACK_POINT);
    } else if (value["cmd"] == "start") {
        if (base_status.robot.mode == MODE_FREE) {
            setting_of_navigation_tracking_mode.start_trajectory_point_index = value["id"].asInt();
            setting_of_navigation_tracking_mode.is_circular_navigation       = value["circulates"].asBool();;       // 260409改 value["circulates"].asBool();
            setting_of_navigation_tracking_mode.is_positive_dir              = value["dir"].asBool();
            // half_path_pause_time为0则避障停车无限等待
            setting_of_navigation_tracking_mode.half_path_pause_time = value["stop_time"].asInt();
            setting_of_navigation.is_tracking_mode                   = false;
            set_speed(value["run_speed"].asDouble());
            start_track_first(setting_of_navigation_tracking_mode.start_trajectory_point_index, setting_of_navigation_tracking_mode.is_positive_dir);

            //轨迹启动反馈反馈
            std::string start_dir = setting_of_navigation_tracking_mode.is_positive_dir ? "forward" : "back";
            push_task_feedback_data_to_mqtt_send_que("track", setting_of_navigation_tracking_mode.start_trajectory_point_index, "", "start", 0, 0, 0, 0, 0, 0);
        } else {
            json_feedback["cmd_type"] = Json::Value("feedback");
            json_feedback["cmd"]      = Json::Value("track_start_error");
            mqtt_send_que.push(JSON_FEEDBACK);
        }
    } else if (value["cmd"] == "stop") {
        stop_track();
        push_task_feedback_data_to_mqtt_send_que("track", setting_of_navigation_tracking_mode.start_trajectory_point_index, "", "stop", 0, 0, 0, 0, 0, 0);
    }
}

/**
 * @brief 处理创建轨迹点命令
 *
 * 创建新的轨迹点并保存到配置文件中。
 *
 * @param value 包含轨迹点信息的JSON对象
 */
void handle_create_trajectory_point_cmd(Json::Value value) {
    std::string        str;
    Json::StyledWriter swriter;
    std::ofstream      ofs;

    str = swriter.write(value);
    ofs.open(trajectory_point_filename);
    ofs << str;
    ofs.close();

    if (base_status.robot.mode != MODE_MAPPING) {
        json_feedback["cmd_type"] = Json::Value("feedback");
        json_feedback["cmd"]      = Json::Value("trajectory_point_sucess");
        mqtt_send_que.push(JSON_FEEDBACK);
    }

    PLOG_INFO << "写入轨迹点文件完成";
}

/**
 * @brief 处理创建路径点命令
 *
 * 创建新的路径点并保存到配置文件中。
 *
 * @param value 包含路径点信息的JSON对象
 */
void handle_create_path_point_create_cmd(Json::Value value) {
    std::string        str;
    Json::StyledWriter swriter;
    std::ofstream      ofs;

    str = swriter.write(value);
    ofs.open(path_point_filename);
    ofs << str;
    ofs.close();

    if (base_status.robot.mode != MODE_MAPPING) {
        json_feedback["cmd_type"] = Json::Value("feedback");
        json_feedback["cmd"]      = Json::Value("path_point_sucess");
        // send
        mqtt_send_que.push(JSON_FEEDBACK);
    }

    printf("writer path point sucess!\n");
}

/**
 * @brief 处理路径点控制命令
 *
 * 处理路径点的控制命令,如开始路径跟踪、停止路径等操作。
 *
 * @param value 包含路径点控制参数的JSON对象
 */
void handle_control_path_point_cmd(Json::Value value) {
    if (value["cmd"] == "get") {
        read_json_file(path_point_filename, &json_path_point);
        // std::cout << json_path_point << std::endl;
        // send
        mqtt_send_que.push(JSON_PATH_POINT);
    }
}

unsigned int get_file_size(const char *fileName) {
    if (fileName == NULL)
        return 0;

    // 这是一个存储文件(夹)信息的结构体,其中有文件大小和创建时间、访问时间、修改时间等
    struct stat statbuf;

    // 提供文件名字符串,获得文件属性结构体
    stat(fileName, &statbuf);

    // 获取文件大小
    unsigned int filesize = statbuf.st_size;
    return filesize;
}

/**
 * @brief 处理上位机下发的关于地图控制命令
 *
 * 处理SLAM地图相关的控制命令：
 * 开始建图： cmd == "start"
 * 停止建图:  cmd == "stop"
 * 保存地图:  cmd == "save"
 * 获取地图:  cmd == "get",
 * 这个应该是建图导航的时候,实时从本地获取地图数据上传到上位机
 *
 * @param value 包含SLAM地图控制参数的JSON对象
 */
void handle_map_cmd(Json::Value value) {
    if (value["cmd"] == "start") {
        if (base_status.robot.mode == MODE_FREE) {
            is_incremental_mapping = value["add_map"].asBool();
            start_mapping();
            if (is_incremental_mapping) {
                //延时2.5s
                ros::Duration(2.5).sleep();
                //加载当前位置
                load_robot_pose();
            }
        } else {
            // 在非空闲模式下建图,返回错误
            json_feedback["cmd_type"] = Json::Value("feedback");
            json_feedback["cmd"]      = Json::Value("slam_start_error");
            mqtt_send_que.push(JSON_FEEDBACK);
        }
    } else if (value["cmd"] == "stop") {
        if (base_status.robot.mode == MODE_MAPPING) {
            // const char *p = map_pgm_filename.c_str();
            // if(getFileSize(p))
            //{
            //    PLOG_ERROR<<"pgm size:"<< strerror(getFileSize(p));
            //}
            // else
            //{
            //    int ret_restore = pthread_create(&thread_restore_map, NULL,
            //    run_restore_map, NULL); pthread_detach(thread_restore_map);
            //}
            // 只有先保存地图才能关闭建图,关闭建图后直接回到move_base模式
            start_move_base();
        }
    } else if (value["cmd"] == "save") {
        //建图模式下才能保存地图
        if (base_status.robot.mode == MODE_MAPPING) {
            // if(add_slam_mode == false)
            //{
            //    int ret_backup = pthread_create(&thread_backup_map, NULL,
            //    run_backup_map, NULL);
            //     pthread_detach(thread_backup_map);
            //}
            //由于同一个进程内的所有线程共享内存和变量,因此在传递参数时需作特殊处理,值传递。
            int ret = pthread_create(&thread_save_map, NULL, run_save_map, NULL);
            if (ret != 0) {
                PLOG_ERROR << "创建保存建图进程失败";
            }
            pthread_detach(thread_save_map);
        } else {
            json_feedback["cmd_type"] = Json::Value("feedback");
            json_feedback["cmd"]      = Json::Value("save_map_error");
            mqtt_send_que.push(JSON_FEEDBACK);
        }
    } else if (value["cmd"] == "get") {
        bool have_map_flag = false;
        int  send_que_size = mqtt_send_que.size();
        for (int i = 0; i < send_que_size; i++) {
            if (mqtt_send_que.front() == JSON_MAP) {
                have_map_flag = true;
            }
            mqtt_send_que.push(mqtt_send_que.front());
            mqtt_send_que.pop();
        }
        if (have_map_flag == false) {
            map_send_index                          = 0;
            process_ros_callback_flag.map_data_flag = true;
        }
    }
}

/**
 * @brief 处理更新命令
 *
 * 处理系统更新相关的命令。
 *
 * @param value 包含更新参数的JSON对象
 */
void handle_update_system_cmd(Json::Value value) {
    //空闲模式下才能更新系统
    if (base_status.robot.mode == MODE_FREE) {
        //由于同一个进程内的所有线程共享内存和变量,因此在传递参数时需作特殊处理,值传递。
        int ret = pthread_create(&thread_update_system, NULL, run_update_system, NULL);
        pthread_detach(thread_update_system);
        json_feedback["cmd_type"] = Json::Value("feedback");
        json_feedback["cmd"]      = Json::Value("updata_sucess");
        mqtt_send_que.push(JSON_FEEDBACK);
    } else {
        json_feedback["cmd_type"] = Json::Value("feedback");
        json_feedback["cmd"]      = Json::Value("updata_error");
        mqtt_send_que.push(JSON_FEEDBACK);
    }
}

/**
 * @brief 发布重置位姿命令
 *
 * 发送重置机器人位姿的命令。
 *
 * @param cmd 重置命令 (true=重置, false=取消重置)
 */
void publish_relocation_cmd(bool cmd) {
    std_msgs::UInt8 data;
    data.data = cmd ? 1 : 0;
    pub_relocation.publish(data);
}

/**
 * @brief 处理重定位命令
 *
 * 处理系统重定位相关的命令。
 *
 * @param value 包含重定位参数的JSON对象
 */
void handle_relocation_cmd(Json::Value value) {
    if (base_status.robot.mode == MODE_FREE) {
        json_feedback["cmd_type"] = Json::Value("feedback");
        json_feedback["cmd"]      = Json::Value("reset_doing");
        mqtt_send_que.push(JSON_FEEDBACK);
        publish_relocation_cmd(true);
        base_status.slam_loc_info.carto_status = false;
        timer_relocation.start();
        base_status.robot.is_relocating = true;
    } else {
        json_feedback["cmd_type"] = Json::Value("feedback");
        json_feedback["cmd"]      = Json::Value("reset_error");
        mqtt_send_que.push(JSON_FEEDBACK);
    }
}

/**
 * @brief 处理错误重置
 *
 * 重置系统错误状态。
 *
 * @param value 包含重置参数的JSON对象
 */
void handle_reset_error_cmd(Json::Value value) {
    if (base_status.robot.mode == MODE_ERROR) {
        // pt error clear
        std_msgs::UInt8 error_msg;
        error_msg.data = 1;
        pub_pt_clear_error.publish(error_msg);
        pub_four_wheel_clear_error.publish(error_msg);
        error_msg.data = 0xff;
        pub_agv_clear_error.publish(error_msg);
        sleep(1);
        // exit charge
        exit_charge_mode();
        //取消导航
        // cancel_navigation_goal();
        if (client_tracker_start_ptr->getState() == actionlib::SimpleClientGoalState::ACTIVE) {
            client_tracker_start_ptr->cancelGoal();
        }
#ifdef LASER_CHARGE
#else
        if (client_scan_icp_ptr->getState() == actionlib::SimpleClientGoalState::ACTIVE) {
            client_scan_icp_ptr->cancelGoal();
        }
#endif
        base_status.robot.mode = MODE_FREE;
    } else {
        json_feedback["cmd_type"] = Json::Value("feedback");
        json_feedback["cmd"]      = Json::Value("error_reset_error");
        // send
        mqtt_send_que.push(JSON_FEEDBACK);
    }
}

/**
 * @brief 处理保存起始点命令
 *
 * 保存当前的机器人位置作为起始点。
 *
 * @param value 包含起始点参数的JSON对象
 */
void handle_save_start_point_cmd(Json::Value value) {
    //只有在各传感器正常才能保存当前位置,且不再见图模式下,只能在空闲模式下
    if (base_status.sensor.laser == true && base_status.sensor.imu == true && base_status.sensor.chassis == true && base_status.robot.mode != MODE_MAPPING && base_status.robot.mode == MODE_FREE) {
        save_robot_pose(base_status.pose.x, base_status.pose.y, base_status.pose.yaw);
        json_feedback["cmd_type"] = Json::Value("feedback");
        json_feedback["cmd"]      = Json::Value("save_start_point_sucess");
        // send
        mqtt_send_que.push(7);
    } else {
        json_feedback["cmd_type"] = Json::Value("feedback");
        json_feedback["cmd"]      = Json::Value("save_start_point_error");
        // send
        mqtt_send_que.push(7);
    }
}

/**
 * @brief 处理虚拟墙控制命令
 *
 * 处理虚拟墙的控制命令,如启动、停止、删除等操作。
 *
 * @param value 包含虚拟墙控制参数的JSON对象
 */
void handle_control_virtual_wall_cmd(Json::Value value) {
    if (value["cmd"] == "delete") {
        // deal all vitual wall
        move_base_virtual_wall_server::DeleteWall srv;
        srv.request.id = value["id"].asInt();
        if (client_delete_virtual_wall.call(srv)) //服务调用
        {
            // ROS_INFO("clear vitual wall");
            PLOG_INFO << "clear vitual wall" << value["id"].asInt();
        }
    } else if (value["cmd"] == "delete_all") {
        // deal all vitual wall
        move_base_virtual_wall_server::DeleteAll srv;
        if (client_delete_all_virtual_wall.call(srv)) //服务调用
        {
            // ROS_INFO("clear vitual wall");
            PLOG_INFO << "clear vitual wall";
        }

        std::ofstream ofs;
        ofs.open(invent_wall_filename);
        ofs.close();
    } else if (value["cmd"] == "get") {
        read_json_file(invent_wall_filename, &json_invent_wall);
        // std::cout << json_invent_wall << std::endl;
        // send
        mqtt_send_que.push(JSON_INVENT_WALL_POINT);
    }
}

/**
 * @brief 处理创建虚拟墙命令
 *
 * 创建新的虚拟墙并保存到配置文件中。
 *
 * @param value 包含虚拟墙信息的JSON对象
 */
void handle_create_virtual_wall_cmd(Json::Value value) {
    Json::Value array = value["point"];
    // deal all vitual wall
    move_base_virtual_wall_server::DeleteAll srv;
    //先清除所有虚拟墙再创建
    if (client_delete_all_virtual_wall.call(srv)) //服务调用
    {
        // ROS_INFO("clear vitual wall");
        PLOG_INFO << "clear vitual wall";
    }

    for (int i = 0; i < value["point"].size(); i++) {
        move_base_virtual_wall_server::CreateWall srv;
        srv.request.start_point.x = array[i]["start_x"].asDouble();
        srv.request.start_point.y = array[i]["start_y"].asDouble();
        srv.request.end_point.x   = array[i]["end_x"].asDouble();
        srv.request.end_point.y   = array[i]["end_y"].asDouble();
        srv.request.id            = i;
        client_create_virtual_wall.call(srv);
    }

    // save invent point
    std::string        str;
    Json::StyledWriter swriter;
    std::ofstream      ofs;

    str = swriter.write(value);
    ofs.open(invent_wall_filename);
    ofs << str;
    ofs.close();

    if (base_status.robot.mode != MODE_MAPPING) {
        json_feedback["cmd_type"] = Json::Value("feedback");
        json_feedback["cmd"]      = Json::Value("invent_wall_sucess");
        // send
        mqtt_send_que.push(JSON_FEEDBACK);
    }

    printf("writer invent wall sucess!\n");
}

/**
 * @brief 处理目标点设置
 *
 * 设置机器人的导航目标点。
 *
 * @param value 包含目标点坐标的JSON对象
 */
void handle_set_goal_point_set_cmd(Json::Value value) {
    //导航模式下
    if (base_status.robot.mode == MODE_FREE) {
        geometry_msgs::Quaternion goal_quat = tf::createQuaternionMsgFromYaw(value["z"].asDouble());
        set_next_navigation_point("map", value["x"].asDouble(), value["y"].asDouble(), goal_quat.z, goal_quat.w);
        base_status.robot.mode = MODE_SIGLE_POINT_NAV;
    } else {
        json_feedback["cmd_type"] = Json::Value("feedback");
        json_feedback["cmd"]      = Json::Value("interest_point_error");
        // send
        mqtt_send_que.push(JSON_FEEDBACK);
    }
}

/**
 * @brief 处理初始位姿设置
 *
 * 设置机器人的初始位姿信息。
 *
 * @param value 包含初始位姿信息的JSON对象
 */
void handle_set_init_pose_cmd(Json::Value value) {
    std_msgs::UInt8                          msg;
    geometry_msgs::PoseWithCovarianceStamped pose;
    pose.header.frame_id      = "map";
    pose.pose.pose.position.x = value["x"].asDouble();
    pose.pose.pose.position.y = value["y"].asDouble();

    geometry_msgs::Quaternion pose_quat = tf::createQuaternionMsgFromYaw(value["z"].asDouble());

    pose.pose.pose.orientation.z = pose_quat.z;
    pose.pose.pose.orientation.w = pose_quat.w;

    float factorPos                 = 0.03;
    float factorRot                 = 0.1;
    pose.pose.covariance[6 * 0 + 0] = (0.5 * 0.5) * factorPos;
    pose.pose.covariance[6 * 1 + 1] = (0.5 * 0.5) * factorPos;
    pose.pose.covariance[6 * 3 + 3] = (M_PI / 12.0 * M_PI / 12.0) * factorRot;

    pub_initial_pose.publish(pose);

    //标记没定位
    base_status.slam_loc_info.carto_status = false;
    //手动设置位置后,停止位置更新时间清0,让其更新10s
    robot_stop_time = 0;
    msg.data        = 0;
    pub_relocation.publish(msg);
}
/**
 * @brief 处理设置命令
 *
 * 更新系统设置参数并保存到配置文件。
 *
 * @param value 包含设置参数的JSON对象
 */
void handle_update_system_setting_cmd(Json::Value value) {
    setting_of_system.power_max = value["power_max"].asDouble();
    setting_of_system.power_min = value["power_min"].asDouble();

    setting_of_system.go_power   = value["go_power"].asInt();
    setting_of_system.exit_power = value["exit_power"].asInt();

    setting_of_system.go_power_check   = value["go_power_check"].asBool();
    setting_of_system.exit_power_check = value["exit_power_check"].asBool();

    setting_of_system.show_scan_data_in_host_computer = value["radra_check"].asBool();
    setting_of_system.path_check                      = value["path_check"].asBool();

    setting_of_system.move_base_pause_time_between_interesting_points = value["nav_time"].asDouble();
    setting_of_system.go_charge_error_time                            = value["go_power_error"].asInt();

    setting_of_system.re_locating_init = value["start_point"].asBool();

    // save  setting
    std::string        str;
    Json::StyledWriter swriter;
    std::ofstream      ofs;

    str = swriter.write(value);
    ofs.open(setting_filename);
    ofs << str;
    ofs.close();
}
/**
 * @brief 处理多任务控制命令
 *
 * 处理多任务的启动、暂停、停止等控制命令。
 *
 * @param value 包含多任务控制参数的JSON对象
 */
void handle_control_multi_task_cmd(Json::Value value) {
    if (value["cmd"] == "start") {
        if (base_status.robot.mode == MODE_FREE || base_status.robot.mode == MODE_MULTI_TASK_PAUSE) {
            setting_of_multi_task.main_loop = value["main_loop"].asBool();
            setting_of_multi_task.sub_loop  = value["sub_loop"].asBool();
            setting_of_multi_task.main_task = value["main_task"].asInt();
            setting_of_multi_task.sub_task  = value["sub_task"].asInt();
            //为0则避障停车无限等待
            setting_of_navigation_tracking_mode.half_path_pause_time = value["stop_time"].asInt();
            set_speed(value["run_speed"].asDouble());
            //多人物模式不用轨道
            // //多人物模式不用轨道
            // nav.path_mode_flag = false;
            setting_of_navigation.is_tracking_mode = value["path_mode"].asBool();
            ;

            base_status.robot.mode = MODE_MULTI_TASK;
            start_more_task();
        } else {
            json_feedback["cmd_type"] = Json::Value("feedback");
            json_feedback["cmd"]      = Json::Value("more_task_error");
            // send
            mqtt_send_que.push(JSON_FEEDBACK);
        }

    } else if (value["cmd"] == "pause") {
        if (base_status.robot.mode == MODE_MULTI_TASK) {
            pause_multi_task();
            base_status.robot.mode = MODE_MULTI_TASK_PAUSE;
        }
    } else if (value["cmd"] == "stop") {
        stop_multi_task();
        base_status.robot.mode      = MODE_FREE;
        base_status.robot.last_mode = MODE_FREE;
    } else if (value["cmd"] == "get") {
        read_json_file(more_task_filename, &json_more_task);
        // std::cout << json_more_task << std::endl;
        // send
        mqtt_send_que.push(JSON_MORE_TASK);
    }
}

/**
 * @brief 处理多任务保存命令
 *
 * 将多任务配置保存到JSON文件中。
 *
 * @param value 包含多任务配置的JSON对象
 */
void handle_save_multi_task_cmd(Json::Value value) {
    std::string        str;
    Json::StyledWriter swriter;
    std::ofstream      ofs;

    str = swriter.write(value);
    ofs.open(more_task_filename);
    ofs << str;
    ofs.close();

    if (base_status.robot.mode != MODE_MAPPING) {
        json_feedback["cmd_type"] = Json::Value("feedback");
        json_feedback["cmd"]      = Json::Value("more_task_sucess");
        // send
        mqtt_send_que.push(JSON_FEEDBACK);
    }

    printf("writer more task sucess!\n");
}

/**
 * @brief 处理获取SLAM地图命令
 *
 * 设置地图数据索引并触发地图数据处理。
 *
 * @param value 包含地图索引参数的JSON对象
 */
void handle_get_map_realtime(Json::Value value) {
    map_send_index                          = value["index"].asInt();
    process_ros_callback_flag.map_data_flag = true;
}

/**
 * @brief 处理软件停止命令
 *
 * 发布软件停止信号到相关节点。
 *
 * @param value 包含停止参数的JSON对象
 */
void handle_stop_software_cmd(Json::Value value) {
    std_msgs::UInt8 stop;
    stop.data = value["stop"].asBool();
    pub_stop_software.publish(stop);
    pub_pt_software_stop.publish(stop);
}

/**
 * @brief 处理磁导航命令
 *
 * 设置磁导航的目标参数并启动磁导航任务。
 *
 * @param value 包含磁导航参数的JSON对象
 */
void handle_control_magnetic_navigation_cmd(Json::Value value) {
    unsigned char aim_id = 0, aim_dir = 0, aim_action = 0;
    aim_id     = value["aim_id"].asUInt();
    aim_dir    = value["aim_dir"].asUInt();
    aim_action = value["aim_action"].asUInt();
    // printf("%d %d %d \n",aim_id,aim_dir,aim_action);
    set_client_magnetic_nav_goal(aim_id, aim_dir, aim_action);
}

//----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------

/**
 * @brief 电源状态监控
 *
 * 监控机器人的电源状态,包括充电状态检测、低电量自动回充、
 * 充电完成和退出充电的处理逻辑。
 */
void monitoring_power(void) {
    static int  go_power_cnt = 0, exit_power_cnt = 0, time_cnt = 0, charge_error = 0, last_charge_status = 0, exit_charge_cnt = 0;
    static bool exit_charge_wait = false;

    //充电成功反馈
    if (base_status.robot.charge_status == 4 && base_status.robot.charge_status != last_charge_status) {
        push_task_feedback_data_to_mqtt_send_que("charge", 0, "", "success", 0, 0, 0, 0, 0, 0);
    }
    //退出充电判断
    else if (base_status.robot.charge_status == 7 && base_status.robot.charge_status != last_charge_status) {
        exit_charge_wait = true;
    }
    if (base_status.robot.vx == 0 && exit_charge_wait == true) {
        exit_charge_cnt++;
        if (exit_charge_cnt > 10) {
            push_task_feedback_data_to_mqtt_send_que("exit_charge", 0, "", "success", 0, 0, 0, 0, 0, 0);
            exit_charge_cnt  = 0;
            exit_charge_wait = false;
        }
    } else {
        exit_charge_cnt = 0;
    }

    last_charge_status = base_status.robot.charge_status;

    //底盘正常通信
    if (base_status.sensor.chassis == true) {
        //电量
        double power = (base_status.robot.power - setting_of_system.power_min) / (setting_of_system.power_max - setting_of_system.power_min) * 100;

        //低电回充
        if (setting_of_system.go_power_check == true) {
            //在巡航模式和轨迹模式和多任务模式下
            if (power < setting_of_system.go_power && base_status.robot.charge_status != 4 &&
                (base_status.robot.mode == MODE_ORDER_POINTS_NAV || base_status.robot.mode == MODE_RANDOM_POINTS_NAV || base_status.robot.mode == MODE_ORDER_TASK_POINTS_NAV ||
                 base_status.robot.mode == MODE_RANDOM_TASK_POINTS_NAV || base_status.robot.mode == MODE_MULTI_TASK)) {
                go_power_cnt++;
                if (go_power_cnt % 5 == 0) {
                    // ROS_INFO("power is low will go charge
                    // num:%d",go_power_cnt);
                    PLOG_INFO << "power is low will go charge num:" << go_power_cnt;
                }
            } else {
                go_power_cnt                         = 0;
                setting_of_multi_task.low_power_flag = false;
            }
            // 10s
            if (go_power_cnt > 100) {
                go_power_cnt = 100;

                //多任务模式下在任务切换时候处理低电量回充
                if (base_status.robot.mode == MODE_MULTI_TASK) {
                    setting_of_multi_task.low_power_flag = true;
                } else {
                    start_charging_task(setting_of_system.go_charge_error_time);
                }
            }
        }

        //高电退出 在自动回充接触情况下
        if (setting_of_system.exit_power_check == true) {
            //在回充模式下
            if (power >= setting_of_system.exit_power && base_status.robot.charge_status == 4 && base_status.robot.mode == MODE_GO_BACK_AND_CHARGING) {
                exit_power_cnt++;
                if (exit_power_cnt % 5 == 0) {
                    // ROS_INFO("power is height will exit charge
                    // num:%d",exit_power_cnt);
                    PLOG_INFO << "power is height will exit charge num:" << exit_power_cnt;
                }
            } else {
                exit_power_cnt = 0;
            }
            // 10s
            if (exit_power_cnt > 100) {
                exit_power_cnt = 100;
                //取消充电
                exit_charge_mode();
            }
        }

        // exit charge
        if (base_status.robot.charge_status == 7) {
            //回退完成后关闭回充
            if (base_status.robot.vx == 0) {
                time_cnt++;
            } else {
                time_cnt = 0;
            }

            if (time_cnt > 10) {
                time_cnt = 0;

                if (base_status.robot.mode == MODE_FREE) {
                    switch (base_status.robot.last_mode) {
                    case MODE_ORDER_POINTS_NAV: {
                        if (json_interesting_point_list["point"].size() == 0) {
                            // ROS_ERROR("error have no interest point");
                            PLOG_ERROR << "error have no interest point";
                            base_status.robot.main_error = MODE_ORDER_POINTS_NAV;
                            base_status.robot.sub_error  = 2;
                            base_status.robot.mode       = MODE_ERROR;
                            return;
                        }

                        geometry_msgs::Quaternion goal_quat = tf::createQuaternionMsgFromYaw(json_interesting_point_list["point"][order_interesting_point_index]["z"].asDouble());
                        set_next_navigation_point(
                            "map",
                            json_interesting_point_list["point"][order_interesting_point_index]["x"].asDouble(),
                            json_interesting_point_list["point"][order_interesting_point_index]["y"].asDouble(),
                            goal_quat.z,
                            goal_quat.w);
                        base_status.robot.mode = MODE_ORDER_POINTS_NAV;
                        break;
                    }
                    case MODE_RANDOM_POINTS_NAV: {
                        if (json_interesting_point_list["point"].size() == 0) {
                            // ROS_ERROR("error have no interest point");
                            PLOG_ERROR << "error have no interest point";
                            base_status.robot.main_error = MODE_ORDER_POINTS_NAV;
                            base_status.robot.sub_error  = 2;
                            base_status.robot.mode       = MODE_ERROR;
                            return;
                        }
                        random_interesting_point_index      = rand() % json_interesting_point_list["point"].size();
                        geometry_msgs::Quaternion goal_quat = tf::createQuaternionMsgFromYaw(json_interesting_point_list["point"][random_interesting_point_index]["z"].asDouble());
                        set_next_navigation_point(
                            "map",
                            json_interesting_point_list["point"][random_interesting_point_index]["x"].asDouble(),
                            json_interesting_point_list["point"][random_interesting_point_index]["y"].asDouble(),
                            goal_quat.z,
                            goal_quat.w);
                        base_status.robot.mode = MODE_RANDOM_POINTS_NAV;
                        break;
                    }
                    case MODE_TRACKING: {
                        break;
                    }
                    case MODE_MULTI_TASK: {
                        if (json_more_task["task"].size() == 0) {
                            // ROS_ERROR("error have no task point");
                            PLOG_ERROR << "error have no task point";
                            base_status.robot.main_error = MODE_MULTI_TASK;
                            base_status.robot.sub_error  = 7;
                            base_status.robot.mode       = MODE_ERROR;
                            return;
                        }

                        // nav point
                        if (json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["type"] == "nav") {
                            start_more_task_interest_point(json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["id"].asInt());
                            base_status.robot.mode = MODE_MULTI_TASK;
                        }
                        // track point
                        else if (json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["type"] == "track") {
                            int id  = json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["id"].asInt();
                            int dir = 0;
                            if (json_more_task["task"][setting_of_multi_task.main_task][setting_of_multi_task.sub_task]["dir"] == "forward") {
                                dir = 2;
                            } else // back
                            {
                                dir = 3;
                            }

                            start_more_task_track_first(id, dir);
                            base_status.robot.mode = MODE_MULTI_TASK;
                        } else {
                            // error
                        }
                        break;
                    }
                    default: {
                        base_status.robot.last_mode = MODE_FREE;
                        break;
                    }
                    }
                }
            }
        }
        // charge error
        else if (base_status.robot.charge_status == 2 || base_status.robot.charge_status == 5 || base_status.robot.charge_status == 6) {
            //回退完成后关闭回充
            if (base_status.robot.vx == 0) {
                time_cnt++;
            } else {
                time_cnt = 0;
            }
            if (time_cnt > 20) {
                time_cnt = 0;
                //回冲模式下对接错误,再次走到回冲点回冲
                if (base_status.robot.mode == MODE_GO_BACK_AND_CHARGING) {
                    if (charge_error < setting_of_system.go_charge_error_time && Go_Charge_Flag == 0) {
                        charge_error++;

                        if (json_charge_point["point"].size() == 0) {
                            // ROS_ERROR("error have no charge point");
                            PLOG_ERROR << "error have no charge point";
                            base_status.robot.main_error = MODE_GO_BACK_AND_CHARGING;
                            base_status.robot.sub_error  = 2;
                            base_status.robot.mode       = MODE_ERROR;
                            return;
                        }

                        int index                           = 0;
                        Go_Charge_Flag                      = 1;
                        geometry_msgs::Quaternion goal_quat = tf::createQuaternionMsgFromYaw(json_charge_point["point"][index]["z"].asDouble());
                        set_next_navigation_point("map", json_charge_point["point"][index]["x"].asDouble(), json_charge_point["point"][index]["y"].asDouble(), goal_quat.z, goal_quat.w);

                        // ROS_WARN("going charge error1 will again!");
                        PLOG_WARNING << "going charge error1 will again!";
                        cout << "回充对接错误将再次回充！" << endl;
                        cout << "----------------------------------------------"
                                "----"
                                "------------------"
                             << endl;
                    } else {
                        // ROS_WARN("going charge error1!:%d",charge_error);
                        PLOG_WARNING << "going charge error1!:" << charge_error;
                        cout << "回充对接错误" << charge_error << endl;
                        cout << "----------------------------------------------"
                                "----"
                                "------------------"
                             << endl;
                        base_status.robot.main_error = MODE_GO_BACK_AND_CHARGING;
                        base_status.robot.sub_error  = 3;
                        base_status.robot.mode       = MODE_ERROR;
                    }
                }
            }
        }

        if (base_status.robot.mode != MODE_GO_BACK_AND_CHARGING) {
            charge_error = 0;
        }
    }
}
/********************************************************************************************************/
/**
 * @brief 处理JSON格式的命令
 *
 * 根据命令类型分发处理不同的JSON命令。
 *
 * @param cmd 命令类型标识
 * @param value 包含命令参数的JSON对象
 */
void handle_cmd(int cmd, Json::Value value) {
    switch (cmd) {
    case CMD_MOVE: {
        handle_move_cmd(value);
        break;
    }
    case CMD_INTEREST_POINT_CONTROL: {
        handle_control_interesting_point_cmd(value);
        break;
    }
    case CMD_INTEREST_POINT_ADD: {
        handle_add_interesting_point_cmd(value);
        break;
    }
    case CMD_CHARGE_POINT_CONTROL: {
        handle_control_charge_point_cmd(value);
        break;
    }
    case CMD_CHARGE_POINT_ADD: {
        handle_add_charge_point_cmd(value);
        break;
    }
    case CMD_TRAJECTORY_POINT_CONTROL: {
        handle_control_trajectory_point_cmd(value);
        break;
    }
    case CMD_TRAJECTORY_POINT_CREATE: {
        handle_create_trajectory_point_cmd(value);
        break;
    }
    case CMD_SLAM_MAP_CONTROL: {
        handle_map_cmd(value);
        break;
    }
    case CMD_RESET: {
        handle_relocation_cmd(value);
        break;
    }
    case CMD_VIRTUAL_WALL_CONTROL: {
        handle_control_virtual_wall_cmd(value);
        break;
    }
    case CMD_VIRTUAL_WALL_CREATE: {
        handle_create_virtual_wall_cmd(value);
        break;
    }
    case CMD_GOAL_POINT_SET: {
        handle_set_goal_point_set_cmd(value);
        break;
    }
    case CMD_INIT_POSE_SET: {
        handle_set_init_pose_cmd(value);
        break;
    }
    case CMD_SETTINGS: {
        handle_update_system_setting_cmd(value);
        break;
    }
    case CMD_MULTI_TASK_CONTROL: {
        handle_control_multi_task_cmd(value);
        break;
    }
    case CMD_MULTI_TASK_SAVE: {
        handle_save_multi_task_cmd(value);
        break;
    }
    case CMD_UPDATE: {
        handle_update_system_cmd(value);
        break;
    }
    case CMD_ERROR_RESET: {
        handle_reset_error_cmd(value);
        break;
    }
    case CMD_LOCATION_POINT_ADD: {
        handle_add_location_point_cmd(value);
        break;
    }
    case CMD_LOCATION_POINT_CONTROL: {
        handle_control_location_point_cmd(value);
        break;
    }
    case CMD_SAVE_START_POINT: {
        handle_save_start_point_cmd(value);
        break;
    }
    case CMD_PATH_POINT_CREATE: {
        handle_create_path_point_create_cmd(value);
        break;
    }
    case CMD_PATH_POINT_CONTROL: {
        handle_control_path_point_cmd(value);
        break;
    }
    case CMD_GET_SLAM_MAP: {
        handle_get_map_realtime(value);
        break;
    }
    case CMD_SOFTWARE_STOP: {
        handle_stop_software_cmd(value);
        break;
    }
    case CMD_MAGNETIC_NAV: {
        handle_control_magnetic_navigation_cmd(value);
        break;
    }
    case CMD_QR_LOCATION_POINT_CONTROL: {
        handle_qr_command(value); //二维码
        break;
    }
    case CMD_QR_LOCATION_POINT_ADD: {
        handle_qr_add(value);
        break;
    }
    case CMD_VEHICLE_DETAILS_CONTROL: {
        handle_control_vehicle_details_cmd(value);
        break;
    }
    default:
        break;
    }
}

/**
 * @brief 接收并解析来自上位机的JSON消息
 *
 * 解析JSON格式的命令消息并分发处理。
 *
 * @param str JSON格式的字符串消息
 */
void sub_msg_from_mqtt(std::string str) {
    Json::Reader reader;
    Json::Value  value;

    if (!reader.parse(str, value)) {
        PLOG_ERROR << "JSON命令解析失败";
        return;
    }

    PLOG_INFO << value["cmd_type"].asString() << ":" << value["cmd"].asString();

    // 移动指令 vx vy vz
    if (value["cmd_type"] == "move") {
        handle_cmd(CMD_MOVE, value);
    }
    //兴趣点控制指令 delete start random stop (time) get
    else if (value["cmd_type"] == "interest_point_control") {
        handle_cmd(CMD_INTEREST_POINT_CONTROL, value);
    }
    //兴趣点增加指令 x y yaw
    else if (value["cmd_type"] == "interest_point_add") {
        handle_cmd(CMD_INTEREST_POINT_ADD, value);
    }
    //分类兴趣点增加指令 x y yaw type
    else if (value["cmd_type"] == "class_interest_point_add") {
        handle_cmd(CMD_CLASS_INTEREST_POINT_ADD, value);
    }
    //分类兴趣点控制指令 delete start random stop (time) get
    else if (value["cmd_type"] == "class_interest_point_control") {
        handle_cmd(CMD_CLASS_INTEREST_POINT_CONTROL, value);
    }

    //回充点控制指令 get goto
    else if (value["cmd_type"] == "charge_point_control") {
        handle_cmd(CMD_CHARGE_POINT_CONTROL, value);
    }

    //回充点增加指令 x y yaw
    else if (value["cmd_type"] == "charge_point_add") {
        handle_cmd(CMD_CHARGE_POINT_ADD, value);
    }

    //轨迹控制 delete (id) delete_all get (id) start(id)
    else if (value["cmd_type"] == "trajectory_point_control") {
        handle_cmd(CMD_TRAJECTORY_POINT_CONTROL, value);
    }
    //轨迹创建 id x y yaw
    else if (value["cmd_type"] == "trajectory_point_creat") {
        handle_cmd(CMD_TRAJECTORY_POINT_CREATE, value);
    }

    //建图控制 start stop save
    else if (value["cmd_type"] == "slam_map_control") {
        handle_cmd(CMD_SLAM_MAP_CONTROL, value);
    }
    //------------------------------------------------------------
    //重定位
    else if (value["cmd_type"] == "reset") {
        handle_cmd(CMD_RESET, value);
    }

    //虚拟墙控制 delete (id) delete_all get
    else if (value["cmd_type"] == "invent_wall_control") {
        handle_cmd(CMD_VIRTUAL_WALL_CONTROL, value);
    }
    //虚拟墙创建 id start_x start_y end_x end_y
    else if (value["cmd_type"] == "invent_wall_add") {
        handle_cmd(CMD_VIRTUAL_WALL_CREATE, value);
    }

    //目标点设置 x y z
    else if (value["cmd_type"] == "goal_point_set") {
        handle_cmd(CMD_GOAL_POINT_SET, value);
    }
    //初始位置设置 x y z
    else if (value["cmd_type"] == "init_pose_set") {
        handle_cmd(CMD_INIT_POSE_SET, value);
    }

    //初始设置
    else if (value["cmd_type"] == "setting") {
        handle_cmd(CMD_SETTINGS, value);
    }
    //多任务控制
    else if (value["cmd_type"] == "more_task_control") {
        handle_cmd(CMD_MULTI_TASK_CONTROL, value);
    }
    //多任务保存
    else if (value["cmd_type"] == "more_task_save") {
        handle_cmd(CMD_MULTI_TASK_SAVE, value);
    }
    //系统更新重启
    else if (value["cmd_type"] == "updata") {
        handle_cmd(CMD_UPDATE, value);
    }
    //错误清除
    else if (value["cmd_type"] == "error_reset") {
        handle_cmd(CMD_ERROR_RESET, value);
    }
    //定位点添加
    else if (value["cmd_type"] == "location_point_add") {
        handle_cmd(CMD_LOCATION_POINT_ADD, value);
    }
    //定位点控制
    else if (value["cmd_type"] == "location_point_control") {
        handle_cmd(CMD_LOCATION_POINT_CONTROL, value);
    }
    //起始点保存
    else if (value["cmd_type"] == "save_start_point") {
        handle_cmd(CMD_SAVE_START_POINT, value);
    }
    //轨道点保存
    else if (value["cmd_type"] == "path_point_creat") {
        handle_cmd(CMD_PATH_POINT_CREATE, value);
    }
    //轨道点控制
    else if (value["cmd_type"] == "path_point_control") {
        handle_cmd(CMD_PATH_POINT_CONTROL, value);
    }
    //地图分包读取
    else if (value["cmd_type"] == "get_slam_map") {
        handle_cmd(CMD_GET_SLAM_MAP, value);
    }
    //软件急停发布
    else if (value["cmd_type"] == "software_stop") {
        handle_cmd(CMD_SOFTWARE_STOP, value);
    } else if (value["cmd_type"] == "magnetic_nav") {
        handle_cmd(CMD_MAGNETIC_NAV, value);
    } else if (value["cmd_type"] == "qr_location_point_control") {
        handle_cmd(CMD_QR_LOCATION_POINT_CONTROL, value); //二维码
    } else if (value["cmd_type"] == "qr_location_point_add") {
        handle_cmd(CMD_QR_LOCATION_POINT_ADD, value); //二维码
    }
    //车辆详情检测控制（颜色/异常）
    else if (value["cmd_type"] == "vehicle_details_control") {
        handle_cmd(CMD_VEHICLE_DETAILS_CONTROL, value);
    }
    // std::cout << value << std::endl;
}

// ==================== 14. 初始化函数 (Initialization Functions)
// ====================

/**
 * @brief 初始化ROS节点和相关参数
 *
 * 初始化ROS节点,设置各种配置文件路径,配置参数服务器参数。
 *
 * @param argc 命令行参数数量
 * @param argv 命令行参数数组
 * @return 初始化结果状态
 */
int ros_init(int argc, char *argv[]) {
    ros::init(argc, argv, "ros_robot_control_node");
    ros::NodeHandle n;
    ros::NodeHandle private_nh("~");

    // 获取主机名字
    struct passwd *pwd;
    uid_t          userid;
    std::string    hostname;
    userid   = getuid();
    pwd      = getpwuid(userid);
    hostname = pwd->pw_name;

    // 获取ROS包路径
    std::string ros_robot_control_package_path = ros::package::getPath("ros_robot_control_mqtt");
    std::string ros_robot_nav_package_path     = ros::package::getPath("zkwl_robot_start");
    std::string ros_sensor_package_path        = ros::package::getPath("ros_camera");
    std::string ros_service_package_path       = ros::package::getPath("ros_service");

    // 参数获取
    private_nh.param<std::string>("mqtt_server_ip", mqtt_server_ip, "127.0.0.1");
    private_nh.param<int>("mqtt_server_port", mqtt_server_port, 1883);
    private_nh.param<std::string>("interest_point_filename", filename_of_interesting_point, ros_robot_control_package_path + "/config/interest_point.json");
    private_nh.param<std::string>("task_interest_point_filename", task_ins_points_filename, ros_robot_control_package_path + "/config/task_interest_point.json");
    private_nh.param<std::string>("invent_wall_filename", invent_wall_filename, ros_robot_control_package_path + "/config/invent_wall.json");
    private_nh.param<std::string>("charge_point_filename", charge_point_filename, ros_robot_control_package_path + "/config/charge_point.json");
    private_nh.param<std::string>("location_point_filename", location_point_filename, ros_robot_control_package_path + "/config/location_point.json");
    private_nh.param<std::string>("qr_location_point_filename", qr_location_point_filename, ros_robot_control_package_path + "/config/qr_location_point.json");
    private_nh.param<std::string>("trajectory_point_filename", trajectory_point_filename, ros_robot_control_package_path + "/config/trajectory_point.json");
    // 临时轨迹文件路径初始化（用于避障重启时保存子轨迹）
    temp_trajectory_filename = trajectory_point_filename + ".tmp";
    // 避障重启专用轨迹文件路径
    trajectory_point1_filename = trajectory_point_filename.substr(0, trajectory_point_filename.find_last_of("/\\")) + "/trajectory_point1.json";
    private_nh.param<std::string>("path_point_filename", path_point_filename, ros_robot_control_package_path + "/config/path_point.json");
    private_nh.param<std::string>("setting_filename", setting_filename, ros_robot_control_package_path + "/config/setting.json");
    private_nh.param<std::string>("more_task_filename", more_task_filename, ros_robot_control_package_path + "/config/more_task.json");
    private_nh.param<std::string>("slam_launch_filename", mapping_launch_filename, ros_robot_nav_package_path + "/launch/carto_slam.launch");
    private_nh.param<std::string>("slam_add_launch_filename", incremental_mapping_launch_filename, ros_robot_nav_package_path + "/launch/carto_slam_add.launch");
    private_nh.param<std::string>("save_map_sh_filename", save_map_sh_filename, ros_robot_nav_package_path + "/sh/savingmap.sh");
    private_nh.param<std::string>("updata_sh_filename", filename_of_system_update_sh, std::string("/home/" + hostname + "/mysh/updata.sh"));
    private_nh.param<std::string>("move_base_filename", move_base_filename, ros_robot_nav_package_path + "/launch/move_base.launch");
    private_nh.param<std::string>("golab_path_topic_name", golab_path_topic_name, std::string("/move_base/GlobalPlanner/plan"));
    private_nh.param<std::string>("local_path_topic_name", local_path_topic_name, std::string("/move_base/TebLocalPlannerROS/local_plan"));
    private_nh.param<std::string>("save_pose_filename", save_pose_filename, ros_robot_control_package_path + "/config/save_pose.json");
    private_nh.param<std::string>("save_pose_filename1", save_pose_filename1, ros_robot_control_package_path + "/config/save_pose1.json");
    private_nh.param<std::string>("map_pgm_filename", map_pgm_filename, ros_robot_nav_package_path + "/map/map.pgm");
    private_nh.param<std::string>("backup_map_sh_filename", backup_map_sh_filename, ros_robot_nav_package_path + "/sh/backup_map.sh");
    private_nh.param<std::string>("restore_map_sh_filename", restore_map_sh_filename, ros_robot_nav_package_path + "/sh/restore_map.sh");
    private_nh.param<std::string>("launch_filename_capture_image", launch_filename_capture_image, ros_sensor_package_path + "/launch/camera.launch");
    private_nh.param<std::string>("launch_filename_process_plate_spot", launch_filename_process_plate_spot, ros_service_package_path + "/launch/process_plate_spot.launch");
    private_nh.param<std::string>("launch_filename_process_vehicle_details", launch_filename_process_vehicle_details, ros_service_package_path + "/launch/process_vehicle_details_and_anomalies.launch");

    // 创建TF监听器
    tf_listener_scan          = new (tf::TransformListener);
    tf_listener_local_planner = new (tf::TransformListener);
    tf_listener_robot         = new (tf::TransformListener);

    // 创建定时器
    timer_move_base             = n.createTimer(ros::Duration(1.0), navigation_timer_callback, false);
    timer_relocation            = n.createTimer(ros::Duration(60.0), reset_pose_timer_callback, false);
    timer_track_stop            = n.createTimer(ros::Duration(60.0), track_stop_timer_callback, false);
    timer_nav_to_traj_watchdog  = n.createTimer(ros::Duration(0.5), nav_to_traj_watchdog_cb, false);
    timer_obstacle_pause        = n.createTimer(ros::Duration(2.0), obstacle_pause_timer_callback, false);
    timer_move_base.stop();
    timer_nav_to_traj_watchdog.stop();
    timer_relocation.stop();
    timer_track_stop.stop();
    timer_obstacle_pause.stop();

    // 订阅
    sub_move_base_result = n.subscribe("move_base/result", 10, callback_move_base_result);
    sub_move_base_status = n.subscribe("move_base/status", 10, callback_move_base_status);
    sub_global_path      = n.subscribe(golab_path_topic_name, 10, global_path_callback);
    // loacl_path_sub      =
    // n.subscribe(local_path_topic_name,10,local_path_callback);
    zkwl_robot_sub                    = n.subscribe("/agv_info", 1, agv_command_callback);
    zkwl_robot1_sub                   = n.subscribe("/four_info", 1, four_wheel_callback);
    zkwl_robot2_sub                   = n.subscribe("/PT_Robot_info", 1, pt_command_callback);
    zkwl_robot3_sub                   = n.subscribe("/DT_Robot_agv1", 1, dt_command_callback);
    zkwl_robot4_sub                   = n.subscribe("/agv_info_dt", 1, agv_dt_callback);
    zkwl_robot5_sub                   = n.subscribe("/four_wheel_info", 1, four_wheel_pt_callback);
    sub_scan                          = n.subscribe("/scan", 1, laser_scan_callback);
    sub_map                           = n.subscribe("/map", 1, map_data_callback);
    sub_icp_status                    = n.subscribe("/icp_status", 1, icp_status_callback);
    sub_rosout                        = n.subscribe("/rosout", 100, rosout_callback);
    sub_imu                           = n.subscribe("/sensor_imu", 1, imu_data_callback);
    sub_icp_score                     = n.subscribe("/icp_fitness_score", 1, icp_fitness_score_callback);
    sub_contraint                     = n.subscribe("/constraint_list", 1, constraint_list_callback);
    sub_trajectory_stop               = n.subscribe("/move_base/TebLocalPlannerROS/trajectory_stop_pub", 1, trajectory_stop_callback);
    sub_bms                           = n.subscribe("/kuma_bms_info", 1, bms_info_callback);
    sub_half_traffic_path             = n.subscribe("/ros_half_planner/traffic_path", 10, half_traffic_path_callback);
    sub_half_traffic_planner_feedback = n.subscribe("/ros_half_planner/feedback", 10, half_feedback_callback);
    sub_global_planner_feedback       = n.subscribe("/move_base/GlobalPlanner/feedback", 10, global_feedback_callback);

    // 发布
    pub_next_navigation_point                  = n.advertise<geometry_msgs::PoseStamped>("move_base_simple/goal", 100);
    pub_next_navigation_point_in_tracking_mode = n.advertise<geometry_msgs::PoseStamped>("move_base_simple/goal1", 100);
    pub_move_base_cancel                       = n.advertise<actionlib_msgs::GoalID>("move_base/cancel", 1);
    pub_go_charge                              = n.advertise<std_msgs::UInt8>("go_charge", 100);
    pub_agv_go_charge                          = n.advertise<std_msgs::UInt8>("agv_go_charge", 100);
    pub_four_wheel_go_charge                   = n.advertise<std_msgs::UInt8>("four_wheel_go_charge", 100);
    pub_cross_intersection                     = n.advertise<std_msgs::UInt8>("/cross_intersection", 10);
    pub_return_charge                          = n.advertise<std_msgs::UInt8>("/return_charge", 10);
    pub_cmd_vel                                = n.advertise<geometry_msgs::Twist>("cmd_vel", 10);
    pub_initial_pose                           = n.advertise<geometry_msgs::PoseWithCovarianceStamped>("initialpose1", 10);
    // trajectory_point_pub=
    // n.advertise<geometry_msgs::PoseArray>("trajectory_points", 10);
    pub_trajectory_point       = n.advertise<geometry_msgs::PoseArray>("/move_base/GlobalPlanner/trajectory_points", 10);
    pub_relocation             = n.advertise<std_msgs::UInt8>("/reset_pose", 10);
    pub_imu                    = n.advertise<sensor_msgs::Imu>("/robot_imu", 1);
    pub_pt_clear_error         = n.advertise<std_msgs::UInt8>("/collision_release", 10);
    pub_four_wheel_clear_error = n.advertise<std_msgs::UInt8>("/four_wheel_fault_clean", 10);
    pub_agv_clear_error        = n.advertise<std_msgs::UInt8>("/agv_fault_clean", 10);
    pub_stop_software          = n.advertise<std_msgs::UInt8>("/go_stop", 10);
    pub_pt_software_stop       = n.advertise<std_msgs::UInt8>("/four_wheel_stop_ctrl", 10);

    // 服务器
    client_create_virtual_wall     = private_nh.serviceClient<move_base_virtual_wall_server::CreateWall>("/virtual_wall_server/create_wall");
    client_delete_all_virtual_wall = private_nh.serviceClient<move_base_virtual_wall_server::DeleteAll>("/virtual_wall_server/delete_all");
    client_delete_virtual_wall     = private_nh.serviceClient<move_base_virtual_wall_server::DeleteWall>("/virtual_wall_server/delete_wall");
    client_clear_costmap           = private_nh.serviceClient<std_srvs::Empty>("/move_base/clear_costmaps");
    client_tracker_save            = private_nh.serviceClient<ar_pose_tracker::tracker_save>("/tracker_save");

    // UDP初始化,主要用于wifi IP检测
    udp_send_init();
    // 加载配置
    load_system_setting();
    // 开机启动move_base
    start_move_base();
    // 加载之前保存位置,作为初始位姿,方便后续重定位
    load_robot_pose();
    //如果系统设置文件中设置
    if (setting_of_system.re_locating_init == true) {
        PLOG_INFO << "开始重定位...";
        publish_relocation_cmd(true);
        // 开始重定位
        timer_relocation.start();
        base_status.robot.is_relocating = true;
    }
}

/***********************************************MQTT*******************************************************************/
static int                   s_qos = 0;
static struct mg_connection *s_conn;

/**
 * @brief MQTT消息轮询处理线程
 *
 * 建立MQTT连接并持续轮询处理MQTT消息,包括连接管理、消息接收和发送。
 *
 * @param arg 线程参数（未使用）
 * @return 线程返回值
 */
void *run_mqtt_poll(void *arg) {
    // 动态构建MQTT连接地址
    std::string mqtt_address = "mqtt://" + mqtt_server_ip + ":" + std::to_string(mqtt_server_port);

    struct mg_mgr       mgr;
    struct mg_mqtt_opts opts;
    bool                done = false;
    mg_mgr_init(&mgr);

    opts.user         = mg_str("");
    opts.pass         = mg_str("");
    opts.clean        = true;
    opts.will_topic   = mg_str("s_pub_topic");
    opts.will_message = mg_str("robot_topic");
    opts.will_qos     = s_qos;
    opts.client_id    = mg_str("0");
    opts.version      = 4;
    opts.keepalive    = 50; // 10;
    opts.will_retain  = false;

    s_conn = NULL;
    s_conn = mg_mqtt_connect(&mgr, mqtt_address.c_str(), &opts, fn, &done);

    while (ros::ok() && !done) {
        // 10s超时
        mg_mgr_poll(&mgr, 20);
    }
    mg_mgr_free(&mgr);
    MG_INFO(("MQTT Main is close"));
    return NULL;
}

/**
 * @brief MQTT事件处理回调函数
 *
 * 处理MQTT连接的各种事件,包括连接建立、断开、消息接收等。
 *
 * @param c MQTT连接结构体指针
 * @param ev 事件类型
 * @param ev_data 事件数据
 * @param fn_data 用户数据指针
 */
static void fn(struct mg_connection *c, int ev, void *ev_data, void *fn_data) {
    if (ev == MG_EV_OPEN) {
        MG_INFO(("CREATED"));
    } else if (ev == MG_EV_CONNECT) {
        MG_INFO(("MQTT  CONNECTED "));
        PLOG_INFO << "MQTT连接成功";
    } else if (ev == MG_EV_MQTT_OPEN) {
        // MQTT connect is successful
        MG_INFO(("MQTT  OPEN  AND SUB"));
        PLOG_INFO << "MQTT打开";
        // sub
        mg_mqtt_sub(s_conn, mg_str("robot_control"), 0);
        // Set a label that we're logged in
        c->label[0] = 'X';
    } else if (ev == MG_EV_MQTT_MSG) {
        // When we get echo response, print it
        struct mg_mqtt_message *mm = (struct mg_mqtt_message *)ev_data;
        // MG_INFO(("RECEIVED %.*s <- %.*s", (int) mm->data.len,
        // mm->data.ptr,(int) mm->topic.len, mm->topic.ptr));

        std::string rx_data;
        //加入线程锁
        pthread_mutex_lock(&mqtt_data_mutex);
        sub_msg_from_mqtt(rx_data.assign(mm->data.ptr, mm->data.len));
        pthread_mutex_unlock(&mqtt_data_mutex);
    } else if (ev == MG_EV_POLL && c->label[0] == 'X') {
        static unsigned long prev_second;
        unsigned long        now_second = (*(unsigned long *)ev_data) / 20;
        if (now_second != prev_second) {
            // pub 加入线程锁
            pthread_mutex_lock(&mqtt_data_mutex);
            TRY pub_msg_to_mqtt(c);
            END_TRY
            pthread_mutex_unlock(&mqtt_data_mutex);
            prev_second = now_second;
        }
    }

    if (ev == MG_EV_ERROR || ev == MG_EV_CLOSE) {
        MG_INFO(("Got event %d, stopping...", ev));
        PLOG_INFO << "MQTT关闭";
        *(bool *)fn_data = true; // Signal that we're done
    }
}

/**
 * @brief 处理MQTT发布逻辑
 *
 * 根据发送队列的内容,通过MQTT发布相应的JSON数据。
 *
 * @param c MQTT连接结构体指针
 */
void pub_msg_to_mqtt(struct mg_connection *c) {
    if (!mqtt_send_que.empty()) {
        switch (mqtt_send_que.front()) {
        case JSON_BASE_STATUS: {
            // 发布基础状态
            update_base_status();
            publish_json_to_mqtt(c, (char *)"base_status", json_base_status, s_qos);
            mqtt_send_que.pop();
            break;
        }
        case JSON_SCAN: {
            // 发布激光点云数据
            // 如果设置了激光点云可见,才上传显示,否则不显示
            if (setting_of_system.show_scan_data_in_host_computer) {
                publish_json_to_mqtt(c, (char *)"scan", json_scan, s_qos);
            } else {
                json_scan["cmd_type"] = Json::Value("scan");
                json_scan["hed"]      = Json::Value("");
                json_scan["ranges"]   = Json::Value("");
                json_scan["pose"]     = Json::Value("");
            }
            mqtt_send_que.pop();
            break;
        }
        case JSON_INS_POINTS: {
            publish_json_to_mqtt(c, (char *)"interest_point", json_interesting_point_list, s_qos);
            mqtt_send_que.pop();
            break;
        }
        case JSON_CHARGE_POINT: {
            publish_json_to_mqtt(c, (char *)"charge_point", json_charge_point, s_qos);
            mqtt_send_que.pop();
            break;
        }
        case JSON_LOCATION_POINT: {
            publish_json_to_mqtt(c, (char *)"location_point", json_location_point, s_qos);
            mqtt_send_que.pop();
            break;
        }
        case JSON_GLOBA_PATH: {
            if (setting_of_system.path_check) {
                if (json_gloab_path.empty() == true) {
                    //多次清空会段错误
                    // json_gloab_path.clear();
                    json_gloab_path["point"]    = Json::Value("");
                    json_gloab_path["cmd_type"] = Json::Value("gloab_path");
                }
                publish_json_to_mqtt(c, (char *)"gloab_path", json_gloab_path, s_qos);
            } else {
                //多次清空会段错误
                // json_gloab_path.clear();
                json_gloab_path["point"]    = Json::Value("");
                json_gloab_path["cmd_type"] = Json::Value("gloab_path");
                publish_json_to_mqtt(c, (char *)"gloab_path", json_gloab_path, s_qos);
            }
            mqtt_send_que.pop();
            break;
        }
        case JSON_LOCAL_PATH: {
            if (setting_of_system.path_check) {
                publish_json_to_mqtt(c, (char *)"local_path", json_local_path, s_qos);
            } else {
                //多次清空会段错误
                // json_local_path.clear();
                json_local_path["point"]    = Json::Value("");
                json_local_path["cmd_type"] = Json::Value("local_path");
                publish_json_to_mqtt(c, (char *)"local_path", json_local_path, s_qos);
            }
            break;
            mqtt_send_que.pop();
        }
        case JSON_QR_POSE: {
            publish_json_to_mqtt(c, (char *)"qr_location_point", json_qr_pose, s_qos);
            mqtt_send_que.pop();
            break;
        }
        case JSON_FEEDBACK: {
            publish_json_to_mqtt(c, (char *)"feedback", json_feedback, s_qos);
            mqtt_send_que.pop();
            break;
        }
        case JSON_MAP: {
            publish_json_to_mqtt(c, (char *)"map", json_map, s_qos);
            mqtt_send_que.pop();
            break;
        }
        case JSON_TASK_FEEDBACK: {
            publish_json_to_mqtt(c, (char *)"task_feedback", json_task_feedback, s_qos);
            mqtt_send_que.pop();
            break;
        }
        case JSON_INVENT_WALL_POINT: {
            publish_json_to_mqtt(c, (char *)"invent_wall", json_invent_wall, s_qos);
            mqtt_send_que.pop();
            break;
        }
        case JSON_MORE_TASK: {
            publish_json_to_mqtt(c, (char *)"more_task", json_more_task, s_qos);
            mqtt_send_que.pop();
            break;
        }
        case JSON_TRACK_POINT: {
            publish_json_to_mqtt(c, (char *)"trajectory_point", json_trajectory_point_list, s_qos);
            mqtt_send_que.pop();
            break;
        }
        case JSON_PATH_POINT: {
            publish_json_to_mqtt(c, (char *)"path_point", json_path_point, s_qos);
            mqtt_send_que.pop();
            break;
        }
        default: {
            mqtt_send_que.pop();
            break;
        }
        }
    }
}

/**
 * @brief 将JSON数据发布到MQTT对应的主题
 *
 * 将Json::Value对象序列化为字符串并通过MQTT连接发布到指定主题。
 *
 * @param c MQTT连接结构体指针
 * @param topic MQTT主题名称
 * @param root 要发布的JSON数据
 * @param s_qos MQTT服务质量等级
 */
void publish_json_to_mqtt(struct mg_connection *c, char *topic, Json::Value root, int s_qos) {
    if (root.empty() == false) {
        std::string      str;
        Json::FastWriter swriter;
        try {
            str = swriter.write(root);
            mg_mqtt_pub(c, mg_str(topic), mg_str(str.c_str()), s_qos, false);
        } catch (const std::exception &e) {
            std::cerr << e.what() << '\n';
        }
    } else {
        MG_INFO(("Json  is empty"));
    }
}

/**
 * @brief 定时将部分数据推送到mqtt_send_que中
 *
 * 定时处理MQTT数据发布任务,向上位机发布数据
 *
 * @param c MQTT连接结构体指针
 */
void push_scheduled_data_to_mqtt_send_que(struct mg_connection *c) {
    static unsigned int cnt = 0;
    cnt++;

    // mqtt_pub每100s调用一次,频率为10Hz。
    // 100ms
    if (cnt % 1 == 0) {
        //电量监测
        monitoring_power();
    }
    // 200ms, 每200ms发送一次全局路径、雷达数据
    if (cnt % 2 == 0) {
        if (base_status.robot.mode != MODE_FREE) {
            mqtt_send_que.push(JSON_GLOBA_PATH);
        }

        if (base_status.sensor.laser) {
            mqtt_send_que.push(JSON_SCAN);
        }
    }
    // 300ms, 每300ms发送一次基础状态
    if (cnt % 3 == 0) {
        mqtt_send_que.push(JSON_BASE_STATUS);
    }

    // 1000ms,每1000ms
    if (cnt % 10 == 0) {
        // if (mqtt_send_que.size()) {
        //     printf("send_que size:%ld  front:%d  cpu:%d\n", mqtt_send_que.size(),
        //     mqtt_send_que.front(), get_cpu_usage_percentage());
        // }
        // 更新机器人位置
        update_robot_location_when_long_time_static();
        udp_send();
    }
    // 2000 ms
    if (cnt % 20 == 0) {
        // pub
        // send_que.push(Json_Map);
    }
    if (cnt >= 20) {
        cnt = 0;
    }
}

/**
 * @brief ROS回调数据处理线程
 *
 * 定期处理ROS回调的地图和激光扫描数据,防止其数据在ROS中处理,阻塞ROS进程
 * @param arg 线程参数（未使用）
 * @return 线程返回值
 */
void *run_process_ros_callback(void *arg) {
    process_ros_callback_flag.map_data_flag  = false;
    process_ros_callback_flag.scan_data_flag = false;
    ros::Rate loop_rate(50);
    while (ros::ok()) {
        if (process_ros_callback_flag.map_data_flag == true) {
            update_and_push_map_data_to_mqtt_send_que();
            process_ros_callback_flag.map_data_flag = false;
        }

        if (process_ros_callback_flag.scan_data_flag == true) {
            update_scan_data();
            process_ros_callback_flag.scan_data_flag = false;
        }
        loop_rate.sleep();
    }
    return NULL;
}

/**
 * @brief 主函数
 *
 * 初始化日志系统、ROS节点、MQTT通信和各种客户端,启动多线程处理并进入主循环。
 *
 * @param argc 命令行参数数量
 * @param argv 命令行参数数组
 * @return 程序退出状态
 */

// ==================== 15. 主函数和控制循环 (Main Function and Control Loops)
// ====================

int main(int argc, char *argv[]) {
    // 日志初始化 - 确保日志目录存在
    system("mkdir -p /home/user/catkin_ws/log");
    static plog::ColorConsoleAppender<plog::TxtFormatter> consoleAppender;
    plog::init(plog::debug, "/home/user/catkin_ws/log/ros_robot_control.log", 1024 * 1024 * 20, 5).addAppender(&consoleAppender);

    // ROS初始化
    ros_init(argc, argv);

    // 创建图像采集线程
    start_capture_image();

    // 创建rosbridge线程
    start_rosbridge();

    // 创建MQTT处理线程
    int ret_thread_mqtt = pthread_create(&thread_mqtt_poll, NULL, run_mqtt_poll, NULL);
    if (ret_thread_mqtt != 0) {
        PLOG_ERROR << "创建MQTT线程失败: " << strerror(ret_thread_mqtt);
    }
    pthread_detach(thread_mqtt_poll);

    // 创建专门处理地图数据和激光扫描数据的线程(因为数据量大,因此不在ROS回调中处理,防止阻塞,新启一个线程处理）
    int ret_thread_data_process = pthread_create(&thread_process_map_scan_data, NULL, run_process_ros_callback, NULL);
    if (ret_thread_data_process != 0) {
        PLOG_ERROR << "创建callback处理线程失败: " << strerror(ret_thread_data_process);
    }
    pthread_detach(thread_process_map_scan_data);

    // 定义Action客户端
    ScanIcpActionClient client1("ros_end_control", true);
    client_scan_icp_ptr = &client1;

    MagneticNavActionClient client2("/ros_magnetic_nav_service", true);
    client_magnetic_nav_ptr = &client2;

    PoseTrackerActionClient client3("/tracker_start", true);
    client_tracker_start_ptr = &client3;

    // 启动多线程处理回调函数
    ros::AsyncSpinner spinner(8);
    spinner.start();

    // 向上位机实时发送数据频率为10Hz
    ros::Rate loop_rate(10);
    while (ros::ok()) {
        push_scheduled_data_to_mqtt_send_que(s_conn);
        loop_rate.sleep();
    }
    ros::waitForShutdown();
    close(lfd);
}

/**
 * @brief 启动图像捕捉进程
 *
 */
void start_capture_image(void) {
    int ret = pthread_create(&thread_capture_image, NULL, run_capture_image, NULL);

    if (ret) {
        PLOG_ERROR << "创建图像捕捉线程失败: " << strerror(ret);
    } else {
        PLOG_INFO << "图像捕捉线程创建成功";
    }
    pthread_detach(thread_capture_image);
}

/**
 * @brief 图像捕捉线程函数
 *
 * 根据建图模式启动相应的ROS launch文件进行图像捕捉。
 *
 * @param arg 线程参数（未使用）
 * @return 线程返回值
 */
void *run_capture_image(void *arg) {
    std::string str    = "roslaunch " + launch_filename_capture_image;
    const char *p      = str.c_str();
    int         status = system(p);
    if (status < 0) {
        PLOG_ERROR << "图像捕捉进程启动失败";
        pthread_detach(thread_mapping);
    } else {
        PLOG_INFO << "图像捕捉进程启动成功";
    }
    return NULL;
}

/**
 * @brief 启动rosbridge进程
 */
void start_rosbridge(void) {
    int ret = pthread_create(&thread_rosbridge, NULL, run_rosbridge, NULL);

    if (ret) {
        PLOG_ERROR << "创建rosbridge线程失败: " << strerror(ret);
    } else {
        PLOG_INFO << "rosbridge线程创建成功";
    }
    pthread_detach(thread_rosbridge);
}

/**
 * @brief rosbridge线程函数
 *
 * 启动rosbridge进程以支持ROS与外部系统的通信。
 *
 * @param arg 线程参数（未使用）
 * @return 线程返回值
 */
void *run_rosbridge(void *arg) {
    std::string str    = "roslaunch rosbridge_server rosbridge_websocket.launch port:=" + std::to_string(setting_of_rosbridge.port) + " address:=" + setting_of_rosbridge.ip_address;
    const char *p      = str.c_str();
    int         status = system(p);
    if (status < 0) {
        PLOG_ERROR << "rosbridge节点启动失败";
        pthread_detach(thread_rosbridge);
    } else {
        PLOG_INFO << "rosbridge节点启动成功, port= " << std::to_string(setting_of_rosbridge.port) << " ip_addresss=" << setting_of_rosbridge.ip_address;
    }
    return NULL;
}

/**
 * @brief 启动车牌检测和车位处理进程
 */
void start_process_plate_spot(void) {
    get_running_nodes();
    if (is_node_running("process_plate_spot")) {
        PLOG_INFO << "车牌检测节点已在运行,跳过启动";
        return;
    }

    int ret = pthread_create(&thread_process_plate_spot, NULL, run_process_plate_spot, NULL);

    if (ret) {
        PLOG_ERROR << "创建车牌检测和车位处理线程失败: " << strerror(ret);
    } else {
        PLOG_INFO << "车牌检测和车位处理线程创建成功";
    }
    pthread_detach(thread_process_plate_spot);
}

/**
 * @brief 关闭车牌检测和车位处理进程
 */
void stop_process_plate_spot(void) {
    // 获取所有的节点
    get_running_nodes();
    // 停止车牌检测和车位绑定融合节点
    if (is_node_running("process_plate_spot")) {
        kill_specific_node("process_plate_spot");
        PLOG_INFO << "车牌检测和车位绑定融合节点已停止";
    } else {
        PLOG_INFO << "车牌检测和车位绑定融合节点在停止前已关闭";
    }
}

/**
 * @brief 车牌检测和车位处理线程函数
 *
 * 启动车牌检测和车位处理进程。
 *
 * @param arg 线程参数（未使用）
 * @return 线程返回值
 */
void *run_process_plate_spot(void *arg) {
    // 启动车牌检测和车位绑定融合节点
    std::string str_process_plate_spot    = "roslaunch " + launch_filename_process_plate_spot + " &";
    const char *p_process_plate_spot      = str_process_plate_spot.c_str();
    int         status_process_plate_spot = system(p_process_plate_spot);

    if (status_process_plate_spot < 0) {
        PLOG_ERROR << "车牌检测和车位绑定融合节点启动失败";
        pthread_detach(thread_process_plate_spot);
    } else {
        PLOG_INFO << "车牌检测和车位绑定融合节点启动成功";
    }
    return NULL;
}

// ==================== 车辆详情检测功能（颜色/异常） ====================

/**
 * @brief 启动车辆详情检测进程
 *
 * 启动 process_vehicle_details_and_anomalies 节点,
 * 用于检测车辆颜色、车灯状态、车位异常等。
 */
void start_process_vehicle_details(void) {
    get_running_nodes();
    if (is_node_running("process_vehicle_details_and_anomalies")) {
        PLOG_INFO << "车辆详情检测节点已在运行,跳过启动";
        return;
    }

    int ret = pthread_create(&thread_process_vehicle_details, NULL, run_process_vehicle_details, NULL);

    if (ret) {
        PLOG_ERROR << "创建车辆详情检测线程失败: " << strerror(ret);
    } else {
        PLOG_INFO << "车辆详情检测线程创建成功";
    }
    pthread_detach(thread_process_vehicle_details);
}

/**
 * @brief 关闭车辆详情检测进程
 */
void stop_process_vehicle_details(void) {
    get_running_nodes();
    if (is_node_running("process_vehicle_details_and_anomalies")) {
        kill_specific_node("process_vehicle_details_and_anomalies");
        PLOG_INFO << "车辆详情检测节点已停止";
    } else {
        PLOG_INFO << "车辆详情检测节点在停止前已关闭";
    }
}

/**
 * @brief 车辆详情检测线程函数
 *
 * @param arg 线程参数（未使用）
 * @return 线程返回值
 */
void *run_process_vehicle_details(void *arg) {
    std::string str_cmd    = "roslaunch " + launch_filename_process_vehicle_details + " &";
    const char *p_cmd      = str_cmd.c_str();
    int         status_cmd = system(p_cmd);

    if (status_cmd < 0) {
        PLOG_ERROR << "车辆详情检测节点启动失败";
        pthread_detach(thread_process_vehicle_details);
    } else {
        PLOG_INFO << "车辆详情检测节点启动成功";
    }
    return NULL;
}

/**
 * @brief 处理车辆详情检测控制命令
 *
 * 支持 start / stop 两种操作。
 * MQTT JSON 示例:
 *   {"cmd_type": "vehicle_details_control", "cmd": "start"}
 *   {"cmd_type": "vehicle_details_control", "cmd": "stop"}
 *
 * @param value 包含命令参数的JSON对象
 */
void handle_control_vehicle_details_cmd(Json::Value value) {
    std::string cmd = value["cmd"].asString();

    if (cmd == "start") {
        PLOG_INFO << "收到启动车辆详情检测命令";
        start_process_vehicle_details();
    } else if (cmd == "stop") {
        PLOG_INFO << "收到停止车辆详情检测命令";
        stop_process_vehicle_details();
    } else {
        PLOG_WARNING << "未知的车辆详情检测命令: " << cmd;
    }
}
