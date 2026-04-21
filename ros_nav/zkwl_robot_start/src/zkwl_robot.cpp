#include "zkwl_robot.h"
#include <deque>
#include <algorithm>

/***
 @ Description	-> 
 @ Param		-> 6D 
 @ Author		-> zxp
 @ Date			-> 2019-03-10
 @ Function     -> Zkwl_start_object()
***/

// ==================== ImuFilter 类实现 ====================

// 静态常量定义
const float ImuFilter::STATIONARY_VX_THRESHOLD = 0.05f;   // 静止判断线速度阈值 (m/s)
const float ImuFilter::STATIONARY_VTH_THRESHOLD = 0.01f;  // 静止判断角速度阈值 (rad/s)

ImuFilter::ImuFilter() 
    : alpha_lowpass(0.85f),           // 低通滤波系数，默认0.85（0.7-0.9之间，越大越平滑）
      bias_z(0.0f),                   // 初始零飘为0
      bias_update_rate(0.005f),        // 零飘更新率，默认0.005（0.001-0.01之间，越小更新越慢）
      calibration_samples(50),        // 校准所需样本数（约1秒，假设50Hz）
      calibration_count(0),
      last_filtered_value(0.0f),
      is_calibrated(false)
{
}

float ImuFilter::filterAngularVelocityZ(float raw_gyro_z, float robot_vx, float robot_vth) {
    // 判断机器人是否静止
    bool is_stationary = (abs(robot_vx) < STATIONARY_VX_THRESHOLD && 
                          abs(robot_vth) < STATIONARY_VTH_THRESHOLD);
    
    // 1. 零飘校准（静止时）
    if (is_stationary) {
        if (calibration_count < calibration_samples) {
            // 初始校准阶段：计算平均零飘
            bias_z = (bias_z * calibration_count + raw_gyro_z) / (calibration_count + 1);
            calibration_count++;
            last_filtered_value = 0.0f;  // 校准期间输出0
            return 0.0f;
        } else {
            // 校准完成后，持续更新零飘（适应温漂）
            // 使用指数移动平均，缓慢更新零飘估计
            bias_z = bias_z * (1.0f - bias_update_rate) + raw_gyro_z * bias_update_rate;
            is_calibrated = true;
        }
    } else {
        // 运动时：如果校准计数未满，重置校准
        if (calibration_count < calibration_samples) {
            calibration_count = 0;
            bias_z = 0.0f;
        }
    }
    
    // 2. 去除零飘
    float corrected = raw_gyro_z - bias_z;
    
    // 3. 低通滤波（减少高频噪声）
    // 一阶低通滤波: y(n) = α * y(n-1) + (1-α) * x(n)
    float filtered = alpha_lowpass * last_filtered_value + (1.0f - alpha_lowpass) * corrected;
    last_filtered_value = filtered;
    
    return filtered;
}

void ImuFilter::reset() {
    bias_z = 0.0f;
    calibration_count = 0;
    last_filtered_value = 0.0f;
    is_calibrated = false;
}

// ==================== Zkwl_start_object 类实现 ====================

Zkwl_start_object::Zkwl_start_object()
{
  x = y = th = vx = vy = vth = dt = 0.0;
  filtered_vth = 0.0;  // 初始化滤波后的角速度

  /* Get Luncher file define value */
  ros::NodeHandle nh_private("~");
  nh_private.param<std::string>("robot_frame_id", this->robot_frame_id, "base_footprint");
  nh_private.param<float>("filter_Vx_match", this->filter_Vx_match, 1.0f); 
  nh_private.param<float>("filter_Vth_match", this->filter_Vth_match, 1.0f);
  
  // 打印参数值，用于调试验证
  ROS_INFO("[ZXP] filter_Vx_match = %.3f, filter_Vth_match = %.3f", 
           this->filter_Vx_match, this->filter_Vth_match); 

  /* Create a boot node for the underlying driver layer of the robot base_controller */
  this->zkwl_robot_sub  = n.subscribe("/agv_info", 100,  &Zkwl_start_object::cmd_agvCallback,     this);
  this->zkwl_robot1_sub = n.subscribe("/four_info", 100, &Zkwl_start_object::cmd_fourCallback,    this);
  this->zkwl_robot2_sub = n.subscribe("/PT_Robot_info", 100, &Zkwl_start_object::cmd_ptCallback,    this);
  this->zkwl_robot3_sub = n.subscribe("/DT_Robot_agv1", 100, &Zkwl_start_object::cmd_dtCallback,    this);
  this->zkwl_robot4_sub = n.subscribe("/agv_info_dt", 100, &Zkwl_start_object::cmd_agv_dtCallback,    this);
  this->zkwl_robot5_sub = n.subscribe("/four_wheel_info", 100, &Zkwl_start_object::cmd_agv_fourCallback,    this);
  this->imu_data_sub    = n.subscribe("/robot_imu", 1,   &Zkwl_start_object::cmd_imuCallback,     this);

  this->odom_pub        = n.advertise<nav_msgs::Odometry>("odom", 50);
}

Zkwl_start_object::~Zkwl_start_object()
{
	//Robot_Serial.close();
}

/***
 @ Description	-> amcl pose Callback function
 @ Param		-> const geometry_msgs::Twist &twist_aux 
 @ Author		-> zxp
 @ Date			-> 2021-03-10
 @ Function     -> Zkwl_start_object::cmd_AmclvelCallback(const geometry_msgs::PoseWithCovarianceStampedConstPtr &amclPose)
***/
void Zkwl_start_object::cmd_imuCallback(const sensor_msgs::Imu &imu_msg)
{

  Mpu6050.linear_acceleration.x = imu_msg.linear_acceleration.x;
  Mpu6050.linear_acceleration.y = imu_msg.linear_acceleration.y;
  Mpu6050.linear_acceleration.z = imu_msg.linear_acceleration.z;


  Mpu6050.angular_velocity.x = imu_msg.angular_velocity.x;
  Mpu6050.angular_velocity.y = imu_msg.angular_velocity.y;
  Mpu6050.angular_velocity.z = imu_msg.angular_velocity.z;
  
  // IMU角速度滤波：使用当前机器人状态进行滤波
  // 注意：vx和vth可能来自上一次底盘回调，但这不影响滤波效果
  float raw_gyro_z = imu_msg.angular_velocity.z;
  filtered_vth = imu_filter.filterAngularVelocityZ(raw_gyro_z, this->vx, this->vth);
}

void Zkwl_start_object::cmd_ptCallback(const ros_pt_msg::pt1  &pt_msg)
{
  this->current_time = ros::Time::now();
  if(first_flag == true)
  {
    first_flag = false;
    this->last_time = this->current_time;
  }
  this->dt = (current_time - last_time).toSec();

  // 计算原始速度（未乘以 filter_Vx_match）
  double raw_vx = (pt_msg.flwspeed + pt_msg.frwspeed + pt_msg.blwspeed + pt_msg.brwspeed) /4.0 / 1000.0;
  this->vx = raw_vx * filter_Vx_match;

  //this->vth = -agv_msg.Vz;
  // 使用滤波后的IMU角速度（已在IMU回调中更新）
  this->vth = filtered_vth * filter_Vth_match;

  double delta_x = (vx * cos(th) - vy * sin(th)) * dt;
  double delta_y = (vx * sin(th) + vy * cos(th)) * dt;
  double delta_th = vth * dt;
  x += delta_x;
  y += delta_y;
  th += delta_th;
  
  // 调试输出：每1秒打印一次里程计信息（用于验证参数效果）
  static ros::Time last_debug_time = ros::Time::now();
  static double last_x = 0.0, last_y = 0.0;
  if ((current_time - last_debug_time).toSec() > 1.0) {
    double distance = sqrt(x*x + y*y);
    double delta_distance = sqrt((x-last_x)*(x-last_x) + (y-last_y)*(y-last_y));
    ROS_INFO("[ZXP] Odom: x=%.3f, y=%.3f, th=%.3f, total_dist=%.3f, delta_dist=%.3f, raw_vx=%.4f, vx=%.4f, filter_Vx_match=%.3f", 
             x, y, th, distance, delta_distance, raw_vx, vx, filter_Vx_match);
    last_x = x;
    last_y = y;
    last_debug_time = current_time;
  }
	
  PublisherOdom(current_time);				
  this->last_time = current_time;
}

void Zkwl_start_object::cmd_dtCallback(const ros_dt_msg::dt1  &dt1_msg)
{
  this->current_time = ros::Time::now();
  if(first_flag == true)
  {
    first_flag = false;
    this->last_time = this->current_time;
  }
  this->dt = (current_time - last_time).toSec();

  /* Get robot speed value */
  this->vx =  dt1_msg.Vx / 1000.0 * filter_Vx_match;

  //his->vth = agv_msg.Vz;
  // 使用滤波后的IMU角速度（已在IMU回调中更新）
  this->vth = filtered_vth * filter_Vth_match;

  double delta_x = (vx * cos(th) - vy * sin(th)) * dt;
  double delta_y = (vx * sin(th) + vy * cos(th)) * dt;
  double delta_th = vth * dt;
  x += delta_x;
  y += delta_y;
  th += delta_th;

  PublisherOdom(current_time);

  this->last_time = current_time;
}

void Zkwl_start_object::cmd_fourCallback(const ros_four1_msg::four1  &four1_msg)
{
  this->current_time = ros::Time::now();
  if(first_flag == true)
  {
    first_flag = false;
    this->last_time = this->current_time;
  }
  this->dt = (current_time - last_time).toSec();

  this->vx =  (four1_msg.FLSpeed + four1_msg.FRSpeed + four1_msg.BLSpeed + four1_msg.BRSpeed) /4.0 / 1000.0 * filter_Vx_match;

  //this->vth = -agv_msg.Vz;
  // 使用滤波后的IMU角速度（已在IMU回调中更新）
  this->vth = filtered_vth * filter_Vth_match;

  double delta_x = (vx * cos(th) - vy * sin(th)) * dt;
  double delta_y = (vx * sin(th) + vy * cos(th)) * dt;
  double delta_th = vth * dt;
  x += delta_x;
  y += delta_y;
  th += delta_th;
	
  PublisherOdom(current_time);				

  this->last_time = current_time;
}

void Zkwl_start_object::cmd_agv_dtCallback(const agv_msgs::agv &agv_msg)
{
  this->current_time = ros::Time::now();
  if(first_flag == true)
  {
    first_flag = false;
    this->last_time = this->current_time;
  }
  this->dt = (current_time - last_time).toSec();

  /* Get robot speed value */
  this->vx =  agv_msg.linear_velocity * filter_Vx_match;

  //his->vth = agv_msg.Vz;
  this->vth = Mpu6050.angular_velocity.z;

  double delta_x = (vx * cos(th) - vy * sin(th)) * dt;
  double delta_y = (vx * sin(th) + vy * cos(th)) * dt;
  double delta_th = vth * dt;
  x += delta_x;
  y += delta_y;
  th += delta_th;

  PublisherOdom(current_time);

  this->last_time = current_time;
}

void Zkwl_start_object::cmd_agv_fourCallback(const four_wheel_msgs::four_wheel &agv_msg)
{
  this->current_time = ros::Time::now();
  if(first_flag == true)
  {
    first_flag = false;
    this->last_time = this->current_time;
  }
  this->dt = (current_time - last_time).toSec();

  /* Get robot speed value */
  this->vx =  agv_msg.linear_velocity * filter_Vx_match;

  //his->vth = agv_msg.Vz;
  // 使用滤波后的IMU角速度（已在IMU回调中更新）
  this->vth = filtered_vth * filter_Vth_match;

  double delta_x = (vx * cos(th) - vy * sin(th)) * dt;
  double delta_y = (vx * sin(th) + vy * cos(th)) * dt;
  double delta_th = vth * dt;
  x += delta_x;
  y += delta_y;
  th += delta_th;

  PublisherOdom(current_time);

  this->last_time = current_time;
}

void Zkwl_start_object::cmd_agvCallback(const ros_agv3_msg::agv1 &agv_msg)
{
  this->current_time = ros::Time::now();
  if(first_flag == true)
  {
    first_flag = false;
    this->last_time = this->current_time;
  }
  this->dt = (current_time - last_time).toSec();

  /* Get robot speed value */
  this->vx =  agv_msg.Vx / 1000.0 * filter_Vx_match;

  //his->vth = agv_msg.Vz;
  // 使用滤波后的IMU角速度（已在IMU回调中更新）
  this->vth = filtered_vth * filter_Vth_match;

  double delta_x = (vx * cos(th) - vy * sin(th)) * dt;
  double delta_y = (vx * sin(th) + vy * cos(th)) * dt;
  double delta_th = vth * dt;
  x += delta_x;
  y += delta_y;
  th += delta_th;

  PublisherOdom(current_time);

  this->last_time = current_time;
}

/***
 @ Description	-> Publisher Odom
 @ Param		-> null
 @ Author		-> zxp
 @ Date			-> 2021-03-10
 @ Function     -> void Zkwl_start_object::PublisherOdom()
***/
void Zkwl_start_object::PublisherOdom(ros::Time timestamp)
{

  geometry_msgs::Quaternion odom_quat = tf::createQuaternionMsgFromYaw(th);

  //next, we'll publish the odometry message over ROS
  nav_msgs::Odometry odom;
  odom.header.stamp = timestamp;
  odom.header.frame_id = "odom";

  //set the position
  odom.pose.pose.position.x = x;
  odom.pose.pose.position.y = y;
  odom.pose.pose.position.z = 0.0;
  odom.pose.pose.orientation = odom_quat;

  //set the velocity
  odom.child_frame_id = this->robot_frame_id;
  odom.twist.twist.linear.x =  this->vx;
  odom.twist.twist.linear.y =  this->vy;
  odom.twist.twist.angular.z = this->vth;		

  if(this->vx == 0)
  {
    memcpy(&odom.pose.covariance, odom_pose_covariance2, sizeof(odom_pose_covariance2));
    memcpy(&odom.twist.covariance, odom_twist_covariance2, sizeof(odom_twist_covariance2));
  }
  else
  {
    memcpy(&odom.pose.covariance, odom_pose_covariance, sizeof(odom_pose_covariance));
    memcpy(&odom.twist.covariance, odom_twist_covariance, sizeof(odom_twist_covariance));
  }				

  //publish the message
  odom_pub.publish(odom);
}


int main(int argc, char** argv)
{
	/* Voltage thread fb*/

	ros::init(argc, argv, "base_controller");
	ROS_INFO("[ZXP] base controller node start! ");

	Zkwl_start_object Robot_Control; 
	//Robot_Control.ReadAndWriteLoopProcess();
	ros::spin();
	return 0;
}


