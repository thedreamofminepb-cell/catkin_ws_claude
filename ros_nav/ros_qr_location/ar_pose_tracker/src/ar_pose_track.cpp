#include "ar_pose_track.h"

void *run_usb_cam(void *arg)
{
    std::string str="roslaunch " + usb_cam_filename;
    const char *p = str.c_str();//同上，要加const或者等号右边用char*

    int status = system(p);
    if(status < 0)
    {
        PLOG_ERROR<<"usb_cam error:"<< strerror(errno);
        pthread_detach(thread_usb_cam); // 线程分离，结束时自动回收资源
    }
}

// 初始化设置
Ar_pose_track::Ar_pose_track()
{
  ros::NodeHandle nh_private("~");
  nh_private.param<std::string>("camera_frame", this -> camera_frame, "usb_cam");
  nh_private.param<std::string>("footprint", this -> Footprint, "[[0.25,-0.21],[0.25,0.21],[-0.25,0.21],[-0.25,-0.21]]"); 
  nh_private.param<double>("Forward_obstacle_dis", this -> Forward_obstacle_dis, 0.01); //前方避障距离
  nh_private.param<double>("Side_obstacle_dis", this -> Side_obstacle_dis, 0.03); //侧方避障距离
  nh_private.param<double>("v_max", this -> v_max, 0.10); 
  nh_private.param<double>("v_min", this -> v_min, 0.005); 
  nh_private.param<double>("rotation_bias", this -> rotation_bias, 1.30);
  nh_private.param<double>("rotation_yaw", this -> rotation_yaw, 0.03);
  nh_private.param<double>("rotation_th", this -> rotation_th, 0.50);

  ros::NodeHandle n;
  this -> state_sub = n.subscribe("/ar_state", 1, &Ar_pose_track::Ar_state_callback, this);
  this -> cmd_vel_pub = n.advertise<geometry_msgs::Twist>("/cmd_vel", 100);
  this -> set_id_client = n.serviceClient<ar_pose_tracker::set_target_id>("set_target_id");
  this -> tracker_save_service = n.advertiseService("tracker_save", &Ar_pose_track::Ar_tracker_save_service, this);

  //停障相关话题
  this -> costmap_sub = n.subscribe("/move_base/local_costmap/costmap", 10, &Ar_pose_track::costmap_Callback, this);
  this -> costmap_updates_sub = n.subscribe("/move_base/local_costmap/costmap_updates", 10, &Ar_pose_track::costmap_updata_Callback, this);
  this -> costmap_robot_pose_sub = n.subscribe("/move_base/local_costmap/robot_pose",10, &Ar_pose_track::costmap_robot_poseCallback, this);

  Ar_read_target_pose();
  save_list = load_list;

  Tf_sub("base_footprint", camera_frame);
  base2camera_x = x; base2camera_y = y;

  tracker_as_ = new Server(n, "tracker_start", boost::bind(&Ar_pose_track::tracker_start_actioncb, this, _1), false);
  tracker_as_ -> start();

  //设置footprint的距离
  if(costmap_2d::makeFootprintFromString(Footprint,footprint))
  {
    printf("ros_end_control get footprint %s\n",Footprint.data());
    printf("Forward_obstacle_dis:%f\n",Forward_obstacle_dis);
    printf("Side_obstacle_dis:%f\n",Side_obstacle_dis);
    footprint[0].x += Forward_obstacle_dis;
    footprint[1].x += Forward_obstacle_dis;
    footprint[0].y -= Side_obstacle_dis;
    footprint[1].y += Side_obstacle_dis;
    footprint[2].y += Side_obstacle_dis;
    footprint[3].y -= Side_obstacle_dis;
  }
  else
  {
    printf("not get footprint %s\n",Footprint.data());
  }

  if (!cost_translation_)
  {
    cost_translation_ = new uint8_t[101];
    for (int i = 0; i < 101; ++i) 
    {
      cost_translation_[i] = static_cast<uint8_t>(i * 254 / 100);
    }
  }
}


//costmap callback
void Ar_pose_track::costmap_Callback(const nav_msgs::OccupancyGrid::ConstPtr & msg)
{
  std::lock_guard<std::mutex> lock(map_update_mutex_);
  if (!costmap_) 
  {
    ROS_WARN("scan icp Initiate new costmap");
    costmap_ = std::make_shared<costmap_2d::Costmap2D>(msg->info.width, msg->info.height, msg->info.resolution,
                                                                                                                            msg->info.origin.position.x, msg->info.origin.position.y);
  } 
  else 
  {
    //ROS_WARN("Update costmap!");
    costmap_->resizeMap(msg->info.width, msg->info.height, msg->info.resolution,msg->info.origin.position.x, msg->info.origin.position.y);
  }

  costmap_->setCost(0, 1, costmap_2d::NO_INFORMATION);
    
  uint32_t x;
  for (uint32_t y = 0; y < msg->info.height; y++) 
  {
    for (x = 0; x < msg->info.width; x++) 
    {       
      if (msg->data[y * msg->info.width + x] < 0)
      {
        costmap_->setCost(x, y, costmap_2d::NO_INFORMATION);
        continue;
      }
      costmap_->setCost(x, y, cost_translation_[msg->data[y * msg->info.width + x]]);
    }
  }
  
  costmap_model_ = boost::make_shared<base_local_planner::CostmapModel>(*costmap_.get());
  costmap_init = true;
}


//costmap updata
void Ar_pose_track::costmap_updata_Callback(const map_msgs::OccupancyGridUpdate::ConstPtr & msg) 
{
  std::lock_guard<std::mutex> lock(map_update_mutex_);
  if (!costmap_) 
  {
    ROS_WARN("Costmap not initiate yet");
    return;
  }
  if (msg->width * msg->height != msg->data.size()  || msg->x + msg->width > costmap_->getSizeInCellsX()  || msg->y + msg->height > costmap_->getSizeInCellsY())
  {
    ROS_ERROR("Costmap update got invalid data set");
    return;
  }

  size_t index = 0;
  int x;
  for (auto y = msg->y; y < msg->y + msg->height; y++) 
  {
    for (x = msg->x; x < msg->x + msg->width; x++) 
    {
      if (msg->data[index] < 0) {
        costmap_->setCost(x, y, costmap_2d::NO_INFORMATION);
        index++;
        continue;
      }
      costmap_->setCost(x, y, cost_translation_[msg->data[index++]]);
    }
  }
}


//获取局部代价地图位姿
void Ar_pose_track::costmap_robot_poseCallback(const geometry_msgs::Pose2D::ConstPtr &msg)
{
  run_con.map_pose.x = msg->x;
  run_con.map_pose.y = msg->y;
  run_con.map_pose.yaw = msg->theta; //角度
}


//停障判断
bool Ar_pose_track::direct_obstacle_avoidance()
{
  static int stop_cnt = 0;
  if(costmap_init)
  {
    double footprint_cost = costmap_model_->footprintCost(run_con.map_pose.x, run_con.map_pose.y, run_con.map_pose.yaw, footprint, 0.0, 0.0);
    // std::cout << "footprint_cost: " << footprint_cost << std::endl;
    if(footprint_cost == -1)
    {
      stop_cnt = 10;
    }
    else if(stop_cnt)
    {
      stop_cnt--;
    }
    if(stop_cnt)
    {
      return true;
    }
    return false;
  }
}


// 接收二维码TF变换
void Ar_pose_track::Ar_tf_sub(std::string parent_frame, std::string child_frame)
{
  try
  {
    tf::TransformListener listener;
    tf::StampedTransform transform;
    listener.waitForTransform(parent_frame, child_frame, ros::Time(0), ros::Duration(1));
    listener.lookupTransform(parent_frame, child_frame, ros::Time(0), transform);
    x = transform.getOrigin().x() + base2camera_x;
    y = transform.getOrigin().z() + base2camera_y;
    z = transform.getRotation().getY();
    w = transform.getRotation().getW(); 
  }
  catch(std::exception e)
  {
    std::cout << "Can not find the frame" << std::endl;
  }
}


// 接收里程计TF变换
void Ar_pose_track::Tf_sub(std::string parent_frame, std::string child_frame)
{
  try
  {
    tf::TransformListener listener;
    tf::StampedTransform transform;
    listener.waitForTransform(parent_frame, child_frame, ros::Time(0), ros::Duration(1));
    listener.lookupTransform(parent_frame, child_frame, ros::Time(0), transform);
    x = transform.getOrigin().x();
    y = transform.getOrigin().y();
    z = transform.getRotation().getZ();
    w = transform.getRotation().getW(); 
  }
  catch(std::exception e)
  {
    std::cout << "Can not find the frame" << std::endl;
  }
}


//发布目标tf
void Ar_pose_track::Ar_tf_pub(double x, double y, double z, double w, std::string parent_frame, std::string child_frame)
{
    tf::Transform transform;
    tf::TransformBroadcaster tran2tar;
    transform = tf::Transform( tf::Quaternion(0, y, 0, w) , tf::Vector3(x, 0, z) );
    tran2tar.sendTransform(tf::StampedTransform(transform, ros::Time::now(), parent_frame, child_frame));
}


//四元数转欧拉角
double Ar_pose_track::Get_yaw(double qz, double qw)
{
  double yaw;
  yaw = tf::getYaw(tf::Quaternion(0, 0, qz, qw));
  return yaw;
}


//数值映射
double Ar_pose_track::Remap(double src, double src_min, double src_max, double dst_min, double dst_max)
{
  double dst = (dst_max - dst_min) / (src_max - src_min) * (src - src_min) + dst_min;
  return dst;
}


//计算定位数据
pose_data Ar_pose_track::Ar_get_pose(ar_data base_pose, ar_data tran_pose)
{
  pose_data pose;
  double yaw = Get_yaw(base_pose.z, base_pose.w);
  double tran_yaw = Get_yaw(tran_pose.z, tran_pose.w);
  pose.yaw = yaw - tran_yaw;
  pose.x = base_pose.x - tran_pose.x;
  pose.y = base_pose.y - tran_pose.y;
  pose.r = sqrt(pose.x * pose.x + pose.y * pose.y);
  if(pose.x) pose.th_x = std::atan(pose.y / pose.x);
  else pose.th_x = 0;
  if(pose.y) pose.th_y = std::atan(pose.x / pose.y);
  else pose.th_y = 0;
  return pose;
}


// 接收搜索目标二维码状态
void Ar_pose_track::Ar_state_callback(const std_msgs::Int8::ConstPtr & state_msg)
{
  try
  {
    ar_state = state_msg -> data; 
  }
  catch(std::exception e)
  {
    std::cout<<"Can not find the ar_state"<<std::endl;
  }
}


//发布速度
void Ar_pose_track::Cmd_vel_pub(double v, double w)
{
  geometry_msgs::Twist control_vel;
  control_vel.linear.x = v;
  control_vel.angular.z = w;
  cmd_vel_pub.publish(control_vel);
}


// 储存目标列表
void Ar_pose_track::Ar_save_target_pose()
{
  Json::Value root;
  Json::StyledWriter swriter;
  std::ofstream ofs;
  std::string str;
  // 打印点位列表
  for(int i = 0; i < save_list.size(); i++)
  {
    Json::Value id_data;
    id_data["id"] = Json::Value(save_list[i].id);
    id_data["x"] = Json::Value(save_list[i].x);
    id_data["y"] = Json::Value(save_list[i].y);
    id_data["z"] = Json::Value(save_list[i].z);
    id_data["w"] = Json::Value(save_list[i].w);
    root["pose_list"].append(id_data);
  }
  str = swriter.write(root);
  ofs.open(target_save_filename);
  ofs << str;
  ofs.close();
}

// 读取目标列表
void Ar_pose_track::Ar_read_target_pose()
{
  Json::Reader reader;
  Json::Value root;
  std::ifstream ifs(target_save_filename.c_str(), std::ifstream::in);
  if(ifs.is_open())
  {
    std::cout <<"File is already open"<< std::endl;
  }
  if(reader.parse(ifs, root))
  {
    load_list.clear();
    for(int i = 0; i < root["pose_list"].size(); i++)
    {
      ar_data pose;
      pose.id = root["pose_list"][i]["id"].asInt();
      pose.x = root["pose_list"][i]["x"].asDouble();
      pose.y = root["pose_list"][i]["y"].asDouble();
      pose.z = root["pose_list"][i]["z"].asDouble();
      pose.w = root["pose_list"][i]["w"].asDouble();
      load_list.push_back(pose);
    }
  }
  else
  {
    std::cout <<"File open failure"<< std::endl;
  }
  ifs.close();
}


//搜索列表中的id
s16 Ar_pose_track::Ar_search_id_list(u16 id, std::vector<ar_data> ar_list)
{
  //搜索相同id
  std::vector<int> same_id;
  for(int i = 0; i < ar_list.size(); i++)
  {
    if(ar_list[i].id == id) same_id.push_back(i);
  }
  if(same_id.size() > 0) //出现相同id时仅保留最后一个
  {
    for(int j =  0; j < same_id.size() - 1; j++)
    {
      same_id.erase(same_id.begin() + same_id[j]);
    }
    return same_id[0]; //输出搜索id在列表中的位置
  }
  else
  {
    return -1; //未搜索到id返回-1
  }
}

//搜索列表中的id
s16 Ar_pose_track::Ar_search_num_list(u16 id_num, std::vector<ar_data> ar_list)
{
  //搜索相同id序号
  if(id_num <= ar_list.size()-1)
  {
    return id_num; //输出搜索id在列表中的位置
  }
  else
  {
    return -1; //未搜索到id返回-1
  }
}

//后退控制
void Ar_pose_track::Back_control()
{
  Tf_sub("odom", "base_footprint");
  double save_x = x;
  double save_y = y;
  double dr = 0;
  ros::Rate loop_rate(10);
  while(dr < 0.5)
  {
    Tf_sub("odom", "base_footprint");
    dr = sqrt(std::pow((x - save_x), 2) + std::pow((y - save_y), 2));
    Cmd_vel_pub(-0.1, 0);
    ros::spinOnce();
    loop_rate.sleep();
  }
}


//追踪控制
void Ar_pose_track::Move_control(pose_data pose, pose_data integral)
{
  std::cout<<"th:"<<(pose.th_y/pi*180)<<std::endl;
  std::cout<<"yaw:"<<(pose.yaw/pi*180)<<std::endl;
  double v, w;
  if(if_rotation)
  {
    if(pose.th_y > 0.02)
    {
      if(pose.th_y < (bias.th_y*-rotation_bias)) if_rotation=false;
      Cmd_vel_pub(0, bias.th_y/abs(bias.th_y)*-0.1);
    }
    else if(pose.th_y < -0.02)
    {
      if(pose.th_y > (bias.th_y*-rotation_bias)) if_rotation=false;
      Cmd_vel_pub(0, bias.th_y/abs(bias.th_y)*-0.1);
    }
    else if_rotation = false;
  }
  else
  {
    v = Remap(pose.r, 0, bias.r, v_min, v_max);
    w = pose.yaw *  Remap(pose.r, 0, bias.r, 0, rotation_yaw) - pose.th_y * Remap(pose.r, 0, bias.r, rotation_th, 0);
    if(pose.r < 0.05 and w > 0.05) w = 0.05;
    if(pose.r < 0.05 and w < -0.05) w = -0.05;
    Cmd_vel_pub(v, w);
  }
}


//启用二维码位姿保存
bool Ar_pose_track::Ar_tracker_save_service(ar_pose_tracker::tracker_save::Request &req, ar_pose_tracker::tracker_save::Response &res)
{
  // int ret = pthread_create(&thread_usb_cam, NULL, run_usb_cam, NULL);  //创建线程
  // pthread_detach(thread_usb_cam); // 线程分离，结束时自动回收资源
  // if(ret) PLOG_ERROR<<"usb_cam start error";
  // sleep(2); //等待服务启动
    
  ar_pose_tracker::set_target_id set_id_srv;
  // set_id_srv.request.id = req.save_id;
  set_id_srv.request.id = 10;
  if(set_id_client.call(set_id_srv))
  {	
    // if(req.save_id == ar_state)
    if(ar_state == 10)
    {
      Ar_tf_sub(camera_frame, "ar_frame");
      // std::cout << x << y << z << w << std::endl;
      ar_data ar_target_pose;
      ar_target_pose.id = req.save_id;
      ar_target_pose.x = x; ar_target_pose.y = y; ar_target_pose.z = z; ar_target_pose.w = w;
      Ar_read_target_pose();
      // s16 if_same = Ar_search_id_list(req.save_id, save_list);
      s16 if_same = Ar_search_num_list(req.save_id, save_list);
      if(if_same >= 0) save_list[if_same] = ar_target_pose;
      else  save_list.push_back(ar_target_pose);
      Ar_save_target_pose();
      // res.result = req.save_id;
      res.result = ar_state;
    }
    else
    {
      res.result = -1;
      ROS_INFO("Failed to save");
    }
  }
  else 
  {
    res.result = -2;
    ROS_INFO("Failed to call service");
  }


  return true;
}


// 服务端进程发布
void Ar_pose_track::tracker_start_action_feedback_publish(u8 step_flag)
{
  tracker_ac_feed.step = step_flag;
  tracker_ac_feed.target_id = num_state;
  tracker_as_ -> publishFeedback(tracker_ac_feed);
}


// 服务端结果发布
void Ar_pose_track::tracker_start_action_result_publish(u8 error_flag)
{
  if(!error_flag or error_flag == 10)
  {
    tracker_ac_result.result = 1;
    tracker_ac_result.error = 0;
    tracker_ac_result.target_id = num_state;
    tracker_as_ -> setPreempted(tracker_ac_result);
  }
  else
  {
    if(error_flag == 8)
    {
      tracker_ac_result.result = 0;
      tracker_ac_result.error = error_flag;
      tracker_ac_result.target_id = num_state;
      tracker_as_ -> setPreempted(tracker_ac_result);
    }
    else
    {
      tracker_ac_result.result = -1;
      tracker_ac_result.error = error_flag;
      tracker_ac_result.target_id = num_state;
      tracker_as_ -> setPreempted(tracker_ac_result);
    }
  }
}


//中断追踪服务进程
void Ar_pose_track::tracker_start_action_preempted(u8 error_flag)
{
  if (tracker_as_ -> isActive()) 
  {
    tracker_start_action_result_publish(error_flag);
  }
}


// 服务端任务执行
bool Ar_pose_track::tracker_start_actioncb(const ar_pose_tracker::action1GoalConstPtr &goal)
{
  enum tracker_error mode;
  enum tracker_step step;
  int lost_count = 0;
  if(!goal -> mode and !if_finish)
  {
    mode = Track_Begin_Standby; //客户端接收mode为0, 开始追踪
    step = Standby;
  }
  else if(goal -> mode and if_finish)
  {
    mode = Track_Back_Standby;  //客户端接收mode为1，开始后退
    step = Finish_Track;
  }
  else if(goal -> mode and !if_finish)
  {
    mode = Track_Cancel;
    step = Finish_Track;
  }

  while(mode!=Track_Finish)
  {
    ros::spinOnce();
    ros::Rate loop_rate(10);

    if(mode == Track_Begin_Standby) //启动阶段待机模式
    {
      // int ret = pthread_create(&thread_usb_cam, NULL, run_usb_cam, NULL);  //创建线程
      // pthread_detach(thread_usb_cam); // 线程分离，结束时自动回收资源
      // if(ret) PLOG_ERROR<<"usb_cam start error";
      // sleep(2); //等待服务启动

      num_state = goal -> target_id; //在保存列表中搜索目标id
      Ar_read_target_pose();
      // s16 same_id = Ar_search_id_list(goal -> target_id, load_list);
      s16 same_id = Ar_search_num_list(goal -> target_id, load_list);
      if(same_id < 0) //保存列表中未搜索到目标id
      {mode = List_Error; continue;}

      tran = load_list[same_id];  //读取目标id数据
      // if(tran.id != goal -> target_id or tran.id != ar_state)
      if(tran.id != goal -> target_id) //保存id与目标id不符
      {mode = Id_Error; continue;}

      ar_pose_tracker::set_target_id set_id_srv; //调用选择id服务
      // set_id_srv.request.id = goal -> target_id; 
      set_id_srv.request.id = 10; 
      if(!set_id_client.call(set_id_srv)) //无法调用选择id服务
      {mode = Service_Error; continue;}

      sleep(1);
      if(ar_state != 10) 
      {mode = Goal_Lose; continue;}
      Ar_tf_sub(camera_frame, "ar_frame");
      base.x = x; base.y = y; base.z = z; base.w = w;
      err = Ar_get_pose(base, tran);
      bias.r = err.r; bias.x = err.x; bias.th_y = err.th_y;
      if_rotation = true;
      std::cout<<"bias.x"<<bias.x<<"bias.th_y"<<bias.th_y<<std::endl;
      std::cout<< "Start to tracking"<<std::endl;
      mode = Track_Work; //启用追踪
      continue;
    }

    else if(mode == Track_Back_Standby) //启动阶段待机模式
    {
      std::cout<<"Go back"<<std::endl;
      step = Back_Off;
      tracker_start_action_feedback_publish(step);
      Back_control();

      std::cout<<"Back finish"<<std::endl; 
      mode = Track_Finish;  //追踪完成
      step = Finish_Back;  
      if_finish = false;
      tracker_start_action_feedback_publish(step);
      tracker_start_action_preempted(Track_Finish);
      return 0;
    }

    else if(mode == List_Error)  //未找到保存数据错误 (错误码#1)
    {
      std::cout<<"Failed to find the target in the list"<<std::endl;
      mode = Track_Finish;
      tracker_start_action_preempted(List_Error);
      return 0;
    }

    else if(mode == Id_Error)  //保存id不符错误 (错误码#2)
    {
      std::cout<<"Goal id differ in the list"<<std::endl;
      mode = Track_Finish;
      tracker_start_action_preempted(Id_Error);
      return 0;
    }

    else if(mode == Service_Error) //服务端调用错误 (错误码#3)
    {
      std::cout<<"Open service fail"<<std::endl;
      mode = Track_Finish;
      tracker_start_action_preempted(Service_Error);
      return 0;
    }

    else if(mode == Goal_Lose) //丢失二维码错误 (错误码#4)
    {
      std::cout<<"Lost the goal"<<std::endl;
      mode = Track_Finish;
      tracker_start_action_preempted(Goal_Lose);
      return 0;
    }

    else if(mode ==Obstacle_Error)  //停障模式 (错误码#5)
    {
      std::cout<<"Track stop"<<std::endl;
      step = Standby;
      tracker_start_action_feedback_publish(step);
      if(!direct_obstacle_avoidance())  mode = Track_Work;
      continue;
    }

    else if(mode == Track_Work)  //追踪模式
    {
      std::cout<<"Track working"<<std::endl;
      step = Track;
      tracker_start_action_feedback_publish(step);

      Ar_tf_sub(camera_frame, "ar_frame");
      base.x = x; base.y = y; base.z = z; base.w = w; //设置记录追踪数据结构体
      err = Ar_get_pose(base, tran);        

      if(err.r > 0.003 and err.y >0)
      {
        if(direct_obstacle_avoidance()) //检测到障碍物
        {mode = Obstacle_Error; continue;}
        if(tracker_as_->isPreemptRequested()) //检测到取消追踪
        {mode = Track_Cancel; continue;}
        if(ar_state != 10) //丢失二维码
        {
          lost_count ++;
          if(lost_count >= 2)
          {mode = Goal_Lose; continue;}
        }
        Ar_tf_sub(camera_frame, "ar_frame");
        base.x = x; base.y = y; base.z = z; base.w = w;
        err = Ar_get_pose(base, tran);
        Move_control(err, integral);
      }
      else
      {
        mode = Track_Back_Standby;
        step = Finish_Track;
        if_finish = true;
        tracker_start_action_feedback_publish(step);
        tracker_start_action_preempted(Track_Back_Standby);
        break;
      }
    }

    else if(mode == Track_Cancel)  //取消追踪模式 (错误码#9)
    {
      std::cout<<"Track cancel"<<std::endl;
      mode = Track_Finish;
      tracker_start_action_preempted(Track_Cancel);
      return 0;
    }

    else if(Data_Error)
    {
        
      continue;
    }

    else
    {
      std::cout<<"Waiting for the next step"<<std::endl;
      continue;
    }
  }
  return 0;
}


int main(int argc, char *argv[])
{
  ros::init(argc, argv, "ar_pose_track");
  ros::NodeHandle nh("~");

  //获得主机名字
  struct passwd* pwd;
	uid_t userid;
  std:string hostname;
	userid = getuid();
	pwd = getpwuid(userid);
  hostname = pwd->pw_name;
  std::cout << "hostname:" <<hostname  << std::endl;

  nh.param<std::string>("usb_cam_filename",usb_cam_filename, 
  std::string("/home/" + hostname + "/catkin_ws/src/ros_nav/ros_qr_location/usb_cam/launch/usb_cam_with_calibration.launch"));
  nh.param<std::string>("target_save_filename", target_save_filename, 
  std::string("/home/" + hostname + "/catkin_ws/src/ros_nav/ros_qr_location/ar_pose_tracker/json/target_save.json"));

  Ar_pose_track ar_pose_track;
  ros::spin();
  return 0;
}
