#include "path_record_and_track.h"

// 初始化设置
Path_record_and_track::Path_record_and_track()
{
  ros::NodeHandle nh_private("~");
  nh_private.param<std::string>("save_target_filename", this -> save_target_filename, std::string("/home/robotcar/catkin_ws/src/ros_nav/path_record_and_track/json/target_save.json"));
  nh_private.param<double>("threshold", this -> threshold, 0.2);

  ros::NodeHandle n;
  this -> start_record_service = n.advertiseService("/start_record", &Path_record_and_track::Start_record_response, this);
  this -> finish_record_service = n.advertiseService("/finish_record", &Path_record_and_track::Finish_record_response, this);
  this -> goal_pub = n.advertise<geometry_msgs::PoseStamped>("/move_base_simple/goal", 1000);
  this -> movebase_cancel_pub = n.advertise<actionlib_msgs::GoalID>("/move_base/cancel", 1);
  // this -> movebase_result_sub = n.subscribe("/move_base/result", 10, &Path_record_and_track::Movebase_result_callback, this);

  tracker_as_ = new Server(n, "/tracker_start", boost::bind(&Path_record_and_track::tracker_start_actioncb, this, _1), false);
  tracker_as_ -> start();
}


// 接收TF变换
void Path_record_and_track::Tf_sub(std::string parent_frame, std::string child_frame)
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
void Path_record_and_track::Tf_pub(double x, double y, double z, double w, std::string parent_frame, std::string child_frame)
{
    tf::Transform transform;
    tf::TransformBroadcaster tran2tar;
    transform = tf::Transform( tf::Quaternion(0, 0, z, w) , tf::Vector3(x, y, 0) );
    tran2tar.sendTransform(tf::StampedTransform(transform, ros::Time::now(), parent_frame, child_frame));
}


//四元数转欧拉角
double Path_record_and_track::Get_yaw(double qz, double qw)
{
  double yaw;
  yaw = tf::getYaw(tf::Quaternion(0, 0, qz, qw));
  return yaw;
}


// 储存目标列表
void Path_record_and_track::Save_target_pose()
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
    id_data["stop"] = Json::Value(save_list[i].delay);
    root["pose_list"].append(id_data);
  }
  str = swriter.write(root);
  ofs.open(save_target_filename);
  ofs << str;
  ofs.close();
}


// 读取目标列表
void Path_record_and_track::Read_target_pose()
{
  Json::Reader reader;
  Json::Value root;
  std::ifstream ifs(save_target_filename.c_str(), std::ifstream::in);
  if(ifs.is_open())
  {
    std::cout <<"File is already open"<< std::endl;
  }
  if(reader.parse(ifs, root))
  {
    load_list.clear();
    for(int i = 0; i < root["pose_list"].size(); i++)
    {
      target_data pose;
      pose.id = root["pose_list"][i]["id"].asInt();
      pose.x = root["pose_list"][i]["x"].asDouble();
      pose.y = root["pose_list"][i]["y"].asDouble();
      pose.z = root["pose_list"][i]["z"].asDouble();
      pose.w = root["pose_list"][i]["w"].asDouble();
      pose.delay = root["pose_list"][i]["stop"].asInt();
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
s16 Path_record_and_track::Search_id_list(u16 id, std::vector<target_data> target_list)
{
  //搜索相同id
  std::vector<int> same_id;
  for(int i = 0; i < target_list.size(); i++)
  {
    if(target_list[i].id == id) same_id.push_back(i);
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


//启用位姿保存
bool Path_record_and_track::Start_record_response(path_record_and_track::start_record::Request &req, path_record_and_track::start_record::Response &res)
{
  if(req.start)
  {
    record = true;
    u8 id;
    ros::Rate loop_rate(10);
    while(record)
    {
      ros::spinOnce();
      loop_rate.sleep();
      Tf_sub("map", "base_footprint");
      target_data target_pose, last_pose;
      target_pose.id = id;
      target_pose.x = x; target_pose.y = y; target_pose.z = z; target_pose.w = w; target_pose.delay = delay;
      double r = sqrt(pow((target_pose.x - last_pose.x), 2) + pow((target_pose.y - target_pose.y), 2));
      std::cout << r << std::endl;
      if(r > 0.2)
      {
        s16 if_same = Search_id_list(id, save_list);
        if(if_same >= 0) save_list[if_same] = target_pose;
        else  save_list.push_back(target_pose);
        last_pose.x = x; last_pose.y = y; last_pose.z = z; last_pose.w = w;    
        res.result = true;  res.id = id;
        if(target_pose.delay) delay = 0;
        id++;
      }
    }
    Save_target_pose();
  }
  return true;
}


//完成位姿保存
bool Path_record_and_track::Finish_record_response(path_record_and_track::finish_record::Request &req, path_record_and_track::finish_record::Response &res)
{
  if(req.finish)
  {
    record = false;
    res.result = true;
    res.list_size = save_list.size();
  }
  else
  {
    if(req.delay)
    {
      delay = req.delay;
      res.result = false;
      res.list_size = save_list.size();
    }
  }
  return true;
}


// //获取到达目标的状态
// void Path_record_and_track::Movebase_result_callback(const move_base_msgs::MoveBaseActionResult &msg)
// {
//   if(msg.status.status == 3) arrive = true;
// }


//导航取消函数
void Path_record_and_track::Move_base_cancel()
{
  actionlib_msgs::GoalID cancel_goal;
  movebase_cancel_pub.publish(cancel_goal);
}


//发布导航目标点信息
void Path_record_and_track::Set_goal(std::string frame,double x,double y,double z,double w)
{
  geometry_msgs::PoseStamped goal;
  //设置frame
  goal.header.frame_id= frame;
  //设置时刻
  goal.header.stamp=ros::Time::now();
  goal.pose.position.x= x;
  goal.pose.position.y= y;
  goal.pose.position.z= 0;
  goal.pose.orientation.z= z;
  goal.pose.orientation.w= w;
  goal_pub.publish(goal);
  ros::spinOnce();
}


// 服务端进程发布
void Path_record_and_track::tracker_start_action_feedback_publish(s16 step)
{
  tracker_ac_feed.step = step;
  tracker_as_ -> publishFeedback(tracker_ac_feed);
}


// 服务端结果发布
void Path_record_and_track::tracker_start_action_result_publish(s16 result, s16 error, s16 target_id)
{
  if (tracker_as_ -> isActive())
  {
    tracker_ac_result.result = result;
    tracker_ac_result.error = error;
    tracker_ac_result.target_id = target_id;
  }
}


// 服务端任务执行
bool Path_record_and_track::tracker_start_actioncb(const path_record_and_track::action1GoalConstPtr &goal)
{
  if(goal -> mode)
  {
    double x_list, y_list, z_list, w_list;
    double r_now, r_last;
    u8 id; u16 delay_list;
    Tf_sub("map", "base_footprint");
    Read_target_pose();

    //搜索最近点
    for(int i = 0; i < load_list.size(); i++)
    {
      x_list = load_list[i].x;
      y_list = load_list[i].y;
      r_now = sqrt(pow((x_list - x), 2) + pow((y_list - y), 2));
      if(r_now > r_last && r_last > 0) 
      {
        id = i;
        break;
      }
      r_last = r_now;
    }

    ros::Rate loop_rate(10);
    while(ros::ok())
    {
      ros::spinOnce();
      loop_rate.sleep();

      if(id > (goal -> target_id)) break;
      Tf_sub("map", "base_footprint");
      for (int j = id; j <= (goal -> target_id); j++)
      {
        x_list = load_list[j].x;
        y_list = load_list[j].y;
        z_list = load_list[j].z;
        w_list = load_list[j].w;
        delay_list = load_list[j].delay;
        r_now = sqrt(pow((x_list - x), 2) + pow((y_list - y), 2));
        if(r_now > threshold)
        {
          id = j;
          break;
        }
      }
      
      if (delay_list)
      {
        Set_goal("map", x_list, y_list, z_list, w_list);
        arrive = false;
        while (!arrive)
        {
          ros::spinOnce();
          loop_rate.sleep();

          Tf_sub("map", "base_footprint");
          r_now = sqrt(pow((x_list - x), 2) + pow((y_list - y), 2));
          if(r_now < 0.1) break;
          if (tracker_as_->isPreemptRequested())
          {
            tracker_start_action_result_publish(0, 0, id);
            return 0;
          }
        }
        sleep(delay_list);
        arrive = true;
      }
      else
      {
        Set_goal("map", x_list, y_list, z_list, w_list);
        tracker_start_action_feedback_publish(id);
      }
      
      if (tracker_as_->isPreemptRequested())
      {
        tracker_start_action_result_publish(0, 0, id);
        return 0;
      }
    }
    
    tracker_start_action_result_publish(1, 0, goal -> target_id);
    return 0;
  }
}


int main(int argc, char *argv[])
{
  ros::init(argc, argv, "path_record_and_track");
  Path_record_and_track path_control;
  ros::spin();
  return 0;
}
