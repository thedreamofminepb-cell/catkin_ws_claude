#include "ar_pose_tf.h"

Ar_pose_tf::Ar_pose_tf()
{
    ros::NodeHandle nh_private("~");
    nh_private.param<std::string>("camera_frame", this->camera_frame, "usb_cam");

    this -> ar_sub = n.subscribe("/ar_pose_marker", 100, &Ar_pose_tf::Ar_callback, this);//接收二维码话题
    this -> state_pub = n.advertise<std_msgs::Int8>("ar_state", 1);
    this -> odom_pub = n.advertise<nav_msgs::Odometry>("ar_odom", 50);

    this -> set_id_service = n.advertiseService("set_target_id",  &Ar_pose_tf::Ar_set_id_service, this);
}


//接收二维码位姿回调
void Ar_pose_tf::Ar_callback(const ar_track_alvar_msgs::AlvarMarkers::ConstPtr & ar_msg)
{  
    ar_pose_list.clear();
    ar_pose_list.resize(ar_msg -> markers.size());
    if(ar_msg -> markers.size() > 0)
    {
        for(int n = 0; n < ar_msg -> markers.size(); n++)
        {
            ar_pose_list[n] = ar_msg -> markers[n];
        }
        //按照x值重新排序
        for(int i = 0; i < ar_msg -> markers.size() - 1; ++i)
        { 
            bool no_sort = true;
            for(int j = 0; j < ar_msg -> markers.size() - i - 1; ++j)
            {
                if(ar_pose_list[j].pose.pose.position.x > ar_pose_list[j+1].pose.pose.position.x)
                {
                    ar_track_alvar_msgs::AlvarMarker t = ar_pose_list[j];
                    ar_pose_list[j] = ar_pose_list[j+1];
                    ar_pose_list[j+1] = t;
                    no_sort = false;
                }
            }
            if(no_sort) break;
        }
        Ar_find_id(target_id); //搜索目标id
    }
    else 
    {
        Ar_stare_pub(-1); //发布状态
        std::cout << "Find nothing" << std::endl;
    }
}


//搜索目标id
void Ar_pose_tf::Ar_find_id(u16 target)
{
    find_id = false; id_correct = false;
    u16 id = 0;
    //采集到多个二维码
    if(ar_pose_list.size() > 1)
    {
        //搜索目标id
        for(int i = 0; i < ar_pose_list.size(); i++)
        {
            for(int j = i+1; j < ar_pose_list.size(); j++)
            {
                id = ar_pose_list[i].id*10 + ar_pose_list[j].id;
                // std::cout << "id:" << id << std::endl;
                if(id == target)
                {
                    first_pose = ar_pose_list[i].pose;
                    second_pose = ar_pose_list[j].pose;
                    find_id = true;
                    id_correct = true;
                }
            }
        }
        find_id = true;
    }
    //采集到单个或没有二维码
    if(ar_pose_list.size() < 2)
    {
        find_id = false;
        id_correct = false;
        first_pose = clear_pose;
        second_pose = clear_pose;
    }
    //汇报搜索结果
    if(id_correct)
    {
        Ar_tf_pub(); //发布tf
        Ar_stare_pub(id); //发布状态
        // Ar_odom_pub(); //发布视觉里程
        std::cout << target << std::endl;
    }
    else
    {
        Ar_stare_pub(-2); //发布状态
        std::cout << "Cannot find the target ID" << std::endl;
    }
}


//接受目标id服务处理
bool Ar_pose_tf::Ar_set_id_service(ar_pose_tracker::set_target_id::Request &req, ar_pose_tracker::set_target_id::Response &res)
{
    target_id = req.id;
    return true;
}


//发布tf
void Ar_pose_tf::Ar_tf_pub()
{
    tf::Transform transform;
    static tf::TransformBroadcaster base2ar;
    double x = (first_pose.pose.position.x+second_pose.pose.position.x) / 2;
    double z = (first_pose.pose.position.z+second_pose.pose.position.z) / 2;
    double th = std::atan((second_pose.pose.position.z-first_pose.pose.position.z) / (second_pose.pose.position.x-first_pose.pose.position.x));
    // std::cout << "x:" << x << "z:" << z << "th:" << th << std::endl;
    transform.setOrigin( tf::Vector3(x, 0, z));
    tf::Quaternion q;
    q.setRPY(0, th, 0);
    transform.setRotation(q);
    base2ar.sendTransform(tf::StampedTransform(transform, ros::Time::now(), camera_frame, "ar_frame"));
}


//发布搜索目标二维码状态
void Ar_pose_tf::Ar_stare_pub(u16 id)
{
    std_msgs::Int8 state;
    state.data = id;
    state_pub.publish(state);
}


//发布视觉里程
void Ar_pose_tf::Ar_odom_pub()
{
    double x = (first_pose.pose.position.x+second_pose.pose.position.x) / 2;
    double y = (first_pose.pose.position.z+second_pose.pose.position.z) / 2;
    double th = std::atan((second_pose.pose.position.z-first_pose.pose.position.z) / (second_pose.pose.position.x-first_pose.pose.position.x));
    current_time = ros::Time::now();
    if(first_flag == true)
    {
        first_flag = false;
        last_time = current_time;
    }
    double dt = (current_time - last_time).toSec();

    geometry_msgs::Quaternion odom_quat = tf::createQuaternionMsgFromYaw(th);
    odom.header.stamp = ros::Time::now();;
    odom.header.frame_id = "ar_odom";
    odom.pose.pose.position.x = x;
    odom.pose.pose.position.y = y;
    odom.pose.pose.position.z = 0.0;
    odom.pose.pose.orientation = odom_quat;
    odom.twist.twist.linear.x = (x - last_x) / dt;
    odom.twist.twist.linear.y = (y - last_y) / dt;
    odom.twist.twist.angular.z = (th - last_th) / dt;

    if((x - last_x) / dt == 0)
    {
        memcpy(&odom.pose.covariance, odom_pose_covariance2, sizeof(odom_pose_covariance2));
        memcpy(&odom.twist.covariance, odom_twist_covariance2, sizeof(odom_twist_covariance2));
    }
    else
    {
        memcpy(&odom.pose.covariance, odom_pose_covariance, sizeof(odom_pose_covariance));
        memcpy(&odom.twist.covariance, odom_twist_covariance, sizeof(odom_twist_covariance));
    }

    odom_pub.publish(odom);
    last_time = current_time;
    last_x = x; last_y = y; last_th = th;
}


int main(int argc, char** argv)
{
	ros::init(argc, argv, "ar_pose_tf");

	Ar_pose_tf ar_pose_tf; 
	ros::spin();
	return 0;
}