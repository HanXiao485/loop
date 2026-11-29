#include <ros/ros.h>
#include <mavros_msgs/WaypointList.h>
#include "mavros_msgs/Waypoint.h"
#include <vector>
#include <map>
#include <XmlRpcValue.h>
#include "std_msgs/Int8.h"

ros::Subscriber sub_enter_window;
ros::Publisher waypoint_pub;
mavros_msgs::WaypointList waypoint_list;

void enter_window_cb(const std_msgs::Int8::ConstPtr& msg)
{
    if (msg->data == 1)
    {
        // 发布消息
        waypoint_pub.publish(waypoint_list);
        ROS_INFO_STREAM("pub " << waypoint_list.waypoints.size() << " waypoints");
        std::cout << "---------------------------------------------" << std::endl;
    }
}
int main(int argc, char** argv)
{
    ros::init(argc, argv, "waypoint_yaml");
    ros::NodeHandle nh("~");  // 使用私有命名空间

    std::string param_namespace;
    if (!nh.getParam("param_namespace", param_namespace))
    {
        ROS_ERROR_STREAM("未获取到参数命名空间");
        return 1;
    }

    ros::NodeHandle nh_namespace(param_namespace);  // 使用从参数服务器获取的命名空间

    // 创建发布者，发布到mavros的waypoints话题
    waypoint_pub = nh.advertise<mavros_msgs::WaypointList>("/pub_waypoints", 10);
    sub_enter_window = nh.subscribe("/enter_window", 10, &enter_window_cb);

    // 用于存储航点信息的向量
    std::vector<std::map<std::string, double>> waypoints_data;

    // 从参数服务器获取 waypoints 列表
    XmlRpc::XmlRpcValue waypoints_param;
    if (!nh_namespace.getParam("waypoints", waypoints_param))
    {
        ROS_ERROR_STREAM("未在参数服务器找到 waypoints 参数");
        return 1;
    }

    if (waypoints_param.getType() != XmlRpc::XmlRpcValue::TypeArray)
    {
        ROS_ERROR_STREAM("waypoints 参数不是列表类型");
        return 1;
    }

    for (int i = 0; i < waypoints_param.size(); ++i)
    {
        if (waypoints_param[i].getType() != XmlRpc::XmlRpcValue::TypeStruct)
        {
            ROS_ERROR_STREAM("waypoints 列表中的元素不是字典类型");
            continue;
        }
        std::map<std::string, double> waypoint_map;
        for (auto it = waypoints_param[i].begin(); it != waypoints_param[i].end(); ++it)
        {
            if (it->second.getType() == XmlRpc::XmlRpcValue::TypeDouble)
            {
                waypoint_map[it->first] = static_cast<double>(it->second);
            }
            else if (it->second.getType() == XmlRpc::XmlRpcValue::TypeInt)
            {
                waypoint_map[it->first] = static_cast<double>(static_cast<int>(it->second));
            }
        }
        waypoints_data.push_back(waypoint_map);
    }

    // 遍历 waypoints 列表参数
    for (const auto& waypoint_map : waypoints_data)
    {
        mavros_msgs::Waypoint wp;
        // wp.frame = mavros_msgs::Waypoint::FRAME_LOCAL_NED;  // 本地坐标系
        // wp.command = mavros_msgs::Waypoint::CMD_NAV_WAYPOINT;
        wp.command = 10000;
        wp.is_current = false;
        wp.autocontinue = false;

        // 从字典中获取航点的各个参数
        auto frame_it = waypoint_map.find("frame");
        if (frame_it != waypoint_map.end())
        {
            wp.frame = frame_it->second;
        }
        else
        {
            ROS_WARN_STREAM("航点缺少 frame 参数");
        }
        auto param1_it = waypoint_map.find("param1");
        if (param1_it != waypoint_map.end())
        {
            wp.param1 = param1_it->second;
        }
        else
        {
            ROS_WARN_STREAM("航点缺少 param1 参数");
        }
        auto param2_it = waypoint_map.find("param2");
        if (param2_it != waypoint_map.end())
        {
            wp.param2 = param2_it->second;
        }
        else
        {
            ROS_WARN_STREAM("航点缺少 param2 参数");
        }
        auto param3_it = waypoint_map.find("param3");
        if (param3_it != waypoint_map.end())
        {
            wp.param3 = param3_it->second;
        }
        else
        {
            ROS_WARN_STREAM("航点缺少 param3 参数");
        }
        auto param4_it = waypoint_map.find("param4");
        if (param4_it != waypoint_map.end())
        {
            wp.param4 = param4_it->second;
        }
        else
        {
            ROS_WARN_STREAM("航点缺少 param4 参数");
        }
        auto x_lat_it = waypoint_map.find("x_lat");
        if (x_lat_it != waypoint_map.end())
        {
            wp.x_lat = x_lat_it->second;
        }
        else
        {
            ROS_WARN_STREAM("航点缺少 x_lat 参数");
        }
        auto y_long_it = waypoint_map.find("y_long");
        if (y_long_it != waypoint_map.end())
        {
            wp.y_long = y_long_it->second;
        }
        else
        {
            ROS_WARN_STREAM("航点缺少 y_long 参数");
        }
        auto z_alt_it = waypoint_map.find("z_alt");
        if (z_alt_it != waypoint_map.end())
        {
            wp.z_alt = z_alt_it->second;
        }
        else
        {
            ROS_WARN_STREAM("航点缺少 z_alt 参数");
        }

        waypoint_list.waypoints.push_back(wp);
    }

    ros::spin();
    return 0;
}