#include "nav_msgs/Odometry.h"
#include "ros/init.h"
#include <ros/ros.h>
#include <nav_msgs/OccupancyGrid.h>
#include <geometry_msgs/PoseStamped.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <iostream>
#include <cmath>
#include <vector>
#include <algorithm>

ros::Subscriber base_link_map_sub;
ros::Publisher waypoint_map_pub;
ros::Subscriber odom_sub;

nav_msgs::Odometry current_odom;

// 定义避障检测区域参数
struct ObstacleCheckArea
{
    double length;         // 检测区域长度（前方距离）
    double width;          // 检测区域宽度
    double safety_margin;  // 安全边界

    ObstacleCheckArea(double l = 0.8, double w = 0.5, double margin = 0.1)
        : length(l), width(w), safety_margin(margin)
    {
    }
};

double getYaw(const geometry_msgs::PoseStamped& pose)
{
    // 从四元数姿态中提取当前偏航角
    tf2::Quaternion q(pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z,
                      pose.pose.orientation.w);
    tf2::Matrix3x3 m(q);
    double roll, pitch, yaw;
    m.getRPY(roll, pitch, yaw);
    return yaw;
}

// 在机体坐标系中检查避障区域
bool checkObstacleInBodyFrame(const nav_msgs::OccupancyGrid& grid_map,
                              const ObstacleCheckArea& check_area = ObstacleCheckArea(),
                              int occupancy_threshold = 50)
{
    // 获取地图参数
    double resolution = grid_map.info.resolution;
    int width = grid_map.info.width;
    int height = grid_map.info.height;

    // 计算检测区域在机体坐标系中的边界
    // 机体坐标系：x向前，y向左，z向上
    double min_x = 0;  // 从机体中心开始
    double max_x = check_area.length;
    double min_y = -check_area.width / 2;
    double max_y = check_area.width / 2;

    // 考虑安全边界
    min_x -= check_area.safety_margin;
    max_x += check_area.safety_margin;
    min_y -= check_area.safety_margin;
    max_y += check_area.safety_margin;

    // 将机体坐标系下的检测区域转换到栅格地图坐标系
    // 假设栅格地图原点在机体中心，x向前，y向左
    int start_x = static_cast<int>((min_x + width * resolution / 2) / resolution);
    int start_y = static_cast<int>((min_y + height * resolution / 2) / resolution);
    int end_x = static_cast<int>((max_x + width * resolution / 2) / resolution);
    int end_y = static_cast<int>((max_y + height * resolution / 2) / resolution);

    // 确保索引在有效范围内
    start_x = std::max(0, std::min(width - 1, start_x));
    start_y = std::max(0, std::min(height - 1, start_y));
    end_x = std::max(0, std::min(width - 1, end_x));
    end_y = std::max(0, std::min(height - 1, end_y));

    // 确保start小于end
    if (start_x > end_x)
        std::swap(start_x, end_x);
    if (start_y > end_y)
        std::swap(start_y, end_y);

    std::cout << "检测区域机体坐标系边界: x[" << min_x << ", " << max_x << "], y[" << min_y << ", "
              << max_y << "]" << std::endl;
    std::cout << "检测区域栅格索引: x[" << start_x << ", " << end_x << "], y[" << start_y << ", "
              << end_y << "]" << std::endl;

    // 检查区域内的每个栅格
    for (int x = start_x; x <= end_x; ++x)
    {
        for (int y = start_y; y <= end_y; ++y)
        {
            int index = y * width + x;
            if (index >= 0 && index < static_cast<int>(grid_map.data.size()))
            {
                // 如果栅格被占据（值大于阈值），则认为有障碍物
                if (grid_map.data[index] > occupancy_threshold)
                {
                    std::cout << "在位置(" << x << ", " << y
                              << ")发现障碍物，占据值: " << static_cast<int>(grid_map.data[index])
                              << std::endl;
                    return true;
                }
            }
        }
    }
    return false;
}

// 栅格地图旋转函数
nav_msgs::OccupancyGrid rotateGridMap(const nav_msgs::OccupancyGrid& input_map,
                                      double rotation_angle)
{
    nav_msgs::OccupancyGrid output_map = input_map;

    // 获取地图参数
    double resolution = input_map.info.resolution;
    int width = input_map.info.width;
    int height = input_map.info.height;

    // 计算地图中心点（像素坐标）
    double center_x = width / 2.0;
    double center_y = height / 2.0;

    // 计算旋转角度的正弦和余弦值
    double cos_angle = std::cos(rotation_angle);
    double sin_angle = std::sin(rotation_angle);

    // 创建临时存储旋转后数据的向量
    std::vector<int8_t> rotated_data(width * height, -1);  // 初始化为未知值

    // 对每个输出像素进行反向映射和插值[1,3](@ref)
    for (int y = 0; y < height; ++y)
    {
        for (int x = 0; x < width; ++x)
        {
            // 将像素坐标转换到以中心为原点的坐标系
            double dx = x - center_x;
            double dy = y - center_y;

            // 应用逆旋转变换，找到在原始地图中对应的位置[5](@ref)
            double src_x = center_x + dx * cos_angle + dy * sin_angle;
            double src_y = center_y - dx * sin_angle + dy * cos_angle;

            // 计算最近的四个源像素位置（双线性插值）
            int x1 = static_cast<int>(std::floor(src_x));
            int y1 = static_cast<int>(std::floor(src_y));
            int x2 = x1 + 1;
            int y2 = y1 + 1;

            // 边界检查
            if (x1 < 0 || x2 >= width || y1 < 0 || y2 >= height)
            {
                rotated_data[y * width + x] = -1;  // 边界外设为未知
                continue;
            }

            // 计算插值权重[1](@ref)
            double wx2 = src_x - x1;
            double wx1 = 1.0 - wx2;
            double wy2 = src_y - y1;
            double wy1 = 1.0 - wy2;

            // 双线性插值计算目标像素值[3](@ref)
            double interpolated_value = 0.0;
            double total_weight = 0.0;
            int valid_count = 0;

            // 四个相邻像素的插值
            auto get_pixel_value = [&](int px, int py) -> double
            {
                if (px >= 0 && px < width && py >= 0 && py < height)
                {
                    int index = py * width + px;
                    if (input_map.data[index] >= 0)
                    {  // 只处理有效数据
                        return static_cast<double>(input_map.data[index]);
                    }
                }
                return -1.0;
            };

            double p11 = get_pixel_value(x1, y1);
            double p12 = get_pixel_value(x1, y2);
            double p21 = get_pixel_value(x2, y1);
            double p22 = get_pixel_value(x2, y2);

            // 进行加权平均
            if (p11 >= 0)
            {
                interpolated_value += p11 * wx1 * wy1;
                total_weight += wx1 * wy1;
                valid_count++;
            }
            if (p12 >= 0)
            {
                interpolated_value += p12 * wx1 * wy2;
                total_weight += wx1 * wy2;
                valid_count++;
            }
            if (p21 >= 0)
            {
                interpolated_value += p21 * wx2 * wy1;
                total_weight += wx2 * wy1;
                valid_count++;
            }
            if (p22 >= 0)
            {
                interpolated_value += p22 * wx2 * wy2;
                total_weight += wx2 * wy2;
                valid_count++;
            }

            if (valid_count > 0 && total_weight > 0)
            {
                interpolated_value /= total_weight;
                rotated_data[y * width + x] = static_cast<int8_t>(std::round(interpolated_value));
            }
            else
            {
                rotated_data[y * width + x] = -1;  // 无有效数据
            }
        }
    }

    output_map.data = rotated_data;
    return output_map;
}

// 基于机体坐标系栅格地图的障碍物检测函数
bool checkObstacleOnPathBodyFrame(const geometry_msgs::PoseStamped& current_pose,
                                  const geometry_msgs::PoseStamped& next_waypoint,
                                  const nav_msgs::OccupancyGrid& grid_map,
                                  const double& angle_threshold,
                                  const ObstacleCheckArea& check_area = ObstacleCheckArea())
{
    // 1. 计算到下一个航点的距离和方向（世界坐标系）
    double dx = next_waypoint.pose.position.x - current_pose.pose.position.x;
    double dy = next_waypoint.pose.position.y - current_pose.pose.position.y;
    double distance_to_wp = std::hypot(dx, dy);

    // 2. 计算航线方向角（世界坐标系）
    double path_angle_global = std::atan2(dy, dx);

    // 3. 获取当前机体航向角
    double current_heading = getYaw(current_pose);

    // 4. 计算航线方向相对于机体坐标系的角度
    double relative_path_angle = current_heading - path_angle_global;

    // 归一化到[-π, π]范围
    relative_path_angle = std::fmod(relative_path_angle, 2 * M_PI);
    if (relative_path_angle > M_PI)
        relative_path_angle -= 2 * M_PI;
    if (relative_path_angle < -M_PI)
        relative_path_angle += 2 * M_PI;

    std::cout << "全局航线角度: " << path_angle_global * 180.0 / M_PI << "°" << std::endl;
    std::cout << "机体航向: " << current_heading * 180.0 / M_PI << "°" << std::endl;
    std::cout << "相对航线角度: " << relative_path_angle * 180.0 / M_PI << "°" << std::endl;
    std::cout << "到航点距离: " << distance_to_wp << "米" << std::endl;
    // check_area.length = std::min(check_area.length, distance_to_wp);

    // 5. 如果角度差超过阈值，旋转栅格地图
    nav_msgs::OccupancyGrid rotated_map = grid_map;
    double angle_threshold_rad = angle_threshold * M_PI / 180.0;  // 转换为弧度

    if (std::abs(relative_path_angle) > angle_threshold_rad)
    {
        std::cout << "进行栅格地图旋转: " << relative_path_angle * 180.0 / M_PI << "°" << std::endl;
        rotated_map = rotateGridMap(grid_map, relative_path_angle);
    }
    else
    {
        std::cout << "角度差较小，跳过地图旋转" << std::endl;
    }
    // 发布旋转后的地图用于调试
    waypoint_map_pub.publish(rotated_map);
    ObstacleCheckArea check_area_update(std::min(check_area.length, distance_to_wp),
                                        check_area.width, check_area.safety_margin);
    // 6. 在旋转后的地图中进行避障检测
    bool has_obstacle = checkObstacleInBodyFrame(rotated_map, check_area_update);

    std::cout << "障碍物检测结果: " << (has_obstacle ? "存在障碍物" : "安全") << std::endl;

    return has_obstacle;
}

// 定义检测区域（符合您的要求：长0.8米，宽0.5米）
ObstacleCheckArea check_area(0.8, 0.6, 0.0);

void mapCallback(const nav_msgs::OccupancyGrid::ConstPtr& msg)
{
    // 示例数据
    geometry_msgs::PoseStamped next_waypoint;
    next_waypoint.pose.position.x = 10.0;  // 修改为前方航点
    next_waypoint.pose.position.y = 0.0;

    geometry_msgs::PoseStamped current_pose;
    current_pose.pose.position.x = current_odom.pose.pose.position.x;
    current_pose.pose.position.y = current_odom.pose.pose.position.y;
    current_pose.pose.orientation = current_odom.pose.pose.orientation;
    double angle_threshold = 1.0;  // 5度阈值

    nav_msgs::OccupancyGrid grid_map = *msg;
    // 检查障碍物
    if (checkObstacleOnPathBodyFrame(current_pose, next_waypoint, grid_map, angle_threshold,
                                     check_area))
    {
        std::cout << "检测到障碍物！执行避障动作" << std::endl;
    }
    else
    {
        std::cout << "航线安全，继续飞行" << std::endl;
    }
}

void odomCallback(const nav_msgs::Odometry::ConstPtr& msg)
{
    current_odom = *msg;
}

// 主函数示例
int main(int argc, char** argv)
{
    ros::init(argc, argv, "map_test");
    ros::NodeHandle nh("~");
    base_link_map_sub = nh.subscribe("/map_obstacle", 10, mapCallback);
    odom_sub = nh.subscribe("/Odometry", 10, odomCallback);
    waypoint_map_pub = nh.advertise<nav_msgs::OccupancyGrid>("/map_waypoint", 10);
    ros::spin();
    return 0;
}