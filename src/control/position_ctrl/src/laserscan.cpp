#include "geometry_msgs/PointStamped.h"
#include <cmath>
#include <vector>
#include <algorithm>
#include <iostream>
#include <sensor_msgs/LaserScan.h>
#include <geometry_msgs/PoseStamped.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

// 定义点结构体（假设使用局部坐标系，单位：米）
struct Point
{
    double x;
    double y;
};

double getYaw(geometry_msgs::PoseStamped pose_data)
{
    // 从四元数姿态中提取当前偏航角
    tf2::Quaternion q(pose_data.pose.orientation.x, pose_data.pose.orientation.y,
                      pose_data.pose.orientation.z, pose_data.pose.orientation.w);
    tf2::Matrix3x3 m(q);
    double roll, pitch, yaw;
    m.getRPY(roll, pitch, yaw);
    return yaw;
}

// 将角度归一化到[0, 2π)范围内
double normalizeAngle(double angle)
{
    angle = std::fmod(angle, 2 * M_PI);
    if (angle < 0)
    {
        angle += 2 * M_PI;
    }
    return angle;
}

// 计算激光雷达索引（考虑角度循环）
int calculateLidarIndex(double angle, const sensor_msgs::LaserScan& lidar_scan)
{
    // 归一化角度到[0, 2π)
    angle = normalizeAngle(angle);

    // 计算相对于扫描起始角度的索引
    double index_float = (angle - lidar_scan.angle_min) / lidar_scan.angle_increment;

    // 处理角度循环（当角度超出扫描范围时）
    int num_points = lidar_scan.ranges.size();
    int index = static_cast<int>(std::round(index_float)) % num_points;

    // 确保索引在有效范围内
    if (index < 0)
        index += num_points;
    index %= num_points;

    return index;
}

// 障碍物检测函数
bool checkObstacleOnPath(const geometry_msgs::PoseStamped current_pose,   //飞机当前位置
                         const geometry_msgs::PoseStamped next_waypoint,  // 下一个航点位置
                         const sensor_msgs::LaserScan& lidar_scan,        // 激光雷达数据
                         double CHECK_RANGE_DEG = 15.0,                   // 检查范围±度数
                         double collision_threshold = 0.8                 // 碰撞阈值（米）
)
{
    double current_heading = getYaw(current_pose) * 180.0 / M_PI;  // 转换为度数
    std::cout << "当前航向角：" << current_heading << std::endl;
    // 1. 计算航线方向向量
    double dx = next_waypoint.pose.position.x - current_pose.pose.position.x;
    double dy = next_waypoint.pose.position.y - current_pose.pose.position.y;
    double distance_to_wp = std::hypot(dx, dy);  // 计算当前位置到航点的距离

    // 2. 计算航线方向角（0-360度）
    double path_angle = std::atan2(dy, dx) * 180.0 / M_PI;
    if (path_angle < 0)
        path_angle += 360.0;

    std::cout << "航线方向角：" << path_angle << std::endl;
    // 3. 计算相对于飞机航向的角度差
    double angle_diff = path_angle - current_heading;
    // 归一化到[-180, 180]范围
    angle_diff = std::fmod(angle_diff + 180.0, 360.0);
    if (angle_diff < 0)
        angle_diff += 360.0;
    angle_diff -= 180.0;

    std::cout << "相对于飞机航向的角度差：" << angle_diff << std::endl;
    // 4. 计算对应的激光雷达角度（弧度）
    double relative_angle = angle_diff;                // 转换为0-360范围
    double angle_rad = relative_angle * M_PI / 180.0;  // 转换为弧度
    std::cout << "偏转角度" << angle_rad << std::endl;

    // 5. 计算中心索引（考虑角度循环）
    int center_index = calculateLidarIndex(angle_rad, lidar_scan);
    std::cout << "中心索引：" << center_index << std::endl;

    // 6. 检查航线前方扇形区域（±15度）
    const double CHECK_RANGE_RAD = CHECK_RANGE_DEG * M_PI / 180.0;  // 转换为弧度

    // 计算起始和结束角度
    double start_angle = normalizeAngle(angle_rad - CHECK_RANGE_RAD);
    double end_angle = normalizeAngle(angle_rad + CHECK_RANGE_RAD);

    // 计算起始和结束索引（考虑角度循环）
    int min_index = calculateLidarIndex(start_angle, lidar_scan);
    int max_index = calculateLidarIndex(end_angle, lidar_scan);

    std::cout << "检查索引范围：" << min_index << " to " << max_index << std::endl;

    int num_points = lidar_scan.ranges.size();
    double min_distance = std::numeric_limits<double>::max();

    // 处理索引范围（考虑循环）
    if (min_index <= max_index)
    {
        // 正常范围，不跨越0点
        for (int idx = min_index; idx <= max_index; ++idx)
        {
            // 忽略无效数据
            if (std::isnan(lidar_scan.ranges[idx]) || std::isinf(lidar_scan.ranges[idx]))
                continue;
            if (lidar_scan.ranges[idx] < lidar_scan.range_min ||
                lidar_scan.ranges[idx] > lidar_scan.range_max)
                continue;

            min_distance = std::min(min_distance, static_cast<double>(lidar_scan.ranges[idx]));
        }
    }
    else
    {
        // 跨越0点（例如，min_index=350, max_index=10）
        // 第一部分：从min_index到结尾
        for (int idx = min_index; idx < num_points; ++idx)
        {
            if (std::isnan(lidar_scan.ranges[idx]) || std::isinf(lidar_scan.ranges[idx]))
                continue;
            if (lidar_scan.ranges[idx] < lidar_scan.range_min ||
                lidar_scan.ranges[idx] > lidar_scan.range_max)
                continue;

            min_distance = std::min(min_distance, static_cast<double>(lidar_scan.ranges[idx]));
        }

        // 第二部分：从0到max_index
        for (int idx = 0; idx <= max_index; ++idx)
        {
            if (std::isnan(lidar_scan.ranges[idx]) || std::isinf(lidar_scan.ranges[idx]))
                continue;
            if (lidar_scan.ranges[idx] < lidar_scan.range_min ||
                lidar_scan.ranges[idx] > lidar_scan.range_max)
                continue;

            min_distance = std::min(min_distance, static_cast<double>(lidar_scan.ranges[idx]));
        }
    }

    std::cout << "航线前方最小障碍物距离：" << min_distance << " 米" << std::endl;

    // 7. 检查是否低于安全阈值
    collision_threshold = std::min(collision_threshold, distance_to_wp);
    return min_distance < collision_threshold;
}

// 主控制循环示例
int main()
{
    // 示例数据
    double CHECK_RANGE_DEG = 5.0;  // 检查±5度
    geometry_msgs::PoseStamped next_waypoint;
    next_waypoint.pose.position.x = -10.6;
    next_waypoint.pose.position.y = 0.0;
    geometry_msgs::PoseStamped current_pose;
    current_pose.pose.position.x = 0;
    current_pose.pose.position.y = 0;
    current_pose.pose.position.z = 0.0;
    current_pose.pose.orientation.x = 0.0;
    current_pose.pose.orientation.y = 0.0;
    current_pose.pose.orientation.z = 0.0;
    current_pose.pose.orientation.w = 1.0;  // 无旋转

    // 创建模拟激光雷达数据
    sensor_msgs::LaserScan lidar_scan;
    lidar_scan.angle_min = -M_PI;                   // 起始角度（弧度）
    lidar_scan.angle_max = M_PI;                    // 结束角度（弧度）
    lidar_scan.angle_increment = 2 * M_PI / 360.0;  // 角度增量（弧度）
    lidar_scan.range_min = 0.1;                     // 最小测量距离
    lidar_scan.range_max = 30.0;                    // 最大测量距离

    // 初始化距离数据（360个值）
    lidar_scan.ranges.resize(360, 10.5);  // 默认10米安全距离

    // 在航线方向上设置一个障碍物（0.5米）
    // 计算航线方向：东北方向（45°），转换为弧度
    double obstacle_angle = 180.0 * M_PI / 180.0;
    int obstacle_index =
        static_cast<int>((obstacle_angle - lidar_scan.angle_min) / lidar_scan.angle_increment);
    lidar_scan.ranges[0] = 0.5;

    // 检查障碍物
    if (checkObstacleOnPath(current_pose, next_waypoint, lidar_scan, CHECK_RANGE_DEG))
    {
        // 触发悬停操作
        std::cout << "障碍物检测！执行悬停操作" << std::endl;
        // 这里添加悬停控制代码
    }
    else
    {
        std::cout << "航线安全，继续飞行" << std::endl;
    }

    return 0;
}