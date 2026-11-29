#include <iostream>
#include <cmath>
#include <vector>

struct Point3D
{
    double x, y, z;
    Point3D(double x = 0, double y = 0, double z = 0) : x(x), y(y), z(z) {}

    Point3D operator+(const Point3D& other) const
    {
        return Point3D(x + other.x, y + other.y, z + other.z);
    }

    Point3D operator-(const Point3D& other) const
    {
        return Point3D(x - other.x, y - other.y, z - other.z);
    }

    Point3D operator*(double scalar) const
    {
        return Point3D(x * scalar, y * scalar, z * scalar);
    }

    double length() const
    {
        return std::sqrt(x * x + y * y + z * z);
    }

    Point3D normalize() const
    {
        double len = length();
        if (len < 1e-10)
            return *this;
        return Point3D(x / len, y / len, z / len);
    }
};

class VelocityPlanner
{
private:
    Point3D start_point;
    Point3D start_current_point;
    Point3D end_point;
    double max_acceleration;
    double max_deceleration;
    double target_speed;
    double control_frequency;
    double control_period;

    // 预计算的路径参数
    double total_distance;
    Point3D path_direction;
    double acceleration_distance;
    double deceleration_distance;
    double cruise_distance;

public:
    VelocityPlanner(Point3D start,
                    Point3D start_current,
                    Point3D end,
                    double max_acc,
                    double max_dec,
                    double speed,
                    double frequency)
        : start_point(start)
        , start_current_point(start_current)
        , end_point(end)
        , max_acceleration(max_acc)
        , max_deceleration(max_dec)
        , target_speed(speed)
        , control_frequency(frequency)
    {
        control_period = 1.0 / frequency;

        // 计算路径方向向量和总距离
        Point3D path_vector = end_point - start_point;
        total_distance = path_vector.length();
        path_direction = path_vector.normalize();

        // 计算加速段、减速段和巡航段的距离
        calculatePathSegments();

        std::cout << "Path planning parameters:total distance=" << total_distance
                  << ", acceleration segment=" << acceleration_distance
                  << ", cruise segment=" << cruise_distance
                  << ", deceleration segment=" << deceleration_distance << std::endl;
    }

    /**
     * @brief 计算经过速度规划后的目标位置
     * @param current_position 当前位置
     * @param desired_target 期望的目标位置（未限制的）
     * @return 经过限制后的目标位置
     */
    Point3D calculateLimitedTarget(Point3D current_position, Point3D desired_target)
    {
        // 计算当前位置在路径上的投影
        Point3D to_current = current_position - start_point;
        double current_projection = dotProduct(to_current, path_direction);
        current_projection = std::max(0.0, std::min(current_projection, total_distance));

        // std::cout << "Current projection: " << current_projection << std::endl;

        // 计算当前位置对应的允许速度
        double allowed_speed = getAllowedSpeed(current_projection);
        // std::cout << "Allowed speed: " << allowed_speed << std::endl;

        // 计算期望的目标位置在路径上的投影
        Point3D to_desired = desired_target - start_point;
        double desired_projection = dotProduct(to_desired, path_direction);

        // 计算限制后的目标投影位置
        double limited_projection =
            calculateLimitedProjection(current_projection, desired_projection, allowed_speed);

        // 将投影位置转换回3D坐标
        return start_point + path_direction * limited_projection;
    }

    /**
     * @brief 计算当前位置的速度矢量
     * @param current_position 当前位置
     * @return 速度矢量
     */
    Point3D calculateVelocity(Point3D current_position)
    {
        Point3D velocity;

        // 计算当前位置在路径上的投影
        Point3D to_current = current_position - start_current_point;
        double current_projection = dotProduct(to_current, path_direction);
        current_projection = std::max(0.0, std::min(current_projection, total_distance));

        // 计算允许速度大小
        double allowed_speed = getAllowedSpeed(current_projection);

        // 速度矢量方向为路径方向
        velocity = path_direction * allowed_speed;

        return velocity;
    }

    /**
     * @brief 计算加速度矢量
     * @param current_position 当前位置
     * @return 加速度矢量
     */
    Point3D calculateAcceleration(Point3D current_position)
    {
        // 计算当前位置在路径上的投影
        Point3D to_current = current_position - start_point;
        double current_projection = dotProduct(to_current, path_direction);
        current_projection = std::max(0.0, std::min(current_projection, total_distance));
        Point3D acceleration(0, 0, 0);

        // 计算加速度方向（始终沿着路径方向）
        Point3D accel_direction = path_direction;

        if (current_projection <= acceleration_distance)
        {
            // 加速段
            acceleration = accel_direction * max_acceleration;
        }
        else if (current_projection <= acceleration_distance + cruise_distance)
        {
            // 巡航段，加速度为0（忽略微小调整）
            acceleration = Point3D(0, 0, 0);
        }
        else
        {
            // 减速段
            acceleration = accel_direction * (-max_deceleration);
        }

        return acceleration;
    }

private:
    /**
     * @brief 计算路径分段距离
     */
    void calculatePathSegments()
    {
        // 计算加速到目标速度所需的距离
        acceleration_distance = (target_speed * target_speed) / (2 * max_acceleration);

        // 计算从目标速度减速到0所需的距离
        deceleration_distance = (target_speed * target_speed) / (2 * max_deceleration);

        // 检查是否需要分段
        if (acceleration_distance + deceleration_distance > total_distance)
        {
            // 无法达到目标速度，需要重新计算
            double max_achievable_speed =
                std::sqrt((2 * max_acceleration * max_deceleration * total_distance) /
                          (max_acceleration + max_deceleration));

            acceleration_distance =
                (max_achievable_speed * max_achievable_speed) / (2 * max_acceleration);
            deceleration_distance = total_distance - acceleration_distance;
            cruise_distance = 0;
        }
        else
        {
            cruise_distance = total_distance - acceleration_distance - deceleration_distance;
        }
    }

    /**
     * @brief 计算指定位置对应的允许速度
     * @param position 在路径上的投影位置
     * @return 允许的速度
     */
    double getAllowedSpeed(double position)
    {
        if (position <= acceleration_distance)
        {
            // 加速段: v = sqrt(2 * a * s)
            return std::sqrt(2 * max_acceleration * position);
            // return std::sqrt(2 * max_acceleration * std::max(position, 1e-6));
        }
        else if (position <= acceleration_distance + cruise_distance)
        {
            // 巡航段: 保持目标速度
            return target_speed;
        }
        else
        {
            // 减速段: 计算到终点的剩余距离
            double remaining_distance = total_distance - position;
            return std::sqrt(2 * max_deceleration * remaining_distance);
        }
    }

    /**
     * @brief 计算限制后的投影位置
     */
    double
    calculateLimitedProjection(double current_pos, double desired_pos, double current_allowed_speed)
    {
        // 计算最大允许的移动距离（考虑加速度限制）
        double max_move_distance = current_allowed_speed * control_period +
                                   0.5 * max_acceleration * control_period * control_period;

        // 计算最小允许的移动距离（考虑减速度限制）
        double min_move_distance = current_allowed_speed * control_period -
                                   0.5 * max_deceleration * control_period * control_period;

        // 期望的移动距离
        double desired_move = desired_pos - current_pos;

        // 应用限制
        double limited_move;
        if (desired_move > 0)
        {
            limited_move = std::min(desired_move, max_move_distance);
        }
        else
        {
            limited_move = std::max(desired_move, -min_move_distance);
        }

        // 计算新的投影位置，确保在路径范围内
        double new_projection = current_pos + limited_move;
        return std::max(0.0, std::min(new_projection, total_distance));
    }

    /**
     * @brief 计算点积
     */
    double dotProduct(const Point3D& a, const Point3D& b)
    {
        return a.x * b.x + a.y * b.y + a.z * b.z;
    }
};