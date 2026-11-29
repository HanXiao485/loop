#include "position_ctrl/velocity_planner.hpp"

// 测试函数
void runTests()
{
    std::cout << "=== 速度规划器测试 ===" << std::endl;

    double max_acceleration = 5.0;    // 最大加速度 (m/s^2)
    double max_deceleration = 5.0;    // 最大减速度 (m/s^2)
    double target_speed = 1.0;        // 目标速度 (m/s)
    double control_frequency = 50.0;  // 控制频率50Hz
    double control_period = 1.0 / control_frequency;
    std::cout << "最大加速度: " << max_acceleration << " m/s^2" << std::endl;
    std::cout << "最大减速度: " << max_deceleration << " m/s^2" << std::endl;
    std::cout << "目标速度: " << target_speed << " m/s" << std::endl;
    std::cout << "控制频率: " << control_frequency << " Hz" << std::endl;
    std::cout << "控制周期: " << control_period << " 秒" << std::endl;
    // 测试用例1: 基本功能测试
    {
        std::cout << "\n测试1: 基本功能测试" << std::endl;
        Point3D start(0, 0, 0);
        Point3D end(10, 0, 0);
        VelocityPlanner planner(start, start, end, max_acceleration, max_deceleration, target_speed,
                                control_frequency);

        // 当前位置在起点附近
        Point3D current_pos(1, 0, 0);
        // 期望目标位置：当前位置 + 目标速度 * 时间
        Point3D desired_target = current_pos + Point3D(target_speed * control_period, 0, 0);

        Point3D limited_target = planner.calculateLimitedTarget(current_pos, desired_target);

        std::cout << "当前位置: (" << current_pos.x << ", " << current_pos.y << ", "
                  << current_pos.z << ")" << std::endl;
        std::cout << "期望目标: (" << desired_target.x << ", " << desired_target.y << ", "
                  << desired_target.z << ")" << std::endl;
        std::cout << "限制目标: (" << limited_target.x << ", " << limited_target.y << ", "
                  << limited_target.z << ")" << std::endl;
    }

    // 测试用例2: 随机方向测试
    {
        std::cout << "\n测试2: 随机方向测试" << std::endl;
        Point3D start(0, 0, 0);
        Point3D end(10, 5, 3);  // 斜线路径
        VelocityPlanner planner(start, start, end, max_acceleration, max_deceleration, target_speed,
                                control_frequency);

        // 随机当前位置
        Point3D current_pos(3, 1.5, 0.9);
        // 期望沿路径方向移动
        Point3D path_direction = (end - start).normalize();
        Point3D desired_target = current_pos + path_direction * (target_speed * control_period);

        Point3D limited_target = planner.calculateLimitedTarget(current_pos, desired_target);

        std::cout << "当前位置: (" << current_pos.x << ", " << current_pos.y << ", "
                  << current_pos.z << ")" << std::endl;
        std::cout << "期望目标: (" << desired_target.x << ", " << desired_target.y << ", "
                  << desired_target.z << ")" << std::endl;
        std::cout << "限制目标: (" << limited_target.x << ", " << limited_target.y << ", "
                  << limited_target.z << ")" << std::endl;

        // 验证目标位置是否在路径上
        Point3D to_target = limited_target - start;
        Point3D to_end = end - start;
        double projection =
            (to_target.x * to_end.x + to_target.y * to_end.y + to_target.z * to_end.z) /
            to_end.length();
        std::cout << "目标位置在路径上的投影: " << projection << "/" << to_end.length()
                  << std::endl;
    }

    // 测试用例3: 接近终点时的减速测试
    {
        std::cout << "\n测试3: 接近终点减速测试" << std::endl;
        Point3D start(0, 0, 0);
        Point3D end(10, 0, 0);
        VelocityPlanner planner(start, start, end, max_acceleration, max_deceleration, target_speed,
                                control_frequency);

        // 当前位置接近终点
        Point3D current_pos(9.5, 0, 0);
        Point3D desired_target = current_pos + Point3D(target_speed * control_period, 0, 0);

        Point3D limited_target = planner.calculateLimitedTarget(current_pos, desired_target);

        std::cout << "当前位置: (" << current_pos.x << ", " << current_pos.y << ", "
                  << current_pos.z << ")" << std::endl;
        std::cout << "期望目标: (" << desired_target.x << ", " << desired_target.y << ", "
                  << desired_target.z << ")" << std::endl;
        std::cout << "限制目标: (" << limited_target.x << ", " << limited_target.y << ", "
                  << limited_target.z << ")" << std::endl;
        std::cout << "移动距离: " << (limited_target - current_pos).length() << std::endl;
    }

    // 测试用例4: 完整路径模拟
    {
        std::cout << "\n测试4: 完整路径模拟" << std::endl;
        Point3D start(0, 0, 0);
        Point3D end(10, 0, 0);
        VelocityPlanner planner(start, start, end, max_acceleration, max_deceleration, target_speed,
                                control_frequency);

        Point3D current_pos = start;
        std::cout << "时间\t位置\t速度" << std::endl;

        for (int i = 0; i < 1000; ++i)
        {
            // 期望目标：沿路径以最大速度移动
            Point3D desired_target = current_pos + Point3D(target_speed * control_period, 0, 0);
            Point3D limited_target = planner.calculateLimitedTarget(current_pos, desired_target);

            // 计算当前速度
            double speed = (limited_target - current_pos).length() / control_period;

            if (i % 10 == 0)
            {
                std::cout << i * control_period << "s\t" << current_pos.x << "\t" << speed << "m/s"
                          << std::endl;
            }

            current_pos = limited_target;

            // 如果接近终点，提前结束
            if ((end - current_pos).length() < 0.01)
            {
                std::cout << "到达终点附近，模拟结束" << std::endl;
                break;
            }
        }
    }
}

int main()
{
    runTests();
    return 0;
}