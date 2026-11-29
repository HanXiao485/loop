/*
 * @Author       : rxl-nuc 787053789@qq.com
 * @Date         : 2024-06-13 09:23:24
 * @LastEditors  : rxl-nuc 787053789@qq.com
 * @LastEditTime : 2024-06-13 09:56:19
 * @FilePath     : /ifc_plus/src/control/mission_control/include/mission_control/gps_to_enu.hpp
 * @Description  : gps点转换头文件
 *
 * Copyright (c) 2024 by rxl-nuc, All Rights Reserved.
 */

#pragma once
#include <math.h>
namespace gps_to_enu
{
static double EARTH_RADIUS = 6378.137;

struct GpsPose
{
    double latitude;
    double longitude;
    double altitude;
};

inline double rad(double d)
{
    return d * 3.1415926 / 180.0;
}

inline void gps_to_enu_Transform(const GpsPose& init_pose, GpsPose& gps_pose)
{
    double radLat1, radLat2, radLong1, radLong2, delta_lat, delta_long, x, y;
    radLat1 = rad(init_pose.latitude);
    radLong1 = rad(init_pose.longitude);
    radLat2 = rad(gps_pose.latitude);
    radLong2 = rad(gps_pose.longitude);
    delta_long = 0;
    delta_lat = radLat2 - radLat1;
    if (delta_lat > 0)
        y = 2 * asin(sqrt(pow(sin(delta_lat / 2), 2) +
                          cos(radLat1) * cos(radLat2) * pow(sin(delta_long / 2), 2)));
    else
        y = -2 * asin(sqrt(pow(sin(delta_lat / 2), 2) +
                           cos(radLat1) * cos(radLat2) * pow(sin(delta_long / 2), 2)));

    y = y * EARTH_RADIUS * 1000;
    delta_lat = 0;
    delta_long = radLong2 - radLong1;
    if (delta_long > 0)
        x = 2 * asin(sqrt(pow(sin(delta_lat / 2), 2) +
                          cos(radLat2) * cos(radLat2) * pow(sin(delta_long / 2), 2)));
    else
        x = -2 * asin(sqrt(pow(sin(delta_lat / 2), 2) +
                           cos(radLat2) * cos(radLat2) * pow(sin(delta_long / 2), 2)));
    x = x * EARTH_RADIUS * 1000;

    gps_pose.latitude = x;
    gps_pose.longitude = y;
}
};  // namespace gps_to_enu