#include <ros/ros.h>
#include "version_generator/version_generator.hpp"

int main(int argc, char** argv)
{
    ros::init(argc, argv, "version_generator_node");
    ros::NodeHandle nh;

    VersionGenerator versionGenerator;
    std::string softwareVersion = versionGenerator.getSoftwareVersion();
    std::string softwareBranch = versionGenerator.getSoftwareBranch();
    std::string softwareTag = versionGenerator.getSoftwareTag();
    std::string softwareCommit = versionGenerator.getSoftwarecommit();
    std::string softwareAuthor = versionGenerator.getSoftwareAuthor();
    std::string softwareDate = versionGenerator.getSoftwareDate();

    ROS_INFO(" softwareVersion: %s", softwareVersion.c_str());
    ROS_INFO(" softwareBranch: %s", softwareBranch.c_str());
    ROS_INFO(" softwareTag: %s", softwareTag.c_str());
    ROS_INFO(" Softwarecommit: %s", softwareCommit.c_str());
    ROS_INFO(" softwareAuthor: %s", softwareAuthor.c_str());
    ROS_INFO(" softwareDate: %s", softwareDate.c_str());

    return 0;
}
