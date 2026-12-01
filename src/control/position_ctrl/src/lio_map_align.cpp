#include <algorithm>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <boost/bind/bind.hpp>
#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/TransformStamped.h>
#include <message_filters/pass_through.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <std_msgs/Bool.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>

namespace
{
Eigen::Isometry3d odometryToIsometry(const nav_msgs::Odometry& odometry)
{
    const auto& position = odometry.pose.pose.position;
    const auto& orientation = odometry.pose.pose.orientation;

    Eigen::Quaterniond rotation(orientation.w, orientation.x, orientation.y, orientation.z);
    rotation.normalize();

    Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
    transform.linear() = rotation.toRotationMatrix();
    transform.translation() = Eigen::Vector3d(position.x, position.y, position.z);
    return transform;
}

double rotationError(const Eigen::Matrix3d& lhs, const Eigen::Matrix3d& rhs)
{
    return Eigen::AngleAxisd(lhs.transpose() * rhs).angle();
}
}

class LioMapAlign
{
public:
    using SyncPolicy = message_filters::sync_policies::ApproximateTime<nav_msgs::Odometry,
                                                                      nav_msgs::Odometry>;

    LioMapAlign()
        : nh_()
        , pnh_("~")
    {
        pnh_.param<std::string>("localization_odom_topic", localization_odom_topic_,
                                "/Odometry");
        pnh_.param<std::string>("mavros_odom_topic", mavros_odom_topic_,
                                "/mavros/local_position/odom");
        pnh_.param<std::string>("parent_frame", parent_frame_, "map");
        pnh_.param<std::string>("child_frame", child_frame_, "camera_init");
        pnh_.param<std::string>("localization_body_frame", localization_body_frame_, "body");
        pnh_.param<std::string>("mavros_body_frame", mavros_body_frame_, "base_link");
        pnh_.param<std::string>("publish_mode", publish_mode_, "dynamic");
        pnh_.param<std::string>("time_source", time_source_, "header");
        pnh_.param("sample_count", sample_count_, 100);
        pnh_.param("max_time_difference", max_time_difference_, 0.05);
        pnh_.param("max_translation_residual", max_translation_residual_, 0.5);
        pnh_.param("max_rotation_residual", max_rotation_residual_, 0.35);

        std::vector<double> body_xyz;
        std::vector<double> body_rpy;
        pnh_.param("base_link_to_body_xyz", body_xyz, std::vector<double>{0.0, 0.0, 0.0});
        pnh_.param("base_link_to_body_rpy", body_rpy, std::vector<double>{0.0, 0.0, 0.0});
        if (parent_frame_.empty() || child_frame_.empty() || parent_frame_ == child_frame_ ||
            localization_body_frame_.empty() || mavros_body_frame_.empty() ||
            (publish_mode_ != "static" && publish_mode_ != "dynamic") ||
            (time_source_ != "header" && time_source_ != "receipt") || sample_count_ < 1 ||
            !std::isfinite(max_time_difference_) || max_time_difference_ <= 0.0 ||
            !std::isfinite(max_translation_residual_) || max_translation_residual_ <= 0.0 ||
            !std::isfinite(max_rotation_residual_) || max_rotation_residual_ <= 0.0 ||
            body_xyz.size() != 3 || body_rpy.size() != 3 ||
            !std::all_of(body_xyz.begin(), body_xyz.end(), [](double value) { return std::isfinite(value); }) ||
            !std::all_of(body_rpy.begin(), body_rpy.end(), [](double value) { return std::isfinite(value); }))
        {
            throw std::invalid_argument("Invalid frame alignment parameters");
        }
        base_link_to_body_.translation() = Eigen::Vector3d(body_xyz[0], body_xyz[1], body_xyz[2]);
        base_link_to_body_.linear() =
            (Eigen::AngleAxisd(body_rpy[2], Eigen::Vector3d::UnitZ()) *
             Eigen::AngleAxisd(body_rpy[1], Eigen::Vector3d::UnitY()) *
             Eigen::AngleAxisd(body_rpy[0], Eigen::Vector3d::UnitX())).toRotationMatrix();

        SyncPolicy policy(60);
        policy.setMaxIntervalDuration(ros::Duration(max_time_difference_));
        synchronizer_ = std::make_unique<message_filters::Synchronizer<SyncPolicy>>(
            policy);
        synchronizer_->connectInput(localization_filter_, mavros_filter_);
        synchronizer_->registerCallback(
            boost::bind(&LioMapAlign::odometryCallback, this,
                        boost::placeholders::_1, boost::placeholders::_2));
        localization_sub_ = nh_.subscribe(localization_odom_topic_, 60,
                                          &LioMapAlign::localizationCallback, this,
                                          ros::TransportHints().tcpNoDelay());
        mavros_sub_ = nh_.subscribe(mavros_odom_topic_, 60,
                                    &LioMapAlign::mavrosCallback, this,
                                    ros::TransportHints().tcpNoDelay());
        aligned_pose_pub_ = pnh_.advertise<geometry_msgs::PoseStamped>("aligned_pose", 10);
        ready_pub_ = pnh_.advertise<std_msgs::Bool>("ready", 1, true);
        publishReady();
        health_timer_ = nh_.createWallTimer(ros::WallDuration(0.1),
                           &LioMapAlign::healthCallback, this);

        candidates_.reserve(static_cast<std::size_t>(sample_count_));
        ROS_INFO("LIO map alignment: %s -> %s, mode=%s, time_source=%s, samples=%d",
                 parent_frame_.c_str(), child_frame_.c_str(), publish_mode_.c_str(),
                 time_source_.c_str(), sample_count_);
        if (time_source_ == "receipt")
        {
            ROS_WARN("Receipt-time synchronization is approximate; transport delays are not compensated");
        }
        if (base_link_to_body_.matrix().isApprox(Eigen::Matrix4d::Identity()) &&
            localization_body_frame_ != mavros_body_frame_)
        {
            ROS_WARN("Assuming %s and %s are coincident with identical axes; configure body extrinsics if not",
                     mavros_body_frame_.c_str(), localization_body_frame_.c_str());
        }
    }

    ~LioMapAlign()
    {
        if (validation_count_ > 0)
        {
            ROS_INFO("Alignment summary: mode=%s, validation_pairs=%zu, translation_RMS=%.6f m, rotation_RMS=%.6f deg",
                     publish_mode_.c_str(), validation_count_,
                     std::sqrt(translation_squared_error_ / validation_count_),
                     std::sqrt(rotation_squared_error_ / validation_count_) * 180.0 / M_PI);
        }
    }

private:
    void publishReady()
    {
        std_msgs::Bool message;
        message.data = alignment_ready_ && !faulted_;
        ready_pub_.publish(message);
    }

    void latchFault(const char* reason)
    {
        faulted_ = true;
        alignment_ready_ = false;
        publishReady();
        ROS_ERROR("LIO map alignment stopped: %s; inspect inputs and restart the node", reason);
    }

    void healthCallback(const ros::WallTimerEvent&)
    {
        if (alignment_ready_ && (ros::WallTime::now() - last_pair_wall_).toSec() > 1.0)
        {
            latchFault("no matched odometry pair for 1 s");
        }
        publishReady();
    }

    nav_msgs::OdometryConstPtr prepareOdometry(const nav_msgs::OdometryConstPtr& input,
                                              const std::string& world_frame,
                                              const std::string& body_frame)
    {
        const auto& position = input->pose.pose.position;
        const auto& rotation = input->pose.pose.orientation;
        const Eigen::Vector3d translation(position.x, position.y, position.z);
        const Eigen::Quaterniond quaternion(rotation.w, rotation.x, rotation.y, rotation.z);
        if (input->header.frame_id != world_frame || input->child_frame_id != body_frame ||
            !translation.allFinite() || !quaternion.coeffs().allFinite() ||
            quaternion.norm() < 1e-6)
        {
            ROS_ERROR_THROTTLE(1.0, "Invalid odometry pose or frames: expected %s -> %s, received %s -> %s",
                               world_frame.c_str(), body_frame.c_str(),
                               input->header.frame_id.c_str(), input->child_frame_id.c_str());
            return nav_msgs::OdometryConstPtr();
        }
        if (time_source_ == "receipt")
        {
            nav_msgs::OdometryPtr normalized(new nav_msgs::Odometry(*input));
            normalized->header.stamp = ros::Time::now();
            if (normalized->header.stamp.isZero())
            {
                return nav_msgs::OdometryConstPtr();
            }
            return normalized;
        }
        if (input->header.stamp.isZero())
        {
            ROS_ERROR_THROTTLE(1.0, "Cannot synchronize zero odometry timestamps");
            return nav_msgs::OdometryConstPtr();
        }
        return input;
    }

    void localizationCallback(const nav_msgs::OdometryConstPtr& input)
    {
        if (faulted_)
        {
            return;
        }
        if (alignment_ready_ && input->header.stamp < latest_localization_stamp_)
        {
            latchFault("localization odometry timestamp moved backward");
            return;
        }
        latest_localization_stamp_ = input->header.stamp;
        checkClockDomains();
        const auto prepared = prepareOdometry(input, child_frame_, localization_body_frame_);
        if (prepared)
        {
            localization_filter_.add(prepared);
        }
    }

    void mavrosCallback(const nav_msgs::OdometryConstPtr& input)
    {
        if (faulted_)
        {
            return;
        }
        if (alignment_ready_ && input->header.stamp < latest_mavros_stamp_)
        {
            latchFault("MAVROS odometry timestamp moved backward");
            return;
        }
        latest_mavros_stamp_ = input->header.stamp;
        checkClockDomains();
        const auto prepared = prepareOdometry(input, parent_frame_, mavros_body_frame_);
        if (prepared)
        {
            mavros_filter_.add(prepared);
        }
    }

    void checkClockDomains() const
    {
        if (time_source_ == "header" && !latest_localization_stamp_.isZero() &&
            !latest_mavros_stamp_.isZero() &&
            std::abs(latest_localization_stamp_.toSec() - latest_mavros_stamp_.toSec()) > 10.0)
        {
            ROS_ERROR_THROTTLE(2.0, "Odometry clocks differ by more than 10 s; fix timestamps or explicitly select receipt time");
        }
    }

    void odometryCallback(const nav_msgs::OdometryConstPtr& localization,
                          const nav_msgs::OdometryConstPtr& mavros)
    {
        if (faulted_)
        {
            return;
        }
        const double time_difference =
            std::abs((localization->header.stamp - mavros->header.stamp).toSec());
        if (time_difference > max_time_difference_)
        {
            ROS_WARN_THROTTLE(2.0, "Rejecting odometry pair with %.3f s timestamp difference",
                              time_difference);
            return;
        }
        last_pair_wall_ = ros::WallTime::now();

        const Eigen::Isometry3d camera_to_body = odometryToIsometry(*localization);
        const Eigen::Isometry3d map_to_base_link = odometryToIsometry(*mavros);
        const Eigen::Isometry3d candidate =
            map_to_base_link * base_link_to_body_ * camera_to_body.inverse();

        if (!alignment_ready_)
        {
            candidates_.push_back(candidate);
            ROS_INFO_THROTTLE(1.0, "Collecting alignment samples: %zu/%d",
                              candidates_.size(), sample_count_);

            if (candidates_.size() >= static_cast<std::size_t>(sample_count_))
            {
                alignment_ = averageCandidates();
                for (const auto& sample : candidates_)
                {
                    if ((sample.translation() - alignment_.translation()).norm() > max_translation_residual_ ||
                        rotationError(sample.rotation(), alignment_.rotation()) > max_rotation_residual_)
                    {
                        ROS_WARN("Unstable initialization window; discarding %zu alignment samples",
                                 candidates_.size());
                        candidates_.clear();
                        return;
                    }
                }
                alignment_ready_ = true;
                publishAlignment(localization->header.stamp);
                publishReady();
                ROS_INFO("Alignment initialized from %zu samples", candidates_.size());
            }
            return;
        }

        const Eigen::Isometry3d predicted_map_to_base =
            alignment_ * camera_to_body * base_link_to_body_.inverse();
        const double translation_residual =
            (predicted_map_to_base.translation() - map_to_base_link.translation()).norm();
        const double rotation_residual =
            rotationError(predicted_map_to_base.rotation(), map_to_base_link.rotation());

        ++validation_count_;
        translation_squared_error_ += translation_residual * translation_residual;
        rotation_squared_error_ += rotation_residual * rotation_residual;

        ROS_INFO_THROTTLE(
            1.0,
            "Previous-transform validation: translation=%.3f m, rotation=%.2f deg, RMS=(%.3f m, %.2f deg)",
            translation_residual, rotation_residual * 180.0 / M_PI,
            std::sqrt(translation_squared_error_ / validation_count_),
            std::sqrt(rotation_squared_error_ / validation_count_) * 180.0 / M_PI);

        if (translation_residual > max_translation_residual_ ||
            rotation_residual > max_rotation_residual_)
        {
            ROS_WARN_THROTTLE(1.0, "Frame alignment residual exceeds configured limit");
            if (publish_mode_ == "dynamic")
            {
                latchFault("dynamic alignment residual exceeds configured limit");
                return;
            }
        }
        if (publish_mode_ == "dynamic")
        {
            alignment_ = candidate;
            publishAlignment(localization->header.stamp);
        }
        const Eigen::Isometry3d aligned_base =
            alignment_ * camera_to_body * base_link_to_body_.inverse();
        geometry_msgs::PoseStamped aligned_pose;
        aligned_pose.header.stamp = localization->header.stamp;
        aligned_pose.header.frame_id = parent_frame_;
        aligned_pose.pose.position.x = aligned_base.translation().x();
        aligned_pose.pose.position.y = aligned_base.translation().y();
        aligned_pose.pose.position.z = aligned_base.translation().z();
        const Eigen::Quaterniond aligned_rotation(aligned_base.rotation());
        aligned_pose.pose.orientation.x = aligned_rotation.x();
        aligned_pose.pose.orientation.y = aligned_rotation.y();
        aligned_pose.pose.orientation.z = aligned_rotation.z();
        aligned_pose.pose.orientation.w = aligned_rotation.w();
        aligned_pose_pub_.publish(aligned_pose);
    }

    Eigen::Isometry3d averageCandidates() const
    {
        Eigen::Vector3d translation_sum = Eigen::Vector3d::Zero();
        Eigen::Matrix4d quaternion_accumulator = Eigen::Matrix4d::Zero();

        for (const auto& candidate : candidates_)
        {
            translation_sum += candidate.translation();
            Eigen::Quaterniond quaternion(candidate.rotation());
            quaternion.normalize();
            const Eigen::Vector4d coefficients = quaternion.coeffs();
            quaternion_accumulator += coefficients * coefficients.transpose();
        }

        Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d> solver(quaternion_accumulator);
        const Eigen::Vector4d average_coefficients = solver.eigenvectors().col(3);
        Eigen::Quaterniond average_rotation(average_coefficients(3), average_coefficients(0),
                                            average_coefficients(1), average_coefficients(2));
        average_rotation.normalize();

        Eigen::Isometry3d average = Eigen::Isometry3d::Identity();
        average.translation() = translation_sum / static_cast<double>(candidates_.size());
        average.linear() = average_rotation.toRotationMatrix();
        return average;
    }

    void publishAlignment(const ros::Time& stamp)
    {
        Eigen::Quaterniond rotation(alignment_.rotation());
        rotation.normalize();

        geometry_msgs::TransformStamped transform;
        transform.header.stamp = stamp;
        transform.header.frame_id = parent_frame_;
        transform.child_frame_id = child_frame_;
        transform.transform.translation.x = alignment_.translation().x();
        transform.transform.translation.y = alignment_.translation().y();
        transform.transform.translation.z = alignment_.translation().z();
        transform.transform.rotation.x = rotation.x();
        transform.transform.rotation.y = rotation.y();
        transform.transform.rotation.z = rotation.z();
        transform.transform.rotation.w = rotation.w();
        if (publish_mode_ == "static")
        {
            static_broadcaster_.sendTransform(transform);
        }
        else
        {
            dynamic_broadcaster_.sendTransform(transform);
        }
        ROS_INFO_THROTTLE(2.0, "Published %s TF %s -> %s: xyz=(%.4f, %.4f, %.4f), q=(%.5f, %.5f, %.5f, %.5f)",
                          publish_mode_.c_str(), parent_frame_.c_str(), child_frame_.c_str(),
                          alignment_.translation().x(), alignment_.translation().y(),
                          alignment_.translation().z(), rotation.x(), rotation.y(), rotation.z(), rotation.w());
    }

    ros::NodeHandle nh_;
    ros::NodeHandle pnh_;
    ros::Subscriber localization_sub_;
    ros::Subscriber mavros_sub_;
    ros::Publisher aligned_pose_pub_;
    ros::Publisher ready_pub_;
    ros::WallTimer health_timer_;
    message_filters::PassThrough<nav_msgs::Odometry> localization_filter_;
    message_filters::PassThrough<nav_msgs::Odometry> mavros_filter_;
    std::unique_ptr<message_filters::Synchronizer<SyncPolicy>> synchronizer_;
    tf2_ros::StaticTransformBroadcaster static_broadcaster_;
    tf2_ros::TransformBroadcaster dynamic_broadcaster_;

    std::string localization_odom_topic_;
    std::string mavros_odom_topic_;
    std::string parent_frame_;
    std::string child_frame_;
    std::string localization_body_frame_;
    std::string mavros_body_frame_;
    std::string publish_mode_;
    std::string time_source_;
    int sample_count_ = 100;
    double max_time_difference_ = 0.05;
    double max_translation_residual_ = 0.5;
    double max_rotation_residual_ = 0.35;

    std::vector<Eigen::Isometry3d> candidates_;
    Eigen::Isometry3d alignment_ = Eigen::Isometry3d::Identity();
    Eigen::Isometry3d base_link_to_body_ = Eigen::Isometry3d::Identity();
    ros::Time latest_localization_stamp_;
    ros::Time latest_mavros_stamp_;
    ros::WallTime last_pair_wall_;
    bool alignment_ready_ = false;
    bool faulted_ = false;
    std::size_t validation_count_ = 0;
    double translation_squared_error_ = 0.0;
    double rotation_squared_error_ = 0.0;
};

int main(int argc, char** argv)
{
    ros::init(argc, argv, "lio_map_align");
    try
    {
        LioMapAlign alignment;
        ros::spin();
    }
    catch (const std::exception& error)
    {
        ROS_FATAL("Cannot start LIO map alignment: %s", error.what());
        return 1;
    }
    return 0;
}