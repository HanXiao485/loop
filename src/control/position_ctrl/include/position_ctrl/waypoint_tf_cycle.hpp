#pragma once

#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/TransformStamped.h>
#include <mavros_msgs/PositionTarget.h>
#include <ros/ros.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2/utils.h>
#include <cmath>
#include <stdexcept>
#include <string>

namespace waypoint_tf {

struct Config {
    bool enabled = true;
    bool require_ready = true;
    bool static_transform = false;
    std::string planning_frame = "camera_init";
    std::string control_frame = "map";
    std::string ready_topic = "/lio_map_align/ready";
    double task_trigger_timeout = 3.0;
    double max_tf_age = 0.2;
    double max_alignment_age = 1.0;
    double max_feedback_age = 0.5;
    double max_future_skew = 0.05;
    double max_translation_step = 0.5;
    double max_rotation_step = 0.35;
    double max_target_step = 0.75;

    void load(const ros::NodeHandle& node) {
        node.param("require_alignment_ready", require_ready, true);
        node.param("tf_transform/enabled", enabled, enabled);
        node.param("tf_transform/static_transform", static_transform, static_transform);
        node.param("tf_transform/planning_frame", planning_frame, planning_frame);
        node.param("tf_transform/control_frame", control_frame, control_frame);
        node.param("tf_transform/alignment_ready_topic", ready_topic, ready_topic);
        node.param("tf_transform/task_trigger_timeout", task_trigger_timeout, task_trigger_timeout);
        node.param("tf_transform/max_tf_age", max_tf_age, max_tf_age);
        node.param("tf_transform/max_alignment_age", max_alignment_age, max_alignment_age);
        node.param("tf_transform/max_feedback_age", max_feedback_age, max_feedback_age);
        node.param("tf_transform/max_future_skew", max_future_skew, max_future_skew);
        node.param("tf_transform/max_translation_step", max_translation_step, max_translation_step);
        node.param("tf_transform/max_rotation_step", max_rotation_step, max_rotation_step);
        node.param("tf_transform/max_target_step", max_target_step, max_target_step);
        if (enabled) require_ready = true;
        if (planning_frame.empty() || control_frame.empty() ||
            (!enabled && planning_frame != control_frame)) {
            throw std::invalid_argument("TF disabled requires identical nonempty planning/control frames");
        }
        for (double value : {task_trigger_timeout, max_tf_age, max_alignment_age, max_feedback_age,
                             max_future_skew, max_translation_step, max_rotation_step, max_target_step}) {
            if (!std::isfinite(value) || value <= 0.0)
                throw std::invalid_argument("TF limits must be finite and positive");
        }
    }
};

inline bool finitePoint(const geometry_msgs::Point& point) {
    return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z);
}

inline bool finiteVector(const geometry_msgs::Vector3& value) {
    return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z);
}

inline bool validQuaternion(const geometry_msgs::Quaternion& value) {
    const double norm = value.x * value.x + value.y * value.y + value.z * value.z + value.w * value.w;
    return std::isfinite(norm) && std::abs(norm - 1.0) < 1e-3;
}

inline double rotationDistance(const tf2::Transform& first, const tf2::Transform& second) {
    return first.getRotation().angleShortestPath(second.getRotation());
}

class Cycle {
public:
    Config config;
    bool valid = false;
    std::string error = "not initialized";
    tf2::Transform transform = tf2::Transform::getIdentity();
    ros::Time stamp;

    void beginMission() {
        have_feedforward_ = false;
    }

    void holdPosition(const geometry_msgs::Point& position) {
        last_output_ = tf2::Vector3(position.x, position.y, position.z);
        have_output_ = true;
    }

    bool feedbackValid(const geometry_msgs::PoseStamped& raw, const ros::Time& now,
                       const ros::WallTime& received, const ros::WallTime& wall) const {
        return !now.isZero() && raw.header.frame_id == config.control_frame &&
            fresh(raw.header.stamp, now, config.max_feedback_age) &&
            !received.isZero() && (wall - received).toSec() >= 0.0 &&
            (wall - received).toSec() <= config.max_feedback_age &&
            finitePoint(raw.pose.position) && validQuaternion(raw.pose.orientation);
    }

    bool update(const geometry_msgs::TransformStamped& candidate,
                const geometry_msgs::PoseStamped& raw, geometry_msgs::PoseStamped& planning,
                bool ready, const ros::WallTime& ready_wall, const ros::WallTime& feedback_wall,
                const ros::Time& now, const ros::WallTime& wall) {
        valid = false;
        if (now.isZero() || (!last_now_.isZero() && now < last_now_)) {
            last_now_ = now;
            return fail("ROS time zero or moved backwards");
        }
        if (last_now_.isZero() || now > last_now_) clock_progress_wall_ = wall;
        last_now_ = now;
        if ((wall - clock_progress_wall_).toSec() > config.max_feedback_age)
            return fail("ROS time stalled");
        if (config.require_ready && (!ready || ready_wall.isZero() ||
            (wall - ready_wall).toSec() < 0.0 ||
            (wall - ready_wall).toSec() > config.max_alignment_age))
            return fail("alignment not ready or heartbeat expired");
        if (!feedbackValid(raw, now, feedback_wall, wall))
            return fail("invalid, stale or unexpected-frame MAVROS feedback");

        tf2::Transform next = tf2::Transform::getIdentity();
        if (config.enabled) {
            if (candidate.header.frame_id != config.control_frame ||
                candidate.child_frame_id != config.planning_frame ||
                !finiteVector(candidate.transform.translation) ||
                !validQuaternion(candidate.transform.rotation))
                return fail("invalid transform frames or geometry");
            if (!config.static_transform) {
                if (!fresh(candidate.header.stamp, now, config.max_tf_age))
                    return fail("TF timestamp stale, zero or future");
                if (candidate.header.stamp != stamp) tf_progress_wall_ = wall;
                if (!stamp.isZero() && candidate.header.stamp < stamp)
                    return fail("TF timestamp moved backwards");
                if ((wall - tf_progress_wall_).toSec() > config.max_tf_age)
                    return fail("TF timestamp stopped advancing");
            }
            tf2::fromMsg(candidate.transform, next);
            if (have_previous_ &&
                ((next.getOrigin() - transform.getOrigin()).length() > config.max_translation_step ||
                 rotationDistance(next, transform) > config.max_rotation_step))
                return fail("TF translation or rotation discontinuity");
            if (config.static_transform && have_previous_ &&
                ((next.getOrigin() - transform.getOrigin()).length() > 1e-6 ||
                 rotationDistance(next, transform) > 1e-6))
                return fail("configured static TF moved");
        }
        transform = next;
        stamp = candidate.header.stamp;
        have_previous_ = true;
        geometry_msgs::TransformStamped inverse;
        inverse.header.frame_id = config.planning_frame;
        inverse.child_frame_id = config.control_frame;
        inverse.transform = tf2::toMsg(transform.inverse());
        tf2::doTransform(raw, planning, inverse);
        planning.header.stamp = raw.header.stamp;
        valid = true;
        error.clear();
        return true;
    }

    bool outputPose(const geometry_msgs::PoseStamped& input, geometry_msgs::PoseStamped& output,
                    const ros::Time& now) {
        if (!valid || input.header.frame_id != config.planning_frame ||
            !finitePoint(input.pose.position) || !validQuaternion(input.pose.orientation))
            return fail("invalid planning pose target or TF snapshot");
        geometry_msgs::TransformStamped forward;
        forward.header.frame_id = config.control_frame;
        forward.transform = tf2::toMsg(transform);
        tf2::doTransform(input, output, forward);
        output.header.stamp = now;
        return acceptPosition(output.pose.position);
    }

    bool outputRaw(const mavros_msgs::PositionTarget& input, mavros_msgs::PositionTarget& output,
                   const ros::Time& now) {
        using Target = mavros_msgs::PositionTarget;
        if (!valid || input.header.frame_id != config.planning_frame ||
            input.coordinate_frame != Target::FRAME_LOCAL_NED)
            return fail("invalid raw target frame or TF snapshot");
        const auto mask = input.type_mask;
        const unsigned position_mask = Target::IGNORE_PX | Target::IGNORE_PY | Target::IGNORE_PZ;
        const unsigned velocity_mask = Target::IGNORE_VX | Target::IGNORE_VY | Target::IGNORE_VZ;
        const unsigned acceleration_mask = Target::IGNORE_AFX | Target::IGNORE_AFY | Target::IGNORE_AFZ;
        for (unsigned group : {position_mask, velocity_mask, acceleration_mask}) {
            if ((mask & group) != 0 && (mask & group) != group)
                return fail("partial-axis raw masks cannot be rotated coherently");
        }
        const bool position_active = !(mask & position_mask);
        const bool velocity_active = !(mask & velocity_mask);
        const bool acceleration_active = !(mask & acceleration_mask);
        const bool yaw_active = !(mask & Target::IGNORE_YAW);
        const bool yaw_rate_active = !(mask & Target::IGNORE_YAW_RATE);
        if ((position_active && !finitePoint(input.position)) ||
            (velocity_active && !finiteVector(input.velocity)) ||
            (acceleration_active && !finiteVector(input.acceleration_or_force)) ||
            (yaw_active && !std::isfinite(input.yaw)) ||
            (yaw_rate_active && !std::isfinite(input.yaw_rate)))
            return fail("nonfinite active raw target field");
        if (config.enabled && (velocity_active || acceleration_active ||
            (yaw_rate_active && std::abs(input.yaw_rate) > 1e-9))) {
            if (!have_feedforward_) {
                feedforward_transform_ = transform;
                have_feedforward_ = true;
            }
            if ((transform.getOrigin() - feedforward_transform_.getOrigin()).length() > 1e-6 ||
                rotationDistance(transform, feedforward_transform_) > 1e-6)
                return fail("moving alignment with trajectory feedforward is unsupported");
        }
        output = input;
        output.header.frame_id = config.control_frame;
        output.header.stamp = now;
        if (position_active) {
            const tf2::Vector3 result = transform * tf2::Vector3(input.position.x, input.position.y, input.position.z);
            output.position.x = result.x();
            output.position.y = result.y();
            output.position.z = result.z();
        }
        if (velocity_active) rotate(input.velocity, output.velocity);
        if (acceleration_active) rotate(input.acceleration_or_force, output.acceleration_or_force);
        if (yaw_active) {
            tf2::Quaternion orientation;
            orientation.setRPY(0.0, 0.0, input.yaw);
            output.yaw = tf2::getYaw(transform.getRotation() * orientation);
        }
        if (yaw_rate_active && std::abs(input.yaw_rate) > 1e-9 &&
            std::abs(transform.getBasis()[2][2] - 1.0) > 1e-6)
            return fail("nonplanar yaw-rate conversion unsupported");
        return !position_active || acceptPosition(output.position);
    }

    bool fail(const std::string& reason) {
        valid = false;
        error = reason;
        return false;
    }

private:
    bool have_previous_ = false;
    bool have_output_ = false;
    bool have_feedforward_ = false;
    tf2::Vector3 last_output_;
    tf2::Transform feedforward_transform_;
    ros::Time last_now_;
    ros::WallTime clock_progress_wall_;
    ros::WallTime tf_progress_wall_;

    bool fresh(const ros::Time& value, const ros::Time& now, double limit) const {
        if (value.isZero()) return false;
        const double age = (now - value).toSec();
        return age <= limit && age >= -config.max_future_skew;
    }

    void rotate(const geometry_msgs::Vector3& input, geometry_msgs::Vector3& output) const {
        const tf2::Vector3 result = transform.getBasis() * tf2::Vector3(input.x, input.y, input.z);
        output.x = result.x();
        output.y = result.y();
        output.z = result.z();
    }

    bool acceptPosition(const geometry_msgs::Point& position) {
        if (!finitePoint(position)) return fail("nonfinite transformed target");
        const tf2::Vector3 next(position.x, position.y, position.z);
        if (have_output_ && (next - last_output_).length() > config.max_target_step)
            return fail("outgoing position target discontinuity");
        last_output_ = next;
        have_output_ = true;
        return true;
    }
};

}