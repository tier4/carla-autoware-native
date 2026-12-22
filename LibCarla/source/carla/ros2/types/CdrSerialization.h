// Copyright (c) 2025 Computer Vision Center (CVC) at the Universitat Autonoma de Barcelona (UAB).
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#pragma once

#include <fastcdr/Cdr.h>
#include <fastcdr/FastBuffer.h>
#include <fastcdr/exceptions/BadParamException.h>
#include <fastcdr/exceptions/Exception.h>

#include <cstdint>
#include <vector>

#include "carla/ros2/types/msg/AckermannDrive.h"
#include "carla/ros2/types/msg/AckermannDriveStamped.h"
#include "carla/ros2/types/msg/CameraInfo.h"
#include "carla/ros2/types/msg/CarlaCollisionEvent.h"
#include "carla/ros2/types/msg/CarlaEgoVehicleControl.h"
#include "carla/ros2/types/msg/CarlaLineInvasion.h"
#include "carla/ros2/types/msg/Clock.h"
#include "carla/ros2/types/msg/Control.h"
#include "carla/ros2/types/msg/ControlModeReport.h"
#include "carla/ros2/types/msg/Engage.h"
#include "carla/ros2/types/msg/Float32.h"
#include "carla/ros2/types/msg/GearCommand.h"
#include "carla/ros2/types/msg/GearReport.h"
#include "carla/ros2/types/msg/HazardLightsCommand.h"
#include "carla/ros2/types/msg/HazardLightsReport.h"
#include "carla/ros2/types/msg/Header.h"
#include "carla/ros2/types/msg/Image.h"
#include "carla/ros2/types/msg/Imu.h"
#include "carla/ros2/types/msg/Lateral.h"
#include "carla/ros2/types/msg/Longitudinal.h"
#include "carla/ros2/types/msg/NavSatFix.h"
#include "carla/ros2/types/msg/NavSatStatus.h"
#include "carla/ros2/types/msg/Odometry.h"
#include "carla/ros2/types/msg/Accel.h"
#include "carla/ros2/types/msg/AccelWithCovariance.h"
#include "carla/ros2/types/msg/AccelWithCovarianceStamped.h"
#include "carla/ros2/types/msg/Point.h"
#include "carla/ros2/types/msg/Point32.h"
#include "carla/ros2/types/msg/PointCloud2.h"
#include "carla/ros2/types/msg/PointField.h"
#include "carla/ros2/types/msg/Pose.h"
#include "carla/ros2/types/msg/PoseStamped.h"
#include "carla/ros2/types/msg/PoseWithCovariance.h"
#include "carla/ros2/types/msg/PoseWithCovarianceStamped.h"
#include "carla/ros2/types/msg/Quaternion.h"
#include "carla/ros2/types/msg/RegionOfInterest.h"
#include "carla/ros2/types/msg/SteeringReport.h"
#include "carla/ros2/types/msg/String.h"
#include "carla/ros2/types/msg/TF2Error.h"
#include "carla/ros2/types/msg/TFMessage.h"
#include "carla/ros2/types/msg/Time.h"
#include "carla/ros2/types/msg/Transform.h"
#include "carla/ros2/types/msg/TransformStamped.h"
#include "carla/ros2/types/msg/TurnIndicatorsCommand.h"
#include "carla/ros2/types/msg/TurnIndicatorsReport.h"
#include "carla/ros2/types/msg/Twist.h"
#include "carla/ros2/types/msg/TwistWithCovariance.h"
#include "carla/ros2/types/msg/Vector3.h"
#include "carla/ros2/types/msg/VehicleEmergencyStamped.h"
#include "carla/ros2/types/msg/VelocityReport.h"
#include "carla/ros2/types/msg/UUID.h" // tier4
#include "carla/ros2/types/msg/Polygon.h" // tier4
#include "carla/ros2/types/msg/ObjectClassification.h" // tier4
#include "carla/ros2/types/msg/Shape.h" // tier4
#include "carla/ros2/types/msg/DetectedObjectKinematics.h" // tier4
#include "carla/ros2/types/msg/DetectedObject.h" // tier4
#include "carla/ros2/types/msg/DetectedObjects.h" // tier4
#include "carla/ros2/types/msg/TrackedObjectKinematics.h" // tier4
#include "carla/ros2/types/msg/TrackedObject.h" // tier4
#include "carla/ros2/types/msg/TrackedObjects.h" // tier4
#include "carla/ros2/types/msg/ObjectLidarVisibility.h" // tier4
#include "carla/ros2/types/msg/ObjectLidarVisibilityArray.h" // tier4

namespace carla {
namespace ros2 {

// ==========================================================================
// Internal CDR helpers — one overload pair per message type.
// Ordered from least-dependent to most-dependent so each helper's body
// can call the helpers for its nested types without forward declarations.
//
// Wire format: OMG DDSI-RTPS v2.5 Section 10 + DDS-XTypes 1.3 clause 7.4.1.1
// (Classic CDR, encoding version 1, little-endian). Sequences are encoded
// as a uint32_t length followed by elements; strings as a uint32_t length
// (including the terminating NUL) followed by bytes; bool as a single octet.
// ==========================================================================

/// Sanity cap for the length field of a CDR sequence read from the wire.
/// Protects against malformed/hostile payloads claiming a multi-GB sequence,
/// which would otherwise OOM-abort the process inside std::vector::resize().
/// 1,048,576 elements is far above any realistic ROS2 message (PointCloud2
/// rarely has more than a dozen fields; TFMessage rarely has more than a few
/// hundred transforms) while bounding the worst-case allocation to ~80 MiB.
static constexpr uint32_t kMaxCdrSequenceElements = 1u << 20;

// --------------------------------------------------------------------------
// Leaf types (no nested msg:: fields)
// --------------------------------------------------------------------------

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::Time& m) {
  cdr << m.sec;
  cdr << m.nanosec;
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::Time& m) {
  cdr >> m.sec;
  cdr >> m.nanosec;
}

// --

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::Vector3& m) {
  cdr << m.x;
  cdr << m.y;
  cdr << m.z;
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::Vector3& m) {
  cdr >> m.x;
  cdr >> m.y;
  cdr >> m.z;
}

// --

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::Quaternion& m) {
  cdr << m.x;
  cdr << m.y;
  cdr << m.z;
  cdr << m.w;
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::Quaternion& m) {
  cdr >> m.x;
  cdr >> m.y;
  cdr >> m.z;
  cdr >> m.w;
}

// --

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::Point& m) {
  cdr << m.x;
  cdr << m.y;
  cdr << m.z;
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::Point& m) {
  cdr >> m.x;
  cdr >> m.y;
  cdr >> m.z;
}

// --

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::Point32& m) {
  cdr << m.x;
  cdr << m.y;
  cdr << m.z;
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::Point32& m) {
  cdr >> m.x;
  cdr >> m.y;
  cdr >> m.z;
}

// --

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::NavSatStatus& m) {
  cdr << m.status;
  cdr << m.service;
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::NavSatStatus& m) {
  cdr >> m.status;
  cdr >> m.service;
}

// --

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::RegionOfInterest& m) {
  cdr << m.x_offset;
  cdr << m.y_offset;
  cdr << m.height;
  cdr << m.width;
  cdr << m.do_rectify;
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::RegionOfInterest& m) {
  cdr >> m.x_offset;
  cdr >> m.y_offset;
  cdr >> m.height;
  cdr >> m.width;
  cdr >> m.do_rectify;
}

// --

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::Float32& m) {
  cdr << m.data;
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::Float32& m) {
  cdr >> m.data;
}

// --

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::AckermannDrive& m) {
  cdr << m.steering_angle;
  cdr << m.steering_angle_velocity;
  cdr << m.speed;
  cdr << m.acceleration;
  cdr << m.jerk;
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::AckermannDrive& m) {
  cdr >> m.steering_angle;
  cdr >> m.steering_angle_velocity;
  cdr >> m.speed;
  cdr >> m.acceleration;
  cdr >> m.jerk;
}

// --

/// PointField: name is a string; offset, datatype, count are primitives.
inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::PointField& m) {
  cdr << m.name;
  cdr << m.offset;
  cdr << m.datatype;
  cdr << m.count;
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::PointField& m) {
  cdr >> m.name;
  cdr >> m.offset;
  cdr >> m.datatype;
  cdr >> m.count;
}

// --

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::TF2Error& m) {
  cdr << m.error;
  cdr << m.error_string;
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::TF2Error& m) {
  cdr >> m.error;
  cdr >> m.error_string;
}

// --------------------------------------------------------------------------
// Types with nested msg:: fields
// --------------------------------------------------------------------------

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::Header& m) {
  serialize_cdr(cdr, m.stamp);
  cdr << m.frame_id;
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::Header& m) {
  deserialize_cdr(cdr, m.stamp);
  cdr >> m.frame_id;
}

// --

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::Lateral& m) {
  serialize_cdr(cdr, m.stamp);
  serialize_cdr(cdr, m.control_time);
  cdr << m.steering_tire_angle;
  cdr << m.steering_tire_rotation_rate;
  cdr << m.is_defined_steering_tire_rotation_rate;
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::Lateral& m) {
  deserialize_cdr(cdr, m.stamp);
  deserialize_cdr(cdr, m.control_time);
  cdr >> m.steering_tire_angle;
  cdr >> m.steering_tire_rotation_rate;
  cdr >> m.is_defined_steering_tire_rotation_rate;
}

// --

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::Longitudinal& m) {
  serialize_cdr(cdr, m.stamp);
  serialize_cdr(cdr, m.control_time);
  cdr << m.velocity;
  cdr << m.acceleration;
  cdr << m.jerk;
  cdr << m.is_defined_acceleration;
  cdr << m.is_defined_jerk;
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::Longitudinal& m) {
  deserialize_cdr(cdr, m.stamp);
  deserialize_cdr(cdr, m.control_time);
  cdr >> m.velocity;
  cdr >> m.acceleration;
  cdr >> m.jerk;
  cdr >> m.is_defined_acceleration;
  cdr >> m.is_defined_jerk;
}

// --

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::Control& m) {
  serialize_cdr(cdr, m.stamp);
  serialize_cdr(cdr, m.control_time);
  serialize_cdr(cdr, m.lateral);
  serialize_cdr(cdr, m.longitudinal);
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::Control& m) {
  deserialize_cdr(cdr, m.stamp);
  deserialize_cdr(cdr, m.control_time);
  deserialize_cdr(cdr, m.lateral);
  deserialize_cdr(cdr, m.longitudinal);
}

// --

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::Twist& m) {
  serialize_cdr(cdr, m.linear);
  serialize_cdr(cdr, m.angular);
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::Twist& m) {
  deserialize_cdr(cdr, m.linear);
  deserialize_cdr(cdr, m.angular);
}

// --

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::Transform& m) {
  serialize_cdr(cdr, m.translation);
  serialize_cdr(cdr, m.rotation);
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::Transform& m) {
  deserialize_cdr(cdr, m.translation);
  deserialize_cdr(cdr, m.rotation);
}

// --

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::Pose& m) {
  serialize_cdr(cdr, m.position);
  serialize_cdr(cdr, m.orientation);
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::Pose& m) {
  deserialize_cdr(cdr, m.position);
  deserialize_cdr(cdr, m.orientation);
}

// --

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::Clock& m) {
  serialize_cdr(cdr, m.clock);
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::Clock& m) {
  deserialize_cdr(cdr, m.clock);
}

// --

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::String& m) {
  cdr << m.data;
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::String& m) {
  cdr >> m.data;
}

// --

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::TransformStamped& m) {
  serialize_cdr(cdr, m.header);
  cdr << m.child_frame_id;
  serialize_cdr(cdr, m.transform);
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::TransformStamped& m) {
  deserialize_cdr(cdr, m.header);
  cdr >> m.child_frame_id;
  deserialize_cdr(cdr, m.transform);
}

// --

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::TwistWithCovariance& m) {
  serialize_cdr(cdr, m.twist);
  cdr << m.covariance;
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::TwistWithCovariance& m) {
  deserialize_cdr(cdr, m.twist);
  cdr >> m.covariance;
}

// -- tier4: geometry_msgs/Accel* (sensorless Autoware localization)

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::Accel& m) {
  serialize_cdr(cdr, m.linear);
  serialize_cdr(cdr, m.angular);
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::Accel& m) {
  deserialize_cdr(cdr, m.linear);
  deserialize_cdr(cdr, m.angular);
}

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::AccelWithCovariance& m) {
  serialize_cdr(cdr, m.accel);
  cdr << m.covariance;
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::AccelWithCovariance& m) {
  deserialize_cdr(cdr, m.accel);
  cdr >> m.covariance;
}

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::AccelWithCovarianceStamped& m) {
  serialize_cdr(cdr, m.header);
  serialize_cdr(cdr, m.accel);
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::AccelWithCovarianceStamped& m) {
  deserialize_cdr(cdr, m.header);
  deserialize_cdr(cdr, m.accel);
}

// --

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::PoseWithCovariance& m) {
  serialize_cdr(cdr, m.pose);
  cdr << m.covariance;
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::PoseWithCovariance& m) {
  deserialize_cdr(cdr, m.pose);
  cdr >> m.covariance;
}

// --

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::PoseStamped& m) {
  serialize_cdr(cdr, m.header);
  serialize_cdr(cdr, m.pose);
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::PoseStamped& m) {
  deserialize_cdr(cdr, m.header);
  deserialize_cdr(cdr, m.pose);
}

// --

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::PoseWithCovarianceStamped& m) {
  serialize_cdr(cdr, m.header);
  serialize_cdr(cdr, m.pose);
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::PoseWithCovarianceStamped& m) {
  deserialize_cdr(cdr, m.header);
  deserialize_cdr(cdr, m.pose);
}

// --

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::AckermannDriveStamped& m) {
  serialize_cdr(cdr, m.header);
  serialize_cdr(cdr, m.drive);
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::AckermannDriveStamped& m) {
  deserialize_cdr(cdr, m.header);
  deserialize_cdr(cdr, m.drive);
}

// --

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::GearCommand& m) {
  serialize_cdr(cdr, m.stamp);
  cdr << m.command;
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::GearCommand& m) {
  deserialize_cdr(cdr, m.stamp);
  cdr >> m.command;
}

// --

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::TurnIndicatorsCommand& m) {
  serialize_cdr(cdr, m.stamp);
  cdr << m.command;
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::TurnIndicatorsCommand& m) {
  deserialize_cdr(cdr, m.stamp);
  cdr >> m.command;
}

// --

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::HazardLightsCommand& m) {
  serialize_cdr(cdr, m.stamp);
  cdr << m.command;
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::HazardLightsCommand& m) {
  deserialize_cdr(cdr, m.stamp);
  cdr >> m.command;
}

// --

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::Engage& m) {
  serialize_cdr(cdr, m.stamp);
  cdr << m.engage;
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::Engage& m) {
  deserialize_cdr(cdr, m.stamp);
  cdr >> m.engage;
}

// --

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::VehicleEmergencyStamped& m) {
  serialize_cdr(cdr, m.stamp);
  cdr << m.emergency;
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::VehicleEmergencyStamped& m) {
  deserialize_cdr(cdr, m.stamp);
  cdr >> m.emergency;
}

// --

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::SteeringReport& m) {
  serialize_cdr(cdr, m.stamp);
  cdr << m.steering_tire_angle;
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::SteeringReport& m) {
  deserialize_cdr(cdr, m.stamp);
  cdr >> m.steering_tire_angle;
}

// --

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::GearReport& m) {
  serialize_cdr(cdr, m.stamp);
  cdr << m.report;
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::GearReport& m) {
  deserialize_cdr(cdr, m.stamp);
  cdr >> m.report;
}

// --

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::ControlModeReport& m) {
  serialize_cdr(cdr, m.stamp);
  cdr << m.mode;
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::ControlModeReport& m) {
  deserialize_cdr(cdr, m.stamp);
  cdr >> m.mode;
}

// --

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::TurnIndicatorsReport& m) {
  serialize_cdr(cdr, m.stamp);
  cdr << m.report;
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::TurnIndicatorsReport& m) {
  deserialize_cdr(cdr, m.stamp);
  cdr >> m.report;
}

// --

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::HazardLightsReport& m) {
  serialize_cdr(cdr, m.stamp);
  cdr << m.report;
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::HazardLightsReport& m) {
  deserialize_cdr(cdr, m.stamp);
  cdr >> m.report;
}

// --

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::VelocityReport& m) {
  serialize_cdr(cdr, m.header);
  cdr << m.longitudinal_velocity;
  cdr << m.lateral_velocity;
  cdr << m.heading_rate;
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::VelocityReport& m) {
  deserialize_cdr(cdr, m.header);
  cdr >> m.longitudinal_velocity;
  cdr >> m.lateral_velocity;
  cdr >> m.heading_rate;
}

// --

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::CarlaCollisionEvent& m) {
  serialize_cdr(cdr, m.header);
  cdr << m.other_actor_id;
  serialize_cdr(cdr, m.normal_impulse);
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::CarlaCollisionEvent& m) {
  deserialize_cdr(cdr, m.header);
  cdr >> m.other_actor_id;
  deserialize_cdr(cdr, m.normal_impulse);
}

// --

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::NavSatFix& m) {
  serialize_cdr(cdr, m.header);
  serialize_cdr(cdr, m.status);
  cdr << m.latitude;
  cdr << m.longitude;
  cdr << m.altitude;
  cdr << m.position_covariance;
  cdr << m.position_covariance_type;
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::NavSatFix& m) {
  deserialize_cdr(cdr, m.header);
  deserialize_cdr(cdr, m.status);
  cdr >> m.latitude;
  cdr >> m.longitude;
  cdr >> m.altitude;
  cdr >> m.position_covariance;
  cdr >> m.position_covariance_type;
}

// --

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::Imu& m) {
  serialize_cdr(cdr, m.header);
  serialize_cdr(cdr, m.orientation);
  cdr << m.orientation_covariance;
  serialize_cdr(cdr, m.angular_velocity);
  cdr << m.angular_velocity_covariance;
  serialize_cdr(cdr, m.linear_acceleration);
  cdr << m.linear_acceleration_covariance;
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::Imu& m) {
  deserialize_cdr(cdr, m.header);
  deserialize_cdr(cdr, m.orientation);
  cdr >> m.orientation_covariance;
  deserialize_cdr(cdr, m.angular_velocity);
  cdr >> m.angular_velocity_covariance;
  deserialize_cdr(cdr, m.linear_acceleration);
  cdr >> m.linear_acceleration_covariance;
}

// --

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::CarlaEgoVehicleControl& m) {
  serialize_cdr(cdr, m.header);
  cdr << m.throttle;
  cdr << m.steer;
  cdr << m.brake;
  cdr << m.hand_brake;
  cdr << m.reverse;
  cdr << m.gear;
  cdr << m.manual_gear_shift;
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::CarlaEgoVehicleControl& m) {
  deserialize_cdr(cdr, m.header);
  cdr >> m.throttle;
  cdr >> m.steer;
  cdr >> m.brake;
  cdr >> m.hand_brake;
  cdr >> m.reverse;
  cdr >> m.gear;
  cdr >> m.manual_gear_shift;
}

// --

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::CarlaLineInvasion& m) {
  serialize_cdr(cdr, m.header);
  cdr << m.crossed_lane_markings;
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::CarlaLineInvasion& m) {
  deserialize_cdr(cdr, m.header);
  cdr >> m.crossed_lane_markings;
}

// --

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::Odometry& m) {
  serialize_cdr(cdr, m.header);
  cdr << m.child_frame_id;
  serialize_cdr(cdr, m.pose);
  serialize_cdr(cdr, m.twist);
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::Odometry& m) {
  deserialize_cdr(cdr, m.header);
  cdr >> m.child_frame_id;
  deserialize_cdr(cdr, m.pose);
  deserialize_cdr(cdr, m.twist);
}

// --

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::Image& m) {
  serialize_cdr(cdr, m.header);
  cdr << m.height;
  cdr << m.width;
  cdr << m.encoding;
  cdr << m.is_bigendian;
  cdr << m.step;
  cdr << m.data;
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::Image& m) {
  deserialize_cdr(cdr, m.header);
  cdr >> m.height;
  cdr >> m.width;
  cdr >> m.encoding;
  cdr >> m.is_bigendian;
  cdr >> m.step;
  cdr >> m.data;
}

// --

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::CameraInfo& m) {
  serialize_cdr(cdr, m.header);
  cdr << m.height;
  cdr << m.width;
  cdr << m.distortion_model;
  cdr << m.d;
  cdr << m.k;
  cdr << m.r;
  cdr << m.p;
  cdr << m.binning_x;
  cdr << m.binning_y;
  serialize_cdr(cdr, m.roi);
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::CameraInfo& m) {
  deserialize_cdr(cdr, m.header);
  cdr >> m.height;
  cdr >> m.width;
  cdr >> m.distortion_model;
  cdr >> m.d;
  cdr >> m.k;
  cdr >> m.r;
  cdr >> m.p;
  cdr >> m.binning_x;
  cdr >> m.binning_y;
  deserialize_cdr(cdr, m.roi);
}

// --

/// PointCloud2::fields is a sequence of structs; FastCDR's generic vector
/// operator calls serialize() on each element, which our POD types don't
/// provide. Write length + elements manually.
inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::PointCloud2& m) {
  serialize_cdr(cdr, m.header);
  cdr << m.height;
  cdr << m.width;
  // CDR sequence length is uint32_t per DDS-XTypes 1.3 clause 7.4.1.1.
  cdr << static_cast<uint32_t>(m.fields.size());
  for (const auto& f : m.fields) {
    serialize_cdr(cdr, f);
  }
  cdr << m.is_bigendian;
  cdr << m.point_step;
  cdr << m.row_step;
  cdr << m.data;
  cdr << m.is_dense;
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::PointCloud2& m) {
  deserialize_cdr(cdr, m.header);
  cdr >> m.height;
  cdr >> m.width;
  uint32_t fields_size{0u};
  cdr >> fields_size;
  if (fields_size > kMaxCdrSequenceElements) {
    throw eprosima::fastcdr::exception::BadParamException(
        "PointCloud2::fields length exceeds sane CDR sequence cap");
  }
  m.fields.resize(static_cast<size_t>(fields_size));
  for (auto& f : m.fields) {
    deserialize_cdr(cdr, f);
  }
  cdr >> m.is_bigendian;
  cdr >> m.point_step;
  cdr >> m.row_step;
  cdr >> m.data;
  cdr >> m.is_dense;
}

// --

/// TFMessage::transforms is a sequence of TransformStamped structs.
/// Write length + elements manually.
inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::TFMessage& m) {
  // CDR sequence length is uint32_t per DDS-XTypes 1.3 clause 7.4.1.1.
  cdr << static_cast<uint32_t>(m.transforms.size());
  for (const auto& t : m.transforms) {
    serialize_cdr(cdr, t);
  }
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::TFMessage& m) {
  uint32_t transforms_size{0u};
  cdr >> transforms_size;
  if (transforms_size > kMaxCdrSequenceElements) {
    throw eprosima::fastcdr::exception::BadParamException(
        "TFMessage::transforms length exceeds sane CDR sequence cap");
  }
  m.transforms.resize(static_cast<size_t>(transforms_size));
  for (auto& t : m.transforms) {
    deserialize_cdr(cdr, t);
  }
}

// --------------------------------------------------------------------------
// tier4: autoware_perception_msgs objects, unique_identifier_msgs/UUID,
// geometry_msgs/Polygon and carla_autoware_msgs object LiDAR visibility.
// --------------------------------------------------------------------------

// Sequence of nested messages: uint32 length followed by the elements.
// Macros rather than templates: an unqualified call in a template only sees
// the overloads declared before it (the msg:: types bring no ADL into
// carla::ros2), and these sequences hold types declared further down.
#define CARLA_CDR_WRITE_SEQUENCE(cdr, v)              \
  do {                                                \
    (cdr) << static_cast<uint32_t>((v).size());       \
    for (const auto& e_ : (v)) {                      \
      serialize_cdr((cdr), e_);                       \
    }                                                 \
  } while (false)

#define CARLA_CDR_READ_SEQUENCE(cdr, v, what)                              \
  do {                                                                     \
    uint32_t size_{0u};                                                    \
    (cdr) >> size_;                                                        \
    if (size_ > kMaxCdrSequenceElements) {                                 \
      throw eprosima::fastcdr::exception::BadParamException(what);         \
    }                                                                      \
    (v).resize(static_cast<size_t>(size_));                                \
    for (auto& e_ : (v)) {                                                 \
      deserialize_cdr((cdr), e_);                                          \
    }                                                                      \
  } while (false)

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::UUID& m) {
  cdr << m.uuid;
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::UUID& m) {
  cdr >> m.uuid;
}

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::Polygon& m) {
  CARLA_CDR_WRITE_SEQUENCE(cdr, m.points);
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::Polygon& m) {
  CARLA_CDR_READ_SEQUENCE(cdr, m.points, "Polygon::points length exceeds sane CDR sequence cap");
}

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::ObjectClassification& m) {
  cdr << m.label;
  cdr << m.probability;
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::ObjectClassification& m) {
  cdr >> m.label;
  cdr >> m.probability;
}

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::Shape& m) {
  cdr << m.type;
  serialize_cdr(cdr, m.footprint);
  serialize_cdr(cdr, m.dimensions);
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::Shape& m) {
  cdr >> m.type;
  deserialize_cdr(cdr, m.footprint);
  deserialize_cdr(cdr, m.dimensions);
}

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::DetectedObjectKinematics& m) {
  serialize_cdr(cdr, m.pose_with_covariance);
  cdr << m.has_position_covariance;
  cdr << m.orientation_availability;
  serialize_cdr(cdr, m.twist_with_covariance);
  cdr << m.has_twist;
  cdr << m.has_twist_covariance;
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::DetectedObjectKinematics& m) {
  deserialize_cdr(cdr, m.pose_with_covariance);
  cdr >> m.has_position_covariance;
  cdr >> m.orientation_availability;
  deserialize_cdr(cdr, m.twist_with_covariance);
  cdr >> m.has_twist;
  cdr >> m.has_twist_covariance;
}

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::DetectedObject& m) {
  cdr << m.existence_probability;
  CARLA_CDR_WRITE_SEQUENCE(cdr, m.classification);
  serialize_cdr(cdr, m.kinematics);
  serialize_cdr(cdr, m.shape);
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::DetectedObject& m) {
  cdr >> m.existence_probability;
  CARLA_CDR_READ_SEQUENCE(cdr, m.classification,
      "DetectedObject::classification length exceeds sane CDR sequence cap");
  deserialize_cdr(cdr, m.kinematics);
  deserialize_cdr(cdr, m.shape);
}

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::DetectedObjects& m) {
  serialize_cdr(cdr, m.header);
  CARLA_CDR_WRITE_SEQUENCE(cdr, m.objects);
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::DetectedObjects& m) {
  deserialize_cdr(cdr, m.header);
  CARLA_CDR_READ_SEQUENCE(cdr, m.objects,
      "DetectedObjects::objects length exceeds sane CDR sequence cap");
}

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::TrackedObjectKinematics& m) {
  serialize_cdr(cdr, m.pose_with_covariance);
  serialize_cdr(cdr, m.twist_with_covariance);
  serialize_cdr(cdr, m.acceleration_with_covariance);
  cdr << m.orientation_availability;
  cdr << m.is_stationary;
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::TrackedObjectKinematics& m) {
  deserialize_cdr(cdr, m.pose_with_covariance);
  deserialize_cdr(cdr, m.twist_with_covariance);
  deserialize_cdr(cdr, m.acceleration_with_covariance);
  cdr >> m.orientation_availability;
  cdr >> m.is_stationary;
}

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::TrackedObject& m) {
  serialize_cdr(cdr, m.object_id);
  cdr << m.existence_probability;
  CARLA_CDR_WRITE_SEQUENCE(cdr, m.classification);
  serialize_cdr(cdr, m.kinematics);
  serialize_cdr(cdr, m.shape);
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::TrackedObject& m) {
  deserialize_cdr(cdr, m.object_id);
  cdr >> m.existence_probability;
  CARLA_CDR_READ_SEQUENCE(cdr, m.classification,
      "TrackedObject::classification length exceeds sane CDR sequence cap");
  deserialize_cdr(cdr, m.kinematics);
  deserialize_cdr(cdr, m.shape);
}

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::TrackedObjects& m) {
  serialize_cdr(cdr, m.header);
  CARLA_CDR_WRITE_SEQUENCE(cdr, m.objects);
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::TrackedObjects& m) {
  deserialize_cdr(cdr, m.header);
  CARLA_CDR_READ_SEQUENCE(cdr, m.objects,
      "TrackedObjects::objects length exceeds sane CDR sequence cap");
}

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::ObjectLidarVisibility& m) {
  serialize_cdr(cdr, m.object_id);
  cdr << m.actor_id;
  cdr << m.status;
  cdr << m.source;
  cdr << m.observed_points;
  cdr << m.ray_sampling_ratio;
  cdr << m.estimated_full_points;
  cdr << m.lidars_counted;
  cdr << m.distance_m;
  cdr << m.detection_evaluated;
  cdr << m.detection_probability;
  cdr << m.detected;
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::ObjectLidarVisibility& m) {
  deserialize_cdr(cdr, m.object_id);
  cdr >> m.actor_id;
  cdr >> m.status;
  cdr >> m.source;
  cdr >> m.observed_points;
  cdr >> m.ray_sampling_ratio;
  cdr >> m.estimated_full_points;
  cdr >> m.lidars_counted;
  cdr >> m.distance_m;
  cdr >> m.detection_evaluated;
  cdr >> m.detection_probability;
  cdr >> m.detected;
}

inline void serialize_cdr(
    eprosima::fastcdr::Cdr& cdr, const msg::ObjectLidarVisibilityArray& m) {
  serialize_cdr(cdr, m.header);
  serialize_cdr(cdr, m.capture_stamp);
  cdr << m.frame;
  cdr << m.lidars_expected;
  cdr << m.lidars_counted;
  cdr << m.scene_incomplete;
  CARLA_CDR_WRITE_SEQUENCE(cdr, m.objects);
}

inline void deserialize_cdr(
    eprosima::fastcdr::Cdr& cdr, msg::ObjectLidarVisibilityArray& m) {
  deserialize_cdr(cdr, m.header);
  deserialize_cdr(cdr, m.capture_stamp);
  cdr >> m.frame;
  cdr >> m.lidars_expected;
  cdr >> m.lidars_counted;
  cdr >> m.scene_incomplete;
  CARLA_CDR_READ_SEQUENCE(cdr, m.objects,
      "ObjectLidarVisibilityArray::objects length exceeds sane CDR sequence cap");
}

#undef CARLA_CDR_WRITE_SEQUENCE
#undef CARLA_CDR_READ_SEQUENCE

// ==========================================================================
// Public API
// ==========================================================================

/// Serialize a msg::X to a CDR byte buffer including the DDS encapsulation
/// header (Classic CDR, encoding version 1, little-endian). The returned
/// buffer is wire-compatible with all ROS2 distros and can be passed to
/// FastDDS write_serialized_payload() or CycloneDDS dds_writecdr().
/// Returns an empty vector if Fast-CDR raises an exception (e.g. out of
/// memory while growing the internal FastBuffer).
template<typename T>
std::vector<uint8_t> serialize_to_cdr(const T& msg) {
  eprosima::fastcdr::FastBuffer fb;
  // Force LITTLE_ENDIANNESS so the encapsulation header is CDR_LE
  // ({0x00, 0x01}) per DDSI-RTPS v2.5 Table 10.3, regardless of host
  // endianness. ROS2 ecosystems test against CDR_LE.
  eprosima::fastcdr::Cdr cdr{
      fb,
      eprosima::fastcdr::Cdr::LITTLE_ENDIANNESS,
      eprosima::fastcdr::CdrVersion::XCDRv1};
  try {
    cdr.serialize_encapsulation();
    serialize_cdr(cdr, msg);
  } catch (const eprosima::fastcdr::exception::Exception&) {
    return std::vector<uint8_t>{};
  }
  const char* buf{fb.getBuffer()};
  const size_t len{cdr.get_serialized_data_length()};
  return std::vector<uint8_t>{
      reinterpret_cast<const uint8_t*>(buf),
      reinterpret_cast<const uint8_t*>(buf) + len};
}

/// Return the exact CDR-serialized size in bytes for a message instance,
/// including the 4-byte DDS encapsulation header. Used by GenericCdrPubSubType
/// to tell FastDDS the actual payload size before write(), so the payload
/// buffer is sized correctly for variable-length fields (e.g. Image::data,
/// PointCloud2::data). The result is provably equal to serialize_to_cdr(msg).size().
template<typename T>
uint32_t cdr_serialized_size(const T& msg) {
  eprosima::fastcdr::FastBuffer fb;
  eprosima::fastcdr::Cdr cdr{
      fb,
      eprosima::fastcdr::Cdr::LITTLE_ENDIANNESS,
      eprosima::fastcdr::CdrVersion::XCDRv1};
  cdr.serialize_encapsulation();
  serialize_cdr(cdr, msg);
  return static_cast<uint32_t>(cdr.get_serialized_data_length());
}

/// Deserialize a msg::X from a CDR byte buffer that was produced by
/// serialize_to_cdr() or by any ROS2-compatible DDS middleware.
/// Returns true on success, false on any Fast-CDR error (truncated buffer,
/// malformed encapsulation header, sequence length exceeding the sanity
/// cap, etc.). The buffer must include the 4-byte DDS encapsulation header.
template<typename T>
bool deserialize_from_cdr(
    const uint8_t* data, size_t size, T& msg) {
  eprosima::fastcdr::FastBuffer fb{
      // FastBuffer requires a non-const pointer; the buffer is only read.
      reinterpret_cast<char*>(const_cast<uint8_t*>(data)),
      size};
  eprosima::fastcdr::Cdr cdr{
      fb,
      eprosima::fastcdr::Cdr::LITTLE_ENDIANNESS,
      eprosima::fastcdr::CdrVersion::XCDRv1};
  try {
    cdr.read_encapsulation();
    deserialize_cdr(cdr, msg);
  } catch (const eprosima::fastcdr::exception::Exception&) {
    return false;
  }
  return true;
}

} // namespace ros2
} // namespace carla
