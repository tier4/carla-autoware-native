// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

// tier4: CDR wire format of the object recognition messages
// (autoware_perception_msgs DetectedObjects / TrackedObjects,
// carla_autoware_msgs ObjectLidarVisibilityArray). The golden buffers were
// serialized by rclpy (ROS 2 Jazzy, rosidl from autoware_msgs bb8e7bf and
// Util/ROS2/carla_autoware_msgs); decoding them field by field proves that our
// structs follow the same layout and alignment. rclpy leaves padding bytes
// uninitialised, so the buffers are compared by content and length, not byte
// for byte.

#define CARLA_ROS2_MIDDLEWARE_TESTING
#define CARLA_ROS2_MIDDLEWARE_FASTDDS

#include "test.h"

#include <carla/ros2/types/CdrSerialization.h>
#include <carla/ros2/types/CdrTopicInfo.h>

#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

namespace {

const char *kGoldenDetected =
    "000100000c00000059010000040000006d617000010000000000803f01000000027bb4000000403f10a9b30000000000"
    "4cd4f5405c8fc2f56019e540000000000000164000000000000000000000000000000000f0054b74e8aede3f507d5b06"
    "2815ec3f000000000000d03f000000000000000000000000000000000000000000000000000000000000000000000000"
    "000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000"
    "000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000"
    "000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000"
    "000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000"
    "000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000"
    "0000c03f0101000070a9b3000000000000000c4000000000000000000000000000000000000000000000000000000000"
    "00000000000000000000d0bf000000000000000000000000000000000000000000000000000000000000000000000000"
    "000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000"
    "000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000"
    "000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000"
    "000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000"
    "000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000"
    "00000000000000000000000001000000010000000000803f000000c00000003fa8a0b3000000000000001240cdcccccc"
    "ccccfc3f000000000000f83f";

const char *kGoldenTracked =
    "000100000c00000059010000040000006d61700001000000000102030405060708090a0b0c0d0e0f0000803f01000000"
    "0200730e0000403f00f00600000000004cd4f5405c8fc2f56019e5400000000000001640000000000000000000000000"
    "00000000f0054b74e8aede3f507d5b062815ec3f000000000000d03f0000000000000000000000000000000000000000"
    "000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000"
    "000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000"
    "000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000"
    "000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000"
    "000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000"
    "000000000000000000000000000000000000c03f0000000000000c400000000000000000000000000000000000000000"
    "000000000000000000000000000000000000d0bf00000000000000000000000000000000000000000000000000000000"
    "000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000"
    "000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000"
    "000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000"
    "000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000"
    "000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000"
    "0000000000000000000000000000000000000000000000000000f8bf0000000000000000000000000000000000000000"
    "000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000"
    "000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000"
    "000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000"
    "000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000"
    "000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000"
    "000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000"
    "000000000000000000000000000000000000000002010000010000000000803f000000c00000003f1000007d00000000"
    "00001240cdccccccccccfc3f000000000000f83f";

const char *kGoldenVisibility =
    "000100000c00000059010000040000006d6170000b000000e7030000141a99be1c00000008000700013fb40001000000"
    "101112131415161718191a1b1c1d1e1f2a0000000102000011000000cdcccc3d00002a430700000000000e4201730000"
    "0000603f01";

std::vector<uint8_t> FromHex(const char *hex) {
  std::vector<uint8_t> out;
  const std::string s(hex);
  for (std::size_t i = 0u; i + 1u < s.size(); i += 2u) {
    out.push_back(static_cast<uint8_t>(std::stoul(s.substr(i, 2u), nullptr, 16)));
  }
  return out;
}

using namespace carla::ros2;

void FillCommon(msg::ObjectClassification &c, msg::Shape &shape) {
  c.label = msg::ObjectClassification::TRUCK;
  c.probability = 0.75f;
  shape.type = msg::Shape::BOUNDING_BOX;
  msg::Point32 p;
  p.x = 1.0f;
  p.y = -2.0f;
  p.z = 0.5f;
  shape.footprint.points = {p};
  shape.dimensions.x = 4.5;
  shape.dimensions.y = 1.8;
  shape.dimensions.z = 1.5;
}

template <typename Kinematics>
void FillPoseTwist(Kinematics &k) {
  k.pose_with_covariance.pose.position.x = 89412.75;
  k.pose_with_covariance.pose.position.y = 43211.03;
  k.pose_with_covariance.pose.position.z = 5.5;
  k.pose_with_covariance.pose.orientation.z = std::sin(0.5);
  k.pose_with_covariance.pose.orientation.w = std::cos(0.5);
  k.pose_with_covariance.covariance[0] = 0.25;
  k.pose_with_covariance.covariance[35] = 0.125;
  k.twist_with_covariance.twist.linear.x = 3.5;
  k.twist_with_covariance.twist.angular.z = -0.25;
}

void SetHeader(msg::Header &h) {
  h.stamp.sec = 12;
  h.stamp.nanosec = 345u;
  h.frame_id = "map";
}

template <typename Kinematics>
void ExpectPoseTwist(const Kinematics &k) {
  EXPECT_DOUBLE_EQ(k.pose_with_covariance.pose.position.x, 89412.75);
  EXPECT_DOUBLE_EQ(k.pose_with_covariance.pose.position.y, 43211.03);
  EXPECT_DOUBLE_EQ(k.pose_with_covariance.pose.position.z, 5.5);
  EXPECT_DOUBLE_EQ(k.pose_with_covariance.pose.orientation.z, std::sin(0.5));
  EXPECT_DOUBLE_EQ(k.pose_with_covariance.pose.orientation.w, std::cos(0.5));
  EXPECT_DOUBLE_EQ(k.pose_with_covariance.covariance[0], 0.25);
  EXPECT_DOUBLE_EQ(k.pose_with_covariance.covariance[35], 0.125);
  EXPECT_DOUBLE_EQ(k.twist_with_covariance.twist.linear.x, 3.5);
  EXPECT_DOUBLE_EQ(k.twist_with_covariance.twist.angular.z, -0.25);
}

template <typename Object>
void ExpectCommon(const Object &o) {
  EXPECT_FLOAT_EQ(o.existence_probability, 1.0f);
  ASSERT_EQ(o.classification.size(), 1u);
  EXPECT_EQ(o.classification[0].label, msg::ObjectClassification::TRUCK);
  EXPECT_FLOAT_EQ(o.classification[0].probability, 0.75f);
  EXPECT_EQ(o.shape.type, msg::Shape::BOUNDING_BOX);
  ASSERT_EQ(o.shape.footprint.points.size(), 1u);
  EXPECT_FLOAT_EQ(o.shape.footprint.points[0].y, -2.0f);
  EXPECT_DOUBLE_EQ(o.shape.dimensions.x, 4.5);
  EXPECT_DOUBLE_EQ(o.shape.dimensions.y, 1.8);
  EXPECT_DOUBLE_EQ(o.shape.dimensions.z, 1.5);
  ExpectPoseTwist(o.kinematics);
}

}  // namespace

TEST(cdr_autoware_objects, detected_objects_decode_rclpy_bytes) {
  const auto golden = FromHex(kGoldenDetected);
  msg::DetectedObjects m;
  ASSERT_TRUE(deserialize_from_cdr(golden.data(), golden.size(), m));
  EXPECT_EQ(m.header.stamp.sec, 12);
  EXPECT_EQ(m.header.stamp.nanosec, 345u);
  EXPECT_EQ(m.header.frame_id, "map");
  ASSERT_EQ(m.objects.size(), 1u);
  ExpectCommon(m.objects[0]);
  EXPECT_TRUE(m.objects[0].kinematics.has_position_covariance);
  EXPECT_EQ(m.objects[0].kinematics.orientation_availability, 1u);
  EXPECT_TRUE(m.objects[0].kinematics.has_twist);
  EXPECT_FALSE(m.objects[0].kinematics.has_twist_covariance);
}

TEST(cdr_autoware_objects, detected_objects_encode_like_rclpy) {
  msg::DetectedObjects m;
  SetHeader(m.header);
  msg::DetectedObject o;
  o.existence_probability = 1.0f;
  o.classification.resize(1u);
  FillCommon(o.classification[0], o.shape);
  FillPoseTwist(o.kinematics);
  o.kinematics.has_position_covariance = true;
  o.kinematics.orientation_availability = 1u;
  o.kinematics.has_twist = true;
  m.objects = {o};
  const auto bytes = serialize_to_cdr(m);
  EXPECT_EQ(bytes.size(), FromHex(kGoldenDetected).size());
  msg::DetectedObjects back;
  ASSERT_TRUE(deserialize_from_cdr(bytes.data(), bytes.size(), back));
  ASSERT_EQ(back.objects.size(), 1u);
  ExpectCommon(back.objects[0]);
}

TEST(cdr_autoware_objects, tracked_objects_decode_rclpy_bytes) {
  const auto golden = FromHex(kGoldenTracked);
  msg::TrackedObjects m;
  ASSERT_TRUE(deserialize_from_cdr(golden.data(), golden.size(), m));
  EXPECT_EQ(m.header.frame_id, "map");
  ASSERT_EQ(m.objects.size(), 1u);
  const auto &o = m.objects[0];
  for (std::size_t i = 0u; i < 16u; ++i) {
    EXPECT_EQ(o.object_id.uuid[i], i);
  }
  ExpectCommon(o);
  EXPECT_DOUBLE_EQ(o.kinematics.acceleration_with_covariance.accel.linear.x, -1.5);
  EXPECT_EQ(o.kinematics.orientation_availability, 2u);
  EXPECT_TRUE(o.kinematics.is_stationary);
}

TEST(cdr_autoware_objects, tracked_objects_encode_like_rclpy) {
  msg::TrackedObjects m;
  SetHeader(m.header);
  msg::TrackedObject o;
  for (uint8_t i = 0u; i < 16u; ++i) {
    o.object_id.uuid[i] = i;
  }
  o.existence_probability = 1.0f;
  o.classification.resize(1u);
  FillCommon(o.classification[0], o.shape);
  FillPoseTwist(o.kinematics);
  o.kinematics.acceleration_with_covariance.accel.linear.x = -1.5;
  o.kinematics.orientation_availability = 2u;
  o.kinematics.is_stationary = true;
  m.objects = {o};
  const auto bytes = serialize_to_cdr(m);
  EXPECT_EQ(bytes.size(), FromHex(kGoldenTracked).size());
  msg::TrackedObjects back;
  ASSERT_TRUE(deserialize_from_cdr(bytes.data(), bytes.size(), back));
  ASSERT_EQ(back.objects.size(), 1u);
  ExpectCommon(back.objects[0]);
  EXPECT_TRUE(back.objects[0].kinematics.is_stationary);
}

TEST(cdr_autoware_objects, object_visibility_decode_rclpy_bytes) {
  const auto golden = FromHex(kGoldenVisibility);
  msg::ObjectLidarVisibilityArray m;
  ASSERT_TRUE(deserialize_from_cdr(golden.data(), golden.size(), m));
  EXPECT_EQ(m.header.stamp.sec, 12);
  EXPECT_EQ(m.capture_stamp.sec, 11);
  EXPECT_EQ(m.capture_stamp.nanosec, 999u);
  EXPECT_EQ(m.frame, 123456789012ull);
  EXPECT_EQ(m.lidars_expected, 8u);
  EXPECT_EQ(m.lidars_counted, 7u);
  EXPECT_TRUE(m.scene_incomplete);
  ASSERT_EQ(m.objects.size(), 1u);
  const auto &e = m.objects[0];
  EXPECT_EQ(e.object_id.uuid[0], 16u);
  EXPECT_EQ(e.object_id.uuid[15], 31u);
  EXPECT_EQ(e.actor_id, 42u);
  EXPECT_EQ(e.status, msg::ObjectLidarVisibility::STATUS_VISIBLE);
  EXPECT_EQ(e.source, msg::ObjectLidarVisibility::SOURCE_LIGHTWEIGHT);
  EXPECT_EQ(e.observed_points, 17u);
  EXPECT_FLOAT_EQ(e.ray_sampling_ratio, 0.1f);
  EXPECT_FLOAT_EQ(e.estimated_full_points, 170.0f);
  EXPECT_EQ(e.lidars_counted, 7u);
  EXPECT_FLOAT_EQ(e.distance_m, 35.5f);
  EXPECT_TRUE(e.detection_evaluated);
  EXPECT_FLOAT_EQ(e.detection_probability, 0.875f);
  EXPECT_TRUE(e.detected);
  // And back.
  const auto bytes = serialize_to_cdr(m);
  EXPECT_EQ(bytes.size(), golden.size());
}

TEST(cdr_autoware_objects, topic_info_names_and_hashes) {
  EXPECT_STREQ(CdrTopicInfo<msg::DetectedObjects>::type_name(),
      "autoware_perception_msgs::msg::dds_::DetectedObjects_");
  EXPECT_STREQ(CdrTopicInfo<msg::TrackedObjects>::type_name(),
      "autoware_perception_msgs::msg::dds_::TrackedObjects_");
  EXPECT_STREQ(CdrTopicInfo<msg::ObjectLidarVisibilityArray>::type_name(),
      "carla_autoware_msgs::msg::dds_::ObjectLidarVisibilityArray_");
  for (const char *hash : {
           CdrTopicInfo<msg::UUID>::type_hash(),
           CdrTopicInfo<msg::Polygon>::type_hash(),
           CdrTopicInfo<msg::ObjectClassification>::type_hash(),
           CdrTopicInfo<msg::Shape>::type_hash(),
           CdrTopicInfo<msg::DetectedObjectKinematics>::type_hash(),
           CdrTopicInfo<msg::DetectedObject>::type_hash(),
           CdrTopicInfo<msg::DetectedObjects>::type_hash(),
           CdrTopicInfo<msg::TrackedObjectKinematics>::type_hash(),
           CdrTopicInfo<msg::TrackedObject>::type_hash(),
           CdrTopicInfo<msg::TrackedObjects>::type_hash(),
           CdrTopicInfo<msg::ObjectLidarVisibility>::type_hash(),
           CdrTopicInfo<msg::ObjectLidarVisibilityArray>::type_hash()}) {
    ASSERT_NE(hash, nullptr);
    const std::string h(hash);
    EXPECT_EQ(h.size(), 7u + 64u);
    EXPECT_EQ(h.rfind("RIHS01_", 0u), 0u);
  }
}
