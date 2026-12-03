#ifndef VOXBLOX_ROS_TRANSFORMER_H_
#define VOXBLOX_ROS_TRANSFORMER_H_

#include <string>

#include <voxblox/core/common.h>

#include <voxblox_ros/ros_interface.hpp>

namespace voxblox {

inline void transformMsgToKindr(const geometry_msgs::msg::Transform& msg,
                                Transformation* kindr) {
  CHECK_NOTNULL(kindr);
  *kindr = Transformation(
      Transformation::Rotation(static_cast<FloatingPoint>(msg.rotation.w),
                               static_cast<FloatingPoint>(msg.rotation.x),
                               static_cast<FloatingPoint>(msg.rotation.y),
                               static_cast<FloatingPoint>(msg.rotation.z)),
      Transformation::Position(static_cast<FloatingPoint>(msg.translation.x),
                               static_cast<FloatingPoint>(msg.translation.y),
                               static_cast<FloatingPoint>(msg.translation.z)));
}

inline void transformKindrToMsg(const Transformation& kindr,
                                geometry_msgs::msg::Transform* msg) {
  CHECK_NOTNULL(msg);
  msg->translation.x = kindr.getPosition().x();
  msg->translation.y = kindr.getPosition().y();
  msg->translation.z = kindr.getPosition().z();
  msg->rotation.w = kindr.getRotation().w();
  msg->rotation.x = kindr.getRotation().x();
  msg->rotation.y = kindr.getRotation().y();
  msg->rotation.z = kindr.getRotation().z();
}

class Transformer {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  Transformer(NodeHandle& nh, NodeHandle& nh_private);

  bool lookupTransform(const std::string& from_frame,
                       const std::string& to_frame, const Time& timestamp,
                       Transformation* transform);

  void transformCallback(TransformStampedMsg::ConstSharedPtr transform_msg);

 private:
  bool lookupTransformTf(const std::string& from_frame,
                         const std::string& to_frame,
                         const Time& timestamp, Transformation* transform);

  bool lookupTransformQueue(const Time& timestamp,
                            Transformation* transform);

  NodeHandle nh_;
  NodeHandle nh_private_;

  /**
   * Global/map coordinate frame. Will always look up TF transforms to this
   * frame.
   */
  std::string world_frame_;
  std::string sensor_frame_;
  bool use_tf_transforms_;
  int64_t timestamp_tolerance_ns_;
  Transformation T_B_C_;
  Transformation T_B_D_;
  /**
   * If we use topic transforms, we have 2 parts: a dynamic transform from a
   * topic and a static transform from parameters.
   * Static transform should be T_G_D (where D is whatever sensor the
   * dynamic coordinate frame is in) and the static should be T_D_C (where
   * C is the sensor frame that produces the depth data). It is possible to
   * specify T_C_D and set invert_static_transform to true.
   */

  /**
   * To be replaced (at least optionally) with odometry + static transform
   * from IMU to visual frame.
   */
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  // l Only used if use_tf_transforms_ set to false.
  Subscriber<TransformStampedMsg> transform_sub_;

  // l Transform queue, used only when use_tf_transforms is false.
  AlignedDeque<TransformStampedMsg> transform_queue_;
};

}  // namespace voxblox

#endif  // VOXBLOX_ROS_TRANSFORMER_H_
