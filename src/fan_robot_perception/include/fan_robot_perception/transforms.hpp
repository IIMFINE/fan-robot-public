#pragma once

#include <opencv2/core.hpp>

namespace fan_robot_perception {

bool is_rigid_transform(const cv::Matx44d &transform, double tolerance = 1e-5);
cv::Matx44d invert_rigid_transform(const cv::Matx44d &transform);
cv::Matx44d make_rigid_transform(const cv::Matx33d &rotation,
                                 const cv::Vec3d &translation);
cv::Matx44d make_rigid_transform_rpy(const cv::Vec3d &translation,
                                     const cv::Vec3d &rpy_rad);
cv::Vec3d transform_point(const cv::Matx44d &transform,
                          const cv::Vec3d &point);
cv::Vec3d transform_translation(const cv::Matx44d &transform);
cv::Vec4d transform_rotation_quaternion_wxyz(const cv::Matx44d &transform);

} // namespace fan_robot_perception
