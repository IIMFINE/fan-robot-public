#include "fan_robot_perception/transforms.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace fan_robot_perception {

bool is_rigid_transform(const cv::Matx44d &transform, double tolerance) {
  const cv::Matx33d rotation(transform(0, 0), transform(0, 1), transform(0, 2),
                             transform(1, 0), transform(1, 1), transform(1, 2),
                             transform(2, 0), transform(2, 1), transform(2, 2));
  const cv::Matx33d identity = rotation.t() * rotation;
  const double determinant = cv::determinant(cv::Mat(rotation));
  double maximum_error = std::abs(determinant - 1.0);
  for (int row = 0; row < 3; ++row) {
    for (int column = 0; column < 3; ++column) {
      const double expected = row == column ? 1.0 : 0.0;
      maximum_error =
          std::max(maximum_error, std::abs(identity(row, column) - expected));
    }
  }
  maximum_error = std::max(maximum_error, std::abs(transform(3, 0)));
  maximum_error = std::max(maximum_error, std::abs(transform(3, 1)));
  maximum_error = std::max(maximum_error, std::abs(transform(3, 2)));
  maximum_error = std::max(maximum_error, std::abs(transform(3, 3) - 1.0));
  return std::isfinite(maximum_error) && maximum_error <= tolerance;
}

cv::Matx44d invert_rigid_transform(const cv::Matx44d &transform) {
  if (!is_rigid_transform(transform)) {
    throw std::invalid_argument("cannot invert a non-rigid transform");
  }
  const cv::Matx33d rotation(transform(0, 0), transform(0, 1), transform(0, 2),
                             transform(1, 0), transform(1, 1), transform(1, 2),
                             transform(2, 0), transform(2, 1), transform(2, 2));
  const cv::Vec3d translation = transform_translation(transform);
  return make_rigid_transform(rotation.t(), -(rotation.t() * translation));
}

cv::Matx44d make_rigid_transform(const cv::Matx33d &rotation,
                                 const cv::Vec3d &translation) {
  return {rotation(0, 0),
          rotation(0, 1),
          rotation(0, 2),
          translation[0],
          rotation(1, 0),
          rotation(1, 1),
          rotation(1, 2),
          translation[1],
          rotation(2, 0),
          rotation(2, 1),
          rotation(2, 2),
          translation[2],
          0.0,
          0.0,
          0.0,
          1.0};
}

cv::Matx44d make_rigid_transform_rpy(const cv::Vec3d &translation,
                                     const cv::Vec3d &rpy_rad) {
  const double cr = std::cos(rpy_rad[0]);
  const double sr = std::sin(rpy_rad[0]);
  const double cp = std::cos(rpy_rad[1]);
  const double sp = std::sin(rpy_rad[1]);
  const double cy = std::cos(rpy_rad[2]);
  const double sy = std::sin(rpy_rad[2]);
  const cv::Matx33d rotation(
      cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, sy * cp,
      sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, -sp, cp * sr, cp * cr);
  return make_rigid_transform(rotation, translation);
}

cv::Vec3d transform_point(const cv::Matx44d &transform,
                          const cv::Vec3d &point) {
  const cv::Vec4d homogeneous(point[0], point[1], point[2], 1.0);
  const cv::Vec4d transformed = transform * homogeneous;
  if (!std::isfinite(transformed[3]) || std::abs(transformed[3]) <= 1e-12) {
    throw std::invalid_argument("transform produced an invalid homogeneous point");
  }
  return {transformed[0] / transformed[3], transformed[1] / transformed[3],
          transformed[2] / transformed[3]};
}

cv::Vec3d transform_translation(const cv::Matx44d &transform) {
  return {transform(0, 3), transform(1, 3), transform(2, 3)};
}

cv::Vec4d transform_rotation_quaternion_wxyz(const cv::Matx44d &transform) {
  if (!is_rigid_transform(transform)) {
    throw std::invalid_argument("cannot extract rotation from non-rigid transform");
  }

  const cv::Matx33d rotation(transform(0, 0), transform(0, 1), transform(0, 2),
                             transform(1, 0), transform(1, 1), transform(1, 2),
                             transform(2, 0), transform(2, 1), transform(2, 2));
  cv::Vec4d quaternion;
  const double trace = rotation(0, 0) + rotation(1, 1) + rotation(2, 2);
  if (trace > 0.0) {
    const double scale = std::sqrt(trace + 1.0) * 2.0;
    quaternion[0] = 0.25 * scale;
    quaternion[1] = (rotation(2, 1) - rotation(1, 2)) / scale;
    quaternion[2] = (rotation(0, 2) - rotation(2, 0)) / scale;
    quaternion[3] = (rotation(1, 0) - rotation(0, 1)) / scale;
  } else if (rotation(0, 0) > rotation(1, 1) &&
             rotation(0, 0) > rotation(2, 2)) {
    const double scale = std::sqrt(1.0 + rotation(0, 0) - rotation(1, 1) -
                                   rotation(2, 2)) *
                         2.0;
    quaternion[0] = (rotation(2, 1) - rotation(1, 2)) / scale;
    quaternion[1] = 0.25 * scale;
    quaternion[2] = (rotation(0, 1) + rotation(1, 0)) / scale;
    quaternion[3] = (rotation(0, 2) + rotation(2, 0)) / scale;
  } else if (rotation(1, 1) > rotation(2, 2)) {
    const double scale = std::sqrt(1.0 + rotation(1, 1) - rotation(0, 0) -
                                   rotation(2, 2)) *
                         2.0;
    quaternion[0] = (rotation(0, 2) - rotation(2, 0)) / scale;
    quaternion[1] = (rotation(0, 1) + rotation(1, 0)) / scale;
    quaternion[2] = 0.25 * scale;
    quaternion[3] = (rotation(1, 2) + rotation(2, 1)) / scale;
  } else {
    const double scale = std::sqrt(1.0 + rotation(2, 2) - rotation(0, 0) -
                                   rotation(1, 1)) *
                         2.0;
    quaternion[0] = (rotation(1, 0) - rotation(0, 1)) / scale;
    quaternion[1] = (rotation(0, 2) + rotation(2, 0)) / scale;
    quaternion[2] = (rotation(1, 2) + rotation(2, 1)) / scale;
    quaternion[3] = 0.25 * scale;
  }

  const double norm = std::sqrt(quaternion.dot(quaternion));
  if (!std::isfinite(norm) || norm <= 1e-12) {
    throw std::invalid_argument("transform rotation is invalid");
  }
  quaternion *= 1.0 / norm;
  if (quaternion[0] < 0.0) {
    quaternion *= -1.0;
  }
  return quaternion;
}

} // namespace fan_robot_perception
