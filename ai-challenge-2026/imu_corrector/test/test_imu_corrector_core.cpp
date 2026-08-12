// Copyright 2026 TIER IV, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "imu_corrector/imu_corrector_core.hpp"

#include <gtest/gtest.h>

using COV_IDX = tier4_autoware_utils::xyz_covariance_index::XYZ_COV_IDX;

TEST(TransformCovariance, TakesMaxOfDiagonalAndZeroesOffDiagonal)
{
  std::array<double, 9> cov;
  cov.fill(0.0);
  cov[COV_IDX::X_X] = 0.01;
  cov[COV_IDX::Y_Y] = 0.09;
  cov[COV_IDX::Z_Z] = 0.04;

  const auto result = transformCovariance(cov);

  EXPECT_DOUBLE_EQ(result[COV_IDX::X_X], 0.09);
  EXPECT_DOUBLE_EQ(result[COV_IDX::Y_Y], 0.09);
  EXPECT_DOUBLE_EQ(result[COV_IDX::Z_Z], 0.09);

  // Off-diagonal terms are always zeroed, regardless of index naming.
  size_t nonzero_count = 0;
  for (const double v : result) {
    if (v != 0.0) {
      ++nonzero_count;
    }
  }
  EXPECT_EQ(nonzero_count, 3u);
}

TEST(TransformCovariance, AllZerosStaysZero)
{
  std::array<double, 9> cov;
  cov.fill(0.0);

  const auto result = transformCovariance(cov);
  for (const double v : result) {
    EXPECT_DOUBLE_EQ(v, 0.0);
  }
}

namespace
{
geometry_msgs::msg::TransformStamped identityTransform()
{
  geometry_msgs::msg::TransformStamped transform;
  transform.transform.translation.x = 0.0;
  transform.transform.translation.y = 0.0;
  transform.transform.translation.z = 0.0;
  transform.transform.rotation.x = 0.0;
  transform.transform.rotation.y = 0.0;
  transform.transform.rotation.z = 0.0;
  transform.transform.rotation.w = 1.0;
  return transform;
}
}  // namespace

TEST(TransformVector3, IdentityTransformIsNoOp)
{
  geometry_msgs::msg::Vector3 vec;
  vec.x = 1.0;
  vec.y = 2.0;
  vec.z = 3.0;

  const auto result = transformVector3(vec, identityTransform());

  EXPECT_DOUBLE_EQ(result.x, 1.0);
  EXPECT_DOUBLE_EQ(result.y, 2.0);
  EXPECT_DOUBLE_EQ(result.z, 3.0);
}

TEST(TransformQuaternion, IdentityTransformIsNoOp)
{
  geometry_msgs::msg::Quaternion quat;
  quat.x = 0.0;
  quat.y = 0.0;
  quat.z = 0.0;
  quat.w = 1.0;

  const auto result = transformQuaternion(quat, identityTransform());

  EXPECT_NEAR(result.x, 0.0, 1e-12);
  EXPECT_NEAR(result.y, 0.0, 1e-12);
  EXPECT_NEAR(result.z, 0.0, 1e-12);
  EXPECT_NEAR(result.w, 1.0, 1e-12);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
