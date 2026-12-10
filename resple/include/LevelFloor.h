// Copyright 2026 Ardia Robotics. SPDX-License-Identifier: MIT
#pragma once

#include <Eigen/Geometry>
#include <cmath>
#include <stdexcept>

// Optional kinematic model for a robot that stays on one plane. The local
// datum is anchored at initialization, not re-learned from drifting poses.
// Its normal is the initial body Z axis, not an assumed odometry/map Z axis.
struct LevelFloor {
    bool enabled = false;
    double height_sigma = 0.03;
    double tilt_sigma = 0.008726646259971648;
    Eigen::Vector3d imu_to_base = Eigen::Vector3d::Zero();
    Eigen::Matrix3d imu_R_base = Eigen::Matrix3d::Identity();
    Eigen::Vector3d normal = Eigen::Vector3d::UnitZ();
    Eigen::Vector3d tangent_x = Eigen::Vector3d::UnitX();
    Eigen::Vector3d tangent_y = Eigen::Vector3d::UnitY();
    double offset = 0.0;

    void anchor(const Eigen::Vector3d& position, const Eigen::Quaterniond& rotation) {
        if (!enabled) return;
        if (!imu_to_base.allFinite() || !imu_R_base.allFinite() ||
            !std::isfinite(height_sigma) || !std::isfinite(tilt_sigma) ||
            height_sigma <= 0 || tilt_sigma <= 0 ||
            !(imu_R_base.transpose()*imu_R_base).isApprox(Eigen::Matrix3d::Identity(),1e-8) ||
            std::abs(imu_R_base.determinant()-1.0)>1e-8) {
            throw std::invalid_argument("Invalid level-floor model");
        }
        const Eigen::Matrix3d base_rotation = rotation.toRotationMatrix()*imu_R_base;
        normal = base_rotation.col(2);
        tangent_x = base_rotation.col(0);
        tangent_y = base_rotation.col(1);
        offset = normal.dot(position + rotation*imu_to_base);
    }

    Eigen::Vector3d residual(const Eigen::Vector3d& position,
                             const Eigen::Quaterniond& rotation) const {
        const Eigen::Vector3d up = rotation * imu_R_base.col(2);
        return {normal.dot(position + rotation*imu_to_base)-offset,
                tangent_x.dot(up), tangent_y.dot(up)};
    }
};
