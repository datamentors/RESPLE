// Copyright 2026 Ardia Robotics. SPDX-License-Identifier: MIT
#include "LevelFloor.h"
#include <cassert>
#include <iostream>

int main() {
    LevelFloor f; f.enabled=true; f.imu_to_base={-.0746,-.02329,-1.73638};
    Eigen::Quaterniond q(Eigen::AngleAxisd(.025,Eigen::Vector3d::UnitY()) *
                          Eigen::AngleAxisd(-.015,Eigen::Vector3d::UnitX()));
    f.anchor(Eigen::Vector3d::Zero(),q);
    assert(f.residual(Eigen::Vector3d::Zero(),q).norm()<1e-12);
    const Eigen::Quaterniond turned(Eigen::AngleAxisd(.6,f.normal)*q);
    const Eigen::Vector3d base0=q*f.imu_to_base;
    const Eigen::Vector3d moved=base0+2*f.tangent_x+3*f.tangent_y-turned*f.imu_to_base;
    assert(f.residual(moved,turned).norm()<1e-12);
    assert(std::abs(f.residual(moved-.16*f.normal,turned)[0]+.16)<1e-10);
    const Eigen::Quaterniond tilted(Eigen::AngleAxisd(.03,f.tangent_y)*turned);
    assert(f.residual(moved,tilted).tail<2>().norm()>.025);
    f.height_sigma=0;bool rejected=false;
    try {f.anchor(Eigen::Vector3d::Zero(),q);}catch(const std::invalid_argument&){rejected=true;}
    assert(rejected);
    std::cout<<"PASS level floor: initial plane, lever arm, yaw/XY invariance, drift, invalid calibration\n";
}
