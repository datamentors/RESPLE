// Copyright 2026 Ardia Robotics. SPDX-License-Identifier: MIT
#include "Estimator.h"
#include "InputFreshness.h"
#include <iostream>
#include <stdexcept>

struct FloorEstimatorTest {
  static void run() {
    if (input_freshness(false,3000,0,500)!=InputFreshness::discard_startup ||
        input_freshness(false,100,10,500)!=InputFreshness::accept ||
        input_freshness(true,501,0,500)!=InputFreshness::catch_up ||
        input_freshness(true,100,501,500)!=InputFreshness::catch_up ||
        input_freshness(true,-100,0,500)!=InputFreshness::restart ||
        input_freshness(false,600,0,2000)!=InputFreshness::discard_startup ||
        input_freshness(true,600,500,2000)!=InputFreshness::accept ||
        input_freshness(true,2001,0,2000)!=InputFreshness::catch_up ||
        input_freshness(true,NAN,0,2000)!=InputFreshness::restart ||
        input_freshness(true,100,-1,2000)!=InputFreshness::restart)
      throw std::runtime_error("Startup and live input freshness policies differ from contract");
    Estimator<30> estimator;
    estimator.level_floor.enabled=true;
    estimator.level_floor.imu_to_base={-.0746,-.02329,-1.73638};
    const Eigen::Quaterniond q(Eigen::AngleAxisd(.026,Eigen::Vector3d::UnitX()));
    estimator.setState(20000000,0,Eigen::Vector3d::Zero(),q,
        Eigen::Matrix<double,30,30>::Identity()*.001,
        Eigen::Matrix<double,30,30>::Identity()*.02);
    auto state=estimator.getState();
    for (int i=0;i<4;i++) {
      state[i*6]=2.; state[i*6+2]=-.08;state[i*6+4]=.004;
    }
    estimator.updateState(state);
    const int64_t stamp=estimator.spl.maxTimeNs()-1;
    auto residual=[&]() {
      Eigen::Quaterniond rotation;estimator.spl.itpQuaternion(stamp,&rotation);
      return estimator.level_floor.residual(estimator.spl.itpPosition(stamp),rotation);
    };
    Eigen::VectorXd innov(0),variance(0);
    Eigen::Matrix<double,Eigen::Dynamic,30> H(0,30);
    estimator.appendFloor(stamp,innov,variance,H);
    for(int col=0;col<30;++col) {
      auto delta=state;delta[col]+=1e-6;estimator.updateState(delta);const auto a=residual();
      delta=state;delta[col]-=1e-6;estimator.updateState(delta);const auto b=residual();
      if (((a-b)/2e-6-H.col(col)).norm()>1e-5)
        throw std::runtime_error("Spline floor Jacobian disagrees with finite differences");
    }
    estimator.updateState(state);
    const auto before=residual();
    estimator.update(innov,variance,H,state,estimator.cov_rcp);
    const auto after=residual();
    if (!(std::abs(after[0])<std::abs(before[0])*.25 && after.tail<2>().norm()<before.tail<2>().norm()*.25))
      throw std::runtime_error("Floor measurement did not constrain height/tilt");
    std::cout<<"PASS spline Jacobian all 30 coordinates; height "<<before[0]<<" -> "<<after[0]<<"\n";
    estimator.maximum_prediction_gap_ns=500000000;
    // Delivery age may grow without an acquisition gap. Reproduce the failed
    // trial's >2 s queue age, then consume continuous measurements to catch up.
    for (int i=0;i<80;++i) {
      const double age = 4000.0 - i*50.0;
      if (input_freshness(true,age,age,2000)==InputFreshness::restart)
        throw std::runtime_error("Finite chronological backlog caused an exit");
      estimator.propRCP(estimator.spl.maxTimeNs()+10000000);
    }
    std::cout<<"PASS 4-second continuous backlog catches up without resetting estimator\n";
    estimator.propRCP(estimator.spl.maxTimeNs()+100000000);
    const auto before_gap=estimator.getState();
    const auto covariance=estimator.cov_rcp;
    const auto knots=estimator.spl.numKnots();
    bool rejected=false;
    try { estimator.propRCP(estimator.spl.maxTimeNs()+22114000000LL); }
    catch(const std::runtime_error&) { rejected=true; }
    if (!rejected || estimator.spl.numKnots()!=knots ||
        (estimator.getState()-before_gap).norm()!=0 || (estimator.cov_rcp-covariance).norm()!=0)
      throw std::runtime_error("Long input gap modified estimator before rejection");
    std::cout<<"PASS 22.114-second incident gap rejected before state/covariance/map mutation\n";
  }
};
int main(){FloorEstimatorTest::run();}
