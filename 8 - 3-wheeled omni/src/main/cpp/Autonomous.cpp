#include "Autonomous.h"
#include <algorithm>
#include <cmath>

namespace at=heading_control_config;
double HeadingMotionControl::Request(double error,double oldYaw,double measuredYaw,double dt,
                                     double deadband,double gain,double maxYaw,double minYaw,double ki,double acceleration) {
  if (!std::isfinite(error) || !std::isfinite(oldYaw) || !std::isfinite(measuredYaw) ||
      !std::isfinite(dt) || dt<=0 || dt>localization_config::AUTO_MAX_SAMPLE_GAP_S) { Reset(); return 0; }
  holdRecheck_=std::max(0.0,holdRecheck_-dt);
  if (holdRecheck_>1e-9 && std::fabs(error)<at::HOLD_RECHECK_WINDOW_RAD) { integral_.Reset(); return 0; }
  const double toward=(error<0?-1:1)*measuredYaw;
  // Stop applying turning power BEFORE coasting carries us through the
  // reference. A zero correction stays exactly zero through the output path.
  // Zero horizon disables ALL rate-based coasting influence, including dt.
  // Keep the measured rate intact for odometry and independent safety checks.
  const bool coastingToward=at::HOLD_BRAKE_RESPONSE_S>0 && toward>robot_geometry::Radians(at::STATIONARY_YAW_DPS) &&
      toward*(at::HOLD_BRAKE_RESPONSE_S+dt)>=std::fabs(error)-deadband;
  const double limit=maxYaw;
  const double base=error*gain-measuredYaw*at::HOLD_YAW_RATE_DAMPING;
  // Rate damping releases power; it must not command an opposite turn while
  // still on the same side of the reference. Once the error crosses zero,
  // discard the old turn ramp so it cannot push farther past the reference.
  if (std::fabs(error)<=deadband || coastingToward || base*error<=0) {
    integral_.Reset();
    // Allow a fresh heading sample before applying another correction.
    if (std::fabs(oldYaw)>wheel_drive_config::COMMAND_STOP_RADPS) holdRecheck_=at::HOLD_RECHECK_S;
    return 0;
  }
  const double correction=integral_.Update(error,dt,ki,navigation_config::HEADING_I_LIMIT_RADPS,base,limit);
  const double request=std::max(-limit,std::min(limit,base+correction));
  if (oldYaw*error<0) oldYaw=0;
  const double step=acceleration*dt;
  const double ramped=oldYaw+std::max(-step,std::min(step,request-oldYaw));
  // Apply only after the zero/coasting checks above. Navigation's breakaway
  // floor bypasses the ineffective bottom of the ramp, not its braking logic.
  const double floor=std::min(maxYaw,std::max(0.0,minYaw));
  return std::copysign(std::max(floor,std::fabs(ramped)),error);
}
std::string HeadingMotionControl::CheckFeedback(double previousRequest,double measuredYaw,double dt) {
  lastRequest_=previousRequest; lastMeasured_=measuredYaw;
  if (std::fabs(previousRequest)<=wheel_drive_config::COMMAND_STOP_RADPS) { direction_=0; opposed_=commandTime_=0; return {}; }
  const int requestedDirection=previousRequest<0?-1:1;
  if (requestedDirection!=direction_) opposed_=commandTime_=0;
  direction_=requestedDirection;
  commandTime_+=dt;
  // Allow motor reversal and IMU acquisition latency before diagnosing a
  // sustained wrong-sign response. Do not count coasting into the fault angle.
  if (commandTime_<=at::YAW_RESPONSE_SETTLE_S+1e-9) return {};
  if (direction_!=0 && std::fabs(measuredYaw)>=at::YAW_DIRECTION_CHECK_MIN_RADPS) {
    if (direction_*measuredYaw<0) opposed_+=std::fabs(measuredYaw)*dt;
    else opposed_=0;
    if (opposed_>=at::YAW_DIRECTION_ERROR_RAD)
      return direction_<0?"Yaw direction mismatch: commanded CW, gyro reported CCW - stopped":
          "Yaw direction mismatch: commanded CCW, gyro reported CW - stopped";
  }
  return {};
}

void TapeSearchController::Start(const RobotPose& pose,double now) {
  startPose_=stepPose_=pose; started_=settleStarted_=now;
  activeTime_=travel_=forward_=left_=yaw_=speed_=stepDistance_=0;
  centeredSince_=-1; tapeCandidate_=false;
  state_=State::Settling; heading_.Reset(); stepIntegral_.Reset(); stoppedPose_.Reset();
  status_="Tape: stopped check before the first rightward advance";
}
void TapeSearchController::Abort() {
  state_=State::Aborted; forward_=left_=yaw_=speed_=0;
  heading_.Reset(); stepIntegral_.Reset(); stoppedPose_.Reset();
  centeredSince_=-1; tapeCandidate_=false; status_="Tape task stopped";
}
void TapeSearchController::Fail(const std::string& reason) { Abort(); state_=State::Fault; status_=reason; }
void TapeSearchController::Update(const MotionInput& m,const LineReading& line,bool valid,double stamp,bool stationary) {
  const double oldYaw=yaw_; forward_=left_=yaw_=0;
  if (m.stopRequested) { Abort(); return; }
  if (!Running()) return;
  if (!m.healthy || !robot_geometry::Finite(m.pose) || !std::isfinite(m.now) || !std::isfinite(m.dt) ||
      !std::isfinite(m.yawRateRadps) || m.dt<=0 || m.dt>localization_config::AUTO_MAX_SAMPLE_GAP_S) {
    Fail("Tape: control/IMU unavailable - stopped"); return;
  }
  travel_=std::hypot(m.pose.x_MM-startPose_.x_MM,m.pose.y_MM-startPose_.y_MM);
  const bool fresh=valid && line.communicationValid && AboveThreshold(line.volts,0,true) &&
      std::isfinite(stamp) && stamp>=started_ && stamp<=m.now &&
      m.now-stamp<=localization_config::SENSOR_STALE_S;
  const auto settle=[&] {
    state_=State::Settling; speed_=0; settleStarted_=m.now; centeredSince_=-1;
    heading_.Reset(); stepIntegral_.Reset(); stoppedPose_.Reset();
  };
  if (!fresh) {
    settle(); tapeCandidate_=false;
    status_="Tape: neutral; waiting for fresh valid Cobra"; return;
  }
  const double dt=std::min(m.dt,localization_config::AUTO_MAX_CONTROL_STEP_S);
  const auto issue=heading_.CheckFeedback(oldYaw,m.yawRateRadps,dt);
  if (!issue.empty()) { Fail(issue); return; }
  const bool onTape=Centered(line.volts,true);
  if (onTape) tapeCandidate_=true;
  const double error=robot_geometry::Wrap(startPose_.headingRad-m.pose.headingRad);

  if (state_==State::Approaching) {
    // Encoder feedback ends each small advance. Never reverse to chase its
    // endpoint: reset the next advance from the actual settled robot position.
    const double rightX=std::cos(startPose_.headingRad),rightY=std::sin(startPose_.headingRad);
    const double progress=(m.pose.x_MM-stepPose_.x_MM)*rightX+(m.pose.y_MM-stepPose_.y_MM)*rightY;
    if (onTape || progress>=stepDistance_) {
      settle(); status_=onTape?"Tape detected: stopped verification":"Tape: advance complete; checking Cobra"; return;
    }
    activeTime_+=m.dt;
    if (travel_>=position_driver_config::SCAN_MAX_TRAVEL_MM || activeTime_>=position_driver_config::SCAN_TIMEOUT_S) {
      Fail("Tape not found within scan distance/time - stopped"); return;
    }
    const double wanted=std::max(0.0,std::min(position_driver_config::SCAN_SPEED_MMPS,
        stepIntegral_.Request(stepDistance_-progress,m.dt)));
    const auto ramp=navigation_detail::RampVelocity({0,-speed_},RightwardRequest(wanted),position_driver_config::SCAN_ACCEL_MMPS2*dt);
    speed_=-ramp.y; left_=ramp.y;
    // Correct heading between advances. Tiny mixed yaw/XY demands at breakaway
    // must not change which wheels start or distort a short lateral advance.
    status_="Tape: ramped robot-right position advance";
    return;
  }
  if (state_==State::AligningHeading) {
    yaw_=heading_.Request(error,oldYaw,m.yawRateRadps,dt,heading_control_config::HEADING_TOLERANCE_RAD,
        navigation_config::HEADING_KP,robot_geometry::Radians(position_driver_config::SCAN_MAX_YAW_RATE_DPS),0,
        navigation_config::HEADING_KI,robot_geometry::Radians(position_driver_config::SCAN_YAW_ACCEL_DPS2));
    status_="Tape: gentle heading correction between advances";
    if (yaw_==0) { settle(); status_="Tape: heading released; checking settled pose"; }
    return;
  }
  heading_.Reset();
  if (!stoppedPose_.Update(m.pose,m.now,stationary) || stamp<settleStarted_) {
    centeredSince_=-1; status_="Tape: waiting for stopped pose and fresh Cobra"; return;
  }
  if (!navigation_detail::HeadingWithinTolerance(m.pose.headingRad,startPose_.headingRad)) {
    state_=State::AligningHeading; stoppedPose_.Reset(); centeredSince_=-1; speed_=0;
    status_="Tape: aligning before the next advance"; return;
  }
  if (tapeCandidate_ && RetainsTape(line.volts,true)) {
    if (centeredSince_<0) centeredSince_=m.now;
    if (stamp-centeredSince_<position_driver_config::CENTER_SETTLE_S) {
      status_="Tape: verifying all four channels and critical heading"; return;
    }
    if (onTape) {
      state_=State::Complete; speed_=0;
      status_="Tape and settled goal heading confirmed - stopped"; return;
    }
  }
  // A coasting/rotation dip restarts small advances instead of stranding the
  // task in a lost-tape fault. Only valid black readings can finish it.
  tapeCandidate_=false; centeredSince_=-1;
  if (travel_>=position_driver_config::SCAN_MAX_TRAVEL_MM || activeTime_>=position_driver_config::SCAN_TIMEOUT_S) {
    Fail("Tape not found within scan distance/time - stopped"); return;
  }
  stepPose_=m.pose;
  stepDistance_=SeesTape(line.volts,true)?position_driver_config::SCAN_FINE_STEP_MM:position_driver_config::SCAN_STEP_MM;
  speed_=0; stepIntegral_.Reset(); state_=State::Approaching;
  status_="Tape: starting next short rightward advance";
}
