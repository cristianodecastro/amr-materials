#include "Autonomous.h"
#include <algorithm>
#include <cmath>

namespace at=heading_control_config;
double HeadingMotionControl::Request(double error,double oldYaw,double measuredYaw,double dt,
                                     double deadband,double gain,double maxYaw,double minYaw,double ki) {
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
  const double step=at::HOLD_YAW_ACCEL_RADPS2*dt;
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
  startPose_=pose; started_=now; activeTime_=travel_=forward_=left_=yaw_=0;
  state_=State::Approaching; heading_.Reset(); stoppedPose_.Reset();
  centeredSince_=verifySince_=-1;
  status_="Tape: constant-speed robot-right approach; holding target heading";
}
void TapeSearchController::Abort() {
  state_=State::Aborted; forward_=left_=yaw_=0; heading_.Reset(); stoppedPose_.Reset();
  centeredSince_=verifySince_=-1;
  status_="Tape task stopped";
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
  if (!fresh) {
    heading_.Reset(); stoppedPose_.Reset(); centeredSince_=verifySince_=-1;
    // A latched tape detection never restarts translation after a data dropout.
    if (state_==State::AligningHeading) state_=State::Settling;
    status_="Tape: waiting for fresh valid Cobra data - neutral"; return;
  }
  const double step=std::min(m.dt,localization_config::AUTO_MAX_CONTROL_STEP_S);
  const auto issue=heading_.CheckFeedback(oldYaw,m.yawRateRadps,step);
  if (!issue.empty()) { Fail(issue); return; }
  const bool onTape=Centered(line.volts,true);
  const double headingError=robot_geometry::Wrap(startPose_.headingRad-m.pose.headingRad);
  const auto headingRequest=[&] {
    // Same controller, gains, critical tolerance and yaw limits as navigation.
    return heading_.Request(headingError,oldYaw,m.yawRateRadps,step,
        heading_control_config::HEADING_TOLERANCE_RAD,navigation_config::HEADING_KP,
        navigation_config::MAX_YAW_RATE_RADPS,navigation_config::MIN_YAW_RATE_RADPS);
  };
  if (state_==State::Approaching) {
    if (onTape) {
      // Latch immediately, then observe the real stopped pose before deciding
      // whether a final heading adjustment is needed. Never fake the gyro angle.
      state_=State::Settling; heading_.Reset(); stoppedPose_.Reset();
      centeredSince_=verifySince_=-1;
      status_="Tape detected: neutral while motion settles"; return;
    }
    activeTime_+=m.dt;
    if (travel_>=position_driver_config::SCAN_MAX_TRAVEL_MM || activeTime_>=position_driver_config::SCAN_TIMEOUT_S) {
      Fail("Tape not found within scan distance/time - stopped"); return;
    }
    const auto request=RightwardRequest(position_driver_config::SCAN_SPEED_MMPS);
    forward_=request.x; left_=request.y; yaw_=headingRequest();
    status_="Tape: constant-speed robot-right approach; correcting heading as needed";
    return;
  }
  if (state_==State::AligningHeading) {
    yaw_=headingRequest(); // Translation remains zero after detection.
    status_="Tape detected: aligning to the configured goal heading";
    if (yaw_==0) {
      state_=State::Settling; stoppedPose_.Reset(); heading_.Reset();
      centeredSince_=verifySince_=-1;
      status_="Tape: heading correction released; waiting for motion to settle";
    }
    return;
  }
  // Settling requires actual zero drive/speed AND a quiet raw odometry pose.
  // The verification timer excludes coasting and heading-adjustment time.
  heading_.Reset();
  if (!stoppedPose_.Update(m.pose,m.now,stationary)) {
    centeredSince_=verifySince_=-1;
    status_="Tape detected: neutral while motion settles"; return;
  }
  if (!navigation_detail::HeadingWithinTolerance(m.pose.headingRad,startPose_.headingRad)) {
    state_=State::AligningHeading; stoppedPose_.Reset();
    centeredSince_=verifySince_=-1;
    status_="Tape detected: final heading outside goal tolerance"; return;
  }
  if (verifySince_<0) verifySince_=m.now;
  if (RetainsTape(line.volts,true)) {
    if (centeredSince_<0) centeredSince_=m.now;
    // Hysteresis retains a candidate; only the full detection threshold can
    // finish the task, together with a settled heading inside goal tolerance.
    if (onTape && stamp>=centeredSince_ &&
        stamp-centeredSince_>=position_driver_config::CENTER_SETTLE_S) {
      state_=State::Complete;
      status_="Tape and critical goal heading confirmed - stopped";
      return;
    }
  } else centeredSince_=-1;
  status_="Tape: heading settled; verifying all four Cobra channels";
  if (m.now-verifySince_>=position_driver_config::CENTER_VERIFY_TIMEOUT_S)
    Fail("Tape lost after stopping/alignment - stopped; check Cobra readings");
}
