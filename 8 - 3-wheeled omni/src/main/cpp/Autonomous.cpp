#include "Autonomous.h"
#include "TeleopControl.h"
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
  // Do not accumulate I behind an acceleration-limited yaw request.
  if (oldYaw*error<0) oldYaw=0;
  const double step=acceleration*dt;
  const double available=std::min(limit,std::fabs(oldYaw)+step);
  const double correction=integral_.Update(error,dt,ki,navigation_config::HEADING_I_LIMIT_RADPS,base,available);
  const double request=std::max(-limit,std::min(limit,base+correction));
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

void TapeSearchController::Start(const RobotPose& pose,double now,double initialLeftDirection) {
  startPose_=pose; started_=now; activeTime_=travel_=forward_=left_=yaw_=0;
  centeredSince_=-1; translationRamp_=0; seekDirection_=initialLeftDirection>0?1:-1; tapeSeen_=false;
  state_=State::Approaching; heading_.Reset(); stoppedPose_.Reset();
  status_=seekDirection_<0?"Tape: continuous robot-right seek":"Tape: continuous robot-left seek";
}
void TapeSearchController::Abort() {
  state_=State::Aborted; forward_=left_=yaw_=0;
  heading_.Reset(); stoppedPose_.Reset(); centeredSince_=-1; translationRamp_=0;
  status_="Tape task stopped";
}
void TapeSearchController::Fail(const std::string& reason) { Abort(); state_=State::Fault; status_=reason; }
void TapeSearchController::Update(const MotionInput& m,const LineReading& line,bool valid,double stamp,bool stationary) {
  const double oldLeft=left_,oldYaw=yaw_; forward_=left_=yaw_=0;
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
    state_=State::Approaching; heading_.Reset(); stoppedPose_.Reset(); centeredSince_=-1; translationRamp_=0;
    status_="Tape: neutral; waiting for fresh valid Cobra"; return;
  }
  const double dt=std::min(m.dt,localization_config::AUTO_MAX_CONTROL_STEP_S);
  const auto issue=heading_.CheckFeedback(oldYaw,m.yawRateRadps,dt);
  if (!issue.empty()) { Fail(issue); return; }
  const bool onTape=Centered(line.volts,true);
  const bool headingOK=navigation_detail::HeadingWithinTolerance(m.pose.headingRad,startPose_.headingRad);
  const double error=robot_geometry::Wrap(startPose_.headingRad-m.pose.headingRad);

  if (state_==State::Settling) {
    // The last action is a fresh Cobra/heading check after all motion settles.
    // Any loss resumes continuous correction; a previous detection cannot finish.
    if (!onTape || !headingOK) {
      state_=State::Approaching; stoppedPose_.Reset(); centeredSince_=-1;
    } else {
      if (!stoppedPose_.Update(m.pose,m.now,stationary)) {
        centeredSince_=-1; status_="Tape: neutral while corrected pose settles"; return;
      }
      if (centeredSince_<0) centeredSince_=m.now;
      if (stamp>=centeredSince_ && stamp-centeredSince_>=position_driver_config::CENTER_SETTLE_S) {
        state_=State::Complete; status_="Tape confirmed after position and heading corrections - stopped";
      } else status_="Tape: final fresh Cobra confirmation";
      return;
    }
  }
  activeTime_+=m.dt;
  if (travel_>=position_driver_config::SCAN_MAX_TRAVEL_MM || activeTime_>=position_driver_config::SCAN_TIMEOUT_S) {
    Fail("Tape not found within scan distance/time - stopped"); return;
  }
  const bool visible=SeesTape(line.volts,true);
  tapeSeen_=tapeSeen_ || visible;
  const double balance=LateralBalance(line.volts);
  if (tapeSeen_ && balance>position_driver_config::SCAN_BALANCE_DEADBAND) seekDirection_=1;
  else if (tapeSeen_ && balance<-position_driver_config::SCAN_BALANCE_DEADBAND) seekDirection_=-1;
  // Use exactly the final-position PI gains. Tape only limits yaw rate/ramp;
  // gyro samples, target angle and final heading tolerance remain unchanged.
  yaw_=heading_.Request(error,oldYaw,m.yawRateRadps,dt,heading_control_config::HEADING_TOLERANCE_RAD,
      navigation_config::HEADING_KP,robot_geometry::Radians(position_driver_config::SCAN_MAX_YAW_RATE_DPS),0,
      navigation_config::HEADING_KI,robot_geometry::Radians(position_driver_config::SCAN_YAW_ACCEL_DPS2));
  if (!onTape) {
    // Begin/reverse/recover at the shared minimum. Partial Cobra detection ramps
    // back toward minimum; white floor permits only the small configured rise.
    if (oldLeft==0 || oldLeft*seekDirection_<0) translationRamp_=0;
    else translationRamp_=std::max(0.0,std::min(1.0,translationRamp_+
        (visible?-1:1)*dt/position_driver_config::SCAN_TRANSLATION_RAMP_S));
    const auto request=motor_output::TapeTranslation(seekDirection_,
        1+position_driver_config::SCAN_TRANSLATION_HEADROOM*translationRamp_,yaw_);
    if (!request.valid) { Fail("Tape: PWM floor and cap incompatible - stopped"); return; }
    if (std::fabs(request.yawRadps-yaw_)>1e-9) heading_.ResetIntegral();
    left_=request.leftMMps; yaw_=request.yawRadps;
    // Save the actually applicable yaw, so the next feedback check and ramp
    // cannot treat a clipped correction as a turn that was sent to the motors.
  } else translationRamp_=0;
  if (onTape && headingOK) {
    // Stop on the actual target pattern; do not run a residual ramp through it.
    forward_=left_=yaw_=0; state_=State::Settling;
    heading_.Reset(); stoppedPose_.Reset(); centeredSince_=-1;
    status_="Tape: candidate aligned; starting final stopped confirmation";
  } else status_=tapeSeen_?"Tape: continuous position/yaw recovery until all four channels confirm":
      (seekDirection_<0?"Tape: continuous robot-right seek and heading correction":"Tape: continuous robot-left seek and heading correction");
}
