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
  const bool coastingToward=toward>robot_geometry::Radians(at::STATIONARY_YAW_DPS) &&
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
  running_=true; found_=fault_=acquired_=false; heading_.Reset();
  centerIntegral_.Reset(); crossIntegral_.Reset();
  centeredSince_=lostSince_=-1;
  status_="Searching robot-right for all four channels on tape";
}
void TapeSearchController::Abort() {
  running_=false; forward_=left_=yaw_=0; heading_.Reset(); centerIntegral_.Reset(); crossIntegral_.Reset();
  status_="Tape centring stopped";
}
void TapeSearchController::Fail(const std::string& reason) { Abort(); fault_=true; status_=reason; }
void TapeSearchController::Update(const MotionInput& m,const double (&levels)[4],const LineReading& line,bool valid,double stamp,bool stationary) {
  const double oldForward=forward_,oldLeft=left_,oldYaw=yaw_; forward_=left_=yaw_=0;
  if (m.stopRequested) { Abort(); return; }
  if (!running_) return;
  if (!m.healthy || !robot_geometry::Finite(m.pose) || !std::isfinite(m.now) || !std::isfinite(m.dt) ||
      !std::isfinite(m.yawRateRadps) || m.dt<=0 || m.dt>localization_config::AUTO_MAX_SAMPLE_GAP_S) {
    Fail("Tape centring: control/IMU unavailable - stopped"); return;
  }
  travel_=std::hypot(m.pose.x_MM-startPose_.x_MM,m.pose.y_MM-startPose_.y_MM);
  const bool fresh=valid && std::isfinite(stamp) && stamp>=started_ && stamp<=m.now &&
      m.now-stamp<=localization_config::SENSOR_STALE_S;
  if (!fresh) {
    heading_.Reset(); centerIntegral_.Reset(); crossIntegral_.Reset();
    centeredSince_=-1; status_="Waiting for fresh valid Cobra data"; return;
  }
  for (double level:levels) if (!std::isfinite(level) || level<0 || level>1) {
    heading_.Reset(); centerIntegral_.Reset(); crossIntegral_.Reset();
    centeredSince_=-1; status_="Waiting for valid Cobra levels"; return;
  }
  const double step=std::min(m.dt,localization_config::AUTO_MAX_CONTROL_STEP_S);
  activeTime_+=m.dt;
  const auto issue=heading_.CheckFeedback(oldYaw,m.yawRateRadps,step);
  if (!issue.empty()) { Fail(issue); return; }
  const double headingError=robot_geometry::Wrap(startPose_.headingRad-m.pose.headingRad);
  yaw_=heading_.Request(headingError,oldYaw,m.yawRateRadps,step,heading_control_config::HEADING_TOLERANCE_RAD);
  if (Centered(line.volts,line.communicationValid)) {
    centerIntegral_.Reset(); crossIntegral_.Reset();
    // Neutral XY first, then verify fresh tape readings while physically still.
    status_="All four channels on tape; stopping and verifying";
    if (stationary && std::fabs(headingError)<=heading_control_config::HEADING_TOLERANCE_RAD) {
      if (centeredSince_<0) centeredSince_=m.now;
      if (stamp>=centeredSince_ && stamp-centeredSince_>=position_driver_config::CENTER_SETTLE_S) {
        found_=true; running_=false; yaw_=0; heading_.Reset();
        status_="All four channels match black calibration - stopped";
      }
    } else centeredSince_=-1;
    return;
  }
  centeredSince_=-1;
  if (travel_>=position_driver_config::SCAN_MAX_TRAVEL_MM || activeTime_>=position_driver_config::SCAN_TIMEOUT_S) {
    Fail("Tape not centred within scan distance/time - stopped"); return;
  }
  const int detected=DetectedChannel(levels,true);
  if (detected>=0) { acquired_=true; lostSince_=-1; }
  else if (acquired_) {
    if (lostSince_<0) lostSince_=m.now;
    if (m.now-lostSince_>=position_driver_config::TAPE_LOST_S) acquired_=false;
  }
  double rightward=position_driver_config::SCAN_SPEED_MMPS;
  if (acquired_) {
    const double low=*std::min_element(levels,levels+4),high=*std::max_element(levels,levels+4);
    const double error=BalanceError(levels);
    if (high-low>=position_driver_config::CENTER_MIN_CONTRAST && std::fabs(error)>=1e-6) {
      const double base=error*position_driver_config::CENTER_KP_MMPS;
      const double correction=centerIntegral_.Update(error,step,position_driver_config::CENTER_KI_MMPS,
          position_driver_config::CENTER_I_LIMIT_MMPS,base,position_driver_config::SCAN_SPEED_MMPS);
      const double magnitude=std::min(position_driver_config::SCAN_SPEED_MMPS,
          std::max(position_driver_config::CENTER_MIN_SPEED_MMPS,std::fabs(base+correction)));
      // Positive balance means the tape is left of centre, so move left to follow it.
      rightward=error>0?-magnitude:magnitude;
    } else {
      // Equal partial levels cannot identify centre. Continue robot-right
      // instead of stopping forever at the old CH1/CH2-only pattern.
      centerIntegral_.Reset();
    }
  } else centerIntegral_.Reset();
  // Hold the starting heading and forward coordinate while scanning laterally.
  const double startAngle=robot_geometry::ArenaAngle(startPose_.headingRad);
  const double crossError=std::cos(startAngle)*(startPose_.x_MM-m.pose.x_MM)+
      std::sin(startAngle)*(startPose_.y_MM-m.pose.y_MM);
  double correction=0;
  if (std::fabs(crossError)>position_driver_config::SCAN_CROSS_DEADBAND_MM) {
    const double base=position_driver_config::SCAN_CROSS_KP*crossError;
    const double integral=crossIntegral_.Update(crossError,step,position_driver_config::SCAN_CROSS_KI,
        position_driver_config::SCAN_CROSS_I_LIMIT_MMPS,base,position_driver_config::SCAN_CROSS_MAX_MMPS);
    correction=std::max(-position_driver_config::SCAN_CROSS_MAX_MMPS,std::min(position_driver_config::SCAN_CROSS_MAX_MMPS,base+integral));
  } else crossIntegral_.Reset();
  const double worldX=std::sin(startAngle)*rightward+std::cos(startAngle)*correction;
  const double worldY=-std::cos(startAngle)*rightward+std::sin(startAngle)*correction;
  const double angle=robot_geometry::ArenaAngle(m.pose.headingRad);
  const double wantedForward=std::cos(angle)*worldX+std::sin(angle)*worldY;
  const double wantedLeft=-std::sin(angle)*worldX+std::cos(angle)*worldY;
  const double df=wantedForward-oldForward,dl=wantedLeft-oldLeft,change=std::hypot(df,dl);
  const double fraction=change>0?std::min(1.0,position_driver_config::SCAN_ACCEL_MMPS2*step/change):1;
  forward_=oldForward+df*fraction; left_=oldLeft+dl*fraction;
  status_=acquired_?"Centring on tape; holding arrival heading":"Scanning robot-right; holding arrival heading";
}
