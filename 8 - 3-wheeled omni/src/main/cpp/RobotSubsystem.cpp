#include "RobotControl.h"

#include <frc/RobotState.h>
#include <frc/DriverStation.h>
#include <frc/shuffleboard/Shuffleboard.h>
#include <frc/shuffleboard/BuiltInWidgets.h>
#include <frc/shuffleboard/SimpleWidget.h>
#include <algorithm>
#include <cmath>
#include <string>
#include <sstream>
#include <iomanip>

namespace {
// Presentation only: keep readable precision without changing control samples.
std::string DisplayNumber(double value,int decimals=1) {
  if (!std::isfinite(value)) return "--";
  std::ostringstream out;
  out<<std::fixed<<std::setprecision(decimals)<<value;
  return out.str();
}
std::string DisplayPose(const RobotPose& pose) {
  return "X="+DisplayNumber(pose.x_MM,0)+" Y="+DisplayNumber(pose.y_MM,0)+
      " H="+DisplayNumber(pose.headingRad*180/robot_geometry::PI,1);
}
std::string DisplayWallInput(double value) {
  // Keep the former std::to_string precision in editable inputs; only remove
  // redundant trailing zeros so preset wall coordinates fit their text tiles.
  std::string text=std::to_string(value);
  if (text.find('.')!=std::string::npos) {
    while (!text.empty() && text.back()=='0') text.pop_back();
    if (!text.empty() && text.back()=='.') text.pop_back();
  }
  return text;
}
}

RobotSubsystem::RobotSubsystem() {
  // CobraCheck starts with the exact user-supplied RobotConfig references.
  // Deliberately do not read a saved calibration file or accept recaptures.
  lastLoopTime_=lastSonarPingTime_=frc::Timer::GetFPGATimestamp();
  hardware_.StopDrive();
  hardware_.StopLift();
}
void RobotSubsystem::InitializeDashboard() {
  InitializeNavigationDashboard();
  InitializeSensingDashboard();
  InitializeManipulatorDashboard();
}
void RobotSubsystem::EnterAutonomous() {
  const bool keepReference=navigation_.HasReference();
  StopAll();
  localization_.SetAutonomousMode(true);
  tapeRoutine_.Enter(); autonomousSession_=true; routineNotice_.clear();
  if (!keepReference) navigation_.Enter();
  navigationSelected_=keepReference;
  peakControlDt_=0;
  if (lift_config::CALIBRATE_ON_FIRST_AUTONOMOUS && !autoLiftInitialized_) BeginLiftCalibration(frc::Timer::GetFPGATimestamp(),true);
}
void RobotSubsystem::StopAll() {
  if (PositionDriverRunning()) StopPositionDriver("Position sequence cancelled by mode/Disable");
  StopAutonomousLift();
  hardware_.StopServos(); servoTeleop_.Disarm();
  liftAutoUp_.SetBoolean(false); liftAutoDown_.SetBoolean(false); liftAutoStop_.SetBoolean(false);
  liftCalibrate_.SetBoolean(false); liftGoHeight_.SetBoolean(false);
  hardware_.SetAutonomousDriveEnabled(false);
  hardware_.StopDrive();

  teleopDrive_.Update(false,false,0,0,0,localization_config::CONTROL_PERIOD_S);
  tapeRoutine_.Abort(); autonomousSession_=false;
  if (navigation_.IsRunning()) navigation_.Abort();
  startTapeLeft_.SetBoolean(false); startTapeRight_.SetBoolean(false); stopTape_.SetBoolean(false);
  initializePose_.SetBoolean(false); goToGoal_.SetBoolean(false); stopNavigation_.SetBoolean(false);
  addPosition_.SetBoolean(false); undoPosition_.SetBoolean(false); clearPositions_.SetBoolean(false);
  localization_.SetAutonomousMode(false);
}
void RobotSubsystem::Periodic() {
  const double now=frc::Timer::GetFPGATimestamp(),dt=now-lastLoopTime_;
  lastLoopTime_=now;
  controlDt_=dt;
  if (std::isfinite(dt)) peakControlDt_=std::max(peakControlDt_,dt);
  const bool enabled=frc::RobotState::IsEnabled();
  hardware_.SampleImu(now); // one coherent raw yaw/rate packet for this control frame
  localization_.UpdateOdometry(dt,now);
  // Live sensing at 20 Hz; classification always uses supplied calibration.
  if (lastSensorTime_<0 || now-lastSensorTime_>=localization_config::SENSOR_UPDATE_PERIOD_S) {
    line_=hardware_.ReadLine();
    for (int i=0;i<localization_config::IR_COUNT;++i) irReading_[i]=hardware_.ReadIr(i);
    lastSensorTime_=now;
    // No calibration requests, regardless of Control Station mode.
    cobraCheck_.Update(line_,now);
  }
  UpdateSonarPoll(now);
  bool outputsZero=true;
  for (int i=0;i<localization_config::WHEEL_COUNT;++i) outputsZero=outputsZero && hardware_.GetWheelCommand(i)==0;
  const double bodySpeed=std::hypot(localization_.GetBodyVelocityX_MMps(),localization_.GetBodyVelocityY_MMps());
  const double yawSpeed=localization_.YawRateDegreesPerSecond();
  const bool still=outputsZero && std::isfinite(bodySpeed) && std::isfinite(yawSpeed) &&
      bodySpeed<=heading_control_config::STATIONARY_SPEED_MMPS && std::fabs(yawSpeed)<=heading_control_config::STATIONARY_YAW_DPS;
  if (!still) driveStoppedSince_=-1;
  else if (driveStoppedSince_<0) driveStoppedSince_=now;
  UpdateStartingAreaSelection();
  EditPositionQueue();
  const auto pressed=[](nt::NetworkTableEntry& entry) {
    const bool value=entry.GetBoolean(false);
    if (value) entry.SetBoolean(false);
    return value;
  };
  const bool startLeft=pressed(startTapeLeft_),startRight=pressed(startTapeRight_);
  const bool stopTape=pressed(stopTape_),reference=pressed(initializePose_);
  const bool run=pressed(goToGoal_),stopNav=pressed(stopNavigation_);
  if (enabled && frc::RobotState::IsAutonomous() && !frc::RobotState::IsTest()) {
    if (stopNav) {
      StopPositionDriver("Position sequence stopped");
      tapeRoutine_.Abort();
      if (navigation_.IsRunning()) navigation_.Abort();
      if (autoLiftStartupActive_ || liftCalibration_.Running()) StopAutonomousLift();
    } else if (stopTape) {
      tapeRoutine_.Abort();
      if (positionStage_==PositionStage::Scan) StopPositionDriver("Tape search stopped");
    } else if (run || PositionDriverRunning()) {
      if ((startLeft || startRight || reference) && PositionDriverRunning())
        routineNotice_="Position sequence running; Stop before changing task";
      UpdatePositionDriver(now,dt,run);
    } else if (liftCalibration_.Running() || autoLiftStartupActive_) {
      hardware_.SetAutonomousDriveEnabled(false); hardware_.StopDrive();
      routineNotice_="First Autonomous: calibrating lift and raising above front sonar";
    } else if (reference) {
      if (tapeRoutine_.IsRunning()) routineNotice_="Stop tape task before initializing";
      else { positionStage_=PositionStage::Idle; navigationSelected_=true; routineNotice_.clear(); UpdateNavigation(now,dt,true); }
    } else if (startLeft || startRight) {
      if (navigation_.IsRunning()) routineNotice_="Stop navigation before starting tape task";
      else {
        navigationSelected_=false; navigation_.Enter();
        UpdateTapeRoutine(now,dt,startLeft,startRight,false);
      }
    } else if (navigationSelected_) UpdateNavigation(now,dt);
    else UpdateTapeRoutine(now,dt,false,false,false);
    if (stopNav || stopTape) { hardware_.SetAutonomousDriveEnabled(false); hardware_.StopDrive(); }
  } else {
    if (autonomousSession_) StopAll();
    if (stopNav) { StopPositionDriver("Position sequence stopped"); navigation_.Abort(); }
    if (stopTape) tapeRoutine_.Abort();
    if (!enabled && (reference || (navigationSelected_ && navigation_.GetState()==GoalNavigationRoutine::State::Reference))) {
      if (reference) positionStage_=PositionStage::Idle;
      navigationSelected_=true; routineNotice_.clear(); UpdateNavigation(now,dt,reference);
    } else if (reference) routineNotice_="Disable robot or enable Autonomous to initialize";
    if (run || startLeft || startRight) routineNotice_="Enable Autonomous, then press Run or a tape test";
    if (liftCalibration_.Running()) {
      hardware_.StopDrive();
      teleopDrive_.Update(false,false,0,0,0,localization_config::CONTROL_PERIOD_S);
    } else UpdateTeleopDrive(dt);
  }
  UpdateLift(now); // independent of chassis/IMU; both modes share endpoint stops
  UpdateTeleopServos();
}

bool RobotSubsystem::StartAutonomousLift(int direction) {
  if (!autonomousSession_ || !frc::RobotState::IsAutonomous() || (direction!=1 && direction!=-1)) return false;
  return SetLiftTargetMM(direction>0?lift_config::TRAVEL_MM:0);
}
bool RobotSubsystem::SetLiftTargetMM(double heightMM) {
  const bool allowed=frc::DriverStation::GetInstance().IsDSAttached() && frc::RobotState::IsEnabled() &&
      !frc::RobotState::IsTest() && (frc::RobotState::IsOperatorControl() || (frc::RobotState::IsAutonomous() && autonomousSession_));
  if (!allowed || liftCalibration_.Running()) { liftNotice_="Enable Teleop/Auto; finish calibration first"; return false; }
  if (!lift_.HasLowerReference()) { liftNotice_="Home lift: calibrate or D-pad down first"; return false; }
  if (!liftPosition_.MoveTo(heightMM)) { liftNotice_=liftPosition_.Status(); hardware_.StopLift(); return false; }
  liftTargetHeight_.SetDouble(heightMM); liftManualDirection_=0; liftNotice_.clear();
  return true;
}
void RobotSubsystem::StopAutonomousLift() {
  autoLiftStartupActive_=false;
  liftCalibration_.Abort(); liftPosition_.Stop();
  liftManualDirection_=0; lift_.Stop(); hardware_.StopLift(); liftNotice_.clear();
}
void RobotSubsystem::UpdateLift(double now) {
  const bool attached=frc::DriverStation::GetInstance().IsDSAttached();
  const bool enabled=attached && frc::RobotState::IsEnabled() && !frc::RobotState::IsTest();
  const bool autonomous=enabled && frc::RobotState::IsAutonomous() && autonomousSession_;
  const bool teleop=enabled && frc::RobotState::IsOperatorControl();
  const bool allowed=autonomous || teleop;
  const bool upper=hardware_.LiftUpperPressed(),lower=hardware_.LiftLowerPressed();
  const double raw=hardware_.GetLiftEncoderRaw();
  // The endpoint observer uses the actual prior hardware command, including
  // normal variable PWM. Observations continue while Disabled without moving.
  lift_.ObserveEncoder(hardware_.GetLiftCommand()==0,upper,lower,raw,now);
  const bool up=liftAutoUp_.GetBoolean(false),down=liftAutoDown_.GetBoolean(false),stop=liftAutoStop_.GetBoolean(false);
  const bool calibrate=liftCalibrate_.GetBoolean(false),go=liftGoHeight_.GetBoolean(false);
  if (up) liftAutoUp_.SetBoolean(false);
  if (down) liftAutoDown_.SetBoolean(false);
  if (stop) liftAutoStop_.SetBoolean(false);
  if (calibrate) liftCalibrate_.SetBoolean(false);
  if (go) liftGoHeight_.SetBoolean(false);
  if (!allowed || stop || (up && down) || (calibrate && (up || down || go))) {
    StopAutonomousLift(); return;
  }
  if (calibrate && !liftCalibration_.Running()) {
    if (PositionDriverRunning()) StopPositionDriver("Position sequence stopped for lift calibration");
    BeginLiftCalibration(now,autonomous && !autoLiftInitialized_);
  }
  if (liftCalibration_.Running()) {
    liftCalibration_.Update(allowed,upper,lower,raw,now);
    if (liftCalibration_.Complete()) {
      lift_.SetCalibratedStroke(liftCalibration_.MeanCounts()); // diagnostic span only; mm scale stays 200/3806
      // The constant-duty cycles establish zero at bottom; normal closed-loop
      // control then raises the lift to its configured default, without a click.
      SetLiftTargetMM(lift_config::DEFAULT_HEIGHT_MM);
    }
    hardware_.SetLiftDirection(liftCalibration_.Direction(),autonomous);
    return;
  }
  if (autoLiftStartupActive_) {
    if (!liftCalibration_.Complete()) {
      autoLiftStartupActive_=false;
      liftNotice_="Automatic calibration did not complete; press Calibrate lift to retry";
    } else if (FrontSonarClearNow()) {
      autoLiftInitialized_=true; autoLiftStartupActive_=false;
      routineNotice_.clear();
    }
  }
  if ((go || up || down) && !autoLiftStartupActive_) {
    const double target=up?lift_config::TRAVEL_MM:(down?0:liftTargetHeight_.GetDouble(0));
    SetLiftTargetMM(target);
  }
  const bool controller=teleop && driver_.GetPOVCount()>0;
  const int pov=controller?driver_.GetPOV():-1;
  const int manual=pov==0?1:(pov==180?-1:0);
  if (manual) {
    liftNotice_.clear();
    if (lift_.HasLowerReference()) {
      if (manual!=liftManualDirection_) {
        liftPosition_.MoveTo(manual>0?lift_config::TRAVEL_MM:0);
        liftTargetHeight_.SetDouble(liftPosition_.TargetMM());
      }
    } else {
      liftPosition_.JogUnreferenced(allowed,manual,upper,lower,controlDt_);
      liftManualDirection_=manual;
      hardware_.SetLiftPwm(liftPosition_.Output(),autonomous); return;
    }
  } else if (liftManualDirection_!=0) {
    liftPosition_.StopAt(lift_.HeightMM(raw));
    if (lift_.HasLowerReference()) liftTargetHeight_.SetDouble(liftPosition_.TargetMM());
  }
  liftManualDirection_=manual;
  liftPosition_.Update(allowed,lift_.HasLowerReference(),lift_.HeightMM(raw),upper,lower,controlDt_);
  hardware_.SetLiftPwm(liftPosition_.Output(),autonomous);
}
void RobotSubsystem::UpdateTeleopServos() {
  const bool attached=frc::DriverStation::GetInstance().IsDSAttached();
  const bool allowed=attached && frc::RobotState::IsEnabled() && frc::RobotState::IsOperatorControl() && !frc::RobotState::IsTest();
  const int buttons=attached?driver_.GetButtonCount():0;
  const bool present=buttons>=servo_config::TRIANGLE_BUTTON && buttons>=servo_config::L1_BUTTON && buttons>=servo_config::R1_BUTTON;
  servoTeleop_.Update(allowed,present,
      present && driver_.GetRawButton(servo_config::TRIANGLE_BUTTON),
      present && driver_.GetRawButton(servo_config::L1_BUTTON),present && driver_.GetRawButton(servo_config::R1_BUTTON));
  for (int i=0;i<2;++i) hardware_.SetServoAngle(i,servoTeleop_.TargetDegrees(i),servoTeleop_.OutputEnabled(i));
}
NavigationInput RobotSubsystem::NavigationSample(double now,double dt,bool referenceOnly) {
  NavigationInput in;
  in.driveOutputsZero=true;
  for (int i=0;i<localization_config::WHEEL_COUNT;++i)
    in.driveOutputsZero=in.driveOutputsZero && hardware_.GetWheelCommand(i)==0;
  in.stoppedSince=driveStoppedSince_;
  const bool station=frc::DriverStation::GetInstance().IsDSAttached(),imu=hardware_.IsImuConnected();
  // A sensor reset can recover old odometry faults; it still requires live IMU,
  // Control Station and valid clock/range samples. Travel requires full odometry.
  const bool calibrating=!hardware_.IsImuReady(),odometry=referenceOnly || localization_.IsHealthy();
  in.motion={localization_.GetPose(),now,dt,
      imu && !calibrating && odometry && station,false,false,
      robot_geometry::Radians(localization_.YawRateDegreesPerSecond())};
  in.forwardMMps=localization_.GetBodyVelocityX_MMps(); in.leftMMps=localization_.GetBodyVelocityY_MMps();
  if (!station) in.healthIssue="Control Station disconnected";
  else if (!imu) in.healthIssue="IMU disconnected";
  else if (calibrating) in.healthIssue=hardware_.GetImuStatus();
  else if (!odometry) in.healthIssue=std::string("Odometry: ")+localization_.OdometryFaultReason();
  in.rangeMM[0]=irReading_[0].distanceMM; in.valid[0]=irReading_[0].valid; in.stamp[0]=lastSensorTime_;
  in.rangeMM[2]=irReading_[1].distanceMM; in.valid[2]=irReading_[1].valid; in.stamp[2]=lastSensorTime_;
  in.rangeMM[1]=sonarRanges_MM_[1]; in.valid[1]=sonarRangeValid_[1]; in.stamp[1]=sonarReadTime_[1];
  in.rangeMM[3]=sonarRanges_MM_[0]; in.valid[3]=sonarRangeValid_[0] && frontSampleClear_ && FrontSonarClearNow(); in.stamp[3]=sonarReadTime_[0];
  return in;
}
void RobotSubsystem::UpdateNavigation(double now,double dt,bool reference) {
  const bool referenceOnly=reference || navigation_.GetState()==GoalNavigationRoutine::State::Reference;
  auto in=NavigationSample(now,dt,referenceOnly);
  if (reference) {
    if (navigation_.IsRunning() && navigation_.GetState()!=GoalNavigationRoutine::State::Reference)
      routineNotice_="Stop before reinitializing";
    else {
      PoseInitialization settings;
      settings.xMM=initialX_.GetString("-"); settings.yMM=initialY_.GetString("-");
      settings.headingDeg=initialHeading_.GetString("-");
      settings.useArea=position_driver_config::ValidPosition(selectedStartingArea_);
      if (settings.useArea) {
        const auto seed=position_driver_config::Position(selectedStartingArea_);
        settings.areaPose={seed.xMM,seed.yMM,robot_geometry::Radians(seed.headingDeg)};
      }
      if (navigation_.InitializePose(settings))
        initializedSource_=selectedStartingArea_<navigation_config::GOAL_COUNT?selectedStartingArea_:-1;
    }
  }
  if (hardware_.HasDriveFault() && navigation_.GetState()==GoalNavigationRoutine::State::Driving)
    navigation_.Fail(hardware_.GetDriveStatus());
  const bool wasComplete=navigation_.GetState()==GoalNavigationRoutine::State::Complete;
  navigation_.Update(in);
  if (!wasComplete && navigation_.GetState()==GoalNavigationRoutine::State::Complete)
    initializedSource_=activeGoal_>=0 && activeGoal_<navigation_config::GOAL_COUNT?activeGoal_:-1;
  localization_.CorrectAutonomousPosition(navigation_.PositionCorrection());
  if (navigation_.NeedsPoseReset()) {
    localization_.ApplyReference(navigation_.RequestedPose(),navigation_.NeedsHeadingReset());
    navigation_.ConfirmReference();
  }
  const bool drive=navigation_.GetState()==GoalNavigationRoutine::State::Driving;
  hardware_.SetAutonomousDriveEnabled(drive);
  if (drive) {
    hardware_.DriveAutonomousRobotRelative(navigation_.Forward(),navigation_.Left(),navigation_.Yaw(),
        localization_config::TELEOP_MAX_MOTOR_OUTPUT,dt);
    if (hardware_.HasDriveFault()) {
      navigation_.Fail(hardware_.GetDriveStatus());
      hardware_.SetAutonomousDriveEnabled(false); hardware_.StopDrive();
    }
  } else hardware_.StopDrive();
}

void RobotSubsystem::UpdateTapeRoutine(double now,double dt,bool startLeft,bool startRight,bool stop) {
  bool start=startLeft!=startRight;
  if (stop) { start=false; routineNotice_.clear(); }
  else if (startLeft && startRight) routineNotice_="Choose one approach: both start requests ignored";
  else if (start && tapeRoutine_.IsRunning()) {
    start=false; routineNotice_="Start ignored: tape task already running; Stop before changing approach";
  } else if (start) routineNotice_.clear();
  TapeRoutineInput in;
  // Actual body velocity and sustained pose tolerances govern completion.
  in.motion={localization_.GetPose(),now,dt,
      hardware_.IsImuReady() && localization_.IsHealthy() &&
          frc::DriverStation::GetInstance().IsDSAttached(),
      start,stop,robot_geometry::Radians(localization_.YawRateDegreesPerSecond())};
  in.leftRangeMM=irReading_[0].distanceMM; in.leftValid=irReading_[0].valid; in.leftTime=lastSensorTime_;
  in.rearRangeMM=sonarRanges_MM_[1]; in.rearValid=sonarRangeValid_[1]; in.rearTime=sonarReadTime_[1];
  in.line=line_; in.cobraTime=lastSensorTime_; in.cobraCalibrated=cobraCheck_.Ready();
  in.bodyForwardMMps=localization_.GetBodyVelocityX_MMps();
  in.bodyLeftMMps=localization_.GetBodyVelocityY_MMps();
  in.driveOutputsZero=true;
  for (int i=0;i<localization_config::WHEEL_COUNT;++i)
    in.driveOutputsZero=in.driveOutputsZero && hardware_.GetWheelCommand(i)==0;
  in.stoppedSince=driveStoppedSince_;
  in.approach=startRight?TapeApproach::FromRight:TapeApproach::FromLeft;
  for (int i=0;i<4;++i) in.blackLevel[i]=cobraCheck_.BlackLevel(i);
  if (hardware_.HasDriveFault() && tapeRoutine_.IsRunning()) tapeRoutine_.Fail(hardware_.GetDriveStatus());
  tapeRoutine_.Update(in);
  if (tapeRoutine_.NeedsPoseReset()) {
    const auto& pose=tapeRoutine_.GetReferencePose();
    localization_.Reset(pose.x_MM,pose.y_MM,pose.headingRad*180/robot_geometry::PI);
    tapeRoutine_.ConfirmPoseReset(now);
  }
  hardware_.SetAutonomousDriveEnabled(tapeRoutine_.IsRunning());
  if (tapeRoutine_.IsRunning()) {
    hardware_.DriveAutonomousRobotRelative(tapeRoutine_.GetForwardMMps(),tapeRoutine_.GetLeftMMps(),
        tapeRoutine_.GetYawRadps(),localization_config::TELEOP_MAX_MOTOR_OUTPUT,dt);
    if (hardware_.HasDriveFault()) {
      tapeRoutine_.Fail(hardware_.GetDriveStatus()); hardware_.SetAutonomousDriveEnabled(false); hardware_.StopDrive();
    }
  } else hardware_.StopDrive();
}

void RobotSubsystem::UpdateTeleopDrive(double dt) {
  auto& ds=frc::DriverStation::GetInstance();
  const bool attached=ds.IsDSAttached();
  const int xAxis=localization_config::DRIVER_LEFT_X_AXIS;
  const int yAxis=localization_config::DRIVER_LEFT_Y_AXIS;
  const int rightXAxis=localization_config::DRIVER_RIGHT_X_AXIS;
  const int axes=attached?driver_.GetAxisCount():0;
  const bool axesPresent=xAxis>=0 && yAxis>=0 && rightXAxis>=0 &&
      xAxis!=yAxis && rightXAxis!=xAxis && rightXAxis!=yAxis &&
      axes>std::max(rightXAxis,std::max(xAxis,yAxis));
  driverConnected_=attached && axesPresent;
  driverRawX_=axesPresent?driver_.GetRawAxis(xAxis):0;
  driverRawY_=axesPresent?driver_.GetRawAxis(yAxis):0;
  driverRightX_=axesPresent?driver_.GetRawAxis(rightXAxis):0;
  const bool allowed=localization_config::TELEOP_DRIVE_ENABLED &&
      frc::RobotState::IsEnabled() && frc::RobotState::IsOperatorControl() && !frc::RobotState::IsTest();
  teleopDrive_.Update(allowed,driverConnected_,driverRawX_,driverRawY_,driverRightX_,dt);
  if (allowed && teleopDrive_.IsArmed()) {
    // Teleop yaw comes only from right X; the gyro is observed for odometry only.
    hardware_.DriveTeleopRobotRelative(teleopDrive_.GetForwardMMps(),teleopDrive_.GetLeftMMps(),
        teleopDrive_.GetYawRateRadps(),
        localization_config::TELEOP_MAX_MOTOR_OUTPUT,dt);
  } else {
    hardware_.StopDrive();
  }
}

void RobotSubsystem::UpdateSonarPoll(double now) {
  for (int i=0;i<localization_config::SONAR_COUNT;++i) {
    if (now-sonarReadTime_[i]>localization_config::SONAR_READING_STALE_S) {
      sonarRanges_MM_[i]=-1; sonarRangeValid_[i]=false;
    }
  }
  // Sensor diagnostics remain live while Disabled; motor enable gates are
  // independent. Keep staggering pings to avoid acoustic crosstalk.
  if (sonarAwaitingEcho_) {
    if (now-sonarPingTime_<localization_config::SONAR_ECHO_SETTLE_S) return;
    const int i=nextSonarIndex_;
    const double range=hardware_.GetSonarRangeMM(i);
    // Range belongs to the ping pose, not the later counter-read pose.
    sonarReadTime_[i]=sonarPingTime_;
    if (i==0) frontSampleClear_=frontClearAtPing_ && FrontSonarClearNow();
    sonarRangeValid_[i]=hardware_.IsSonarRangeValid(i) && std::isfinite(range) &&
        range>=localization_config::SONAR_MIN_RANGE_MM && range<=localization_config::SONAR_MAX_RANGE_MM;
    sonarRanges_MM_[i]=sonarRangeValid_[i]?range:-1;
    nextSonarIndex_=(i+1)%localization_config::SONAR_COUNT;
    sonarAwaitingEcho_=false; lastSonarPingTime_=now;
  } else if (now-lastSonarPingTime_>=localization_config::SONAR_PING_SPACING_S) {
    if (nextSonarIndex_==0) frontClearAtPing_=FrontSonarClearNow();
    hardware_.PingSonar(nextSonarIndex_); sonarPingTime_=now; sonarAwaitingEcho_=true;
  }
}
bool RobotSubsystem::FrontSonarClearNow() {
  return lift_config::FrontSonarClear(lift_.HasLowerReference(),lift_.HeightMM(hardware_.GetLiftEncoderRaw()),
      hardware_.LiftUpperPressed(),hardware_.LiftLowerPressed());
}
void RobotSubsystem::BeginLiftCalibration(double now,bool automatic) {
  StopAutonomousLift();
  if (navigation_.IsRunning()) navigation_.Abort();
  tapeRoutine_.Abort(); hardware_.SetAutonomousDriveEnabled(false); hardware_.StopDrive();
  teleopDrive_.Update(false,false,0,0,0,localization_config::CONTROL_PERIOD_S);
  liftTargetHeight_.SetDouble(lift_config::DEFAULT_HEIGHT_MM);
  liftPosition_.StopAt(lift_config::DEFAULT_HEIGHT_MM);
  autoLiftStartupActive_=automatic;
  liftCalibration_.Start(now);
}
void RobotSubsystem::InitializeManipulatorDashboard() {
  auto& tab=frc::Shuffleboard::GetTab("Manipulator");
  tab.AddString("Lift status",[this] {
    return liftNotice_.empty()?std::string(liftPosition_.Status()):liftNotice_;
  }).WithPosition(0,0).WithSize(4,1);
  tab.AddString("Calibration",[this] {
    return std::string(liftCalibration_.Status())+" | "+
        std::to_string(liftCalibration_.UpCount()+liftCalibration_.DownCount())+"/"+
        std::to_string(2*lift_config::CALIBRATION_PASSES_PER_DIRECTION);
  }).WithPosition(4,0).WithSize(4,1);
  tab.AddString("Height mm",[this] {
    return lift_.HasLowerReference()?DisplayNumber(lift_.HeightMM(hardware_.GetLiftEncoderRaw())):std::string("--");
  }).WithPosition(0,1).WithSize(2,1);
  liftTargetHeight_=tab.Add("Target mm",lift_config::DEFAULT_HEIGHT_MM).WithPosition(2,1).WithSize(2,1).GetEntry();
  tab.AddString("Error mm",[this] {
    return lift_.HasLowerReference()?DisplayNumber(liftPosition_.TargetMM()-lift_.HeightMM(hardware_.GetLiftEncoderRaw())):std::string("--");
  }).WithPosition(4,1).WithSize(2,1);
  tab.AddString("M3 PWM %",[this] { return DisplayNumber(hardware_.GetLiftCommand()*100,0); })
      .WithPosition(6,1).WithSize(2,1);
  liftGoHeight_=tab.Add("Go to height",false).WithWidget(frc::BuiltInWidgets::kToggleButton)
      .WithPosition(0,2).WithSize(2,1).GetEntry();
  liftCalibrate_=tab.Add("Calibrate lift",false).WithWidget(frc::BuiltInWidgets::kToggleButton)
      .WithPosition(2,2).WithSize(2,1).GetEntry();
  liftAutoStop_=tab.Add("Stop lift",false).WithWidget(frc::BuiltInWidgets::kToggleButton)
      .WithPosition(4,2).WithSize(2,1).GetEntry();
  tab.AddBoolean("Zero known",[this] { return lift_.HasLowerReference(); }).WithPosition(6,2).WithSize(1,1);
  tab.AddBoolean("At height",[this] { return liftPosition_.Reached(); }).WithPosition(7,2).WithSize(1,1);
  tab.AddBoolean("Upper",[this] { return hardware_.LiftUpperPressed(); }).WithPosition(0,3).WithSize(1,1);
  tab.AddBoolean("Bottom",[this] { return hardware_.LiftLowerPressed(); }).WithPosition(1,3).WithSize(1,1);
  liftAutoDown_=tab.Add("Go 0",false).WithWidget(frc::BuiltInWidgets::kToggleButton)
      .WithPosition(2,3).WithSize(1,1).GetEntry();
  liftAutoUp_=tab.Add("Go top",false).WithWidget(frc::BuiltInWidgets::kToggleButton)
      .WithPosition(3,3).WithSize(1,1).GetEntry();
  tab.AddString("Triangle deg",[this] { return DisplayNumber(servoTeleop_.TargetDegrees(1),0); })
      .WithPosition(4,3).WithSize(1,1);
  tab.AddBoolean("Flex10 on",[this] { return servoTeleop_.OutputEnabled(1); }).WithPosition(5,3).WithSize(1,1);
  tab.AddString("L1 R1 deg",[this] { return DisplayNumber(servoTeleop_.TargetDegrees(0),0); })
      .WithPosition(6,3).WithSize(1,1);
  tab.AddBoolean("Flex11 on",[this] { return servoTeleop_.OutputEnabled(0); }).WithPosition(7,3).WithSize(1,1);
  liftAutoUp_.SetBoolean(false); liftAutoDown_.SetBoolean(false); liftAutoStop_.SetBoolean(false);
  liftCalibrate_.SetBoolean(false); liftGoHeight_.SetBoolean(false);
}
void RobotSubsystem::InitializeSensingDashboard() {
  auto& tab=frc::Shuffleboard::GetTab("Sensing");
  for (int i=0;i<localization_config::SONAR_COUNT;++i) {
    const std::string name=std::string(localization_config::SONARS[i].name);
    tab.AddString(name+" sonar mm",[this,i] {
      return sonarRangeValid_[i]?DisplayNumber(sonarRanges_MM_[i]):std::string("--");
    }).WithPosition(i*3,0).WithSize(2,1);
    tab.AddBoolean(name+" valid",[this,i] { return sonarRangeValid_[i]; }).WithPosition(i*3+2,0).WithSize(1,1);
  }
  tab.AddBoolean("Front ref clear",[this] { return FrontSonarClearNow(); }).WithPosition(6,0).WithSize(1,1);
  tab.AddBoolean("Cobra ready",[this] { return cobraCheck_.Ready() && line_.communicationValid; }).WithPosition(7,0).WithSize(1,1);
  for (int i=0;i<localization_config::IR_COUNT;++i) {
    const std::string name=i==0?"Left IR":"Right IR";
    tab.AddString(name+" mm",[this,i] {
      const bool fresh=lastSensorTime_>=0 &&
          frc::Timer::GetFPGATimestamp()-lastSensorTime_<=localization_config::SENSOR_STALE_S;
      return fresh && irReading_[i].valid?DisplayNumber(irReading_[i].distanceMM):std::string("--");
    }).WithPosition(i*3,1).WithSize(2,1);
    tab.AddBoolean(name+" valid",[this,i] {
      return irReading_[i].valid && lastSensorTime_>=0 &&
          frc::Timer::GetFPGATimestamp()-lastSensorTime_<=localization_config::SENSOR_STALE_S;
    }).WithPosition(i*3+2,1).WithSize(1,1);
  }
  tab.AddBoolean("IMU ready",[this] { return hardware_.IsImuReady(); }).WithPosition(6,1).WithSize(1,1);
  tab.AddBoolean("Odometry",[this] { return localization_.IsHealthy(); }).WithPosition(7,1).WithSize(1,1);
  for (int i=0;i<4;++i) {
    tab.AddString("Cobra CH"+std::to_string(i)+" V + tape",[this,i] {
      if (!line_.communicationValid || !cobraCheck_.ChannelReadingValid(i)) return std::string("-- / invalid");
      if (!cobraCheck_.Ready() || !cobraCheck_.VoltagesValid()) return DisplayNumber(line_.volts[i],3)+" / unknown";
      return DisplayNumber(line_.volts[i],3)+(cobraCheck_.IsBlack(i)?" / black":" / white");
    }).WithPosition(i*2,2).WithSize(2,1);
  }
  startTapeLeft_=tab.Add("Tape from left",false).WithWidget(frc::BuiltInWidgets::kToggleButton)
      .WithPosition(0,3).WithSize(2,1).GetEntry();
  startTapeRight_=tab.Add("Tape from right",false).WithWidget(frc::BuiltInWidgets::kToggleButton)
      .WithPosition(2,3).WithSize(2,1).GetEntry();
  stopTape_=tab.Add("Stop tape",false).WithWidget(frc::BuiltInWidgets::kToggleButton)
      .WithPosition(4,3).WithSize(1,1).GetEntry();
  tab.AddString("Tape task",[this] {
    if (positionStage_==PositionStage::Scan || tapeSearch_.Found()) return tapeSearch_.Status();
    return !navigationSelected_ && !routineNotice_.empty()?routineNotice_:std::string(tapeRoutine_.GetStatus());
  }).WithPosition(5,3).WithSize(3,1);
  startTapeLeft_.SetBoolean(false); startTapeRight_.SetBoolean(false); stopTape_.SetBoolean(false);
}
void RobotSubsystem::UpdateStartingAreaSelection() {
  if (PositionDriverRunning() || navigation_.IsRunning()) return;
  const int selected=startingAreaChooser_.GetSelected();
  if (selected<0 || selected>position_driver_config::POSITION_COUNT || selected==selectedStartingArea_) return;
  navigation_.Enter(); initializedSource_=-1; selectedStartingArea_=selected;
  positionStage_=PositionStage::Idle; routineNotice_.clear();
  if (!position_driver_config::ValidPosition(selected)) return; // manual/current pose retains wall fields
  initialX_.SetString(DisplayWallInput(position_driver_config::WallX(selected)));
  initialY_.SetString(position_driver_config::HasWallY(selected)?DisplayWallInput(position_driver_config::WallY(selected)):"-");
  // Heading remains an explicit operator input: '-' keeps the live gyro reference.
}
void RobotSubsystem::InitializeNavigationDashboard() {
  auto& tab=frc::Shuffleboard::GetTab("Navigation");
  tab.AddString("Pose X Y mm H deg",[this] {
    return DisplayPose(positionStage_==PositionStage::Driving || positionStage_==PositionStage::Scan?
        navigation_.ControlPose():localization_.GetPose());
  }).WithPosition(0,0).WithSize(2,1);
  for (int i=0;i<localization_config::WHEEL_COUNT;++i) {
    const std::string port="M"+std::to_string(localization_config::WHEEL_TITAN_PORT[i]);
    tab.AddString(port+" count mmps PWM%",[this,i] {
      return DisplayNumber(hardware_.GetWheelEncoderRaw(i),0)+" / "+
          DisplayNumber(hardware_.GetWheelMeasuredMMps(i),0)+" / "+DisplayNumber(hardware_.GetWheelCommand(i)*100,0);
    }).WithPosition(2+2*i,0).WithSize(2,1);
  }
  tab.AddString("Navigation P8-r51",[this] {
    if (hardware_.HasDriveFault()) return hardware_.GetDriveStatus();
    if (autoLiftStartupActive_) return std::string("First Auto: calibrating lift / raising to clear sonar");
    if (!routineNotice_.empty()) return routineNotice_;
    if (PositionDriverRunning() || positionStage_==PositionStage::Complete || positionStage_==PositionStage::Stopped)
      return positionStatus_;
    if (frc::RobotState::IsOperatorControl()) return std::string(teleopDrive_.GetStatus());
    return navigation_.HasReference()?navigation_.Status():navigation_.InitializationStatus();
  }).WithPosition(0,1).WithSize(4,1);
  for (int i=0;i<position_driver_config::POSITION_COUNT;++i) {
    const auto pose=position_driver_config::Position(i);
    const std::string label=std::string(pose.name)+" ("+DisplayNumber(pose.xMM,0)+","+
        DisplayNumber(pose.yMM,0)+","+DisplayNumber(pose.headingDeg,0)+")";
    if (i==navigation_config::STORAGE_LEFT) positionChooser_.SetDefaultOption(label,i);
    else positionChooser_.AddOption(label,i);
    if (i==navigation_config::START) startingAreaChooser_.SetDefaultOption(label,i);
    else startingAreaChooser_.AddOption(label,i);
  }
  startingAreaChooser_.AddOption("Current pose / manual walls",position_driver_config::POSITION_COUNT);
  tab.Add("Start near",startingAreaChooser_).WithWidget(frc::BuiltInWidgets::kComboBoxChooser)
      .WithPosition(4,1).WithSize(3,1);
  initializePose_=tab.Add("Initialize",false).WithWidget(frc::BuiltInWidgets::kToggleButton)
      .WithPosition(7,1).WithSize(1,1).GetEntry();
  tab.Add("Next position",positionChooser_).WithWidget(frc::BuiltInWidgets::kComboBoxChooser)
      .WithPosition(0,2).WithSize(3,1);
  addPosition_=tab.Add("Add",false).WithWidget(frc::BuiltInWidgets::kToggleButton)
      .WithPosition(3,2).WithSize(1,1).GetEntry();
  undoPosition_=tab.Add("Undo",false).WithWidget(frc::BuiltInWidgets::kToggleButton)
      .WithPosition(4,2).WithSize(1,1).GetEntry();
  clearPositions_=tab.Add("Clear",false).WithWidget(frc::BuiltInWidgets::kToggleButton)
      .WithPosition(5,2).WithSize(1,1).GetEntry();
  goToGoal_=tab.Add("Run",false).WithWidget(frc::BuiltInWidgets::kToggleButton)
      .WithPosition(6,2).WithSize(1,1).GetEntry();
  stopNavigation_=tab.Add("Stop",false).WithWidget(frc::BuiltInWidgets::kToggleButton)
      .WithPosition(7,2).WithSize(1,1).GetEntry();
  pendingPositions_.assign(std::begin(position_driver_config::DEFAULT_ROUTE),std::end(position_driver_config::DEFAULT_ROUTE));
  tab.AddString("Queued positions",[this] {
    std::string list;
    for (int id:pendingPositions_) {
      if (!list.empty()) list+=" > ";
      list+=position_driver_config::Position(id).name;
    }
    return list.empty()?std::string("Empty: Run uses Next position"):list;
  }).WithPosition(0,3).WithSize(4,1);
  initialX_=tab.Add("Wall X mm(-)",wpi::Twine("-")).WithWidget(frc::BuiltInWidgets::kTextView)
      .WithPosition(4,3).WithSize(1,1).GetEntry();
  initialY_=tab.Add("Wall Y mm(-)",wpi::Twine("-")).WithWidget(frc::BuiltInWidgets::kTextView)
      .WithPosition(5,3).WithSize(1,1).GetEntry();
  initialHeading_=tab.Add("Start deg(-)",wpi::Twine("-")).WithWidget(frc::BuiltInWidgets::kTextView)
      .WithPosition(6,3).WithSize(1,1).GetEntry();
  tapeAfterRoute_=tab.Add("Tape at end",position_driver_config::TAPE_AFTER_ROUTE_DEFAULT)
      .WithWidget(frc::BuiltInWidgets::kToggleButton).WithPosition(7,3).WithSize(1,1).GetEntry();
  UpdateStartingAreaSelection();
  initializePose_.SetBoolean(false); goToGoal_.SetBoolean(false); stopNavigation_.SetBoolean(false);
  addPosition_.SetBoolean(false); undoPosition_.SetBoolean(false); clearPositions_.SetBoolean(false);
}
void RobotSubsystem::EditPositionQueue() {
  const bool clear=clearPositions_.GetBoolean(false),undo=undoPosition_.GetBoolean(false),add=addPosition_.GetBoolean(false);
  if (clear) clearPositions_.SetBoolean(false);
  if (undo) undoPosition_.SetBoolean(false);
  if (add) addPosition_.SetBoolean(false);
  if (clear) pendingPositions_.clear();
  else if (undo && !pendingPositions_.empty()) pendingPositions_.pop_back();
  else if (add) {
    const int selected=positionChooser_.GetSelected();
    if (position_driver_config::ValidPosition(selected) && pendingPositions_.size()<position_driver_config::MAX_ROUTE_POINTS)
      pendingPositions_.push_back(selected);
    else routineNotice_="Position queue full or no valid position selected";
  }
}
bool RobotSubsystem::PositionDriverRunning() const {
  return positionStage_>=PositionStage::WaitingLift && positionStage_<=PositionStage::FinalReference;
}
void RobotSubsystem::StopPositionDriver(const std::string& status) {
  tapeSearch_.Abort(); positionStage_=PositionStage::Stopped; positionStatus_=status; routineNotice_.clear();
  if (navigation_.IsRunning()) navigation_.Abort();
  hardware_.SetAutonomousDriveEnabled(false); hardware_.StopDrive();
}
void RobotSubsystem::UpdatePositionDriver(double now,double dt,bool start) {
  const auto enter=[&](PositionStage stage,const std::string& status) {
    positionStage_=stage; positionStageTime_=now; positionReferenceStarted_=false; positionStatus_=status;
  };
  if (start && !PositionDriverRunning()) {
    if (!autonomousSession_ || !frc::DriverStation::GetInstance().IsDSAttached()) {
      positionStatus_="Enable Autonomous before Run"; return;
    }
    activePositions_=pendingPositions_;
    if (activePositions_.empty()) activePositions_.push_back(positionChooser_.GetSelected());
    for (int id:activePositions_) if (!position_driver_config::ValidPosition(id)) {
      StopPositionDriver("Choose a valid named position"); return;
    }
    activeTapeAfter_=tapeAfterRoute_.GetBoolean(false); nextPosition_=0; activePosition_=-1;
    tapeSearch_=TapeSearchController{};
    tapeRoutine_.Abort(); navigationSelected_=true; routineNotice_.clear();
    hardware_.SetAutonomousDriveEnabled(false); hardware_.StopDrive();
    enter(PositionStage::WaitingLift,"Waiting for lift initialization");
  }
  if (!PositionDriverRunning()) return;
  if (positionStage_==PositionStage::WaitingLift) {
    hardware_.SetAutonomousDriveEnabled(false); hardware_.StopDrive();
    if (autoLiftStartupActive_ || liftCalibration_.Running()) return;
    if (lift_config::CALIBRATE_ON_FIRST_AUTONOMOUS && !autoLiftInitialized_) {
      StopPositionDriver("Lift initialization incomplete; press Calibrate lift, then Run"); return;
    }
    if (navigation_.HasReference()) enter(PositionStage::Next,"Starting position sequence");
    else {
      UpdateNavigation(now,dt,true);
      enter(PositionStage::InitialReference,"Initializing from selected area and wall fields");
    }
  }
  if (positionStage_==PositionStage::InitialReference) {
    UpdateNavigation(now,dt);
    positionStatus_=navigation_.InitializationStatus();
    if (navigation_.GetState()==GoalNavigationRoutine::State::Ready) enter(PositionStage::Next,"Position initialized");
    else return;
  }
  if (positionStage_==PositionStage::Next) {
    if (nextPosition_>=activePositions_.size()) {
      if (activeTapeAfter_) { tapeSearch_.Start(localization_.GetPose(),now); enter(PositionStage::Scan,"Searching robot-right for tape"); }
      else enter(PositionStage::Complete,"Position sequence complete");
      return;
    }
    // Explicit guide positions are continuous pass-throughs; named task positions
    // are stops. The last guide, if no task follows, is itself a final stop.
    std::ostringstream guides; bool explicitGuides=false;
    while (nextPosition_+1<activePositions_.size() && position_driver_config::PassThrough(activePositions_[nextPosition_])) {
      const auto guide=position_driver_config::Position(activePositions_[nextPosition_++]);
      if (explicitGuides) guides<<';';
      guides<<guide.xMM<<','<<guide.yMM<<','<<guide.headingDeg; explicitGuides=true;
    }
    activePosition_=activePositions_[nextPosition_++];
    const auto goal=position_driver_config::Position(activePosition_);
    const auto path=explicitGuides?guides.str():GoalNavigationRoutine::DefaultIntermediates(initializedSource_,activePosition_);
    if (!navigation_.StartGoal({goal.xMM,goal.yMM,robot_geometry::Radians(goal.headingDeg)},NavigationSample(now,dt),path)) {
      StopPositionDriver(navigation_.Status()); return;
    }
    activeGoal_=activePosition_;
    enter(PositionStage::Driving,std::string("To ")+goal.name);
  }
  if (positionStage_==PositionStage::Driving) {
    UpdateNavigation(now,dt);
    const auto goal=position_driver_config::Position(activePosition_);
    positionStatus_=std::string("To ")+goal.name+" ("+DisplayNumber(goal.xMM,0)+","+
        DisplayNumber(goal.yMM,0)+","+DisplayNumber(goal.headingDeg,0)+") | "+navigation_.Status();
    if (navigation_.GetState()==GoalNavigationRoutine::State::Fault || navigation_.GetState()==GoalNavigationRoutine::State::Aborted) {
      StopPositionDriver(navigation_.Status()); return;
    }
    if (navigation_.GetState()==GoalNavigationRoutine::State::Complete)
      enter(PositionStage::Reference,std::string(goal.name)+": stopped wall reference");
    return;
  }
  if (positionStage_==PositionStage::Scan) {
    auto in=NavigationSample(now,dt);
    in.motion.pose=navigation_.ObserveDrivingPose(in);
    double levels[4]; for (int i=0;i<4;++i) levels[i]=cobraCheck_.BlackLevel(i);
    tapeSearch_.Update(in.motion,levels,line_.communicationValid && cobraCheck_.Ready() && cobraCheck_.VoltagesValid(),lastSensorTime_);
    positionStatus_=tapeSearch_.Status();
    if (tapeSearch_.Fault()) { StopPositionDriver(positionStatus_); return; }
    hardware_.SetAutonomousDriveEnabled(tapeSearch_.Running());
    if (tapeSearch_.Running())
      hardware_.DriveAutonomousRobotRelative(tapeSearch_.Forward(),tapeSearch_.Left(),tapeSearch_.Yaw(),
          localization_config::TELEOP_MAX_MOTOR_OUTPUT,dt);
    else hardware_.StopDrive();
    if (hardware_.HasDriveFault()) { StopPositionDriver(hardware_.GetDriveStatus()); return; }
    if (tapeSearch_.Found()) enter(PositionStage::FinalReference,"Tape found; stopped wall reference");
    return;
  }
  if (positionStage_!=PositionStage::Reference && positionStage_!=PositionStage::FinalReference) return;
  hardware_.SetAutonomousDriveEnabled(false); hardware_.StopDrive();
  if (driveStoppedSince_<0 || now-std::max(positionStageTime_,driveStoppedSince_)<position_driver_config::REFERENCE_SETTLE_S) return;
  if (!positionReferenceStarted_) {
    auto in=NavigationSample(now,dt,true);
    const auto goal=position_driver_config::Position(activePosition_);
    PoseInitialization settings;
    settings.useArea=true; settings.areaPose={goal.xMM,goal.yMM,robot_geometry::Radians(goal.headingDeg)};
    // Only request axes supported by a valid, fresh, post-stop measurement
    // consistent with the named wall. Missing axes keep their odometry value.
    bool use[2]={false,false};
    const double wall[2]={position_driver_config::WallX(activePosition_),position_driver_config::WallY(activePosition_)};
    const double angle=robot_geometry::ArenaAngle(in.motion.pose.headingRad),co=std::cos(angle),si=std::sin(angle);
    for (int sensor=0;sensor<4;++sensor) {
      const bool ir=sensor==0 || sensor==2;
      const double stale=ir?localization_config::SENSOR_STALE_S:localization_config::SONAR_READING_STALE_S;
      if (!in.valid[sensor] || !std::isfinite(in.rangeMM[sensor]) ||
          in.rangeMM[sensor]<(ir?localization_config::IR_MIN_RANGE_MM:localization_config::SONAR_MIN_RANGE_MM) ||
          in.rangeMM[sensor]>(ir?localization_config::IR_MAX_RANGE_MM:localization_config::SONAR_MAX_RANGE_MM) ||
          !std::isfinite(in.stamp[sensor]) || in.stamp[sensor]<std::max(positionStageTime_,driveStoppedSince_) ||
          in.stamp[sensor]>now || now-in.stamp[sensor]>stale) continue;
      const auto mount=localization_config::RANGE_SENSOR_MOUNTS[sensor];
      const double origin[2]={co*mount.mountX_MM-si*mount.mountY_MM,si*mount.mountX_MM+co*mount.mountY_MM};
      const double beam=angle+robot_geometry::Radians(mount.beamAngleDeg);
      const double direction[2]={std::cos(beam),std::sin(beam)};
      const double seed[2]={goal.xMM,goal.yMM},pose[2]={in.motion.pose.x_MM,in.motion.pose.y_MM};
      for (int axis=0;axis<2;++axis) {
        if (axis==1 && !position_driver_config::HasWallY(activePosition_)) continue;
        const double side=wall[axis]>=seed[axis]?1:-1;
        const double estimate=wall[axis]-origin[axis]-in.rangeMM[sensor]*direction[axis];
        const double limit=axis==0?localization_config::ARENA_WIDTH_MM:localization_config::ARENA_HEIGHT_MM;
        if (side*direction[axis]>=navigation_config::REFERENCE_MIN_COMPONENT &&
            estimate>=0 && estimate<=limit && std::fabs(estimate-pose[axis])<=navigation_config::WALL_MAX_INNOVATION_MM)
          use[axis]=true;
      }
    }
    settings.xMM=use[0]?DisplayWallInput(wall[0]):"-";
    settings.yMM=use[1]?DisplayWallInput(wall[1]):"-";
    settings.headingDeg="-"; // position referencing never changes the gyro heading
    if (!navigation_.InitializePose(settings)) { StopPositionDriver(navigation_.Status()); return; }
    positionReferenceStarted_=true;
  }
  UpdateNavigation(now,dt);
  positionStatus_=navigation_.InitializationStatus();
  if (navigation_.GetState()==GoalNavigationRoutine::State::Ready) {
    initializedSource_=activePosition_<navigation_config::GOAL_COUNT?activePosition_:-1;
    if (positionStage_==PositionStage::FinalReference)
      enter(PositionStage::Complete,"Tape found on CH"+std::to_string(tapeSearch_.Channel())+"; sequence complete");
    else enter(PositionStage::Next,"Referenced; continuing position sequence");
  }
}
