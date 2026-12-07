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
  InitializeMotionDashboard();
  InitializeSensingDashboard();
  InitializeNavigationDashboard();
  InitializeTapeDashboard();
  InitializeLiftDashboard();
  InitializeServoDashboard();
  InitializeStorageTestDashboard();
}
void RobotSubsystem::EnterAutonomous() {
  const bool keepReference=navigation_.HasReference();
  StopAll();
  localization_.SetAutonomousMode(true);
  tapeRoutine_.Enter(); autonomousSession_=true; routineNotice_.clear();
  if (!keepReference) navigation_.Enter();
  navigationSelected_=keepReference;
  peakControlDt_=0;
}
void RobotSubsystem::StopAll() {
  if (StorageTestRunning()) StopStorageTest("Storage test cancelled by mode/Disable");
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
  startStorageTest_.SetBoolean(false); stopStorageTest_.SetBoolean(false);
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
  UpdateGoalSelection(); // editable settings for the next run; never changes an active route
  const bool startLeft=startTapeLeft_.GetBoolean(false),startRight=startTapeRight_.GetBoolean(false);
  const bool stop=stopTape_.GetBoolean(false);
  const bool reference=initializePose_.GetBoolean(false),go=goToGoal_.GetBoolean(false);
  const bool stopNav=stopNavigation_.GetBoolean(false);
  const bool startStorage=startStorageTest_.GetBoolean(false),stopStorage=stopStorageTest_.GetBoolean(false);
  if (startStorage) startStorageTest_.SetBoolean(false);
  if (stopStorage) stopStorageTest_.SetBoolean(false);
  if (reference) initializePose_.SetBoolean(false);
  if (go) goToGoal_.SetBoolean(false);
  if (stopNav) stopNavigation_.SetBoolean(false);
  if (startLeft) startTapeLeft_.SetBoolean(false);
  if (startRight) startTapeRight_.SetBoolean(false);
  if (stop) stopTape_.SetBoolean(false);
  if (enabled && frc::RobotState::IsAutonomous() && !frc::RobotState::IsTest()) {
    if (liftCalibration_.Running()) {
      // A stroke test owns only M3: keep XY stopped and consume navigation starts.
      hardware_.SetAutonomousDriveEnabled(false); hardware_.StopDrive();
      if (stop || stopNav || stopStorage) StopAutonomousLift();
    } else if (!autonomousSession_) hardware_.StopDrive();
    else if (stop || stopNav || stopStorage) {
      if (StorageTestRunning()) StopStorageTest("Storage test stopped");
      tapeRoutine_.Abort(); navigation_.Abort();
      hardware_.SetAutonomousDriveEnabled(false); hardware_.StopDrive(); routineNotice_.clear();
    } else if (startStorage || StorageTestRunning()) {
      UpdateStorageTest(now,dt,startStorage,false);
    } else if ((reference || go) && (startLeft || startRight)) {
      routineNotice_="Choose either navigation or a tape test";
      // Reject conflicting starts without dropping an active control update.
      if (navigationSelected_) UpdateNavigation(now,dt,false,false);
      else UpdateTapeRoutine(now,dt,false,false,false);
    } else if (reference || go) {
      if (tapeRoutine_.IsRunning()) {
        routineNotice_="Tape test running; Stop before navigation";
        UpdateTapeRoutine(now,dt,false,false,false);
      } else { navigationSelected_=true; routineNotice_.clear(); UpdateNavigation(now,dt,reference,go); }
    } else if (startLeft || startRight) {
      if (navigation_.IsRunning()) {
        routineNotice_="Navigation running; Stop before a tape test";
        UpdateNavigation(now,dt,false,false);
      } else {
        navigationSelected_=false; navigation_.Enter();
        UpdateTapeRoutine(now,dt,startLeft,startRight,false);
      }
    } else if (navigationSelected_) UpdateNavigation(now,dt,false,false);
    else UpdateTapeRoutine(now,dt,false,false,false);
  } else {
    if (autonomousSession_) StopAll();
    if ((stop || stopNav) && liftCalibration_.Running()) StopAutonomousLift();
    if (stop || stopNav) { navigation_.Abort(); routineNotice_.clear(); }
    else if (!enabled && (reference || (navigationSelected_ && navigation_.GetState()==GoalNavigationRoutine::State::Reference))) {
      // Referencing only resets the measured pose; no drive state is started.
      navigationSelected_=true; routineNotice_.clear(); UpdateNavigation(now,dt,reference,false);
    } else if (reference) routineNotice_="Disable robot or select enabled Autonomous to initialize pose";
    if (startLeft || startRight || go) routineNotice_="Select and enable Autonomous, then press the requested task again";
    if (startStorage) storageStatus_="Enable Autonomous, then press Run storage test";
    if (stopStorage && StorageTestRunning()) StopStorageTest("Storage test stopped");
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
    if (StorageTestRunning()) StopStorageTest("Storage test stopped for lift calibration");
    StopAutonomousLift();
    if (navigation_.IsRunning()) navigation_.Abort();
    tapeRoutine_.Abort(); hardware_.SetAutonomousDriveEnabled(false); hardware_.StopDrive();
    teleopDrive_.Update(false,false,0,0,0,localization_config::CONTROL_PERIOD_S);
    liftTargetHeight_.SetDouble(lift_config::DEFAULT_HEIGHT_MM);
    liftPosition_.StopAt(lift_config::DEFAULT_HEIGHT_MM);
    liftCalibration_.Start(now);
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
  if (go || up || down) {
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
  in.rangeMM[3]=sonarRanges_MM_[0]; in.valid[3]=sonarRangeValid_[0]; in.stamp[3]=sonarReadTime_[0];
  return in;
}
void RobotSubsystem::UpdateNavigation(double now,double dt,bool reference,bool go,unsigned referenceMask) {
  const bool referenceOnly=navigation_.GetState()==GoalNavigationRoutine::State::Reference ||
      (reference && !go && !navigation_.IsRunning());
  auto in=NavigationSample(now,dt,referenceOnly);
  if (referenceOnly) for (int i=0;i<4;++i) if (!(referenceMask&(1u<<i))) in.valid[i]=false;
  if (reference && go) routineNotice_="Initialize and Go must be requested separately";
  else if (reference) {
    if (navigation_.IsRunning() && navigation_.GetState()!=GoalNavigationRoutine::State::Reference)
      routineNotice_="Navigation running; Stop before reinitializing";
    else {
      PoseInitialization settings;
      const bool named=selectedStartingArea_>=0 && selectedStartingArea_<navigation_config::GOAL_COUNT;
      settings.xMM=initialX_.GetString("-"); settings.yMM=initialY_.GetString("-");
      settings.headingDeg=initialHeading_.GetString("-");
      settings.useArea=named;
      if (named) settings.areaPose={goalSettings_[selectedStartingArea_].xMM,goalSettings_[selectedStartingArea_].yMM,0};
      if (navigation_.InitializePose(settings))
        initializedSource_=selectedStartingArea_<navigation_config::GOAL_COUNT?selectedStartingArea_:-1;
    }
  } else if (go) {
    UpdateGoalSelection(); // resolve the current source before capturing guides
    const RobotPose goal={goalX_.GetDouble(navigation_config::DEFAULT_GOAL_X_MM),
        goalY_.GetDouble(navigation_config::DEFAULT_GOAL_Y_MM),
        robot_geometry::Radians(goalHeading_.GetDouble(navigation_config::DEFAULT_GOAL_HEADING_DEG))};
    const bool edited=useEditedRoute_.GetBoolean(false) || selectedGoal_==navigation_config::GOAL_COUNT;
    if (!edited && selectedSource_==navigation_config::GOAL_COUNT)
      routineNotice_="Select a starting area and initialize, or explicitly use an edited route";
    else {
      const std::string guides=edited?intermediatePoses_.GetString(""):
          GoalNavigationRoutine::DefaultIntermediates(selectedSource_,selectedGoal_);
      if (navigation_.StartGoal(goal,in,guides)) {
        activeGoal_=selectedGoal_;
        intermediatePoses_.SetString(guides);
      }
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
    const auto pose=navigation_.RequestedPose();
    localization_.ApplyReference(pose,navigation_.NeedsHeadingReset());
    navigation_.ConfirmReference(); in=NavigationSample(now,dt);
    UpdateGoalSelection();
  }
  const auto state=navigation_.GetState();
  const bool drive=state==GoalNavigationRoutine::State::Driving;
  hardware_.SetAutonomousDriveEnabled(drive);
  if (drive) {
    hardware_.DriveAutonomousRobotRelative(navigation_.Forward(),navigation_.Left(),navigation_.Yaw(),
        localization_config::TELEOP_MAX_MOTOR_OUTPUT,dt);
    if (hardware_.HasDriveFault()) { navigation_.Fail(hardware_.GetDriveStatus()); hardware_.SetAutonomousDriveEnabled(false); hardware_.StopDrive(); }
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
    sonarRangeValid_[i]=hardware_.IsSonarRangeValid(i) && std::isfinite(range) &&
        range>=localization_config::SONAR_MIN_RANGE_MM && range<=localization_config::SONAR_MAX_RANGE_MM;
    sonarRanges_MM_[i]=sonarRangeValid_[i]?range:-1;
    nextSonarIndex_=(i+1)%localization_config::SONAR_COUNT;
    sonarAwaitingEcho_=false; lastSonarPingTime_=now;
  } else if (now-lastSonarPingTime_>=localization_config::SONAR_PING_SPACING_S) {
    hardware_.PingSonar(nextSonarIndex_); sonarPingTime_=now; sonarAwaitingEcho_=true;
  }
}
// One task per tab, all within an eight-column, five-row laptop grid.
// Short labels and small numeric/boolean tiles fit the laptop without scrolling.
// All task panels fit an eight-column, four-row grid. Short read-only values
// use explicit display precision; editable entries retain their original types.
void RobotSubsystem::InitializeLiftDashboard() {
  auto& tab=frc::Shuffleboard::GetTab("Lift");
  tab.AddString("Lift status P8-r50",[this] {
    return liftNotice_.empty()?std::string(liftPosition_.Status()):liftNotice_;
  }).WithPosition(0,0).WithSize(4,1);
  tab.AddString("Calibration",[this] { return std::string(liftCalibration_.Status()); })
      .WithPosition(4,0).WithSize(4,1);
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
  tab.AddString("M3 counts",[this] { return DisplayNumber(hardware_.GetLiftEncoderRaw(),0); })
      .WithPosition(4,3).WithSize(2,1);
  tab.AddString("Calibration passes",[this] {
    return std::to_string(liftCalibration_.UpCount()+liftCalibration_.DownCount())+" / "+
        std::to_string(2*lift_config::CALIBRATION_PASSES_PER_DIRECTION);
  }).WithPosition(6,3).WithSize(2,1);
  liftAutoUp_.SetBoolean(false); liftAutoDown_.SetBoolean(false); liftAutoStop_.SetBoolean(false);
  liftCalibrate_.SetBoolean(false); liftGoHeight_.SetBoolean(false);
}
void RobotSubsystem::InitializeServoDashboard() {
  auto& tab=frc::Shuffleboard::GetTab("Servos");
  tab.AddString("Triangle deg",[this] { return DisplayNumber(servoTeleop_.TargetDegrees(1),0); })
      .WithPosition(0,0).WithSize(2,1);
  tab.AddBoolean("Flex10 active",[this] { return servoTeleop_.OutputEnabled(1); }).WithPosition(2,0).WithSize(1,1);
  tab.AddString("L1+15 R1-15 deg",[this] { return DisplayNumber(servoTeleop_.TargetDegrees(0),0); })
      .WithPosition(3,0).WithSize(2,1);
  tab.AddBoolean("Flex11 active",[this] { return servoTeleop_.OutputEnabled(0); }).WithPosition(5,0).WithSize(1,1);
}
void RobotSubsystem::InitializeMotionDashboard() {
  auto& tab=frc::Shuffleboard::GetTab("Motion");
  tab.AddString("Drive status P8-r50",[this] {
    if (hardware_.HasDriveFault()) return hardware_.GetDriveStatus();
    if (frc::RobotState::IsAutonomous()) return std::string("Autonomous drive");
    return std::string(teleopDrive_.GetStatus());
  }).WithPosition(0,0).WithSize(4,1);
  tab.AddBoolean("Enabled",[] { return frc::RobotState::IsEnabled(); }).WithPosition(4,0).WithSize(1,1);
  tab.AddBoolean("Gamepad",[this] { return driverConnected_; }).WithPosition(5,0).WithSize(1,1);
  tab.AddBoolean("IMU ready",[this] { return hardware_.IsImuReady(); }).WithPosition(6,0).WithSize(1,1);
  tab.AddBoolean("Odometry",[this] { return localization_.IsHealthy(); }).WithPosition(7,0).WithSize(1,1);
  tab.AddString("Position X,Y mm",[this] {
    const auto& pose=localization_.GetPose();
    return DisplayNumber(pose.x_MM,0)+" / "+DisplayNumber(pose.y_MM,0);
  }).WithPosition(0,1).WithSize(2,1);
  tab.AddString("Heading N=0 deg",[this] { return DisplayNumber(localization_.GetPose().headingRad*180/robot_geometry::PI); })
      .WithPosition(0,2).WithSize(2,1);
  tab.AddString("Yaw raw,ref,drift deg",[this] {
    return DisplayNumber(hardware_.GetYawDegrees())+" / "+DisplayNumber(localization_.HeadingOffsetDegrees())+
        " / "+DisplayNumber(localization_.YawDriftCorrectionDegrees());
  }).WithPosition(0,3).WithSize(2,1);
  for (int i=0;i<localization_config::WHEEL_COUNT;++i) {
    const std::string port="M"+std::to_string(localization_config::WHEEL_TITAN_PORT[i]);
    tab.AddString(port+" counts",[this,i] { return DisplayNumber(hardware_.GetWheelEncoderRaw(i),0); })
        .WithPosition(2+2*i,1).WithSize(2,1);
    tab.AddString(port+" mmps",[this,i] { return DisplayNumber(hardware_.GetWheelMeasuredMMps(i)); })
        .WithPosition(2+2*i,2).WithSize(2,1);
    tab.AddString(port+" PWM %",[this,i] { return DisplayNumber(hardware_.GetWheelCommand(i)*100,0); })
        .WithPosition(2+2*i,3).WithSize(2,1);
  }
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
  tab.AddBoolean("Cobra I2C",[this] { return line_.communicationValid; }).WithPosition(6,0).WithSize(1,1);
  tab.AddBoolean("Cobra ready",[this] { return cobraCheck_.Ready(); }).WithPosition(7,0).WithSize(1,1);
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
  for (int i=0;i<4;++i) {
    tab.AddString("Cobra CH"+std::to_string(i)+" V + tape",[this,i] {
      if (!line_.communicationValid || !cobraCheck_.ChannelReadingValid(i)) return std::string("-- / invalid");
      if (!cobraCheck_.Ready() || !cobraCheck_.VoltagesValid()) return DisplayNumber(line_.volts[i],3)+" / unknown";
      return DisplayNumber(line_.volts[i],3)+(cobraCheck_.IsBlack(i)?" / black":" / white");
    }).WithPosition(i*2,2).WithSize(2,1);
  }
  tab.AddString("Cobra status",[this] { return cobraCheck_.Status(); }).WithPosition(0,3).WithSize(4,1);
  tab.AddString("Gyro status",[this] {
    return hardware_.GetImuStatus()+(localization_.IsHeadingHeld()?" | stationary correction":"");
  }).WithPosition(4,3).WithSize(4,1);
}
void RobotSubsystem::InitializeTapeDashboard() {
  auto& tab=frc::Shuffleboard::GetTab("Tape test");
  tab.AddString("Tape status P8-r50",[this] {
    return !navigationSelected_ && !routineNotice_.empty()?routineNotice_:std::string(tapeRoutine_.GetStatus());
  }).WithPosition(0,0).WithSize(6,1);
  stopTape_=tab.Add("Stop tape",false).WithWidget(frc::BuiltInWidgets::kToggleButton)
      .WithPosition(6,0).WithSize(2,1).GetEntry();
  startTapeLeft_=tab.Add("From left",false).WithWidget(frc::BuiltInWidgets::kToggleButton)
      .WithPosition(0,1).WithSize(2,1).GetEntry();
  startTapeRight_=tab.Add("From right",false).WithWidget(frc::BuiltInWidgets::kToggleButton)
      .WithPosition(2,1).WithSize(2,1).GetEntry();
  tab.AddBoolean("Auto enabled",[] { return frc::RobotState::IsEnabled() && frc::RobotState::IsAutonomous(); })
      .WithPosition(4,1).WithSize(1,1);
  tab.AddBoolean("Cobra ready",[this] { return cobraCheck_.Ready(); }).WithPosition(5,1).WithSize(1,1);
  tab.AddString("Scan mm",[this] { return DisplayNumber(tapeRoutine_.GetScanTravelMM()); }).WithPosition(6,1).WithSize(2,1);
  tab.AddString("Pose mm,deg",[this] { return DisplayPose(localization_.GetPose()); })
      .WithPosition(0,2).WithSize(4,1);
  tab.AddString("CH1 V",[this] { return DisplayNumber(line_.volts[1],3); }).WithPosition(4,2).WithSize(2,1);
  tab.AddString("CH2 V",[this] { return DisplayNumber(line_.volts[2],3); }).WithPosition(6,2).WithSize(2,1);
  tab.AddString("Rear sonar mm",[this] { return sonarRangeValid_[1]?DisplayNumber(sonarRanges_MM_[1]):std::string("--"); })
      .WithPosition(0,3).WithSize(2,1);
  tab.AddString("Left IR mm",[this] { return irReading_[0].valid?DisplayNumber(irReading_[0].distanceMM):std::string("--"); })
      .WithPosition(2,3).WithSize(2,1);
  tab.AddString("CH1 - CH2 V",[this] {
    return cobraCheck_.VoltagesValid()?DisplayNumber(line_.volts[1]-line_.volts[2],3):std::string("--");
  }).WithPosition(4,3).WithSize(2,1);
  startTapeLeft_.SetBoolean(false); startTapeRight_.SetBoolean(false); stopTape_.SetBoolean(false);
}
void RobotSubsystem::UpdateStartingAreaSelection() {
  if (StorageTestRunning()) return;
  // Freeze selection during driving. A waiting reference can be replaced with
  // another area; Initialize must then be pressed for the newly loaded fields.
  if (navigation_.IsRunning() && navigation_.GetState()!=GoalNavigationRoutine::State::Reference) return;
  const int selected=startingAreaChooser_.GetSelected();
  if (selected<0 || selected>navigation_config::GOAL_COUNT || selected==selectedStartingArea_) return;
  navigation_.Enter(); initializedSource_=-1; selectedStartingArea_=selected;
  if (selected==navigation_config::GOAL_COUNT) return; // keep fields for manual editing
  initialX_.SetString(DisplayWallInput(navigation_config::STARTING_WALLS[selected][0]));
  initialY_.SetString(DisplayWallInput(navigation_config::STARTING_WALLS[selected][1]));
}

void RobotSubsystem::InitializeNavigationDashboard() {
  auto& tab=frc::Shuffleboard::GetTab("Navigation");
  tab.AddString("Navigation status P8-r50",[this] {
    const bool reference=navigation_.GetState()==GoalNavigationRoutine::State::Reference || !navigation_.HasReference();
    std::string status=navigationSelected_ && !routineNotice_.empty()?routineNotice_:
        (reference?navigation_.InitializationStatus():navigation_.Status());
    if (!frc::RobotState::IsEnabled()) status="Disabled | "+status;
    if (navigation_.HasReference()) status+=" | from "+std::string(selectedSource_<navigation_config::GOAL_COUNT?
        navigation_config::GOALS[selectedSource_].name:"Current pose");
    return status;
  }).WithPosition(0,0).WithSize(5,1);
  tab.AddString("X,Y mm; H deg; Left mm",[this] {
    const auto pose=navigation_.HasReference()?navigation_.ControlPose():localization_.GetPose();
    return DisplayNumber(pose.x_MM,0)+","+DisplayNumber(pose.y_MM,0)+" / "+
        DisplayNumber(localization_.GetPose().headingRad*180/robot_geometry::PI)+" / "+DisplayNumber(navigation_.RemainingMM(),0);
  }).WithPosition(5,0).WithSize(3,1);
  for (int i=0;i<navigation_config::GOAL_COUNT;++i) {
    const auto& preset=navigation_config::GOALS[i];
    goalSettings_.push_back({preset.xMM,preset.yMM, preset.headingDeg});
    if (i==0) goalChooser_.SetDefaultOption(preset.name,i); else goalChooser_.AddOption(preset.name,i);
    if (i==navigation_config::START) startingAreaChooser_.SetDefaultOption(preset.name,i);
    else startingAreaChooser_.AddOption(preset.name,i);
  }
  startingAreaChooser_.AddOption("Current pose",navigation_config::GOAL_COUNT);
  goalChooser_.AddOption("Custom",navigation_config::GOAL_COUNT);
  goalSettings_.push_back({navigation_config::DEFAULT_GOAL_X_MM,navigation_config::DEFAULT_GOAL_Y_MM,navigation_config::DEFAULT_GOAL_HEADING_DEG});
  const int count=static_cast<int>(goalSettings_.size());
  routeSettings_.assign(count*count,"");
  for (int source=0;source<navigation_config::GOAL_COUNT;++source)
    for (int goal=0;goal<navigation_config::GOAL_COUNT;++goal)
      routeSettings_[source*count+goal]=GoalNavigationRoutine::DefaultIntermediates(source,goal);

  tab.Add("Start area",startingAreaChooser_).WithWidget(frc::BuiltInWidgets::kComboBoxChooser)
      .WithPosition(0,1).WithSize(2,1);
  initialX_=tab.Add("Wall X mm(-)",wpi::Twine("-"))
      .WithWidget(frc::BuiltInWidgets::kTextView).WithPosition(2,1).WithSize(1,1).GetEntry();
  initialY_=tab.Add("Wall Y mm(-)",wpi::Twine("-"))
      .WithWidget(frc::BuiltInWidgets::kTextView).WithPosition(3,1).WithSize(1,1).GetEntry();
  initialHeading_=tab.Add("Start deg(-)",wpi::Twine("-"))
      .WithWidget(frc::BuiltInWidgets::kTextView).WithPosition(4,1).WithSize(1,1).GetEntry();
  initializePose_=tab.Add("Initialize",false).WithWidget(frc::BuiltInWidgets::kToggleButton)
      .WithPosition(5,1).WithSize(2,1).GetEntry();
  tab.AddBoolean("Referenced",[this] { return navigation_.HasReference(); }).WithPosition(7,1).WithSize(1,1);

  tab.Add("Goal",goalChooser_).WithWidget(frc::BuiltInWidgets::kComboBoxChooser)
      .WithPosition(0,2).WithSize(2,1);
  goalX_=tab.Add("Goal X mm",navigation_config::DEFAULT_GOAL_X_MM).WithPosition(2,2).WithSize(2,1).GetEntry();
  goalY_=tab.Add("Goal Y mm",navigation_config::DEFAULT_GOAL_Y_MM).WithPosition(4,2).WithSize(2,1).GetEntry();
  goalHeading_=tab.Add("Goal deg",navigation_config::DEFAULT_GOAL_HEADING_DEG).WithPosition(6,2).WithSize(2,1).GetEntry();

  intermediatePoses_=tab.Add("Guides x,y,deg; ...",wpi::Twine(""))
      .WithWidget(frc::BuiltInWidgets::kTextView).WithPosition(0,3).WithSize(4,1).GetEntry();
  useEditedRoute_=tab.Add("Edit route",false).WithWidget(frc::BuiltInWidgets::kToggleButton)
      .WithPosition(4,3).WithSize(1,1).GetEntry();
  goToGoal_=tab.Add("Go to goal",false).WithWidget(frc::BuiltInWidgets::kToggleButton)
      .WithPosition(5,3).WithSize(2,1).GetEntry();
  stopNavigation_=tab.Add("Stop",false).WithWidget(frc::BuiltInWidgets::kToggleButton)
      .WithPosition(7,3).WithSize(1,1).GetEntry();
  UpdateStartingAreaSelection(); UpdateGoalSelection();
  initializePose_.SetBoolean(false); goToGoal_.SetBoolean(false); stopNavigation_.SetBoolean(false);
}
void RobotSubsystem::UpdateGoalSelection() {
  if (StorageTestRunning()) return;
  if (goalSettings_.empty()) return;
  const int count=static_cast<int>(goalSettings_.size());
  // Save the displayed destination and source-specific guides before switching.
  // Editing the dashboard does not modify a route already captured by StartGoal.
  if (selectedGoal_>=0) {
    auto& old=goalSettings_[selectedGoal_];
    old={goalX_.GetDouble(old.xMM),goalY_.GetDouble(old.yMM),goalHeading_.GetDouble(old.headingDeg)};
    auto& route=routeSettings_[selectedSource_*count+selectedGoal_];
    route=intermediatePoses_.GetString(route);
  }
  const int selected=goalChooser_.GetSelected();
  if (selected<0 || selected>=count) return;
  int source=selectedSource_;
  // Freeze the source during travel. Named initialization and arrivals retain
  // their identity; measured XY is only a fallback for manual initialization.
  if (!navigation_.IsRunning()) {
    source=navigation_config::GOAL_COUNT;
    if (navigation_.HasReference()) {
      const auto pose=navigation_.GetState()==GoalNavigationRoutine::State::Complete?
          navigation_.ControlPose():localization_.GetPose();
      if (initializedSource_>=0)
        source=initializedSource_; // retain identity through Stop/Disable/enable
      else {
        double nearest=navigation_config::SOURCE_MATCH_RADIUS_MM;
        for (int i=0;i<navigation_config::GOAL_COUNT;++i) {
          const double distance=std::hypot(pose.x_MM-goalSettings_[i].xMM,pose.y_MM-goalSettings_[i].yMM);
          if (distance<=nearest) { nearest=distance; source=i; }
        }
      }
    }
  }
  if (selected==selectedGoal_ && source==selectedSource_) return;
  const auto& next=goalSettings_[selected];
  goalX_.SetDouble(next.xMM); goalY_.SetDouble(next.yMM); goalHeading_.SetDouble(next.headingDeg);
  intermediatePoses_.SetString(routeSettings_[source*count+selected]);
  useEditedRoute_.SetBoolean(false); // default routes are authoritative unless explicitly overridden
  selectedGoal_=selected; selectedSource_=source;
}

bool RobotSubsystem::StorageTestRunning() const {
  return storageStage_>=StorageStage::StartReference && storageStage_<=StorageStage::FinalReference;
}
void RobotSubsystem::StopStorageTest(const std::string& status) {
  storageScan_.Abort(); storageStage_=StorageStage::Stopped; storageStatus_=status;
  StopAutonomousLift(); hardware_.StopServos();
  if (navigation_.IsRunning()) navigation_.Abort();
  hardware_.SetAutonomousDriveEnabled(false); hardware_.StopDrive();
}
void RobotSubsystem::UpdateStorageTest(double now,double dt,bool start,bool stop) {
  const auto enter=[&](StorageStage stage,const std::string& status) {
    storageStage_=stage; storageStageTime_=now; storageReferenceStarted_=false; storageStatus_=status;
  };
  const auto fail=[&](const std::string& message) {
    StopStorageTest(message); storageStage_=StorageStage::Fault; StopAutonomousLift();
  };
  if (stop) { StopStorageTest("Storage test stopped"); return; }
  if (start && !StorageTestRunning()) {
    if (!autonomousSession_ || !frc::RobotState::IsEnabled() || !frc::RobotState::IsAutonomous() ||
        !frc::DriverStation::GetInstance().IsDSAttached()) {
      storageStatus_="Enable Autonomous before Run"; return;
    }
    StopAutonomousLift(); hardware_.StopServos();
    tapeRoutine_.Abort(); hardware_.SetAutonomousDriveEnabled(false); hardware_.StopDrive();
    navigation_.Enter(); navigationSelected_=true; routineNotice_.clear();
    storageScan_=StorageTapeScan{};
    storageStartPoseApplied_=false; // apply the declared Start only after the chassis is stopped
    initializedSource_=navigation_config::START; activeGoal_=-1;
    enter(StorageStage::StartReference,"Start: stopped wall reference");
  }
  if (!StorageTestRunning()) return;
  const auto driveGoal=[&](int source,int destination,StorageStage stage,const std::string& status) {
    const auto& goal=navigation_config::GOALS[destination];
    auto in=NavigationSample(now,dt);
    std::string guides;
    if (source==navigation_config::START && destination==navigation_config::STORAGE_LEFT) {
      const auto& clearance=storage_test_config::WEST_CLEARANCE;
      std::ostringstream extra; extra<<clearance.xMM<<','<<clearance.yMM<<','<<clearance.headingDeg;
      // Start -> clearance already passes the old left guide on the same Y
      // and heading, so only the actual turn/clearance waypoint is needed.
      guides=extra.str();
    } else guides=GoalNavigationRoutine::DefaultIntermediates(source,destination);
    if (!navigation_.StartGoal({goal.xMM,goal.yMM,robot_geometry::Radians(goal.headingDeg)},in,guides)) {
      fail(navigation_.Status()); return;
    }
    activeGoal_=destination; enter(stage,status);
  };
  if (storageStage_==StorageStage::ToStorage || storageStage_==StorageStage::ToST1) {
    const bool storage=storageStage_==StorageStage::ToStorage;
    UpdateNavigation(now,dt,false,false);
    storageStatus_=(storage?"To Storage left: ":"To ST1: ")+navigation_.Status();
    if (navigation_.GetState()==GoalNavigationRoutine::State::Fault || navigation_.GetState()==GoalNavigationRoutine::State::Aborted) {
      fail(navigation_.Status()); return;
    }
    if (navigation_.GetState()==GoalNavigationRoutine::State::Complete) {
      hardware_.StopDrive();
      enter(storage?StorageStage::StorageReference:StorageStage::ST1Reference,
          storage?"Storage left: stopped wall reference":"ST1: stopped wall reference");
    }
    return;
  }
  if (storageStage_==StorageStage::Scan) {
    auto in=NavigationSample(now,dt);
    in.motion.pose=navigation_.ObserveDrivingPose(in); // sensor-assisted driving pose, no global reset
    double levels[4]; for (int i=0;i<4;++i) levels[i]=cobraCheck_.BlackLevel(i);
    storageScan_.Update(in.motion,levels,line_.communicationValid && cobraCheck_.Ready() && cobraCheck_.VoltagesValid(),lastSensorTime_);
    storageStatus_=storageScan_.Status();
    if (storageScan_.Fault()) { fail(storageStatus_); return; }
    if (storageScan_.Found()) {
      hardware_.SetAutonomousDriveEnabled(false); hardware_.StopDrive(); StopAutonomousLift();
      enter(StorageStage::FinalReference,"Tape found: stopped; final wall reference"); return;
    }
    hardware_.SetAutonomousDriveEnabled(storageScan_.Running());
    if (storageScan_.Running()) {
      hardware_.DriveAutonomousRobotRelative(storageScan_.Forward(),storageScan_.Left(),storageScan_.Yaw(),
          localization_config::TELEOP_MAX_MOTOR_OUTPUT,dt);
      if (hardware_.HasDriveFault()) fail(hardware_.GetDriveStatus());
    } else hardware_.StopDrive();
    return;
  }
  // All remaining running stages are stopped references. Only measurements
  // acquired after the stop are eligible; unavailable axes keep known odometry.
  hardware_.SetAutonomousDriveEnabled(false); hardware_.StopDrive();
  if (driveStoppedSince_<0 || now-std::max(storageStageTime_,driveStoppedSince_)<storage_test_config::REFERENCE_SETTLE_S) return;
  const bool initial=storageStage_==StorageStage::StartReference;
  if (initial && !storageStartPoseApplied_) {
    const auto& sp=navigation_config::GOALS[navigation_config::START];
    localization_.Reset(sp.xMM,sp.yMM,sp.headingDeg);
    storageStartPoseApplied_=true;
  }
  const int area=initial?navigation_config::START:(storageStage_==StorageStage::StorageReference?
      navigation_config::STORAGE_LEFT:navigation_config::STORAGE_TAPE_1);
  if (!storageReferenceStarted_) {
    const auto in=NavigationSample(now,dt,true);
    const double wallY=initial?arena_config::HORIZONTAL_WALL_SOUTH_Y_MM:localization_config::ARENA_HEIGHT_MM;
    const double east=std::cos(robot_geometry::ArenaAngle(in.motion.pose.headingRad));
    const auto usable=[&](int sensor) {
      const bool ir=sensor==0;
      const double min=ir?localization_config::IR_MIN_RANGE_MM:localization_config::SONAR_MIN_RANGE_MM;
      const double max=ir?localization_config::IR_MAX_RANGE_MM:localization_config::SONAR_MAX_RANGE_MM;
      const double stale=ir?localization_config::SENSOR_STALE_S:localization_config::SONAR_READING_STALE_S;
      return in.valid[sensor] && std::isfinite(in.rangeMM[sensor]) && in.rangeMM[sensor]>=min && in.rangeMM[sensor]<=max &&
          std::isfinite(in.stamp[sensor]) && in.stamp[sensor]>=std::max(storageStageTime_,driveStoppedSince_) && in.stamp[sensor]<=now &&
          now-in.stamp[sensor]<=stale && east>=navigation_config::REFERENCE_MIN_COMPONENT;
    };
    const double x=east*(localization_config::REAR_SENSOR_OFFSET_MM+in.rangeMM[1]);
    const double y=wallY-east*(localization_config::LEFT_SENSOR_OFFSET_MM+in.rangeMM[0]);
    const bool useX=usable(1) && x>=0 && x<=localization_config::ARENA_WIDTH_MM &&
        std::fabs(x-in.motion.pose.x_MM)<=navigation_config::WALL_MAX_INNOVATION_MM;
    const bool useY=usable(0) && y>=0 && y<=localization_config::ARENA_HEIGHT_MM &&
        std::fabs(y-in.motion.pose.y_MM)<=navigation_config::WALL_MAX_INNOVATION_MM;
    PoseInitialization settings;
    settings.xMM=useX?"0":"-"; settings.yMM=useY?std::to_string(wallY):"-";
    settings.headingDeg=initial?std::to_string(navigation_config::GOALS[navigation_config::START].headingDeg):"-";
    const auto& seed=navigation_config::GOALS[area]; settings.useArea=true;
    settings.areaPose={seed.xMM,seed.yMM,robot_geometry::Radians(seed.headingDeg)};
    storageReferenceStatus_=std::string("X rear ")+(useX?"used":"kept")+"; Y left "+(useY?"used":"kept");
    if (!navigation_.InitializePose(settings)) { fail(navigation_.Status()); return; }
    storageReferenceStarted_=true;
  }
  UpdateNavigation(now,dt,false,false,0x3); // only left IR + rear sonar for these known wall views
  if (navigation_.GetState()==GoalNavigationRoutine::State::Fault) { fail(navigation_.Status()); return; }
  if (!navigation_.HasReference() || navigation_.GetState()!=GoalNavigationRoutine::State::Ready) {
    storageStatus_=navigation_.InitializationStatus(); return;
  }
  if (storageStage_==StorageStage::StartReference)
    driveGoal(navigation_config::START,navigation_config::STORAGE_LEFT,StorageStage::ToStorage,"To Storage left via West clearance");
  else if (storageStage_==StorageStage::StorageReference)
    driveGoal(navigation_config::STORAGE_LEFT,navigation_config::STORAGE_TAPE_1,StorageStage::ToST1,"To ST1");
  else if (storageStage_==StorageStage::ST1Reference) {
    storageScan_.Start(localization_.GetPose(),now); enter(StorageStage::Scan,"ST1: scanning robot-right");
  } else {
    initializedSource_=navigation_config::STORAGE_TAPE_1; activeGoal_=-1;
    storageStage_=StorageStage::Complete;
    storageStatus_="Tape found on CH"+std::to_string(storageScan_.Channel())+"; robot stopped";
    UpdateGoalSelection();
  }
}
void RobotSubsystem::InitializeStorageTestDashboard() {
  auto& tab=frc::Shuffleboard::GetTab("Storage test");
  tab.AddString("Storage test P8-r50",[this] { return storageStatus_; }).WithPosition(0,0).WithSize(6,1);
  stopStorageTest_=tab.Add("Stop",false).WithWidget(frc::BuiltInWidgets::kToggleButton)
      .WithPosition(6,0).WithSize(2,1).GetEntry();
  startStorageTest_=tab.Add("Run storage test",false).WithWidget(frc::BuiltInWidgets::kToggleButton)
      .WithPosition(0,1).WithSize(2,1).GetEntry();
  tab.AddString("Driving pose mm,deg",[this] {
    const bool driving=storageStage_==StorageStage::ToStorage || storageStage_==StorageStage::ToST1 || storageStage_==StorageStage::Scan;
    return DisplayPose(driving?navigation_.ControlPose():localization_.GetPose());
  }).WithPosition(2,1).WithSize(4,1);
  tab.AddBoolean("Auto enabled",[] { return frc::RobotState::IsEnabled() && frc::RobotState::IsAutonomous(); })
      .WithPosition(6,1).WithSize(1,1);
  tab.AddBoolean("Tape found",[this] { return storageScan_.Found(); }).WithPosition(7,1).WithSize(1,1);
  for (int i=0;i<4;++i) {
    tab.AddString("Cobra CH"+std::to_string(i)+" V",[this,i] {
      return cobraCheck_.ChannelReadingValid(i)?DisplayNumber(line_.volts[i],3):std::string("--");
    }).WithPosition(2*i,2).WithSize(2,1);
  }
  tab.AddString("Wall support-reference",[this] {
    const bool driving=storageStage_==StorageStage::ToStorage || storageStage_==StorageStage::ToST1 || storageStage_==StorageStage::Scan;
    if (!driving) return storageReferenceStatus_;
    const auto& status=navigation_.WallSupportStatus();
    return status.substr(0,status.find(';'));
  }).WithPosition(0,3).WithSize(4,1);
  tab.AddString("Scan mm",[this] { return DisplayNumber(storageScan_.TravelMM()); }).WithPosition(4,3).WithSize(2,1);
  tab.AddString("Tape channel",[this] { return storageScan_.Channel()<0?std::string("--"):std::to_string(storageScan_.Channel()); })
      .WithPosition(6,3).WithSize(2,1);
  startStorageTest_.SetBoolean(false); stopStorageTest_.SetBoolean(false);
}
