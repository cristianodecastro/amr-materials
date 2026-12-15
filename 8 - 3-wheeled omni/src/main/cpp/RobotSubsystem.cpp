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

// Presentation only: keep readable precision without changing control samples.
std::string RobotSubsystem::DisplayNumber(double value,int decimals) {
  if (!std::isfinite(value)) return "--";
  std::ostringstream out;
  out<<std::fixed<<std::setprecision(decimals)<<value;
  return out.str();
}
namespace {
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
void RobotSubsystem::StopAll() {
  brake_=BrakeSample{};
  brakeButton_.SetBoolean(false);
  spinStarted_=-1;
  spinButton_.SetBoolean(false);
  if (PositionDriverRunning()) StopPositionDriver("Position sequence cancelled by mode/Disable");
  StopAutonomousLift();
  hardware_.StopServos(); servoTeleop_.Disarm();
  liftAutoUp_.SetBoolean(false); liftAutoDown_.SetBoolean(false); liftAutoStop_.SetBoolean(false);
  liftCalibrate_.SetBoolean(false); liftGoHeight_.SetBoolean(false);
  hardware_.SetAutonomousDriveEnabled(false);
  hardware_.StopDrive();

  teleopDrive_.Update(false,false,0,0,0,localization_config::CONTROL_PERIOD_S);
  autonomousSession_=false;
  if (navigation_.IsRunning()) navigation_.Abort();
  nextTask_.SetBoolean(false); goToGoal_.SetBoolean(false); stopNavigation_.SetBoolean(false);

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
  // Cobra is read every nominal 20ms control frame during tape scanning so a
  // narrow peak is less likely to fall between the normal 20Hz sensor samples.
  if (positionStage_==PositionStage::Scan || lastCobraTime_<0 ||
      now-lastCobraTime_>=localization_config::SENSOR_UPDATE_PERIOD_S) {
    line_=hardware_.ReadLine();
    lastCobraTime_=now;
    cobraCheck_.Update(line_,now); // keep the supplied white/black calibration
  }
  // IR sampling stays at its original 20Hz rate and retains its own timestamp.
  if (lastSensorTime_<0 || now-lastSensorTime_>=localization_config::SENSOR_UPDATE_PERIOD_S) {
    for (int i=0;i<localization_config::IR_COUNT;++i) irReading_[i]=hardware_.ReadIr(i);
    lastSensorTime_=now;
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


  const auto pressed=[](nt::NetworkTableEntry& entry) {
    const bool value=entry.GetBoolean(false);
    if (value) entry.SetBoolean(false);
    return value;
  };
  const bool nextTask=pressed(nextTask_),run=pressed(goToGoal_),stopNav=pressed(stopNavigation_);
  const bool spin=pressed(spinButton_);
  const bool brake=pressed(brakeButton_);
  if (enabled && frc::RobotState::IsAutonomous() && !frc::RobotState::IsTest()) {
    if (stopNav) {
      brake_=BrakeSample{};
      spinStarted_=-1;
      StopPositionDriver("Position sequence stopped");
      if (navigation_.IsRunning()) navigation_.Abort();
      if (autoLiftStartupActive_ || liftCalibration_.Running()) StopAutonomousLift();
    } else if (brake_.start>=0) {
      UpdateBrakeSample(now,dt);
    } else if (spinStarted_>=0) {
      UpdateSpinSample(now,dt);
    } else if (run || nextTask || PositionDriverRunning()) {
      UpdatePositionDriver(now,dt,run,nextTask);
    } else if (brake && !spin) {
      UpdateBrakeSample(now,dt);
    } else if (spin && !brake) {
      UpdateSpinSample(now,dt);
    } else {
      hardware_.SetAutonomousDriveEnabled(false); hardware_.StopDrive();
      if (liftCalibration_.Running() || autoLiftStartupActive_)
        routineNotice_="First Autonomous: calibrating lift";
    }
  } else {
    if (autonomousSession_) StopAll();
    if (stopNav) { StopPositionDriver("Position sequence stopped"); navigation_.Abort(); }
    if (run || nextTask) routineNotice_="Enable Autonomous, then press Run or Next task";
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
    if (brake_.start>=0 || spinStarted_>=0) {
      brake_=BrakeSample{};
      spinStarted_=-1;
      routineNotice_="Drive measurement cancelled for lift calibration";
    }
    if (PositionDriverRunning()) StopPositionDriver("Position sequence stopped for lift calibration");
    BeginLiftCalibration(now,autonomous && !autoLiftInitialized_);
  }
  if (liftCalibration_.Running()) {
    liftCalibration_.Update(allowed,upper,lower,raw,now);
    if (liftCalibration_.Complete()) {
      if (liftCalibration_.UpperHomeOnly()) lift_.ReferenceUpper(raw);
      lift_.SetCalibratedStroke(liftCalibration_.StrokeCounts()); // diagnostic span only; mm scale stays 200/3806
      // The single upward stroke already reached the top; keep the displayed
      // default target at 200 mm without scheduling another traverse.
      SetLiftTargetMM(lift_config::DEFAULT_HEIGHT_MM);
    }
    hardware_.SetLiftDirection(liftCalibration_.Direction(),autonomous);
    return;
  }
  if (autoLiftStartupActive_) {
    if (!liftCalibration_.Complete()) {
      autoLiftStartupActive_=false;
      liftNotice_="Automatic calibration did not complete; press Calibrate lift to retry";
    } else {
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
void RobotSubsystem::BeginLiftCalibration(double now,bool automatic) {
  StopAutonomousLift();
  if (navigation_.IsRunning()) navigation_.Abort();
  hardware_.SetAutonomousDriveEnabled(false); hardware_.StopDrive();
  teleopDrive_.Update(false,false,0,0,0,localization_config::CONTROL_PERIOD_S);
  liftTargetHeight_.SetDouble(lift_config::DEFAULT_HEIGHT_MM);
  liftPosition_.StopAt(lift_config::DEFAULT_HEIGHT_MM);
  autoLiftStartupActive_=automatic;
  liftCalibration_.Start(now,automatic && hardware_.LiftUpperPressed());
}
void RobotSubsystem::InitializeManipulatorDashboard() {
  auto& tab=frc::Shuffleboard::GetTab("Manipulator");
  tab.AddString("Lift status",[this] {
    return liftNotice_.empty()?std::string(liftPosition_.Status()):liftNotice_;
  }).WithPosition(0,0).WithSize(4,1);
  tab.AddString("Calibration",[this] {
    return std::string(liftCalibration_.Status());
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
  tab.AddBoolean("Cobra ready",[this] { return cobraCheck_.Ready() && line_.communicationValid; }).WithPosition(6,0).WithSize(2,1);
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
  tab.AddString("Line alignment",[this] { return tapeSearch_.Status(); })
      .WithPosition(0,3).WithSize(3,1);
  tab.AddString("Wall support X / Y",[this] {
    return positionStage_==PositionStage::Driving?navigation_.WallSupportStatus():std::string("Idle");
  }).WithPosition(3,3).WithSize(2,1);
  tab.AddString("Rear wall yaw (last)",[this] { return navigation_.SonarHeadingStatus(); })
      .WithPosition(5,3).WithSize(3,1);
}
void RobotSubsystem::InitializeNavigationDashboard() {
  auto& tab=frc::Shuffleboard::GetTab("Navigation");
  // Crucial pose components are independent numeric, supplier-only topics.
  tab.AddNumber("X (mm)",[this] {
    return (positionStage_==PositionStage::Driving?
        navigation_.ControlPose():localization_.GetPose()).x_MM;
  }).WithPosition(0,0).WithSize(2,1);
  tab.AddNumber("Y (mm)",[this] {
    return (positionStage_==PositionStage::Driving?
        navigation_.ControlPose():localization_.GetPose()).y_MM;
  }).WithPosition(2,0).WithSize(2,1);
  tab.AddNumber("Theta (deg)",[this] {
    return localization_.GetPose().headingRad*180/robot_geometry::PI;
  }).WithPosition(4,0).WithSize(2,1);
  tab.AddBoolean("Enabled",[] { return frc::RobotState::IsEnabled(); }).WithPosition(6,0).WithSize(1,1);
  tab.AddBoolean("IMU ready",[this] { return hardware_.IsImuReady(); }).WithPosition(7,0).WithSize(1,1);
  for (int i=0;i<localization_config::WHEEL_COUNT;++i) {
    const std::string port="M"+std::to_string(localization_config::WHEEL_TITAN_PORT[i]);
    tab.AddString(port+" count mmps PWM%",[this,i] {
      return DisplayNumber(hardware_.GetWheelEncoderRaw(i),0)+" / "+
          DisplayNumber(hardware_.GetWheelMeasuredMMps(i),0)+" / "+DisplayNumber(hardware_.GetWheelCommand(i)*100,0);
    }).WithPosition(2*i,1).WithSize(2,1);
  }
  tab.AddBoolean("Referenced",[this] { return navigation_.HasReference(); }).WithPosition(6,1).WithSize(1,1);
  tab.AddBoolean("Next ready",[this] { return positionStage_==PositionStage::AwaitingTask; }).WithPosition(7,1).WithSize(1,1);
  tab.AddString("Code route - name (X,Y,deg)",[] {
    std::string route;
    for (const auto& pose:position_driver_config::ROUTE) {
      if (!route.empty()) route+=" > ";
      route+=std::string(pose.name)+" ("+DisplayWallInput(pose.xMM)+","+
          DisplayWallInput(pose.yMM)+","+DisplayWallInput(pose.headingDeg)+")";
    }
    return route;
  }).WithPosition(0,2).WithSize(4,1);
  brakeButton_=tab.Add("Brake test",false).WithWidget(frc::BuiltInWidgets::kToggleButton)
      .WithPosition(4,2).WithSize(1,1).GetEntry();
  brakeButton_.SetBoolean(false);
  tab.AddString("Brake mm/s",[this] { return BrakeLabel(); }).WithPosition(5,2).WithSize(1,1);
  tab.AddString("Start walls, heading",[] {
    const auto& start=position_driver_config::INITIAL_POSITION;
    return std::string(start.name)+" | X="+(start.wallXMM>=0?DisplayWallInput(start.wallXMM):"keep")+
        " Y="+(start.wallYMM>=0?DisplayWallInput(start.wallYMM):"keep")+
        " H="+(position_driver_config::SET_INITIAL_HEADING?DisplayWallInput(start.headingDeg):"keep");
  }).WithPosition(6,2).WithSize(2,1);
  tab.AddString("Navigation P8-r77",[this] {
    if (hardware_.HasDriveFault()) return hardware_.GetDriveStatus();
    if (autoLiftStartupActive_) return std::string("First Auto: calibrating lift");
    if (!routineNotice_.empty()) return routineNotice_;
    if (PositionDriverRunning() || positionStage_==PositionStage::Complete || positionStage_==PositionStage::Stopped)
      return positionStatus_;
    if (frc::RobotState::IsOperatorControl()) return std::string(teleopDrive_.GetStatus());
    return navigation_.HasReference()?navigation_.Status():navigation_.InitializationStatus();
  }).WithPosition(0,3).WithSize(4,1);
  spinButton_=tab.Add("Spin test",false).WithWidget(frc::BuiltInWidgets::kToggleButton)
      .WithPosition(4,3).WithSize(1,1).GetEntry();
  spinButton_.SetBoolean(false);
  nextTask_=tab.Add("Next task",false).WithWidget(frc::BuiltInWidgets::kToggleButton)
      .WithPosition(5,3).WithSize(1,1).GetEntry();
  goToGoal_=tab.Add("Run",false).WithWidget(frc::BuiltInWidgets::kToggleButton)
      .WithPosition(6,3).WithSize(1,1).GetEntry();
  stopNavigation_=tab.Add("Stop",false).WithWidget(frc::BuiltInWidgets::kToggleButton)
      .WithPosition(7,3).WithSize(1,1).GetEntry();
  nextTask_.SetBoolean(false); goToGoal_.SetBoolean(false); stopNavigation_.SetBoolean(false);
}
