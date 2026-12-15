#pragma once

#include <memory>
#include <string>
#include <vector>

#include <frc/AnalogInput.h>
#include <frc/DigitalInput.h>
#include <frc/SPI.h>
#include <frc/Ultrasonic.h>
#include <frc/Timer.h>
#include <frc/Joystick.h>
#include <frc2/command/SubsystemBase.h>
#include <networktables/NetworkTableEntry.h>
#include <studica/TitanQuad.h>
#include <studica/TitanQuadEncoder.h>
#include <studica/Servo.h>
#include <studica/Cobra.h>

#include "AHRS.h"
#include "Sensors.h"
#include "TeleopControl.h"
#include "Autonomous.h"

// Physical IO and final output gating.
class Hardware {
 public:
  Hardware();

  void ResetDriveEncoders();
  double GetWheelEncoderRaw(int wheel);
  void SetWheelPwm(int wheel, double output,
                   double maxOutput=localization_config::TELEOP_MAX_MOTOR_OUTPUT,
                   double runningFloor=wheel_drive_config::MIN_RUNNING_OUTPUT);
  double GetWheelCommand(int wheel) const;
  // Explicit callers keep autonomous output treatment out of manual driving.
  void DriveTeleopRobotRelative(double forward, double left, double yawRadps,
                               double maxOutput, double dt);
  void DriveAutonomousRobotRelative(double forward, double left, double yawRadps,
                                   double maxOutput, double dt);
  // Tape controller bounds translation at the shared floor; yaw-only recovery
  // uses the normal mixer with that same floor through the final Titan output.
  void DriveTapeRobotRelative(double left,double yawRadps,double maxOutput,double dt);
  void DriveRetreatRobotRelative(double forward,double maxOutput,double dt);
  void DriveSpinSample(double duty,double dt);
  double GetWheelMeasuredMMps(int i) const { return wheelDrive_.MeasuredMMps(i); }
  bool HasDriveFault() const { return wheelDrive_.HasFault(); }
  std::string GetDriveStatus() const;
  void StopDrive();
  void StopLift();
  // Constant-duty calibration versus variable-PWM normal position control.
  void SetLiftDirection(int direction,bool autonomousCommand);
  void SetLiftPwm(double output,bool autonomousCommand);
  void SetServoAngle(int servo,double degrees,bool enabled);
  void StopServos();
  double GetLiftEncoderRaw() { return liftEncoder_.GetRaw(); }
  double GetLiftCommand() const { return liftCommand_; }
  bool LiftUpperRaw() { return upperLiftLimit_.Get(); }
  bool LiftLowerRaw() { return lowerLiftLimit_.Get(); }
  bool LiftUpperPressed() { return LiftUpperRaw()==lift_config::UPPER_ACTIVE_LEVEL; }
  bool LiftLowerPressed() { return LiftLowerRaw()==lift_config::LOWER_ACTIVE_LEVEL; }
  void SetAutonomousDriveEnabled(bool enabled) { autonomousDriveEnabled_=enabled; }

  double GetYawDegrees();
  double GetYawRateDegreesPerSecond();
  void SampleImu(double now);
  bool IsImuReady() const { return imuReady_; }
  std::string GetImuStatus() const;
  double GetWorldAccelX_G();
  double GetWorldAccelY_G();
  bool IsImuConnected();
  bool IsImuCalibrating();

  void PingSonar(int index);
  double GetSonarRangeMM(int index) const;
  bool IsSonarRangeValid(int index) const;
  IrReading ReadIr(int index);
  LineReading ReadLine();

 private:
  enum class DriveOutputProfile { Normal, Tape, Retreat, SpinSample };
  DriveOutputProfile lastDriveProfile_=DriveOutputProfile::Normal;
  static bool TeleopMotorMotionAllowed();
  bool AutonomousMotorMotionAllowed() const;
  bool DriveMotorMotionAllowed() const;
  void DriveWithContext(double forward,double left,double yawRadps,
                        double maxOutput,double dt,WheelDriveContext context,
                        DriveOutputProfile profile=DriveOutputProfile::Normal);
  bool autonomousDriveEnabled_=false;
  std::unique_ptr<studica::Cobra> cobra_;
  WheelDriveController wheelDrive_;
  WheelVelocityControl wheelVelocity_[3];
  bool teleopWheelActive_=false;
  double wheelCommands_[localization_config::WHEEL_COUNT] = {0.0, 0.0, 0.0};
  studica::TitanQuad frontLeftMotor_{localization_config::TITAN_CAN_ID,
                              localization_config::TITAN_MOTOR_FREQUENCY_HZ,
                              localization_config::WHEEL_TITAN_PORT[0]};
  studica::TitanQuad rearMotor_{localization_config::TITAN_CAN_ID,
                              localization_config::TITAN_MOTOR_FREQUENCY_HZ,
                              localization_config::WHEEL_TITAN_PORT[1]};
  studica::TitanQuad frontRightMotor_{localization_config::TITAN_CAN_ID,
                              localization_config::TITAN_MOTOR_FREQUENCY_HZ,
                              localization_config::WHEEL_TITAN_PORT[2]};
  studica::TitanQuadEncoder frontLeftEncoder_{
      frontLeftMotor_, localization_config::WHEEL_TITAN_PORT[0],
      localization_config::ENCODER_MM_PER_COUNT};
  studica::TitanQuadEncoder rearEncoder_{
      rearMotor_, localization_config::WHEEL_TITAN_PORT[1],
      localization_config::ENCODER_MM_PER_COUNT};
  studica::TitanQuadEncoder frontRightEncoder_{
      frontRightMotor_, localization_config::WHEEL_TITAN_PORT[2],
      localization_config::ENCODER_MM_PER_COUNT};
  studica::TitanQuad liftMotor_{localization_config::TITAN_CAN_ID,
      localization_config::TITAN_MOTOR_FREQUENCY_HZ,lift_config::TITAN_PORT};
  studica::TitanQuadEncoder liftEncoder_{liftMotor_,lift_config::TITAN_PORT,1.0}; // raw counts, not wheel mm
  frc::DigitalInput upperLiftLimit_{lift_config::UPPER_LIMIT_DIO};
  frc::DigitalInput lowerLiftLimit_{lift_config::LOWER_LIMIT_DIO};
  double liftCommand_=0;
  studica::Servo manualServo_{servo_config::PWM[0]};
  studica::Servo triangleServo_{servo_config::PWM[1]};

  frc::Ultrasonic rearLeftSonar_{localization_config::SONARS[0].triggerDio,
                            localization_config::SONARS[0].echoDio};
  frc::Ultrasonic rearRightSonar_{localization_config::SONARS[1].triggerDio,
                           localization_config::SONARS[1].echoDio};
  frc::AnalogInput leftIr_{localization_config::IR_ANALOG_CHANNEL[0]};
  frc::AnalogInput rightIr_{localization_config::IR_ANALOG_CHANNEL[1]};

  AHRS imu_{frc::SPI::Port::kMXP}; // preserve the original device sampling configuration
  YawRateEstimator yawRate_;
  double imuYawDeg_=0,imuYawRateDps_=0,imuTemperatureC_=0,imuSampleTime_=-1,imuCalibrationDoneSince_=-1;
  double imuUpdateCount_=-1;
  std::uint32_t imuTimestamp_=0;
  bool imuHaveSample_=false,imuConnected_=false,imuCalibrating_=true,imuReady_=false,imuDataFresh_=false;
};

// Mode-isolated pose observers. Only Autonomous uses the simplified odometry.
class Localization {
 public:
  explicit Localization(Hardware* hardware);
  void Reset(double x_MM,double y_MM,double headingDeg);
  void ApplyReference(RobotPose pose,bool resetHeading,double headingCorrection=0);
  void UpdateOdometry(double dtSeconds,double now);
  void SetAutonomousMode(bool autonomous);
  void CorrectAutonomousPose(ArenaPoint delta,double headingCorrection) {
    if (autonomousMode_) {
      odometry_.CorrectPosition(delta.x,delta.y);
      odometry_.CorrectHeading(headingCorrection);
    }
  }
  bool IsHealthy() const { return autonomousMode_?odometry_.Healthy():teleopTelemetry_.Healthy(); }
  const char* OdometryFaultReason() const { return autonomousMode_?odometry_.FaultReason():"Teleop odometry unavailable"; }
  const RobotPose& GetPose() const { return autonomousMode_?odometry_.Pose():teleopTelemetry_.Pose(); }
  double HeadingOffsetDegrees() const {
    return (autonomousMode_?odometry_.HeadingOffsetRad():teleopTelemetry_.HeadingOffsetRad())*180/robot_geometry::PI;
  }
  double GetBodyVelocityX_MMps() const { return autonomousMode_?odometry_.ForwardSpeed():teleopTelemetry_.ForwardSpeed(); }
  double GetBodyVelocityY_MMps() const { return autonomousMode_?odometry_.LeftSpeed():teleopTelemetry_.LeftSpeed(); }
  double YawRateDegreesPerSecond() const {
    return autonomousMode_ && stationaryYaw_.Holding()?0:hardware_->GetYawRateDegreesPerSecond();
  }
  double YawDriftCorrectionDegrees() const { return autonomousMode_?stationaryYaw_.CorrectionDegrees():0; }
  bool IsHeadingHeld() const { return autonomousMode_ && stationaryYaw_.Holding(); }
 private:
  Hardware* hardware_;
  drive_kinematics::EncoderGyroOdometry odometry_;
  drive_kinematics::TeleopPoseTelemetry teleopTelemetry_;
  bool autonomousMode_=false;
  bool imuSynchronized_=false;
  StationaryYawCorrection stationaryYaw_;
  double headingYawDeg_=0;
};
// Project 8: manual driving, position route and operator-started line alignment.
class RobotSubsystem : public frc2::SubsystemBase {
 public:
  RobotSubsystem();
  void Periodic() override;
  void InitializeDashboard(); // called after stale NetworkTables are cleared
  void EnterAutonomous();
  void StopAll();
  // Explicit endpoint tasks; no height scale or mission sequence is assumed.
  bool StartAutonomousLift(int direction); // +1 top height, -1 zero height; enabled Auto only
  bool SetLiftTargetMM(double heightMM); // shared normal height task; also updates Lift target field
  void StopAutonomousLift();

 private:
  static std::string DisplayNumber(double value,int decimals=1);
  void InitializeSensingDashboard();
  void InitializeNavigationDashboard();
  void InitializeManipulatorDashboard();
  enum class PositionStage { Idle, WaitingLift, InitialReference, Next, Driving, AwaitingTask,
    PreparingTape, AlignTapeHeading, Scan, Retreat, Complete, Stopped };
  void UpdatePositionDriver(double now,double dt,bool start,bool nextTask);
  void UpdateSpinSample(double now,double dt);
  void UpdateBrakeSample(double now,double dt);
  std::string BrakeLabel() const;
  void EnterStage(PositionStage stage,const std::string& status);
  void UpdateRoute(double now,double dt);
  void UpdateTapeTask(double now,double dt);
  void UpdateBackwardRetreat(const NavigationInput& in);
  bool PositionDriverRunning() const;
  void StopPositionDriver(const std::string& status);
  void BeginLiftCalibration(double now,bool automatic);
  void UpdateLift(double now);
  void UpdateTeleopServos();
  void UpdateTeleopDrive(double dt);
  void UpdateSonarPoll(double now);
  NavigationInput NavigationSample(double now,double dt,bool referenceOnly=false);
  void UpdateNavigation(double now,double dt,bool reference=false);

  Hardware hardware_;
  Localization localization_{&hardware_};
  GoalNavigationRoutine navigation_;
  PositionStage positionStage_=PositionStage::Idle;
  TapeSearchController tapeSearch_;
  BackwardRetreatController backwardRetreat_;
  unsigned nextPosition_=0;
  int activePosition_=-1;
  std::string positionStatus_="Route is configured in RobotConfig.h; enable Autonomous, then Run";
  nt::NetworkTableEntry nextTask_,goToGoal_,stopNavigation_;
  nt::NetworkTableEntry spinButton_;
  nt::NetworkTableEntry brakeButton_;
  unsigned brakeIndex_=0;
  struct BrakeSample {
    double start=-1, sample=-1, cut=-1;
    double baseline=0, cutDistance=0, speed=0;
    RobotPose origin{};
  } brake_;
  unsigned spinIndex_=0;
  double spinStarted_=-1,spinBaseline_=-1,spinCounts_[3]={};

  bool autonomousSession_=false;
  std::string routineNotice_;
  frc::Joystick driver_{localization_config::DRIVER_JOYSTICK_PORT};
  TeleopDriveController teleopDrive_;
  LiftController lift_;
  LiftPositionController liftPosition_;
  LiftStrokeCalibration liftCalibration_;
  bool autoLiftInitialized_=false,autoLiftStartupActive_=false;
  ServoTeleopController servoTeleop_;
  nt::NetworkTableEntry liftAutoUp_,liftAutoDown_,liftAutoStop_,liftCalibrate_,liftGoHeight_,liftTargetHeight_;
  int liftManualDirection_=0;
  std::string liftNotice_;
  bool driverConnected_=false;
  double driverRawX_=0,driverRawY_=0;
  double driverRightX_=0;
  LineReading line_;
  CobraCheck cobraCheck_;
  double lastLoopTime_=0;
  double controlDt_=localization_config::CONTROL_PERIOD_S;
  double driveStoppedSince_=-1;
  double peakControlDt_=0;
  double lastSensorTime_=-1;
  double lastCobraTime_=-1;
  IrReading irReading_[localization_config::IR_COUNT];
  int nextSonarIndex_=0;
  bool sonarAwaitingEcho_=false;
  double sonarPingTime_=0,lastSonarPingTime_=0;
  double sonarRanges_MM_[localization_config::SONAR_COUNT]={-1,-1};
  double sonarReadTime_[localization_config::SONAR_COUNT]={-1,-1};
  bool sonarRangeValid_[localization_config::SONAR_COUNT]={false,false};
};
