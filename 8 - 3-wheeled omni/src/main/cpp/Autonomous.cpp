// Autonomous operation is organized in execution order. Start at
// RobotSubsystem::UpdatePositionDriver for the route and task transitions.
// RobotSubsystem::Periodic samples hardware and updates odometry once per tick.
// RobotConfig.h owns the waypoints, limits and gains.
#include "Autonomous.h"
#include "TeleopControl.h"
#include <algorithm>
#include <cmath>
#ifndef ARENA_TEST_STANDALONE
#include "RobotControl.h"
#include <frc/DriverStation.h>
#endif

namespace at = heading_control_config;
namespace cfg = position_driver_config;

// Standalone controller checks do not link the VMX or Driver Station libraries.
#ifndef ARENA_TEST_STANDALONE

// ============================================================================
// 1. Mission sequence and drive commands
// ============================================================================

void RobotSubsystem::EnterAutonomous() {
  const bool keepReference = navigation_.HasReference();
  StopAll();
  localization_.SetAutonomousMode(true);
  autonomousSession_ = true;
  routineNotice_.clear();
  if (!keepReference) navigation_.Enter();
  peakControlDt_ = 0;
  if (lift_config::CALIBRATE_ON_FIRST_AUTONOMOUS && !autoLiftInitialized_)
    BeginLiftCalibration(frc::Timer::GetFPGATimestamp(), true);
}

bool RobotSubsystem::PositionDriverRunning() const {
  return positionStage_ >= PositionStage::WaitingLift && positionStage_ <= PositionStage::Retreat;
}

void RobotSubsystem::StopPositionDriver(const std::string& status) {
  tapeSearch_.Abort();
  backwardRetreat_.Abort();
  positionStage_ = PositionStage::Stopped;
  positionStatus_ = status;
  routineNotice_.clear();
  if (navigation_.IsRunning()) navigation_.Abort();
  hardware_.SetAutonomousDriveEnabled(false);
  hardware_.StopDrive();
}

void RobotSubsystem::EnterStage(PositionStage stage, const std::string& status) {
  positionStage_ = stage;
  positionStatus_ = status;
}

// One open-loop calibration point per press. Never chain rotations or resume
// a route. Use net counts over the steady interval, excluding acceleration.
void RobotSubsystem::UpdateSpinSample(double now, double dt) {
  using namespace wheel_drive_config;
  constexpr unsigned steps = sizeof(SPIN_PERCENT) / sizeof(SPIN_PERCENT[0]);
  const int percent = SPIN_PERCENT[spinIndex_ % steps];
  const bool ccw = spinIndex_ < steps;
  const std::string label = std::string(ccw ? "CCW " : "CW ") + std::to_string(percent) + "%";
  const auto finish = [this](const std::string& message) {
    hardware_.SetAutonomousDriveEnabled(false);
    hardware_.StopDrive();
    spinStarted_ = -1;
    routineNotice_ = message;
  };
  if (!autonomousSession_ || !frc::DriverStation::GetInstance().IsDSAttached() ||
      autoLiftStartupActive_ || liftCalibration_.Running() || !std::isfinite(now) ||
      !(dt > 0 && dt <= MAX_SAMPLE_S) || percent < MIN_RUNNING_OUTPUT * 100 - 1e-9 ||
      percent > localization_config::TELEOP_MAX_MOTOR_OUTPUT * 100)
    return finish("Spin cancelled: check mode, lift, timing or PWM");

  if (spinStarted_ < 0) {
    if (driveStoppedSince_ < 0) return finish("Spin test requires a stationary robot");
    spinStarted_ = now;
    spinBaseline_ = -1;
    routineNotice_ = "Measuring " + label;
  }
  if (spinBaseline_ < 0 && now - spinStarted_ >= SPIN_SETTLE_S) {
    spinBaseline_ = now;
    for (int i = 0; i < 3; ++i) spinCounts_[i] = hardware_.GetWheelEncoderRaw(i);
  }
  hardware_.SetAutonomousDriveEnabled(true);
  hardware_.DriveSpinSample((ccw ? percent : -percent) / 100.0, dt);
  if (hardware_.HasDriveFault()) return finish(hardware_.GetDriveStatus());
  if (spinBaseline_ < 0 || now - spinBaseline_ < SPIN_MEASURE_S) return;

  std::string result = label + " M0/1/2 mm/s";
  for (int i = 0; i < 3; ++i) {
    const double counts = hardware_.GetWheelEncoderRaw(i) - spinCounts_[i];
    const double speed = counts * localization_config::WHEEL_ENCODER_SIGN[i] *
                         localization_config::ENCODER_MM_PER_COUNT / (now - spinBaseline_);
    result += " " + DisplayNumber(speed, 1);
  }
  spinIndex_ = (spinIndex_ + 1) % (2 * steps);
  finish(result);
}

// Open-floor measurement only. A button press runs one leg, never an automatic
// return. Project raw encoder/gyro odometry onto the starting travel direction.
std::string RobotSubsystem::BrakeLabel() const {
  static const char* names[]={"Fwd","Back","Left","Right"};
  return std::string(names[brakeIndex_%4])+" "+
         DisplayNumber(wheel_drive_config::BRAKE_TEST_SPEEDS_MMPS[brakeIndex_/4],0);
}

void RobotSubsystem::UpdateBrakeSample(double now,double dt) {
  using namespace wheel_drive_config;
  const auto neutral=[this] {
    hardware_.SetAutonomousDriveEnabled(false);
    hardware_.StopDrive();
  };
  const auto finish=[&](const std::string& message) {
    neutral();
    brake_=BrakeSample{};
    routineNotice_=message;
  };
  const auto in=NavigationSample(now,dt);
  const auto& pose=in.motion.pose;
  const double target=BRAKE_TEST_SPEEDS_MMPS[brakeIndex_/4];
  if (!autonomousSession_ || !in.healthIssue.empty() || !robot_geometry::Finite(pose) || autoLiftStartupActive_ ||
      liftCalibration_.Running() || !(dt>0 && dt<=MAX_SAMPLE_S) || !std::isfinite(now) ||
      !(target>0 && target<=navigation_config::SPEED_MMPS))
    return finish("Brake cancelled: "+(in.healthIssue.empty()?std::string("check lift, timing or speed"):in.healthIssue));

  if (brake_.start<0) {
    if (driveStoppedSince_<0 || now-driveStoppedSince_<BRAKE_TEST_STILL_S)
      return finish("Start at rest");
    brake_.origin=pose;
    brake_.start=now;
  }
  const int direction=brakeIndex_%4;
  const double sign=direction%2==0?1:-1;
  const double angle=robot_geometry::ArenaAngle(brake_.origin.headingRad);
  const double dx=pose.x_MM-brake_.origin.x_MM,dy=pose.y_MM-brake_.origin.y_MM;
  const double forward=dx*std::cos(angle)+dy*std::sin(angle);
  const double left=dy*std::cos(angle)-dx*std::sin(angle);
  const double travel=sign*(direction<2?forward:left);
  const double side=direction<2?left:forward;
  if (travel < -navigation_config::POSITION_TOLERANCE_MM ||
      std::hypot(dx,dy)>BRAKE_TEST_MAX_TRAVEL_MM || std::fabs(side)>BRAKE_TEST_MAX_SIDE_MM ||
      std::fabs(robot_geometry::Wrap(pose.headingRad-brake_.origin.headingRad))>
          robot_geometry::Radians(BRAKE_TEST_MAX_TURN_DEG))
    return finish("Brake cancelled: travel or heading limit");

  if (brake_.cut>=0) {
    neutral();
    if (now-brake_.cut>BRAKE_TEST_COAST_TIMEOUT_S) return finish("Brake: no stable stop");
    if (driveStoppedSince_<brake_.cut || now-driveStoppedSince_<BRAKE_TEST_STILL_S) return;
    const double coast=travel-brake_.cutDistance;
    if (coast < -1 || brake_.speed<target*0.5) return finish("Brake: check travel or encoders");
    const auto result=BrakeLabel()+" | "+DisplayNumber(brake_.speed,1)+" mm/s, "+
                      DisplayNumber(coast,1)+" mm coast";
    constexpr unsigned speeds=sizeof(BRAKE_TEST_SPEEDS_MMPS)/sizeof(BRAKE_TEST_SPEEDS_MMPS[0]);
    brakeIndex_=(brakeIndex_+1)%(4*speeds);
    return finish(result);
  }

  const double elapsed=now-brake_.start;
  const double plateau=target/BRAKE_TEST_ACCEL_MMPS2+BRAKE_TEST_SETTLE_S;
  if (elapsed>=plateau && brake_.sample<0) {
    brake_.sample=now;
    brake_.baseline=travel;
  }
  if (brake_.sample>=0 && now-brake_.sample>=BRAKE_TEST_SAMPLE_S) {
    brake_.speed=(travel-brake_.baseline)/(now-brake_.sample);
    brake_.cut=now;
    brake_.cutDistance=travel;
    neutral();
    routineNotice_=BrakeLabel()+" | Measuring coast";
    return;
  }
  const double speed=sign*std::min(target,BRAKE_TEST_ACCEL_MMPS2*(elapsed+dt));
  routineNotice_=BrakeLabel()+" | Measuring speed";
  hardware_.SetAutonomousDriveEnabled(true);
  hardware_.DriveAutonomousRobotRelative(direction<2?speed:0,direction<2?0:speed,0,
                                         localization_config::TELEOP_MAX_MOTOR_OUTPUT,dt);
  if (hardware_.HasDriveFault()) finish(hardware_.GetDriveStatus());
}

// One scheduler tick. Route setup can advance into driving immediately.
// The tape controller can also hand off directly to retreat within a tick.
void RobotSubsystem::UpdatePositionDriver(double now, double dt, bool start, bool nextTask) {
  if (start && !PositionDriverRunning()) {
    if (!autonomousSession_ || !frc::DriverStation::GetInstance().IsDSAttached()) {
      positionStatus_ = "Enable Autonomous before Run";
      return;
    }
    nextPosition_ = 0;
    activePosition_ = -1;  // ROUTE and follow-up settings come only from the compiled header.
    tapeSearch_ = TapeSearchController{};
    backwardRetreat_ = BackwardRetreatController{};
    navigation_.Enter();
    routineNotice_.clear();
    hardware_.SetAutonomousDriveEnabled(false);
    hardware_.StopDrive();
    EnterStage(PositionStage::WaitingLift, "Waiting for lift initialization");
  }
  if (nextTask) {
    routineNotice_.clear();
    if (positionStage_ == PositionStage::AwaitingTask) {
      EnterStage(PositionStage::PreparingTape, "Next task: preparing tape centring");
    } else if (!PositionDriverRunning())
      routineNotice_ = "Press Run to initialize and reach the tape approach first";
  }
  if (!PositionDriverRunning()) return;
  switch (positionStage_) {
    case PositionStage::WaitingLift:
    case PositionStage::InitialReference:
    case PositionStage::Next:
    case PositionStage::Driving:
      UpdateRoute(now, dt);
      break;
    case PositionStage::AwaitingTask:
    case PositionStage::PreparingTape:
    case PositionStage::AlignTapeHeading:
    case PositionStage::Scan:
      UpdateTapeTask(now, dt);
      break;
    case PositionStage::Retreat:
      UpdateBackwardRetreat(NavigationSample(now, dt));
      break;
    default:
      break;
  }
}

void RobotSubsystem::UpdateRoute(double now, double dt) {
  if (positionStage_ == PositionStage::WaitingLift) {
    hardware_.SetAutonomousDriveEnabled(false);
    hardware_.StopDrive();
    if (autoLiftStartupActive_ || liftCalibration_.Running()) return;
    if (lift_config::CALIBRATE_ON_FIRST_AUTONOMOUS && !autoLiftInitialized_) {
      StopPositionDriver("Lift initialization incomplete; press Calibrate lift, then Run");
      return;
    }
    if (navigation_.HasReference())
      EnterStage(PositionStage::Next, "Starting position sequence");
    else {
      UpdateNavigation(now, dt, true);
      EnterStage(PositionStage::InitialReference, "Applying optional stopped references from RobotConfig.h");
    }
  }
  if (positionStage_ == PositionStage::InitialReference) {
    UpdateNavigation(now, dt);
    positionStatus_ = navigation_.InitializationStatus();
    if (navigation_.GetState() == GoalNavigationRoutine::State::Ready)
      EnterStage(PositionStage::Next, "Position initialized");
    else
      return;
  }
  if (positionStage_ == PositionStage::Next) {
    if (nextPosition_ >= cfg::ROUTE_COUNT) {
      EnterStage(PositionStage::Complete,
                 "Route complete: ST1/ST3 tape tasks and backward retreats finished");
      return;
    }
    // Explicit guide positions are continuous pass-throughs; named task positions
    // are stops. The last guide, if no task follows, is itself a final stop.
    std::vector<RobotPose> guides;
    std::vector<double> guideHeadingTolerances;
    while (nextPosition_ + 1 < cfg::ROUTE_COUNT && !cfg::ROUTE[nextPosition_].stop) {
      const auto& guide = cfg::ROUTE[nextPosition_++];
      guides.push_back({guide.xMM, guide.yMM, robot_geometry::Radians(guide.headingDeg)});
      guideHeadingTolerances.push_back(robot_geometry::Radians(guide.passHeadingToleranceDeg));
    }
    activePosition_ = nextPosition_++;
    const auto& goal = cfg::ROUTE[activePosition_];
    if (!navigation_.StartGoal({goal.xMM, goal.yMM, robot_geometry::Radians(goal.headingDeg)},
                               NavigationSample(now, dt), guides, goal.wallXMM, goal.wallYMM,
                               goal.requireSettledHeading, guideHeadingTolerances,
                               goal.alignRearWallHeading)) {
      StopPositionDriver(navigation_.Status());
      return;
    }
    EnterStage(PositionStage::Driving, std::string("To ") + goal.name);
  }
  if (positionStage_ == PositionStage::Driving) {
    UpdateNavigation(now, dt);
    const auto goal = cfg::ROUTE[activePosition_];
    const unsigned first = static_cast<unsigned>(activePosition_) - navigation_.IntermediateCount();
    const auto& target = cfg::ROUTE[first + navigation_.LegIndex()];
    positionStatus_ = std::string("To ") + target.name + " (" + DisplayNumber(target.xMM, 0) + "," +
                      DisplayNumber(target.yMM, 0) + "," + DisplayNumber(target.headingDeg, 0) + ") | " +
                      navigation_.Status();
    if (navigation_.GetState() == GoalNavigationRoutine::State::Fault ||
        navigation_.GetState() == GoalNavigationRoutine::State::Aborted) {
      StopPositionDriver(navigation_.Status());
      return;
    }
    if (navigation_.GetState() == GoalNavigationRoutine::State::Complete) {
      if (cfg::TapeSeekDirection(goal) != 0) {
        EnterStage(cfg::AUTO_START_TAPE_TASKS ? PositionStage::PreparingTape : PositionStage::AwaitingTask,
                   std::string(goal.name) + ": ready for tape seek and backward retreat");
      } else
        EnterStage(PositionStage::Next, std::string(goal.name) + ": goal and stopped reference complete");
    }
    return;
  }
}

// Range corrections end with regular navigation. Tape and retreat use the
// current encoder/gyro pose. Only the tape controller consumes Cobra readings.
void RobotSubsystem::UpdateTapeTask(double now, double dt) {
  if (positionStage_ == PositionStage::AwaitingTask) {
    hardware_.SetAutonomousDriveEnabled(false);
    hardware_.StopDrive();
    return;
  }
  if (positionStage_ == PositionStage::PreparingTape) {
    hardware_.SetAutonomousDriveEnabled(false);
    hardware_.StopDrive();
    const auto in = NavigationSample(now, dt);
    if (!GoalNavigationRoutine::StationaryForReference(in)) return;
    const auto& goal = cfg::ROUTE[activePosition_];
    if (!navigation_.StartHeadingAlignment(robot_geometry::Radians(goal.headingDeg), in,
                                           robot_geometry::Radians(cfg::SCAN_MAX_YAW_RATE_DPS),
                                           robot_geometry::Radians(cfg::SCAN_YAW_ACCEL_DPS2))) {
      StopPositionDriver(navigation_.Status());
      return;
    }
    EnterStage(PositionStage::AlignTapeHeading, "Before tape: checking the configured critical heading");
    return;
  }
  if (positionStage_ == PositionStage::AlignTapeHeading) {
    UpdateNavigation(now, dt);
    positionStatus_ = "Before tape: " + navigation_.Status();
    if (navigation_.GetState() == GoalNavigationRoutine::State::Fault ||
        navigation_.GetState() == GoalNavigationRoutine::State::Aborted) {
      StopPositionDriver(navigation_.Status());
      return;
    }
    if (navigation_.GetState() != GoalNavigationRoutine::State::Complete) return;
    const auto& goal = cfg::ROUTE[activePosition_];
    auto scanPose = localization_.GetPose();
    // Set the CONTROL TARGET to the code-defined heading, not a measured
    // coast error. This never resets/overwrites the gyro or odometry angle.
    scanPose.headingRad = robot_geometry::Radians(goal.headingDeg);
    tapeSearch_.Start(scanPose, now, cfg::TapeSeekDirection(goal));
    EnterStage(PositionStage::Scan, "Critical heading settled; seeking the storage tape");
    return;
  }
  if (positionStage_ == PositionStage::Scan) {
    auto in = NavigationSample(now, dt);
    // Only encoder/gyro odometry, heading and Cobra enter the tape controller.
    // Range readings remain available for display, never correction here.
    tapeSearch_.Update(in.motion, line_, cobraCheck_.Ready() && cobraCheck_.VoltagesValid(), lastCobraTime_);
    positionStatus_ = tapeSearch_.Status();
    if (tapeSearch_.Fault()) {
      StopPositionDriver(positionStatus_);
      return;
    }
    if (tapeSearch_.Found()) {
      if (!backwardRetreat_.Start(in.motion.pose, now)) {
        StopPositionDriver(backwardRetreat_.Status());
        return;
      }
      positionStage_ = PositionStage::Retreat;
      // Send the first backward command in the same frame as tape detection.
      UpdateBackwardRetreat(in);
      return;
    }
    hardware_.SetAutonomousDriveEnabled(tapeSearch_.Running());
    if (tapeSearch_.Running())
      hardware_.DriveTapeRobotRelative(tapeSearch_.Left(), tapeSearch_.Yaw(),
                                       localization_config::TELEOP_MAX_MOTOR_OUTPUT, dt);
    else
      hardware_.StopDrive();
    if (hardware_.HasDriveFault()) {
      StopPositionDriver(hardware_.GetDriveStatus());
      return;
    }
    return;
  }
}

void RobotSubsystem::UpdateBackwardRetreat(const NavigationInput& in) {
  backwardRetreat_.Update(in.motion, GoalNavigationRoutine::StationaryForReference(in));
  positionStatus_ = backwardRetreat_.Status() + " | " + DisplayNumber(backwardRetreat_.TravelMM(), 0) + "/" +
                    DisplayNumber(cfg::BACKWARD_AFTER_TAPE_MM, 0) + " mm";
  if (backwardRetreat_.Fault()) {
    StopPositionDriver(positionStatus_);
    return;
  }
  hardware_.SetAutonomousDriveEnabled(backwardRetreat_.Running());
  if (backwardRetreat_.Running())
    hardware_.DriveRetreatRobotRelative(backwardRetreat_.Forward(),
                                        localization_config::TELEOP_MAX_MOTOR_OUTPUT, in.motion.dt);
  else
    hardware_.StopDrive();
  if (hardware_.HasDriveFault()) {
    StopPositionDriver(hardware_.GetDriveStatus());
    return;
  }
  if (backwardRetreat_.Complete()) {
    positionStage_ = PositionStage::Next;
    positionStatus_ = "Tape found and backward retreat complete; continuing route";
  }
}

// ============================================================================
// 2. Localization and the boundary between measurements and commands
// ============================================================================

Localization::Localization(Hardware* hardware) : hardware_(hardware) {
  const auto& start = position_driver_config::INITIAL_POSITION;
  Reset(start.xMM, start.yMM, start.headingDeg);
}

void Localization::Reset(double x_MM, double y_MM, double headingDeg) {
  double counts[3];
  for (int i = 0; i < 3; ++i) counts[i] = hardware_->GetWheelEncoderRaw(i);
  const double yaw = autonomousMode_ ? headingYawDeg_ : hardware_->GetYawDegrees();
  odometry_.Reset({x_MM, y_MM, robot_geometry::Radians(headingDeg)}, counts, yaw);
  teleopTelemetry_.Reset({x_MM, y_MM, robot_geometry::Radians(headingDeg)}, counts, yaw,
                         hardware_->GetWorldAccelX_G(), hardware_->GetWorldAccelY_G());
  imuSynchronized_ = hardware_->IsImuReady();
}

void Localization::SetAutonomousMode(bool autonomous) {
  if (autonomous == autonomousMode_) return;
  const auto pose = GetPose();
  autonomousMode_ = autonomous;
  stationaryYaw_.Clear();
  headingYawDeg_ = hardware_->GetYawDegrees();
  Reset(pose.x_MM, pose.y_MM, pose.headingRad * 180 / robot_geometry::PI);
}

void Localization::ApplyReference(RobotPose pose, bool resetHeading, double headingCorrection) {
  if (resetHeading) {
    Reset(pose.x_MM, pose.y_MM, pose.headingRad * 180 / robot_geometry::PI);
    return;
  }
  // Preserve baselines and timing. A validated rear-pair correction adjusts
  // the arena offset only; a missing reference leaves the gyro frame intact.
  odometry_.CorrectPosition(pose.x_MM - odometry_.Pose().x_MM, pose.y_MM - odometry_.Pose().y_MM);
  if (autonomousMode_) odometry_.CorrectHeading(headingCorrection);
  teleopTelemetry_.SetPosition(pose.x_MM, pose.y_MM);
}

void Localization::UpdateOdometry(double dtSeconds, double now) {
  if (!hardware_->IsImuReady()) {
    imuSynchronized_ = false;
    stationaryYaw_.Clear();
    return;
  }
  double counts[3];
  bool neutral = true;
  for (int i = 0; i < 3; ++i) {
    counts[i] = hardware_->GetWheelEncoderRaw(i);
    neutral = neutral && hardware_->GetWheelCommand(i) == 0;
  }
  const double ax = hardware_->GetWorldAccelX_G(), ay = hardware_->GetWorldAccelY_G();
  const bool quiet = std::isfinite(ax) && std::isfinite(ay) &&
                     std::hypot(ax, ay) <= yaw_stability_config::MAX_LINEAR_ACCEL_G;
  headingYawDeg_ = autonomousMode_
                       ? stationaryYaw_.Update(hardware_->GetYawDegrees(), now, counts, neutral, quiet)
                       : hardware_->GetYawDegrees();
  if (!imuSynchronized_) {
    // Bind the arena reference to a post-calibration sample, never constructor
    // zeros or the sensor's still-changing initial yaw-offset phase.
    const auto pose = GetPose();
    Reset(pose.x_MM, pose.y_MM, pose.headingRad * 180 / robot_geometry::PI);
    return;
  }
  if (autonomousMode_)
    odometry_.Update(counts, headingYawDeg_, YawRateDegreesPerSecond(), dtSeconds);
  else
    teleopTelemetry_.Update(counts, hardware_->GetYawDegrees(), hardware_->GetYawRateDegreesPerSecond(),
                            hardware_->GetWorldAccelX_G(), hardware_->GetWorldAccelY_G(), dtSeconds);
}

// Assemble a snapshot from the latest sensor samples without resampling the IMU.
NavigationInput RobotSubsystem::NavigationSample(double now, double dt, bool referenceOnly) {
  NavigationInput in;
  in.driveOutputsZero = true;
  for (int i = 0; i < localization_config::WHEEL_COUNT; ++i)
    in.driveOutputsZero = in.driveOutputsZero && hardware_.GetWheelCommand(i) == 0;
  in.stoppedSince = driveStoppedSince_;
  const bool station = frc::DriverStation::GetInstance().IsDSAttached(), imu = hardware_.IsImuConnected();
  // A sensor reset can recover old odometry faults; it still requires live IMU,
  // Control Station and valid clock/range samples. Travel requires full odometry.
  const bool calibrating = !hardware_.IsImuReady(), odometry = referenceOnly || localization_.IsHealthy();
  in.motion = {localization_.GetPose(),
               now,
               dt,
               imu && !calibrating && odometry && station,
               false,
               false,
               robot_geometry::Radians(localization_.YawRateDegreesPerSecond())};
  in.forwardMMps = localization_.GetBodyVelocityX_MMps();
  in.leftMMps = localization_.GetBodyVelocityY_MMps();
  if (!station)
    in.healthIssue = "Control Station disconnected";
  else if (!imu)
    in.healthIssue = "IMU disconnected";
  else if (calibrating)
    in.healthIssue = hardware_.GetImuStatus();
  else if (!odometry)
    in.healthIssue = std::string("Odometry: ") + localization_.OdometryFaultReason();
  in.rangeMM[0] = irReading_[0].distanceMM;
  in.valid[0] = irReading_[0].valid;
  in.stamp[0] = lastSensorTime_;
  in.rangeMM[2] = irReading_[1].distanceMM;
  in.valid[2] = irReading_[1].valid;
  in.stamp[2] = lastSensorTime_;
  // Navigation alternates IR/sonar: left IR, rear-left, right IR, rear-right.
  for (int i = 0; i < localization_config::SONAR_COUNT; ++i) {
    const int sensor = 2 * i + 1;
    in.rangeMM[sensor] = sonarRanges_MM_[i];
    in.valid[sensor] = sonarRangeValid_[i];
    in.stamp[sensor] = sonarReadTime_[i];
  }
  return in;
}

void RobotSubsystem::UpdateNavigation(double now, double dt, bool reference) {
  const bool referenceOnly = reference || navigation_.GetState() == GoalNavigationRoutine::State::Reference;
  auto in = NavigationSample(now, dt, referenceOnly);
  if (reference) {
    if (navigation_.IsRunning() && navigation_.GetState() != GoalNavigationRoutine::State::Reference)
      routineNotice_ = "Stop before reinitializing";
    else {
      PoseInitialization settings;
      const auto& start = position_driver_config::INITIAL_POSITION;
      settings.xMM = start.wallXMM;
      settings.yMM = start.wallYMM;
      settings.setHeading = position_driver_config::SET_INITIAL_HEADING;
      settings.headingDeg = start.headingDeg;
      settings.useArea = true;
      settings.seedPosition = true;  // Initialize means the robot is at this configured placement
      settings.areaPose = {start.xMM, start.yMM, robot_geometry::Radians(start.headingDeg)};
      navigation_.InitializePose(settings);
    }
  }
  if (hardware_.HasDriveFault() && (navigation_.GetState() == GoalNavigationRoutine::State::Driving ||
                                    navigation_.GetState() == GoalNavigationRoutine::State::AligningHeading))
    navigation_.Fail(hardware_.GetDriveStatus());

  navigation_.Update(in);
  if (navigation_.NeedsPositionCorrection()) {
    // This transaction is entirely neutral. Only after localization commits
    // the delta may the route scheduler release a new movement on a later tick.
    hardware_.SetAutonomousDriveEnabled(false);
    hardware_.StopDrive();
    localization_.CorrectAutonomousPose(navigation_.PositionCorrection(), navigation_.HeadingCorrectionRad());
    navigation_.ConfirmPositionCorrection();
  }
  if (navigation_.NeedsPoseReset()) {
    localization_.ApplyReference(navigation_.RequestedPose(), navigation_.NeedsHeadingReset(),
                                 navigation_.HeadingCorrectionRad());
    navigation_.ConfirmReference();
  }
  const bool drive = navigation_.GetState() == GoalNavigationRoutine::State::Driving ||
                     navigation_.GetState() == GoalNavigationRoutine::State::AligningHeading;
  hardware_.SetAutonomousDriveEnabled(drive);
  if (drive) {
    // Pre-scan alignment uses the same calibrated yaw drive, with XY held at zero.
    const bool alignOnly = positionStage_ == PositionStage::AlignTapeHeading;
    hardware_.DriveAutonomousRobotRelative(alignOnly ? 0 : navigation_.Forward(),
                                           alignOnly ? 0 : navigation_.Left(), navigation_.Yaw(),
                                           localization_config::TELEOP_MAX_MOTOR_OUTPUT, dt);
    if (hardware_.HasDriveFault()) {
      navigation_.Fail(hardware_.GetDriveStatus());
      hardware_.SetAutonomousDriveEnabled(false);
      hardware_.StopDrive();
    }
  } else
    hardware_.StopDrive();
}

#endif

// ============================================================================
// 3. Navigation state transitions and initial pose
// ============================================================================

namespace {
bool Fresh(double now, double stamp, double stale) {
  return std::isfinite(stamp) && stamp >= 0 && now >= stamp && now - stamp <= stale;
}

std::string MotionIssue(const NavigationInput& in) {
  const auto& m = in.motion;
  if (!std::isfinite(m.now) || !std::isfinite(m.dt) || m.dt <= 0) return "Invalid control clock/interval";
  if (m.dt > localization_config::AUTO_MAX_SAMPLE_GAP_S)
    return "Control loop gap " + std::to_string(static_cast<int>(m.dt * 1000)) + " ms exceeds " +
           std::to_string(static_cast<int>(localization_config::AUTO_MAX_SAMPLE_GAP_S * 1000)) + " ms";
  if (!m.healthy) return in.healthIssue.empty() ? "Odometry/IMU health check failed" : in.healthIssue;
  if (!robot_geometry::Finite(m.pose)) return "Odometry pose is not finite";
  if (!std::isfinite(m.yawRateRadps)) return "IMU yaw-rate sample is not finite";
  if (!std::isfinite(in.forwardMMps) || !std::isfinite(in.leftMMps)) return "Odometry velocity is not finite";
  return {};
}

bool HealthyMotion(const NavigationInput& in) { return MotionIssue(in).empty(); }

bool UsableRange(const NavigationInput& in, int sensor) {
  const bool ir = sensor == 0 || sensor == 2;
  const double range = in.rangeMM[sensor];
  return in.valid[sensor] &&
         Fresh(in.motion.now, in.stamp[sensor],
               ir ? localization_config::SENSOR_STALE_S : localization_config::SONAR_READING_STALE_S) &&
         std::isfinite(range) &&
         range >= (ir ? localization_config::IR_MIN_RANGE_MM : localization_config::SONAR_MIN_RANGE_MM) &&
         range <= (ir ? localization_config::IR_MAX_RANGE_MM : localization_config::SONAR_MAX_RANGE_MM);
}
using navigation_detail::KnownWall;
using navigation_detail::SensorRay;
double Median3(const double (&values)[3]) {
  return values[0] + values[1] + values[2] - std::min(values[0], std::min(values[1], values[2])) -
         std::max(values[0], std::max(values[1], values[2]));
}

double KnownClearance(const RobotPose& pose) {
  const auto support = [&](double x, double y) {
    return navigation_detail::FootprintSupport(pose.headingRad, x, y);
  };
  double result = std::min(
      std::min(pose.x_MM - support(-1, 0), localization_config::ARENA_WIDTH_MM - pose.x_MM - support(1, 0)),
      std::min(pose.y_MM - support(0, -1), localization_config::ARENA_HEIGHT_MM - pose.y_MM - support(0, 1)));
  if (pose.x_MM + support(1, 0) >= arena_config::HORIZONTAL_WALL_MIN_X_MM &&
      pose.x_MM - support(-1, 0) <= arena_config::HORIZONTAL_WALL_MAX_X_MM) {
    const double distance = pose.y_MM < arena_config::HORIZONTAL_WALL_SOUTH_Y_MM
                                ? arena_config::HORIZONTAL_WALL_SOUTH_Y_MM - pose.y_MM - support(0, 1)
                                : pose.y_MM - arena_config::HORIZONTAL_WALL_NORTH_Y_MM - support(0, -1);
    result = std::min(result, distance);
  }
  return result;
}
}  // namespace

void GoalNavigationRoutine::Enter() { *this = GoalNavigationRoutine{}; }

void GoalNavigationRoutine::Abort() {
  Stop();
  ResetIntegrals();
  positionCorrection_ = {0, 0};
  headingCorrectionRad_ = 0;
  poseResetPending_ = false;
  state_ = State::Aborted;
  status_ = "Stopped";
}

void GoalNavigationRoutine::Fail(const std::string& message) {
  Stop();
  ResetIntegrals();
  positionCorrection_ = {0, 0};
  headingCorrectionRad_ = 0;
  poseResetPending_ = false;
  state_ = State::Fault;
  status_ = message;
}

bool GoalNavigationRoutine::InitializePose(const PoseInitialization& settings) {
  if (IsRunning() && state_ != State::Reference && state_ != State::ReferenceReady) return false;
  Stop();
  ResetIntegrals();
  positionCorrection_ = {0, 0};
  referenced_ = false;
  state_ = State::Unreferenced;
  refineRearHeading_ = rearHeadingReliable_ = false;
  rearHeadingRefinements_ = 0;
  headingCorrectionRad_ = 0;
  sonarHeadingStatus_ = "Waiting for a stopped wall reference";
  poseResetPending_ = false;
  initialHeadingPending_ = false;
  initialReferenceSince_ = -1;
  captureSince_ = -1;
  stoppedPose_.Reset();
  const auto reject = [this](const std::string& message) {
    status_ = initializationStatus_ = message;
    return false;
  };
  const double wall[2] = {settings.xMM, settings.yMM};
  for (int i = 0; i < 2; ++i) {
    const double limit = i == 0 ? localization_config::ARENA_WIDTH_MM : localization_config::ARENA_HEIGHT_MM;
    if (!std::isfinite(wall[i]) || (wall[i] < 0 && wall[i] != -1) || wall[i] > limit)
      return reject("Wall coordinate must be -1 (keep) or inside arena");
    initialRequested_[i] = wall[i] >= 0;
    initialWall_[i] = wall[i];
  }
  if (settings.setHeading &&
      (!std::isfinite(settings.headingDeg) || settings.headingDeg < -180 || settings.headingDeg > 180))
    return reject("Initial heading must be finite and between -180 and 180 degrees");
  initialHeadingPending_ = settings.setHeading;
  initialHeading_ = robot_geometry::Wrap(robot_geometry::Radians(settings.headingDeg));
  initialUseArea_ = settings.useArea;
  initialArea_ = settings.areaPose;
  initialSeedPosition_ = settings.seedPosition;
  if (initialSeedPosition_ && !initialUseArea_) return reject("Known placement needs its configured pose");
  if (initialUseArea_ && !robot_geometry::Finite(initialArea_)) return reject("Starting area is not finite");
  for (auto& window : ranges_) window = RangeWindow{};
  for (auto& offset : rangeOffset_) offset = 0;
  for (auto& track : wallTrack_) track = {};
  history_.clear();
  heading_.Reset();
  state_ = State::Reference;
  status_ = initializationStatus_ = "Applying heading and selected wall references";
  return true;
}

void GoalNavigationRoutine::ConfirmReference() {
  if (!NeedsPoseReset()) return;
  controlPose_ = requestedPose_;
  poseResetPending_ = false;
  initialHeadingPending_ = false;
  headingCorrectionRad_ = 0;
  if (state_ != State::ReferenceReady) return;
  referenced_ = true;
  state_ = State::Ready;
  status_ = "Ready: " + initializationStatus_;
}

void GoalNavigationRoutine::Update(const NavigationInput& input) {
  NavigationInput in = input;
  const auto& m = in.motion;
  const double previousYaw = yaw_;
  Stop();
  if (m.stopRequested) {
    Abort();
    return;
  }
  // Preserve the one pending update until the producer acknowledges its commit.
  if (NeedsPositionCorrection() || (state_ == State::ReferenceReady && poseResetPending_)) return;
  positionCorrection_ = {0, 0};
  headingCorrectionRad_ = 0;
  if (!IsRunning()) return;
  if (state_ == State::Reference) return UpdateInitialReference(input);
  if (state_ == State::ReferenceReady) return;
  const auto issue = MotionIssue(in);
  if (!issue.empty()) {
    Fail(issue + " - stopped");
    return;
  }
  if (state_ == State::AligningHeading || state_ == State::SettlingHeading)
    return UpdateHeading(in, previousYaw);
  if (state_ == State::Stopping || state_ == State::CapturingReference) return UpdateStoppedReference(input);
  if (state_ != State::Driving) return;

  // Wall assistance changes this tick's local control pose only. A stopped
  // reference commits to localization separately, with the drive neutral.
  CorrectFromWalls(in, !coasting_);
  controlPose_ = m.pose;
  const double positionError = std::hypot(goal_.x_MM - m.pose.x_MM, goal_.y_MM - m.pose.y_MM);
  const double headingError = std::fabs(robot_geometry::Wrap(goal_.headingRad - m.pose.headingRad));
  // A predicted arrival is only a request for neutral. Wait for actual rest
  // before deciding whether the usual XY and heading checks have passed.
  if (coasting_) {
    if (!stoppedPose_.Update(input.motion.pose, m.now, StationaryForReference(input))) return;
    coasting_ = false;
    stoppedPose_.Reset();
  }
  DriveRoute(in, previousYaw);
  if (coasting_) return;
  LimitClearance(in);
  if (leg_ + 1 == route_.size() && positionError <= navigation_config::POSITION_TOLERANCE_MM &&
      headingError <= heading_control_config::HEADING_TOLERANCE_RAD) {
    if (requireSettledHeading_)
      BeginHeadingCheck();
    else
      BeginStoppedReference(input, goalWall_[0], goalWall_[1]);
  }
}

void GoalNavigationRoutine::UpdateInitialReference(const NavigationInput& in) {
  const auto& m = in.motion;
  if (!HealthyMotion(in)) {
    status_ = initializationStatus_ = "Reference waiting: " + MotionIssue(in);
    return;
  }
  if (!StationaryForReference(in)) {
    poseResetPending_ = false;
    initialReferenceSince_ = -1;
    captureSince_ = -1;
    stoppedPose_.Reset();
    ClearRangeWindow();
    status_ = initializationStatus_ = "Reference pending: waiting for chassis to stop";
    return;
  }
  requestedPose_ = m.pose;
  if (initialSeedPosition_) {
    if (initialRequested_[0]) requestedPose_.x_MM = initialArea_.x_MM;
    if (initialRequested_[1]) requestedPose_.y_MM = initialArea_.y_MM;
  }
  if (initialHeadingPending_) requestedPose_.headingRad = initialHeading_;
  poseResetPending_ = initialHeadingPending_;
  const double h = requestedPose_.headingRad;
  const RobotPose seed = initialUseArea_ ? initialArea_ : m.pose;
  const double seedCoordinate[2] = {seed.x_MM, seed.y_MM};
  if (initialSeedPosition_) {
    if (initialReferenceSince_ < 0) {
      initialReferenceSince_ = m.now;
      poseResetPending_ = true;
      status_ = initializationStatus_ = "Known placement set; collecting stable optional ranges";
      return;
    }
    if (!CollectStoppedRanges(in, initialWall_[0], initialWall_[1])) {
      poseResetPending_ = false;
      initializationStatus_ = status_;
      return;
    }
    const auto correction = ReferenceStopped(in, initialWall_[0], initialWall_[1], captureSince_);
    requestedPose_ = {in.motion.pose.x_MM + correction.x, in.motion.pose.y_MM + correction.y,
                      robot_geometry::Wrap(in.motion.pose.headingRad + headingCorrectionRad_)};
    initializationStatus_ =
        "Start referenced: X=" + std::to_string(static_cast<int>(std::round(requestedPose_.x_MM))) +
        ", Y=" + std::to_string(static_cast<int>(std::round(requestedPose_.y_MM))) +
        "; missing ranges use preset";
    poseResetPending_ = true;
    state_ = State::ReferenceReady;
    status_ = "Pose reference ready";
    return;
  }
  unsigned used = 0;
  initializationStatus_.clear();
  static const char* names[4] = {"left IR", "rear-left sonar", "right IR", "rear-right sonar"};
  for (int axis = 0; axis < 2; ++axis) {
    int chosen = -1, facing = -1;
    double strongest = 0, bestDirection = 0, estimate = 0;
    const double side = initialWall_[axis] >= seedCoordinate[axis] ? 1 : -1;
    if (initialRequested_[axis])
      for (int sensor = 0; sensor < 4; ++sensor) {
        const auto ray = SensorRay({0, 0, h}, sensor);
        const double component = side * ray.direction[axis];
        if (component < navigation_config::REFERENCE_MIN_COMPONENT) continue;
        if (axis == 1 && arena_config::HORIZONTAL_WALL_REFERENCE_ENABLED &&
            (initialWall_[axis] == arena_config::HORIZONTAL_WALL_SOUTH_Y_MM ||
             initialWall_[axis] == arena_config::HORIZONTAL_WALL_NORTH_Y_MM)) {
          const auto full = SensorRay({seed.x_MM, seed.y_MM, h}, sensor);
          const double distance = (initialWall_[axis] - full.origin[1]) / full.direction[1];
          const double hitX = full.origin[0] + distance * full.direction[0];
          if (distance <= 0 || hitX < arena_config::HORIZONTAL_WALL_MIN_X_MM ||
              hitX > arena_config::HORIZONTAL_WALL_MAX_X_MM)
            continue;
        }
        if (component > bestDirection) {
          facing = sensor;
          bestDirection = component;
        }
        if ((used & (1u << sensor)) || !UsableRange(in, sensor) || in.stamp[sensor] < in.stoppedSince ||
            component <= strongest)
          continue;
        const double value = initialWall_[axis] - ray.origin[axis] - in.rangeMM[sensor] * ray.direction[axis];
        const double limit =
            axis == 0 ? localization_config::ARENA_WIDTH_MM : localization_config::ARENA_HEIGHT_MM;
        if (!std::isfinite(value) || value < 0 || value > limit) continue;
        strongest = component;
        chosen = sensor;
        estimate = value;
      }
    if (chosen >= 0) {
      used |= 1u << chosen;
      if (axis == 0)
        requestedPose_.x_MM = estimate;
      else
        requestedPose_.y_MM = estimate;
    }
    if (axis) initializationStatus_ += "; ";
    initializationStatus_ += std::string(axis == 0 ? "X " : "Y ") + (chosen >= 0 ? "sensed (" : "kept (");
    initializationStatus_ +=
        chosen >= 0
            ? names[chosen]
            : (!initialRequested_[axis]
                   ? "not requested"
                   : (facing >= 0 ? std::string(names[facing]) + " unavailable" : "no beam faces wall"));
    initializationStatus_ += ")";
  }
  // Missing ranges never block travel or become corrections. Explicit known
  // placement uses its preset on unsensed axes; ordinary references keep XY.
  poseResetPending_ = true;
  state_ = State::ReferenceReady;
  status_ = "Pose reference ready";
  return;
}

void GoalNavigationRoutine::UpdateHeading(NavigationInput& in, double previousYaw) {
  const auto& m = in.motion;
  if (state_ == State::AligningHeading) {
    // This is an explicit yaw-only movement BEFORE range capture, not a
    // correction made during/after the neutral localization transaction.
    // Standalone heading alignment (used before tape) consumes gyro/odometry
    // only. Regular goal alignment keeps its existing range collection.
    if (!alignmentOnly_) CorrectFromWalls(in, false);
    controlPose_ = m.pose;
    xyIntegral_[0].Reset();
    xyIntegral_[1].Reset();
    worldVX_ = worldVY_ = 0;
    yaw_ =
        heading_.Request(robot_geometry::Wrap(goal_.headingRad - m.pose.headingRad), previousYaw,
                         m.yawRateRadps, std::min(m.dt, localization_config::AUTO_MAX_CONTROL_STEP_S),
                         heading_control_config::HEADING_TOLERANCE_RAD, navigation_config::HEADING_KP,
                         alignmentOnly_ ? alignmentMaxYaw_ : navigation_config::MAX_YAW_RATE_RADPS,
                         navigation_config::MIN_YAW_RATE_RADPS, navigation_config::HEADING_KI,
                         alignmentOnly_ ? alignmentYawAccel_ : heading_control_config::HOLD_YAW_ACCEL_RADPS2);
    if (!alignmentOnly_) LimitClearance(in);
    status_ = "Critical heading: correcting yaw only before the next task";
    if (std::fabs(yaw_) <= wheel_drive_config::COMMAND_STOP_RADPS) BeginHeadingCheck();
    return;
  }
  Stop();
  ResetIntegrals();
  worldVX_ = worldVY_ = 0;
  controlPose_ = in.motion.pose;
  if (!stoppedPose_.Update(in.motion.pose, m.now, StationaryForReference(in))) {
    status_ = "Critical heading: neutral, waiting for settled angle";
    return;
  }
  if (!navigation_detail::HeadingWithinTolerance(in.motion.pose.headingRad, goal_.headingRad)) {
    heading_.Reset();
    state_ = State::AligningHeading;
    status_ = "Critical heading outside tolerance: preparing yaw-only correction";
    return;
  }
  if (alignmentOnly_) {
    state_ = State::Complete;
    status_ = "Critical heading settled within tolerance; tape approach may start";
  } else
    BeginStoppedReference(in, goalWall_[0], goalWall_[1]);
}

void GoalNavigationRoutine::UpdateStoppedReference(const NavigationInput& input) {
  Stop();
  ResetIntegrals();
  worldVX_ = worldVY_ = 0;
  controlPose_ = input.motion.pose;  // show raw odometry, not a moving sensor filter
  if (!CollectStoppedRanges(input, goalWall_[0], goalWall_[1])) {
    state_ = captureSince_ >= 0 ? State::CapturingReference : State::Stopping;
    return;
  }
  positionCorrection_ = ReferenceStopped(input, goalWall_[0], goalWall_[1], captureSince_);
  // The pending update is only normal to observed walls; keep unsupported
  // coordinates. Only the validated rear-pair reference may change yaw.
  controlPose_ = {input.motion.pose.x_MM + positionCorrection_.x,
                  input.motion.pose.y_MM + positionCorrection_.y,
                  robot_geometry::Wrap(input.motion.pose.headingRad + headingCorrectionRad_)};
  remaining_ = std::hypot(goal_.x_MM - controlPose_.x_MM, goal_.y_MM - controlPose_.y_MM);
  state_ = State::CorrectionReady;
  status_ = "Neutral: committing stopped pose update";
}

// ============================================================================
// 4. Waypoint tracking, clearance and heading control
// ============================================================================

bool GoalNavigationRoutine::StartGoal(RobotPose goal, const NavigationInput& in,
                                      const std::vector<RobotPose>& intermediates, double wallXMM,
                                      double wallYMM, bool requireSettledHeading,
                                      const std::vector<double>& guideHeadingTolerancesRad,
                                      bool refineRearHeading) {
  if (IsRunning()) return false;
  if (!referenced_) {
    status_ = "Initialize pose first";
    return false;
  }
  if (!HealthyMotion(in)) {
    status_ = "Cannot start: " + MotionIssue(in);
    return false;
  }
  if (!robot_geometry::Finite(goal) || goal.x_MM < 0 || goal.y_MM < 0 ||
      goal.x_MM > localization_config::ARENA_WIDTH_MM || goal.y_MM > localization_config::ARENA_HEIGHT_MM) {
    status_ = "Goal must be inside the arena with finite coordinates";
    return false;
  }
  if (intermediates.size() > navigation_config::MAX_INTERMEDIATE_POINTS) {
    status_ = "Too many route guides";
    return false;
  }
  if (!guideHeadingTolerancesRad.empty() && guideHeadingTolerancesRad.size() != intermediates.size()) {
    status_ = "Route heading tolerances must match guide positions";
    return false;
  }
  for (double tolerance : guideHeadingTolerancesRad)
    if (!std::isfinite(tolerance) || tolerance < 0 || tolerance > robot_geometry::PI) {
      status_ = "Guide heading tolerance must be inside 0..180 degrees";
      return false;
    }
  for (const auto& point : intermediates) {
    if (!robot_geometry::Finite(point) || point.x_MM < 0 || point.y_MM < 0 ||
        point.x_MM > localization_config::ARENA_WIDTH_MM ||
        point.y_MM > localization_config::ARENA_HEIGHT_MM) {
      status_ = "Route guides must be finite and inside the arena";
      return false;
    }
  }
  std::vector<RobotPose> route = intermediates;
  goal.headingRad = robot_geometry::Wrap(goal.headingRad);
  // Pass-through guides retain driving assistance; a stopped reference ends
  // that estimate and hands the next leg the explicitly committed global pose.
  const RobotPose start = {in.motion.pose.x_MM + rangeOffset_[0], in.motion.pose.y_MM + rangeOffset_[1],
                           in.motion.pose.headingRad};
  route.push_back(goal);
  route_ = std::move(route);
  leg_ = 0;
  worldVX_ = worldVY_ = 0;
  guideHeadingTolerancesRad_.assign(route_.size(), 0);
  for (unsigned i = 0; i < guideHeadingTolerancesRad.size(); ++i)
    guideHeadingTolerancesRad_[i] = guideHeadingTolerancesRad[i];
  legStart_ = {start.x_MM, start.y_MM};
  carryHeading_ = transitHeadingActive_ = false;
  finalToleranceActive_ = false;
  coasting_ = false;
  transitHeadingTarget_ = in.motion.pose.headingRad;
  goal_ = goal;
  goal_.headingRad = robot_geometry::Wrap(goal_.headingRad);
  requireSettledHeading_ = requireSettledHeading || refineRearHeading;
  alignmentOnly_ = false;
  refineRearHeading_ = refineRearHeading;
  rearHeadingReliable_ = false;
  rearHeadingRefinements_ = 0;
  captureSince_ = -1;
  stoppedPose_.Reset();
  goalWall_[0] = wallXMM;
  goalWall_[1] = wallYMM;
  remaining_ = 0;
  auto previous = start;
  for (auto p : route_) {
    remaining_ += std::hypot(p.x_MM - previous.x_MM, p.y_MM - previous.y_MM);
    previous = p;
  }
  heading_.Reset();
  ResetIntegrals();
  Stop();
  state_ = State::Driving;
  history_.clear();
  positionCorrection_ = {0, 0};
  headingCorrectionRad_ = 0;
  controlPose_ = start;
  for (auto& window : ranges_) window = RangeWindow{};
  for (auto& stamp : consumedStamp_) stamp = -1;
  status_ = route_.size() == 1 ? "Direct goal: concurrent XY + yaw" : "Manual pose route started";
  return true;
}

void GoalNavigationRoutine::BeginHeadingCheck() {
  Stop();
  ResetIntegrals();
  heading_.Reset();
  worldVX_ = worldVY_ = 0;
  stoppedPose_.Reset();
  captureSince_ = -1;
  ClearRangeWindow();
  headingCorrectionRad_ = 0;
  state_ = State::SettlingHeading;
  status_ = "Critical heading: neutral, waiting for settled angle";
}

bool GoalNavigationRoutine::StartHeadingAlignment(double headingRad, const NavigationInput& in, double maxYaw,
                                                  double acceleration) {
  if (IsRunning()) return false;
  if (!referenced_) {
    status_ = "Initialize pose before heading alignment";
    return false;
  }
  if (!HealthyMotion(in)) {
    status_ = "Cannot align heading: " + MotionIssue(in);
    return false;
  }
  if (!std::isfinite(headingRad)) {
    status_ = "Heading target must be finite";
    return false;
  }
  goal_ = in.motion.pose;
  goal_.headingRad = robot_geometry::Wrap(headingRad);
  goalWall_[0] = goalWall_[1] = -1;
  positionCorrection_ = {0, 0};
  requireSettledHeading_ = true;
  alignmentOnly_ = true;
  refineRearHeading_ = rearHeadingReliable_ = false;
  rearHeadingRefinements_ = 0;
  alignmentMaxYaw_ = std::min(maxYaw, navigation_config::MAX_YAW_RATE_RADPS);
  alignmentYawAccel_ = acceleration;
  BeginHeadingCheck();
  return true;
}

void GoalNavigationRoutine::AdvanceRoute(const NavigationInput& in) {
  const auto& m = in.motion;
  const ArenaPoint center = {m.pose.x_MM, m.pose.y_MM};
  if (carryHeading_ && std::fabs(robot_geometry::Wrap(carriedHeading_ - m.pose.headingRad)) <=
                           navigation_config::INTERMEDIATE_HEADING_TOLERANCE_RAD)
    carryHeading_ = false;
  while (leg_ + 1 < route_.size()) {
    const auto p = route_[leg_];
    const double dx = p.x_MM - legStart_.x, dy = p.y_MM - legStart_.y, length = std::hypot(dx, dy);
    const bool inPlace = length < navigation_config::MIN_SEGMENT_MM;
    const double radius = navigation_config::INTERMEDIATE_POSITION_TOLERANCE_MM;
    const double distance = std::hypot(p.x_MM - center.x, p.y_MM - center.y);
    const bool crossed = !inPlace && (center.x - p.x_MM) * dx + (center.y - p.y_MM) * dy >= 0 &&
                         std::fabs((center.x - p.x_MM) * dy - (center.y - p.y_MM) * dx) / length <= radius;
    if (distance > radius && !crossed) break;
    const double headingError = std::fabs(robot_geometry::Wrap(p.headingRad - m.pose.headingRad));
    const double required = guideHeadingTolerancesRad_[leg_];
    if (required > 0 && headingError > required) break;
    if (inPlace && headingError > navigation_config::INTERMEDIATE_HEADING_TOLERANCE_RAD) break;
    if (required > 0)
      carryHeading_ = false;
    else if (!carryHeading_ && headingError > navigation_config::INTERMEDIATE_HEADING_TOLERANCE_RAD) {
      carryHeading_ = true;
      carriedHeading_ = p.headingRad;
    }
    legStart_ = {p.x_MM, p.y_MM};
    ++leg_;
    ResetIntegrals();
  }
}

namespace {
// Estimate straight-line minimum speed using the same active-wheel threshold
// and bounded common scaling as the mixer. Do not force small diagonal
// components up to an arbitrarily large chassis velocity.
double ApproachFloor(double forward, double left) {
  double projection[3], peak = 0;
  for (int i = 0; i < 3; ++i) {
    projection[i] = std::fabs(drive_kinematics::WheelSpeedMMps(i, forward, left, 0));
    peak = std::max(peak, projection[i]);
  }
  if (peak <= 0) return 0;
  double smallest = peak;
  for (double p : projection)
    if (p > 0 && p >= wheel_drive_config::AUTO_NEUTRAL_WHEEL_RATIO * peak)
      smallest = std::min(smallest, p);
  const double floor = wheel_drive_config::MIXER_FLOOR * localization_config::MAX_WHEEL_SPEED_MMPS;
  return floor * std::min(1 / smallest, wheel_drive_config::VECTOR_PEAK_FLOOR_MULTIPLIER / peak);
}
}  // namespace

void GoalNavigationRoutine::DriveRoute(const NavigationInput& in, double previousYaw) {
  const auto& m = in.motion;
  AdvanceRoute(in);
  const auto& target = route_[leg_];
  const bool intermediate = leg_ + 1 < route_.size();
  const double dx = target.x_MM - m.pose.x_MM, dy = target.y_MM - m.pose.y_MM;
  const double distance = std::hypot(dx, dy);
  remaining_ = distance;
  for (unsigned i = leg_ + 1; i < route_.size(); ++i)
    remaining_ += std::hypot(route_[i].x_MM - route_[i - 1].x_MM, route_[i].y_MM - route_[i - 1].y_MM);

  // Heading remains independent, so XY and yaw can run together.
  const double requiredHeading = guideHeadingTolerancesRad_[leg_];
  const double targetHeading =
      intermediate
          ? (requiredHeading > 0 ? target.headingRad : (carryHeading_ ? carriedHeading_ : target.headingRad))
          : goal_.headingRad;
  const double headingError = robot_geometry::Wrap(targetHeading - m.pose.headingRad);
  const bool inPlace = intermediate && std::hypot(target.x_MM - legStart_.x, target.y_MM - legStart_.y) <
                                           navigation_config::MIN_SEGMENT_MM;
  if (!intermediate && distance <= navigation_config::FINAL_APPROACH_DISTANCE_MM)
    finalToleranceActive_ = true;
  // A loose transit heading is insufficient if it makes the guide footprint
  // unreachable. Correct during travel instead of stalling short of that guide.
  const bool clearanceHeading =
      intermediate &&
      KnownClearance({target.x_MM, target.y_MM, m.pose.headingRad}) < robot_bounds_config::CLEARANCE_MM &&
      KnownClearance(target) >= robot_bounds_config::CLEARANCE_MM;
  const double release =
      inPlace
          ? navigation_config::INTERMEDIATE_HEADING_TOLERANCE_RAD
          : (finalToleranceActive_ || clearanceHeading
                 ? heading_control_config::HEADING_TOLERANCE_RAD
                 : (requiredHeading > 0 ? requiredHeading : navigation_config::TRANSIT_HEADING_RELEASE_RAD));
  const bool narrow = KnownClearance(m.pose) < robot_bounds_config::CLEARANCE_MM +
                                                   navigation_config::INTERMEDIATE_POSITION_TOLERANCE_MM;
  const double start = inPlace || finalToleranceActive_ || clearanceHeading || requiredHeading > 0
                           ? release
                           : (narrow ? std::min(navigation_config::INTERMEDIATE_HEADING_TOLERANCE_RAD,
                                                navigation_config::TRANSIT_HEADING_START_RAD)
                                     : navigation_config::TRANSIT_HEADING_START_RAD);
  if (targetHeading != transitHeadingTarget_) {
    transitHeadingTarget_ = targetHeading;
    transitHeadingActive_ = false;
    heading_.ResetIntegral();
  }
  if (!transitHeadingActive_ && std::fabs(headingError) > start) transitHeadingActive_ = true;
  if (std::fabs(headingError) <= release) transitHeadingActive_ = false;
  const double rampDt = std::min(m.dt, localization_config::AUTO_MAX_CONTROL_STEP_S);
  yaw_ = transitHeadingActive_
             ? heading_.Request(headingError, previousYaw, m.yawRateRadps, rampDt, release,
                                navigation_config::HEADING_KP, navigation_config::MAX_YAW_RATE_RADPS,
                                navigation_config::MIN_YAW_RATE_RADPS)
             : 0;
  if (!transitHeadingActive_) heading_.ResetIntegral();

  const double tolerance = intermediate ? navigation_config::INTERMEDIATE_POSITION_TOLERANCE_MM
                                        : navigation_config::POSITION_TOLERANCE_MM;
  const double angle = robot_geometry::ArenaAngle(m.pose.headingRad), co = std::cos(angle), si = std::sin(angle);
  if (distance <= tolerance) {
    // Neutral inside tolerance: do not turn a deceleration tail into minimum PWM.
    xyIntegral_[0].Reset();
    xyIntegral_[1].Reset();
    worldVX_ = worldVY_ = 0;
  } else {
    double cap = navigation_config::SPEED_MMPS;
    if (!intermediate) {
      const double f = (co * dx + si * dy) / distance, l = (-si * dx + co * dy) / distance;
      const double closing = std::max(0.0, f * in.forwardMMps + l * in.leftMMps);
      // Straight brake samples do not characterize a turn or large side slip.
      // Require the predicted 2D landing point to be inside the goal circle.
      const double side = f * in.leftMMps - l * in.forwardMMps;
      if (!transitHeadingActive_ && std::fabs(headingError) <= release &&
          std::fabs(m.yawRateRadps) <= robot_geometry::Radians(heading_control_config::STATIONARY_YAW_DPS) &&
          distance <= navigation_detail::ReleaseMM(closing, rampDt) &&
          std::hypot(distance - navigation_detail::CoastMM(closing),
                     navigation_detail::CoastMM(std::fabs(side))) <= tolerance) {
        Stop();
        worldVX_ = worldVY_ = 0;
        ResetIntegrals();
        stoppedPose_.Reset();
        coasting_ = true;
        status_ = "Goal: coasting to rest";
        return;
      }
      const double floor = ApproachFloor(f, l);
      cap = navigation_detail::BrakingLimit(distance, closing, floor);
      // Near the floor, integrating a demand for slower motion only stores a
      // push for the next correction. Keep proportional steering available.
      if (cap <= floor + 1e-6) {
        xyIntegral_[0].Reset();
        xyIntegral_[1].Reset();
      }
    }
    const auto ramped = navigation_detail::PositionVelocityRequest(
        xyIntegral_, {dx, dy}, {worldVX_, worldVY_}, cap,
        intermediate ? navigation_config::MIN_PASS_SPEED_MMPS : 0, rampDt, !intermediate);
    worldVX_ = ramped.x;
    worldVY_ = ramped.y;
  }
  forward_ = co * worldVX_ + si * worldVY_;
  left_ = -si * worldVX_ + co * worldVY_;
  status_ = intermediate ? "Intermediate: XY PI + velocity ramp" : "Goal: XY PI + velocity ramp";
}

void GoalNavigationRoutine::LimitClearance(const NavigationInput& in) {
  const auto& pose = in.motion.pose;
  const double rawX = pose.x_MM - rangeOffset_[0], rawY = pose.y_MM - rangeOffset_[1];
  RobotPose observed = pose;
  // Clearance must not lag behind the smooth driving correction. Use the same
  // stable observations directly for a conservative geometry envelope only.
  for (int axis = 0; axis < 2; ++axis) {
    double bias = 0;
    if (StableWallBias(in, axis, bias)) {
      if (axis == 0)
        observed.x_MM = rawX + bias;
      else
        observed.y_MM = rawY + bias;
    }
  }
  const double a = robot_geometry::ArenaAngle(pose.headingRad), co = std::cos(a), si = std::sin(a);
  double vx = co * forward_ - si * left_, vy = si * forward_ + co * left_;
  const double response = navigation_config::CLEARANCE_RESPONSE_S;
  const double acceleration = navigation_config::ACCEL_MMPS2;
  const auto support = [&](double nx, double ny) {
    return std::max(navigation_detail::FootprintSupport(pose.headingRad, nx, ny),
                    navigation_detail::FootprintSupport(pose.headingRad + yaw_ * response, nx, ny));
  };
  const auto limit = [&](double nx, double ny, double centreDistance) {
    const double gap = std::max(0.0, centreDistance - support(nx, ny) - robot_bounds_config::CLEARANCE_MM);
    const double ar = acceleration * response;
    const double maximum = std::sqrt(ar * ar + 2 * acceleration * gap) - ar;
    const double toward = vx * nx + vy * ny;
    if (toward > maximum) {
      vx -= (toward - maximum) * nx;
      vy -= (toward - maximum) * ny;
    }
  };
  // A short raw return can protect the footprint without becoming an odometry reference.
  for (int sensor = 0; sensor < 4; ++sensor) {
    if (!UsableRange(in, sensor) || history_.empty() || in.stamp[sensor] < history_.front().time) continue;
    const auto ray = SensorRay(SamplePose(in.stamp[sensor]), sensor);
    const double nx = ray.direction[0], ny = ray.direction[1];
    const double distance = navigation_detail::ProjectedRangeFromCentre(ray, in.rangeMM[sensor], rawX, rawY);
    limit(nx, ny, distance);
  }
  // Finite horizontal wall: keep sliding west/east until the full manipulator clears its end.
  const double xLow = std::min(pose.x_MM, observed.x_MM), xHigh = std::max(pose.x_MM, observed.x_MM);
  const double yLow = std::min(pose.y_MM, observed.y_MM), yHigh = std::max(pose.y_MM, observed.y_MM);
  const double left = xLow + std::min(0.0, vx * response) - support(-1, 0);
  const double right = xHigh + std::max(0.0, vx * response) + support(1, 0);
  if (right + robot_bounds_config::CLEARANCE_MM >= arena_config::HORIZONTAL_WALL_MIN_X_MM &&
      left - robot_bounds_config::CLEARANCE_MM <= arena_config::HORIZONTAL_WALL_MAX_X_MM) {
    if (pose.y_MM < arena_config::HORIZONTAL_WALL_SOUTH_Y_MM)
      limit(0, 1, arena_config::HORIZONTAL_WALL_SOUTH_Y_MM - yHigh);
    else
      limit(0, -1, yLow - arena_config::HORIZONTAL_WALL_NORTH_Y_MM);
  }
  limit(-1, 0, xLow);
  limit(1, 0, localization_config::ARENA_WIDTH_MM - xHigh);
  limit(0, -1, yLow);
  limit(0, 1, localization_config::ARENA_HEIGHT_MM - yHigh);
  // Translation may make room for rotation; do not swing the longer front into a wall.
  const double minimum =
      std::min(robot_bounds_config::CLEARANCE_MM, std::min(KnownClearance(pose), KnownClearance(observed)));
  const auto fits = [&](double factor) {
    const double h = pose.headingRad + yaw_ * response * factor;
    return KnownClearance({pose.x_MM + vx * response, pose.y_MM + vy * response, h}) >= minimum - 1e-6 &&
           KnownClearance({observed.x_MM + vx * response, observed.y_MM + vy * response, h}) >=
               minimum - 1e-6;
  };
  if (yaw_ != 0 && !fits(1)) {
    double low = 0, high = 1;
    for (int i = 0; i < 8; ++i) {
      const double middle = (low + high) / 2;
      if (fits(middle))
        low = middle;
      else
        high = middle;
    }
    yaw_ *= low;
    heading_.ResetIntegral();
  }
  forward_ = co * vx + si * vy;
  left_ = -si * vx + co * vy;
  // Do not retain accumulated push along an axis suppressed by wall clearance.
  if (std::fabs(vx - worldVX_) > 1e-9) xyIntegral_[0].Reset();
  if (std::fabs(vy - worldVY_) > 1e-9) xyIntegral_[1].Reset();
  worldVX_ = vx;
  worldVY_ = vy;
}

bool GoalNavigationRoutine::StationaryForReference(const NavigationInput& in) {
  return std::isfinite(in.stoppedSince) && in.stoppedSince >= 0 && in.stoppedSince <= in.motion.now &&
         StationaryForReference(in.driveOutputsZero, in.forwardMMps, in.leftMMps, in.motion.yawRateRadps);
}

// Shared heading PI. Inputs are radians, radians per second and seconds.
double HeadingMotionControl::Request(double error, double oldYaw, double measuredYaw, double dt,
                                     double deadband, double gain, double maxYaw, double minYaw, double ki,
                                     double acceleration) {
  if (!std::isfinite(error) || !std::isfinite(oldYaw) || !std::isfinite(measuredYaw) || !std::isfinite(dt) ||
      dt <= 0 || dt > localization_config::AUTO_MAX_SAMPLE_GAP_S) {
    Reset();
    return 0;
  }
  holdRecheck_ = std::max(0.0, holdRecheck_ - dt);
  if (holdRecheck_ > 1e-9 && std::fabs(error) < at::HOLD_RECHECK_WINDOW_RAD) {
    integral_.Reset();
    return 0;
  }
  const double toward = (error < 0 ? -1 : 1) * measuredYaw;
  // Stop applying turning power BEFORE coasting carries us through the
  // reference. A zero correction stays exactly zero through the output path.
  // Zero horizon disables ALL rate-based coasting influence, including dt.
  // Keep the measured rate intact for odometry and independent safety checks.
  const bool coastingToward = at::HOLD_BRAKE_RESPONSE_S > 0 &&
                              toward > robot_geometry::Radians(at::STATIONARY_YAW_DPS) &&
                              toward * (at::HOLD_BRAKE_RESPONSE_S + dt) >= std::fabs(error) - deadband;
  const double base = error * gain - measuredYaw * at::HOLD_YAW_RATE_DAMPING;
  // Rate damping releases power; it must not command an opposite turn while
  // still on the same side of the reference. Once the error crosses zero,
  // discard the old turn ramp so it cannot push farther past the reference.
  if (std::fabs(error) <= deadband || coastingToward || base * error <= 0) {
    integral_.Reset();
    // Allow a fresh heading sample before applying another correction.
    if (std::fabs(oldYaw) > wheel_drive_config::COMMAND_STOP_RADPS) holdRecheck_ = at::HOLD_RECHECK_S;
    return 0;
  }
  // Do not accumulate I behind an acceleration-limited yaw request.
  if (oldYaw * error < 0) oldYaw = 0;
  const double step = acceleration * dt;
  const double available = std::min(maxYaw, std::fabs(oldYaw) + step);
  const double correction =
      integral_.Update(error, dt, ki, navigation_config::HEADING_I_LIMIT_RADPS, base, available);
  const double request = std::max(-maxYaw, std::min(maxYaw, base + correction));
  const double ramped = oldYaw + std::max(-step, std::min(step, request - oldYaw));
  // Apply only after the zero/coasting checks above. Navigation's breakaway
  // floor bypasses the ineffective bottom of the ramp, not its braking logic.
  const double floor = std::min(maxYaw, std::max(0.0, minYaw));
  return std::copysign(std::max(floor, std::fabs(ramped)), error);
}

std::string HeadingMotionControl::CheckFeedback(double previousRequest, double measuredYaw, double dt) {
  if (std::fabs(previousRequest) <= wheel_drive_config::COMMAND_STOP_RADPS) {
    direction_ = 0;
    opposed_ = commandTime_ = 0;
    return {};
  }
  const int requestedDirection = previousRequest < 0 ? -1 : 1;
  if (requestedDirection != direction_) opposed_ = commandTime_ = 0;
  direction_ = requestedDirection;
  commandTime_ += dt;
  // Allow motor reversal and IMU acquisition latency before diagnosing a
  // sustained wrong-sign response. Do not count coasting into the fault angle.
  if (commandTime_ <= at::YAW_RESPONSE_SETTLE_S + 1e-9) return {};
  if (std::fabs(measuredYaw) >= at::YAW_DIRECTION_CHECK_MIN_RADPS) {
    if (direction_ * measuredYaw < 0)
      opposed_ += std::fabs(measuredYaw) * dt;
    else
      opposed_ = 0;
    if (opposed_ >= at::YAW_DIRECTION_ERROR_RAD)
      return direction_ < 0 ? "Yaw direction mismatch: commanded CW, gyro reported CCW - stopped"
                            : "Yaw direction mismatch: commanded CCW, gyro reported CW - stopped";
  }
  return {};
}

// ============================================================================
// 5. Wall observations, stopped references and rear-sonar heading
// ============================================================================

RobotPose GoalNavigationRoutine::SamplePose(double stamp) const {
  for (unsigned i = 1; i < history_.size(); ++i)
    if (stamp <= history_[i].time) {
      const auto& a = history_[i - 1];
      const auto& b = history_[i];
      const double fraction = (stamp - a.time) / (b.time - a.time);
      return {a.pose.x_MM + fraction * (b.pose.x_MM - a.pose.x_MM),
              a.pose.y_MM + fraction * (b.pose.y_MM - a.pose.y_MM),
              robot_geometry::Wrap(a.pose.headingRad +
                                   fraction * robot_geometry::Wrap(b.pose.headingRad - a.pose.headingRad))};
    }
  return history_.back().pose;
}

void GoalNavigationRoutine::CorrectFromWalls(NavigationInput& in, bool assist) {
  const auto& m = in.motion;
  if (!history_.empty() && m.now < history_.back().time) history_.clear();
  if (!history_.empty() && m.now == history_.back().time)
    history_.back().pose = m.pose;
  else
    history_.push_back({m.now, m.pose});
  while (history_.size() > 1 && history_[1].time < m.now - navigation_config::WALL_HISTORY_S)
    history_.erase(history_.begin());
  for (int sensor = 0; sensor < 4; ++sensor) {
    auto& window = ranges_[sensor];
    if (!UsableRange(in, sensor)) {
      window.count = 0;
      continue;
    }
    if (in.stamp[sensor] <= consumedStamp_[sensor]) continue;
    consumedStamp_[sensor] = in.stamp[sensor];
    if (in.stamp[sensor] < history_.front().time) {
      window.count = 0;
      continue;
    }
    const auto ray = SensorRay(SamplePose(in.stamp[sensor]), sensor);
    const auto hit = KnownWall(ray, assist ? navigation_config::REFERENCE_MIN_COMPONENT
                                           : navigation_config::STOP_REFERENCE_MIN_COMPONENT);
    if (hit.axis < 0 ||
        std::fabs(hit.distance - in.rangeMM[sensor]) > navigation_config::WALL_MAX_INNOVATION_MM) {
      window.count = 0;
      continue;
    }
    if (window.count) {
      const double previous = window.stamp[(window.next + 2) % 3];
      const double stale = sensor % 2 ? localization_config::SONAR_READING_STALE_S : localization_config::SENSOR_STALE_S;
      if (window.axis[0] != hit.axis || window.wall[0] != hit.wall || in.stamp[sensor] - previous > stale)
        window.count = 0;
    }
    if (!window.count) window.next = 0;
    const unsigned slot = window.next;
    window.offset[slot] = (hit.distance - in.rangeMM[sensor]) * ray.direction[hit.axis];
    window.range[slot] = in.rangeMM[sensor];
    window.stamp[slot] = in.stamp[sensor];
    window.axis[slot] = hit.axis;
    window.wall[slot] = hit.wall;
    window.next = (slot + 1) % 3;
    window.count = std::min(3u, window.count + 1);
  }
  // A stopped capture only collects ranges. Never drive a permanent pose
  // correction from these moving estimates or replay an old reading.
  using namespace navigation_config;
  const char* state[2] = {"odom", "odom"};
  for (int axis = 0; axis < 2; ++axis) {
    auto& track = wallTrack_[axis];
    WallEvidence evidence;
    double bias = 0;
    if (!assist) continue;
    const bool supported = StableWallBias(in, axis, bias, -1, -1, 0, &evidence);
    if (supported && evidence.stamp > track.stamp) {
      const double elapsed = track.stamp < 0 ? m.dt : evidence.stamp - track.stamp;
      const double dt = std::min(elapsed, WALL_MAX_INTERVAL_S);
      const double alpha = -std::expm1(-dt * evidence.confidence / WALL_BLEND_TAU_S);
      const double step = dt * WALL_CORRECTION_MMPS;
      rangeOffset_[axis] += std::max(-step, std::min(step, alpha * (bias - rangeOffset_[axis])));
      track = {evidence.stamp, 0, 0};
    } else if (track.stamp >= 0) {
      track.travel += std::hypot(in.forwardMMps, in.leftMMps) * m.dt;
      track.turn += std::fabs(m.yawRateRadps) * m.dt;
    }
    if (supported) state[axis] = "live";
    else if (track.stamp >= 0) {
      const bool uncertain = m.now - track.stamp > WALL_CARRY_S || track.travel > WALL_CARRY_MM ||
                             track.turn > robot_geometry::Radians(WALL_CARRY_DEG);
      state[axis] = uncertain ? "uncertain" : "carried";
    }
  }
  // This is a bounded estimate of encoder bias, never integrated sensor velocity.
  in.motion.pose.x_MM += rangeOffset_[0];
  in.motion.pose.y_MM += rangeOffset_[1];
  wallStatus_ = assist ? std::string(state[0]) + " / " + state[1] : "Collecting";
}

bool GoalNavigationRoutine::StableWallBias(const NavigationInput& in, int axis, double& value, double wall,
                                           double since, double headingDelta, WallEvidence* evidence) const {
  double weights = 0;
  double low = 1e9, high = -1e9, total = 0;
  unsigned count = 0;
  double bestNormal = -1, bestValue = 0;
  for (int sensor = 0; sensor < 4; ++sensor) {
    const auto& window = ranges_[sensor];
    if (window.count < 3 || window.axis[0] != axis || !UsableRange(in, sensor)) continue;
    if (history_.empty() || *std::min_element(window.stamp, window.stamp + 3) < history_.front().time) continue;
    if (wall >= 0 && window.wall[0] != wall) continue;
    if (since >= 0 && *std::min_element(window.stamp, window.stamp + 3) < std::max(since, in.stoppedSince))
      continue;
    double offsets[3];
    bool consistent = true;
    for (int sample = 0; sample < 3; ++sample) {
      offsets[sample] = window.offset[sample];
      if (headingDelta == 0) continue;
      auto pose = SamplePose(window.stamp[sample]);
      pose.headingRad += headingDelta;
      const auto ray = SensorRay(pose, sensor);
      const auto hit = KnownWall(ray, navigation_config::STOP_REFERENCE_MIN_COMPONENT);
      if (hit.axis != axis || hit.wall != window.wall[sample] ||
          std::fabs(hit.distance - window.range[sample]) > navigation_config::WALL_MAX_INNOVATION_MM) {
        consistent = false;
        break;
      }
      offsets[sample] = (hit.distance - window.range[sample]) * ray.direction[axis];
    }
    if (!consistent) continue;
    const double minimum = *std::min_element(offsets, offsets + 3);
    const double maximum = *std::max_element(offsets, offsets + 3);
    if (maximum - minimum > navigation_config::WALL_SAMPLE_SPREAD_MM) continue;
    const double candidate = Median3(offsets);
    low = std::min(low, candidate);
    high = std::max(high, candidate);
    const double stamp = *std::max_element(window.stamp, window.stamp + 3);
    const double normal = std::fabs(SensorRay(SamplePose(stamp), sensor).direction[axis]);
    double weight = 1;
    if (evidence) {
      // Stable windows still vary in quality. Prefer normal beams, tight
      // clusters and shorter ranges. Clearance keeps its independent raw guard.
      const double spread = (maximum - minimum) / navigation_config::WALL_SAMPLE_SPREAD_MM;
      const double rangeLimit = sensor%2 ? localization_config::SONAR_MAX_RANGE_MM :
                                           localization_config::IR_MAX_RANGE_MM;
      const double range = Median3(window.range) / rangeLimit;
      weight = normal * normal / (1 + spread * spread + range * range);
      evidence->stamp = std::max(evidence->stamp, stamp);
    }
    total += weight * candidate;
    weights += weight;
    ++count;
    if (normal > bestNormal) {
      bestNormal = normal;
      bestValue = candidate;
    }
  }
  if (!count || high - low > navigation_config::WALL_SAMPLE_SPREAD_MM) return false;
  // Once stopped, prefer the most perpendicular consistent beam. A single
  // wall contributes only its normal coordinate, never tangent position/yaw.
  value = since >= 0 ? bestValue : total / weights;
  if (evidence) {
    const double translation = std::hypot(in.forwardMMps, in.leftMMps) / navigation_config::SPEED_MMPS;
    const double rotation = std::fabs(in.motion.yawRateRadps) / navigation_config::MAX_YAW_RATE_RADPS;
    evidence->confidence = std::min(1.0, weights) / (1 + translation * translation + rotation * rotation);
  }
  return true;
}

void GoalNavigationRoutine::ReferenceRearHeading(const NavigationInput& in, double wallXMM, double wallYMM,
                                                 double since) {
  headingCorrectionRad_ = 0;
  rearHeadingReliable_ = false;
  const auto skip = [this](const char* reason) { sonarHeadingStatus_ = reason; };
  if (!navigation_config::SONAR_HEADING_ENABLED) {
    skip("Disabled in RobotConfig.h");
    return;
  }
  if (!StationaryForReference(in) || since < 0 || history_.empty()) {
    skip("Waiting for settled wall samples");
    return;
  }
  if (!UsableRange(in, 1) || !UsableRange(in, 3)) {
    skip("Skipped: need both rear echoes");
    return;
  }
  const auto& left = ranges_[1];
  const auto& right = ranges_[3];
  if (left.count < 3 || right.count < 3) {
    skip("Skipped: need three rear pairs");
    return;
  }
  if (*std::max_element(left.range, left.range + 3) - *std::min_element(left.range, left.range + 3) >
          navigation_config::WALL_SAMPLE_SPREAD_MM ||
      *std::max_element(right.range, right.range + 3) - *std::min_element(right.range, right.range + 3) >
          navigation_config::WALL_SAMPLE_SPREAD_MM) {
    skip("Skipped: unstable rear distances");
    return;
  }
  const auto lm = localization_config::RANGE_SENSOR_MOUNTS[1],
             rm = localization_config::RANGE_SENSOR_MOUNTS[3];
  if (std::fabs(lm.mountX_MM - rm.mountX_MM) > 1e-6 || lm.beamAngleDeg != 180 || rm.beamAngleDeg != 180 ||
      std::fabs(lm.mountY_MM - rm.mountY_MM - localization_config::SONAR_SPACING_MM) > 1e-6) {
    skip("Skipped: rear mounts not parallel");
    return;
  }
  const int axis = left.axis[0];
  const double wall = left.wall[0];
  if (axis < 0 || (axis == 0 ? wallXMM : wallYMM) != wall) {
    skip("Skipped: no selected rear wall");
    return;
  }
  double innovations[3] = {};
  int leftOrder[3] = {0, 1, 2}, rightOrder[3] = {0, 1, 2};
  std::sort(leftOrder, leftOrder + 3, [&left](int a, int b) { return left.stamp[a] < left.stamp[b]; });
  std::sort(rightOrder, rightOrder + 3, [&right](int a, int b) { return right.stamp[a] < right.stamp[b]; });
  for (int pair = 0; pair < 3; ++pair) {
    const int sample = leftOrder[pair], paired = rightOrder[pair];
    if (std::fabs(left.stamp[sample] - right.stamp[paired]) >
        navigation_config::SONAR_HEADING_MAX_PAIR_SKEW_S) {
      skip("Skipped: rear pair timing");
      return;
    }
    const double stamp[2] = {left.stamp[sample], right.stamp[paired]};
    const double range[2] = {left.range[sample], right.range[paired]};
    const int sensors[2] = {1, 3}, slots[2] = {sample, paired};
    for (int side = 0; side < 2; ++side) {
      const auto& window = ranges_[sensors[side]];
      if (stamp[side] < std::max(since, in.stoppedSince) ||
          range[side] > navigation_config::SONAR_HEADING_MAX_RANGE_MM || window.axis[slots[side]] != axis ||
          window.wall[slots[side]] != wall) {
        skip("Skipped: inconsistent rear wall");
        return;
      }
      const auto ray = SensorRay(SamplePose(stamp[side]), sensors[side]);
      const auto hit = KnownWall(ray, navigation_config::STOP_REFERENCE_MIN_COMPONENT);
      if (hit.axis != axis || hit.wall != wall) {
        skip("Skipped: rear wall changed");
        return;
      }
      // Keep the acoustic cone away from corners and the finite wall's ends.
      const double margin =
          robot_bounds_config::CLEARANCE_MM +
          range[side] *
              std::tan(robot_geometry::Radians(navigation_config::SONAR_HEADING_BEAM_HALF_ANGLE_DEG));
      const double tangent = ray.origin[1 - axis] + hit.distance * ray.direction[1 - axis];
      double low = 0,
             high = axis == 0 ? localization_config::ARENA_HEIGHT_MM : localization_config::ARENA_WIDTH_MM;
      if (axis == 1 && wall != 0 && wall != localization_config::ARENA_HEIGHT_MM) {
        low = arena_config::HORIZONTAL_WALL_MIN_X_MM;
        high = arena_config::HORIZONTAL_WALL_MAX_X_MM;
      }
      if (tangent < low + margin || tangent > high - margin) {
        skip("Skipped: rear beam near wall edge");
        return;
      }
    }
    const auto ray = SensorRay(in.motion.pose, 1);
    const double heading = navigation_detail::RearWallHeading(range[0], range[1], axis, ray.direction[axis]);
    const double tilt = std::atan2(range[1] - range[0], localization_config::SONAR_SPACING_MM);
    innovations[pair] = robot_geometry::Wrap(heading - in.motion.pose.headingRad);
    if (std::fabs(tilt) > robot_geometry::Radians(navigation_config::SONAR_HEADING_MAX_TILT_DEG) ||
        std::fabs(innovations[pair]) >
            robot_geometry::Radians(navigation_config::SONAR_HEADING_MAX_DIFFERENCE_DEG)) {
      skip("Skipped: rear/gyro angle mismatch");
      return;
    }
  }
  if (*std::max_element(innovations, innovations + 3) - *std::min_element(innovations, innovations + 3) >
      robot_geometry::Radians(refineRearHeading_ ? navigation_config::STORAGE_SONAR_HEADING_MAX_SPREAD_DEG
                                                 : navigation_config::SONAR_HEADING_MAX_SPREAD_DEG)) {
    skip("Skipped: unstable rear angle");
    return;
  }
  const double innovation = Median3(innovations);
  rearHeadingReliable_ = true;
  rearWallHeadingRad_ = robot_geometry::Wrap(in.motion.pose.headingRad + innovation);
  headingCorrectionRad_ = navigation_detail::RearHeadingStep(innovation, refineRearHeading_);
  const auto degreeText = [](double radians) {
    const auto text = std::to_string(std::round(radians * 1800 / robot_geometry::PI) / 10);
    return text.substr(0, text.find('.') + 2);
  };
  sonarHeadingStatus_ = degreeText(robot_geometry::Wrap(in.motion.pose.headingRad + innovation)) + " deg / " +
                        degreeText(headingCorrectionRad_) + " applied";
}

ArenaPoint GoalNavigationRoutine::ReferenceStopped(const NavigationInput& in, double wallXMM, double wallYMM,
                                                   double since) {
  ArenaPoint correction = {0, 0};
  correctedAxes_ = 0;
  headingCorrectionRad_ = 0;
  rearHeadingReliable_ = false;
  if (!HealthyMotion(in) || !StationaryForReference(in)) return correction;
  ReferenceRearHeading(in, wallXMM, wallYMM, since);
  const double wall[2] = {wallXMM, wallYMM};
  double* delta[2] = {&correction.x, &correction.y};
  for (int axis = 0; axis < 2; ++axis) {
    if (wall[axis] < 0) continue;
    if (!StableWallBias(in, axis, *delta[axis], wall[axis], since, headingCorrectionRad_)) continue;
    correctedAxes_ |= 1u << axis;
  }
  // Do not smuggle an uncommitted tangential driving bias into the next leg.
  // Only accepted wall-normal components enter global odometry; all other
  // coordinates stay at the raw stopped pose. Rear-pair yaw, when accepted,
  // is a separate bounded reference. Start the next observer fresh.
  for (auto& offset : rangeOffset_) offset = 0;
  for (auto& track : wallTrack_) track = {};
  ClearRangeWindow();
  controlPose_ = {in.motion.pose.x_MM + correction.x, in.motion.pose.y_MM + correction.y,
                  robot_geometry::Wrap(in.motion.pose.headingRad + headingCorrectionRad_)};
  return correction;
}

void GoalNavigationRoutine::ClearRangeWindow() {
  for (auto& window : ranges_) window = RangeWindow{};
  for (auto& stamp : consumedStamp_) stamp = -1;
  history_.clear();
}

bool GoalNavigationRoutine::BeginStoppedReference(const NavigationInput& in, double wallXMM, double wallYMM) {
  if (!referenced_ || NeedsPositionCorrection() || !HealthyMotion(in)) return false;
  Stop();
  ResetIntegrals();
  heading_.Reset();
  worldVX_ = worldVY_ = 0;
  positionCorrection_ = {0, 0};
  goalWall_[0] = wallXMM;
  goalWall_[1] = wallYMM;
  headingCorrectionRad_ = 0;
  alignmentOnly_ = false;
  captureSince_ = -1;
  stoppedPose_.Reset();
  ClearRangeWindow();
  state_ = State::Stopping;
  status_ = "Neutral: waiting for odometry pose to settle";
  return true;
}

bool GoalNavigationRoutine::PendingStoppedRanges(const NavigationInput& in, double wallXMM,
                                                 double wallYMM) const {
  const double walls[2] = {wallXMM, wallYMM};
  for (int axis = 0; axis < 2; ++axis) {
    if (walls[axis] < 0) continue;
    double bias = 0;
    if (StableWallBias(in, axis, bias, walls[axis], captureSince_)) continue;
    // No usable view is not a reason to block the route. Cached valid views
    // do receive a short opportunity to produce NEW post-quiet samples.
    for (int sensor = 0; sensor < 4; ++sensor)
      if (UsableRange(in, sensor)) {
        const auto hit =
            KnownWall(SensorRay(in.motion.pose, sensor), navigation_config::STOP_REFERENCE_MIN_COMPONENT);
        if (hit.axis == axis && hit.wall == walls[axis]) return true;
      }
  }
  return false;
}

bool GoalNavigationRoutine::CollectStoppedRanges(const NavigationInput& input, double wallXMM,
                                                 double wallYMM) {
  if (!stoppedPose_.Update(input.motion.pose, input.motion.now, StationaryForReference(input))) {
    captureSince_ = -1;
    ClearRangeWindow();
    status_ = "Neutral: waiting for odometry pose to settle";
    return false;
  }
  if (captureSince_ < 0) {
    captureSince_ = input.motion.now;
    ClearRangeWindow();
  }
  NavigationInput samples = input;
  CorrectFromWalls(samples, false);  // collect only; keep the driving bias frozen
  status_ = "Stopped pose stable: capturing fresh wall ranges";
  bool rearPending = false;
  if (navigation_config::SONAR_HEADING_ENABLED && UsableRange(input, 1) && UsableRange(input, 3)) {
    const auto a =
        KnownWall(SensorRay(input.motion.pose, 1), navigation_config::STOP_REFERENCE_MIN_COMPONENT);
    const auto b =
        KnownWall(SensorRay(input.motion.pose, 3), navigation_config::STOP_REFERENCE_MIN_COMPONENT);
    rearPending = a.axis >= 0 && a.axis == b.axis && a.wall == b.wall &&
                  (a.axis == 0 ? wallXMM : wallYMM) == a.wall &&
                  (ranges_[1].count < 3 || ranges_[3].count < 3);
  }
  return (!PendingStoppedRanges(input, wallXMM, wallYMM) && !rearPending) ||
         input.motion.now - captureSince_ >= navigation_config::FINAL_SETTLE_S;
}

void GoalNavigationRoutine::ConfirmPositionCorrection() {
  if (!NeedsPositionCorrection()) return;
  const bool updated = correctedAxes_ != 0 || headingCorrectionRad_ != 0;
  const bool outsideWallTolerance =
      refineRearHeading_ && rearHeadingReliable_ &&
      !navigation_detail::HeadingWithinTolerance(rearWallHeadingRad_, goal_.headingRad);
  if (outsideWallTolerance &&
      rearHeadingRefinements_ < navigation_config::STORAGE_SONAR_HEADING_MAX_REFINEMENTS) {
    // Localization has already committed the stopped reference. The following
    // turn is a NEW motion phase, followed by a fresh stopped wall verification.
    ++rearHeadingRefinements_;
    positionCorrection_ = {0, 0};
    headingCorrectionRad_ = 0;
    Stop();
    ResetIntegrals();
    heading_.Reset();
    worldVX_ = worldVY_ = 0;
    state_ = State::AligningHeading;
    alignmentOnly_ = false;
    status_ =
        "Storage: aligning to validated rear-wall heading (" + std::to_string(rearHeadingRefinements_) + ")";
    return;
  }
  positionCorrection_ = {0, 0};
  headingCorrectionRad_ = 0;
  state_ = State::Complete;
  if (outsideWallTolerance) {
    status_ = "Storage: rear-wall angle still outside tolerance; refinement limit reached";
    sonarHeadingStatus_ = "Unconfirmed: residual rear-wall angle exceeds tolerance";
  } else
    status_ = updated ? "Stopped pose updated; next movement may start"
                      : "Stopped pose retained; no usable wall reference";
}

RobotPose GoalNavigationRoutine::ObserveDrivingPose(const NavigationInput& input) {
  NavigationInput in = input;
  positionCorrection_ = {0, 0};
  if (HealthyMotion(in)) {
    CorrectFromWalls(in);
    controlPose_ = in.motion.pose;
  }
  return controlPose_;
}

// ============================================================================
// 6. Tape seeking and backward retreat
// ============================================================================

namespace {
// Both tasks use encoder/gyro motion samples. Reject invalid timing before
// advancing a ramp or commanding the wheels.
bool ValidMotion(const MotionInput& m) {
  return m.healthy && robot_geometry::Finite(m.pose) && std::isfinite(m.now) && std::isfinite(m.dt) &&
         m.dt > 0 && m.dt <= localization_config::AUTO_MAX_SAMPLE_GAP_S && std::isfinite(m.yawRateRadps);
}
}  // namespace

void TapeSearchController::Start(const RobotPose& pose, double now, double initialLeftDirection) {
  startPose_ = pose;
  started_ = now;
  activeTime_ = left_ = yaw_ = 0;
  translationRamp_ = 0;
  seekDirection_ = initialLeftDirection > 0 ? 1 : -1;
  tapeSeen_ = false;
  state_ = State::Approaching;
  heading_.Reset();
  status_ = seekDirection_ < 0 ? "Tape: continuous robot-right seek" : "Tape: continuous robot-left seek";
}

void TapeSearchController::Abort() {
  state_ = State::Aborted;
  left_ = yaw_ = 0;
  heading_.Reset();
  translationRamp_ = 0;
  status_ = "Tape task stopped";
}

void TapeSearchController::Fail(const std::string& reason) {
  Abort();
  state_ = State::Fault;
  status_ = reason;
}
// The ramp is a fraction of the configured headroom above the drive floor.
double TapeSearchController::UpdateSeekRamp(const LineReading& line, double oldLeft, double dt) {
  // Once a channel sees tape, normalized left/right contrast guides recovery.
  const bool visible = SeesTape(line.volts, true);
  tapeSeen_ = tapeSeen_ || visible;
  const double balance = LateralBalance(line.volts);
  if (tapeSeen_ && balance > cfg::SCAN_BALANCE_DEADBAND)
    seekDirection_ = 1;
  else if (tapeSeen_ && balance < -cfg::SCAN_BALANCE_DEADBAND)
    seekDirection_ = -1;

  // Begin/reverse/recover at the shared minimum. Partial Cobra detection ramps
  // back toward minimum; white floor permits only the small configured rise.
  if (oldLeft == 0 || oldLeft * seekDirection_ < 0)
    translationRamp_ = 0;
  else
    translationRamp_ = std::max(
        0.0, std::min(1.0, translationRamp_ + (visible ? -1 : 1) * dt / cfg::SCAN_TRANSLATION_RAMP_S));
  return 1 + cfg::SCAN_TRANSLATION_HEADROOM * translationRamp_;
}

void TapeSearchController::Update(const MotionInput& m, const LineReading& line, bool valid, double stamp) {
  const double oldLeft = left_, oldYaw = yaw_;
  // Default to neutral on every early return, including a stale Cobra sample.
  left_ = yaw_ = 0;
  if (m.stopRequested) {
    Abort();
    return;
  }
  if (!Running()) return;
  if (!ValidMotion(m)) {
    Fail("Tape: control/IMU unavailable - stopped");
    return;
  }
  const bool fresh = valid && line.communicationValid && AboveThreshold(line.volts, 0, true) &&
                     std::isfinite(stamp) && stamp >= started_ && stamp <= m.now &&
                     m.now - stamp <= localization_config::SENSOR_STALE_S;
  if (!fresh) {
    heading_.Reset();
    translationRamp_ = 0;
    status_ = "Tape: neutral; waiting for fresh valid Cobra";
    return;
  }
  const double dt = std::min(m.dt, localization_config::AUTO_MAX_CONTROL_STEP_S);
  if (Centered(line.volts, true)) {
    // Hand off on the first fresh all-channel detection. The caller starts the
    // backward controller in this same scheduler cycle without a stop command.
    state_ = State::Complete;
    status_ = "Tape found; starting backward retreat immediately";
    return;
  }
  const auto issue = heading_.CheckFeedback(oldYaw, m.yawRateRadps, dt);
  if (!issue.empty()) {
    Fail(issue);
    return;
  }
  const double error = robot_geometry::Wrap(startPose_.headingRad - m.pose.headingRad);
  activeTime_ += m.dt;
  const double travel = std::hypot(m.pose.x_MM - startPose_.x_MM, m.pose.y_MM - startPose_.y_MM);
  if (travel >= cfg::SCAN_MAX_TRAVEL_MM || activeTime_ >= cfg::SCAN_TIMEOUT_S) {
    Fail("Tape not found within scan distance/time - stopped");
    return;
  }

  const double scale = UpdateSeekRamp(line, oldLeft, dt);
  // Use exactly the final-position PI gains. Tape only limits yaw rate/ramp;
  // gyro samples, target angle and final heading tolerance remain unchanged.
  yaw_ =
      heading_.Request(error, oldYaw, m.yawRateRadps, dt, heading_control_config::HEADING_TOLERANCE_RAD,
                       navigation_config::HEADING_KP, robot_geometry::Radians(cfg::SCAN_MAX_YAW_RATE_DPS), 0,
                       navigation_config::HEADING_KI, robot_geometry::Radians(cfg::SCAN_YAW_ACCEL_DPS2));
  const auto request = motor_output::TapeTranslation(seekDirection_, scale, yaw_);
  if (!request.valid) {
    Fail("Tape: PWM floor and cap incompatible - stopped");
    return;
  }
  if (std::fabs(request.yawRadps - yaw_) > 1e-9) heading_.ResetIntegral();
  // Use the achievable yaw for next frame's ramp and direction check.
  left_ = request.leftMMps;
  yaw_ = request.yawRadps;
  status_ = tapeSeen_ ? "Tape: continuous position/yaw recovery until all four channels confirm"
                      : (seekDirection_ < 0 ? "Tape: continuous robot-right seek and heading correction"
                                            : "Tape: continuous robot-left seek and heading correction");
}

// Measure signed travel along the starting backward axis. The retreat has
// no lateral or yaw command, even when the measured heading changes.
bool BackwardRetreatController::Start(const RobotPose& pose, double now) {
  Abort();
  if (!robot_geometry::Finite(pose) || !std::isfinite(now)) {
    Fail("Retreat: invalid starting pose/time");
    return false;
  }
  startPose_ = pose;
  started_ = now;
  rampTime_ = travel_ = 0;
  lastStepMM_ = lastStepS_ = 0;
  state_ = State::Moving;
  status_ = "Retreat: starting backward immediately; heading correction off";
  return true;
}

void BackwardRetreatController::Abort() {
  forward_ = 0;
  state_ = State::Aborted;
  stoppedPose_.Reset();
  status_ = "Retreat stopped";
}

void BackwardRetreatController::Fail(const std::string& reason) {
  Abort();
  state_ = State::Fault;
  status_ = reason;
}

void BackwardRetreatController::Update(const MotionInput& m, bool stationary) {
  const bool accelerating = forward_ < 0;
  forward_ = 0;
  if (m.stopRequested) {
    Abort();
    return;
  }
  if (!Running()) return;
  if (!ValidMotion(m) || m.now < started_) {
    Fail("Retreat: control/IMU unavailable - stopped");
    return;
  }
  const double previousTravel = travel_;
  travel_ = navigation_detail::BackwardProgressMM(startPose_, m.pose);
  if (state_ == State::Settling) {
    // Completion is latched: coast/pose noise never restarts translation.
    if (stoppedPose_.Update(m.pose, m.now, stationary)) {
      state_ = State::Complete;
      status_ = "Backward retreat settled - complete";
    }
    return;
  }
  // Two encoder intervals reduce quantization noise. Ignore the first frame
  // inherited from tape seeking and never credit displacement across the line.
  const double step = travel_ - previousTravel;
  const double speed = accelerating && lastStepS_ > 0 ? (step + lastStepMM_) / (m.dt + lastStepS_) : 0;
  lastStepMM_ = step;
  lastStepS_ = accelerating ? m.dt : 0;
  const double release = navigation_detail::ReleaseMM(speed, m.dt);
  if (travel_ + release >= cfg::BACKWARD_AFTER_TAPE_MM) {
    state_ = State::Settling;
    stoppedPose_.Reset();
    status_ = "Retreat: coasting to rest";
    return;
  }
  if (m.now - started_ >= cfg::RETREAT_TIMEOUT_S) {
    Fail("Retreat: encoder travel timeout - stopped");
    return;
  }
  const double dt = std::min(m.dt, localization_config::AUTO_MAX_CONTROL_STEP_S);
  if (accelerating) rampTime_ = std::min(cfg::RETREAT_TRANSLATION_RAMP_S, rampTime_ + dt);
  const double scale = 1 + cfg::RETREAT_TRANSLATION_HEADROOM * rampTime_ / cfg::RETREAT_TRANSLATION_RAMP_S;
  const auto request = motor_output::BackwardTranslation(scale);
  if (!request.valid) {
    Fail("Retreat: PWM floor and cap incompatible - stopped");
    return;
  }
  forward_ = request.forwardMMps;
  status_ = "Retreat: continuous backward PWM ramp; heading correction off";
}
