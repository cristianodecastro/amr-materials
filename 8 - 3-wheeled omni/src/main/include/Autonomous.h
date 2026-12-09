#pragma once
#include <string>
#include <vector>
#include <algorithm>



#include "RobotConfig.h"

namespace navigation_detail {
constexpr RobotPose BackwardGoal(const RobotPose& pose,double distanceMM) {
  // Arena 0 points north, positive yaw turns west.
  return {pose.x_MM+distanceMM*std::sin(pose.headingRad),
      pose.y_MM-distanceMM*std::cos(pose.headingRad),pose.headingRad};
}
// Support of the asymmetric rectangular footprint along a world-space normal.
constexpr double BodySupport(double forwardNormal,double leftNormal) {
  return (forwardNormal>=0?robot_bounds_config::FRONT_MM*forwardNormal:-robot_bounds_config::REAR_MM*forwardNormal)+
      (leftNormal>=0?robot_bounds_config::LEFT_MM*leftNormal:-robot_bounds_config::RIGHT_MM*leftNormal);
}
constexpr double FootprintSupport(double headingRad,double nx,double ny) {
  const double a=headingRad+robot_geometry::PI/2,co=std::cos(a),si=std::sin(a);
  return BodySupport(co*nx+si*ny,-si*nx+co*ny);
}
constexpr bool ValidWaypoint(const Waypoint& point) {
  return point.name && std::isfinite(point.xMM) && std::isfinite(point.yMM) && std::isfinite(point.headingDeg) &&
      point.xMM>=0 && point.xMM<=localization_config::ARENA_WIDTH_MM &&
      point.yMM>=0 && point.yMM<=localization_config::ARENA_HEIGHT_MM &&
      point.headingDeg>=-180 && point.headingDeg<=180 &&
      (point.wallXMM==-1 || (point.wallXMM>=0 && point.wallXMM<=localization_config::ARENA_WIDTH_MM)) &&
      (point.wallYMM==-1 || (point.wallYMM>=0 && point.wallYMM<=localization_config::ARENA_HEIGHT_MM));
}
constexpr bool ValidMission() {
  if (!ValidWaypoint(position_driver_config::INITIAL_POSITION) || position_driver_config::ROUTE_COUNT==0 ||
      position_driver_config::ROUTE_COUNT>navigation_config::MAX_INTERMEDIATE_POINTS) return false;
  for (const auto& point:position_driver_config::ROUTE) if (!ValidWaypoint(point)) return false;
  return true;
}
}
static_assert(navigation_detail::ValidMission(),"Initial waypoint and route must have finite in-arena poses and walls (-1 means keep)");

struct MotionInput {
  RobotPose pose;
  double now, dt;
  bool healthy, startRequested, stopRequested;
  double yawRateRadps=0; // signed CCW gyro rate, independent of the arena yaw offset
};
class HeadingMotionControl {
 public:
  void Reset() { opposed_=commandTime_=lastRequest_=lastMeasured_=0; direction_=0; holdRecheck_=0; }
  double Request(double error,double oldYaw,double measuredYaw,double dt,
      double deadband=heading_control_config::HOLD_HEADING_DEADBAND_RAD,
      double gain=heading_control_config::HOLD_HEADING_KP,
      double maxYaw=heading_control_config::HOLD_HEADING_MAX_YAW_RADPS,double minYaw=0);
  std::string CheckFeedback(double previousRequest,double measuredYaw,double dt);
  double FeedbackRequest() const { return lastRequest_; }
  double FeedbackMeasured() const { return lastMeasured_; }
 private:
  double opposed_=0;
  double commandTime_=0,lastRequest_=0,lastMeasured_=0;
  double holdRecheck_=0;
  int direction_=0;
};

// Stop/settle position controller retained for the tape test only.
class WaypointDrive {
 public:
  void Reset(ArenaPoint target,double now,double speed,double acceleration,
      double initialForward=0,double initialLeft=0);
  void Update(const MotionInput& motion,double measuredForward,double measuredLeft,double headingError);
  bool Reached() const { return reached_; }
  double Forward() const { return forward_; }
  double Left() const { return left_; }
  const std::string& Status() const { return status_; }
 private:
  void LimitTranslation(double oldForward,double oldLeft,double acceleration,double dt);
  enum class WaypointPhase { Travel, Brake, Settle, Correct };
  WaypointPhase waypointPhase_=WaypointPhase::Travel;
  ArenaPoint target_={0,0};
  double forward_=0,left_=0,phaseTime_=0,settleTime_=-1;
  double filteredForward_=0,filteredLeft_=0,correctionX_=0,correctionY_=0;
  double maxSpeed_=0,acceleration_=0;
  bool reached_=false;
  std::string status_;
};

struct NavigationInput {
  MotionInput motion;
  double forwardMMps=0,leftMMps=0;
  // left IR, rear sonar, right IR, front sonar (same order as sensor mounts).
  double rangeMM[4]={-1,-1,-1,-1},stamp[4]={-1,-1,-1,-1};
  bool valid[4]={false,false,false,false};
  bool driveOutputsZero=false; // producer must supply observed hardware state
  double stoppedSince=-1; // runtime-confirmed stop interval; no moving-acquired reference samples
  std::string healthIssue;
};
struct PoseInitialization {
  // Numeric X/Y are WALL coordinates; -1 preserves that pose coordinate.
  double xMM=-1,yMM=-1,headingDeg=0;
  bool setHeading=false;
  bool useArea=false;
  RobotPose areaPose={0,0,0}; // approximate region, for choosing wall-facing rays only
  bool seedPosition=false; // explicit known placement, never an arrival reference
};
// Editable pose route with optional range-based XY odometry support.
class GoalNavigationRoutine {
 public:
  enum class State { Unreferenced, Reference, ReferenceReady, Ready, Driving,
    Complete, Aborted, Fault };
  void Enter();
  bool InitializePose(const PoseInitialization& settings);
  bool StartGoal(RobotPose goal,const NavigationInput& in,const std::vector<RobotPose>& intermediates={},
      double wallXMM=-1,double wallYMM=-1);
  ArenaPoint ReferenceStopped(const NavigationInput& in,double wallXMM,double wallYMM,double since);
  void Update(const NavigationInput& in);
  RobotPose ObserveDrivingPose(const NavigationInput& in); // range support only; never commits odometry
  static bool StationaryForReference(const NavigationInput& in);
  static constexpr bool StationaryForReference(bool outputsZero,double forward,double left,double yawRadps) {
    return outputsZero && std::isfinite(forward) && std::isfinite(left) && std::isfinite(yawRadps) &&
        forward*forward+left*left<=heading_control_config::STATIONARY_SPEED_MMPS*heading_control_config::STATIONARY_SPEED_MMPS &&
        std::fabs(yawRadps)<=heading_control_config::STATIONARY_YAW_DPS*robot_geometry::PI/180;
  }
  void Abort();
  void Fail(const std::string& message);
  State GetState() const { return state_; }
  bool IsRunning() const { return state_==State::Reference || state_==State::ReferenceReady ||
      state_==State::Driving; }
  bool HasReference() const { return referenced_; }
  bool NeedsPoseReset() const { return poseResetPending_; }
  bool NeedsHeadingReset() const { return initialHeadingPending_; }
  const RobotPose& RequestedPose() const { return requestedPose_; }
  void ConfirmReference();
  const RobotPose& Goal() const { return goal_; }
  const std::string& Status() const { return status_; }
  const std::string& InitializationStatus() const { return initializationStatus_; }
  const std::string& WallSupportStatus() const { return wallStatus_; }
  ArenaPoint PositionCorrection() const { return positionCorrection_; }
  const RobotPose& ControlPose() const { return controlPose_; }
  double Forward() const { return forward_; }
  double Left() const { return left_; }
  double Yaw() const { return yaw_; }
  double RemainingMM() const { return remaining_; }
  unsigned IntermediateCount() const { return route_.empty()?0:route_.size()-1; }
  unsigned LegIndex() const { return leg_; }
 private:
  void Stop() { forward_=left_=yaw_=0; }
  void DriveRoute(const NavigationInput& in,double previousYaw);
  void AdvanceRoute(const NavigationInput& in);
  void CorrectFromWalls(NavigationInput& in);
  bool StableWallBias(const NavigationInput& in,int axis,double& value,double wall=-1,double since=-1) const;
  void LimitClearance(const NavigationInput& in);
  RobotPose SamplePose(double stamp) const;
  State state_=State::Unreferenced;
  bool referenced_=false;
  RobotPose goal_{0,0,0},requestedPose_{0,0,0},controlPose_{0,0,0};
  double settled_=-1,remaining_=0;
  double forward_=0,left_=0,yaw_=0;
  std::vector<RobotPose> route_;
  unsigned leg_=0;
  ArenaPoint legStart_={0,0};
  bool carryHeading_=false;
  bool transitHeadingActive_=false;
  bool finalToleranceActive_=false,finalCapture_=false;
  double transitHeadingTarget_=0;
  double carriedHeading_=0,worldVX_=0,worldVY_=0;
  struct PoseSample { double time; RobotPose pose; };
  std::vector<PoseSample> history_;
  struct RangeWindow {
    double offset[3]={},stamp[3]={},wall[3]={};
    int axis[3]={-1,-1,-1};
    unsigned count=0,next=0;
  };
  RangeWindow ranges_[4];
  double consumedStamp_[4]={-1,-1,-1,-1};
  double rangeOffset_[2]={0,0},goalWall_[2]={-1,-1};
  ArenaPoint positionCorrection_={0,0};
  bool initialRequested_[2]={false,false};
  double initialWall_[2]={0,0},initialHeading_=0,initialReferenceSince_=-1;
  bool initialHeadingPending_=false,poseResetPending_=false,initialUseArea_=false,initialSeedPosition_=false;
  RobotPose initialArea_={0,0,0};
  HeadingMotionControl heading_;
  std::string status_="Enable Autonomous, then Run to initialize and follow the route";
  std::string initializationStatus_="Run initializes from the configured starting placement";
  std::string wallStatus_="Encoders + gyro; ranges support XY when usable";
};
enum class TapeApproach { FromLeft, FromRight };

// Operator-started body-right search and calibrated centring after the route.
class TapeSearchController {
 public:
  void Start(const RobotPose& pose,double now);
  void Update(const MotionInput& motion,const double (&blackLevel)[4],bool valid,double stamp,bool stationary);
  void Abort();
  bool Running() const { return running_; }
  bool Found() const { return found_; }
  bool Fault() const { return fault_; }
  double Forward() const { return forward_; }
  double Left() const { return left_; }
  double Yaw() const { return yaw_; }
  double TravelMM() const { return travel_; }
  const std::string& Status() const { return status_; }
  static constexpr int DetectedChannel(const double (&level)[4],bool valid) {
    if (!valid) return -1;
    for (int i=0;i<4;++i) {
      if (!(level[i]>=0 && level[i]<=1)) return -1;
    }
    for (int i=0;i<4;++i)
      if ((position_driver_config::TAPE_CHANNEL_MASK&(1u<<i)) && level[i]>=position_driver_config::TAPE_BLACK_LEVEL) return i;
    return -1;
  }
  static constexpr bool Centered(const double (&b)[4],bool valid) {
    if (DetectedChannel(b,valid)<0) return false;
    return b[1]>=position_driver_config::TAPE_BLACK_LEVEL && b[2]>=position_driver_config::TAPE_BLACK_LEVEL &&
        std::min(b[1],b[2])-0.5*(b[0]+b[3])>=position_driver_config::CENTER_OUTER_CONTRAST &&
        std::fabs(b[1]-b[2])<=position_driver_config::CENTER_LEVEL_TOLERANCE;
  }
  static constexpr double BalanceError(const double (&b)[4]) {
    const double floor=std::min(std::min(b[0],b[1]),std::min(b[2],b[3]));
    const double total=b[0]+b[1]+b[2]+b[3]-4*floor;
    // CH0 is leftmost. Positive error requests robot-left, negative robot-right.
    return total>0?(1.5*(b[0]-b[3])+0.5*(b[1]-b[2]))/total:0;
  }
 private:
  void Fail(const std::string& reason);
  RobotPose startPose_{0,0,0};
  HeadingMotionControl heading_;
  double started_=0,activeTime_=0,travel_=0,forward_=0,left_=0,yaw_=0;
  double centeredSince_=-1,lostSince_=-1;
  bool running_=false,found_=false,fault_=false,acquired_=false;
  std::string status_="Not started";
};

struct TapeRoutineInput {
  MotionInput motion;
  double leftRangeMM=-1,rearRangeMM=-1,leftTime=-1,rearTime=-1,cobraTime=-1;
  bool leftValid=false,rearValid=false,cobraCalibrated=false;
  LineReading line;
  double blackLevel[4]={-1,-1,-1,-1}; // CH0 leftmost -> CH3 rightmost
  double bodyForwardMMps=0,bodyLeftMMps=0;
  bool driveOutputsZero=false;
  double stoppedSince=-1;
  TapeApproach approach=TapeApproach::FromLeft; // latched only on accepted Start
};

class TapeAlignmentRoutine {
 public:
  enum class State { Waiting, Reference, ReferenceReady, DriveToPoint, SearchTape,
    CenterTape, VerifyTape, Complete, Fault, Aborted };
  void Enter();
  void Update(const TapeRoutineInput& in);
  void ConfirmPoseReset(double now);
  void Abort();
  void Fail(const std::string& reason);
  bool IsRunning() const { return state_>=State::Reference && state_<=State::VerifyTape; }
  bool NeedsPoseReset() const { return state_==State::ReferenceReady; }
  State GetState() const { return state_; }
  const RobotPose& GetReferencePose() const { return referencePose_; }
  TapeApproach GetApproach() const { return approach_; }
  ArenaPoint GetTarget() const {
    return approach_==TapeApproach::FromLeft?tape_test_config::TARGET_FROM_LEFT:tape_test_config::TARGET_FROM_RIGHT;
  }
  const std::string& GetStatus() const { return status_; }
  double GetForwardMMps() const { return forward_; }
  double GetLeftMMps() const { return left_; }
  double GetYawRadps() const { return yaw_; }
  double FeedbackRequest() const { return heading_.FeedbackRequest(); }
  double FeedbackMeasured() const { return heading_.FeedbackMeasured(); }
  double GetScanTravelMM() const { return scanTravel_; }
  static bool PoseFromWalls(double leftGap,double rearGap,RobotPose& pose);
 private:
  void Stop() { forward_=left_=yaw_=0; }
  void Begin(const TapeRoutineInput& in);
  void SampleReference(const TapeRoutineInput& in);
  bool CobraHealthy(const TapeRoutineInput& in) const;
  bool Centered(const TapeRoutineInput& in) const;
  void LimitTranslation(double oldForward,double oldLeft,double acceleration,double dt);
  void DriveWaypoint(const TapeRoutineInput& in,double headingError);
  const char* ApproachName() const { return approach_==TapeApproach::FromLeft?"From left: ":"From right: "; }
  TapeApproach approach_=TapeApproach::FromLeft;
  State state_=State::Waiting;
  std::string status_="Supplied Cobra calibration ready; select Autonomous, enable, then choose a tape approach";
  RobotPose referencePose_{0,0,0},scanStart_{0,0,0},progressPose_{0,0,0};
  double forward_=0,left_=0,yaw_=0,stateTime_=0,scanTime_=0,settleTime_=-1,lostTime_=-1;
  double motionEffortTime_=0,scanTravel_=0;
  WaypointDrive point_;
  HeadingMotionControl heading_;
};
