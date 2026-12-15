#pragma once
#include <string>
#include <vector>
#include <algorithm>



#include "RobotConfig.h"

namespace navigation_detail {
struct RangeRay { double origin[2],direction[2]; };
// Shared by initialization, moving assistance and stopped referencing. Keep the
// exact production geometry available to compile-time checks; no motion model.
constexpr RangeRay SensorRay(const RobotPose& pose,int sensor) {
  const auto mount=localization_config::RANGE_SENSOR_MOUNTS[sensor];
  // Trigonometric projection is periodic: wrapping the angle is unnecessary.
  const double angle=pose.headingRad+robot_geometry::PI/2,co=std::cos(angle),si=std::sin(angle);
  const double beam=angle+mount.beamAngleDeg*robot_geometry::PI/180;
  return {{pose.x_MM+co*mount.mountX_MM-si*mount.mountY_MM,pose.y_MM+si*mount.mountX_MM+co*mount.mountY_MM},
      {std::cos(beam),std::sin(beam)}};
}
struct WallHit { int axis=-1; double wall=0,distance=1e9; };
constexpr WallHit KnownWall(const RangeRay& ray,double minComponent=navigation_config::REFERENCE_MIN_COMPONENT) {
  struct Face { int axis; double coordinate,low,high; };
  const Face faces[]={
      {0,0,0,localization_config::ARENA_HEIGHT_MM},
      {0,localization_config::ARENA_WIDTH_MM,0,localization_config::ARENA_HEIGHT_MM},
      {1,0,0,localization_config::ARENA_WIDTH_MM},
      {1,localization_config::ARENA_HEIGHT_MM,0,localization_config::ARENA_WIDTH_MM},
      {1,arena_config::HORIZONTAL_WALL_SOUTH_Y_MM,arena_config::HORIZONTAL_WALL_MIN_X_MM,arena_config::HORIZONTAL_WALL_MAX_X_MM},
      {1,arena_config::HORIZONTAL_WALL_NORTH_Y_MM,arena_config::HORIZONTAL_WALL_MIN_X_MM,arena_config::HORIZONTAL_WALL_MAX_X_MM}};
  WallHit result;
  for (int i=0;i<(arena_config::HORIZONTAL_WALL_REFERENCE_ENABLED?6:4);++i) {
    const auto face=faces[i];
    if (std::fabs(ray.direction[face.axis])<minComponent) continue;
    const double distance=(face.coordinate-ray.origin[face.axis])/ray.direction[face.axis];
    const int other=1-face.axis;
    const double hit=ray.origin[other]+distance*ray.direction[other];
    if (distance>0 && distance<result.distance && hit>=face.low && hit<=face.high)
      result={face.axis,face.coordinate,distance};
  }
  return result;
}
constexpr double ProjectedRangeFromCentre(const RangeRay& ray,double range,double centreX,double centreY) {
  return (ray.origin[0]+range*ray.direction[0]-centreX)*ray.direction[0]+
      (ray.origin[1]+range*ray.direction[1]-centreY)*ray.direction[1];
}
// Parallel, equally rearward sonar mounts: right-minus-left is positive CCW
// from the inward normal of the wall. Absolute direction comes from that wall.
constexpr double RearWallHeading(double leftRange,double rightRange,int axis,double rearDirection) {
  const double normal=axis==0?(rearDirection<0?-robot_geometry::PI/2:robot_geometry::PI/2):
      (rearDirection<0?0:robot_geometry::PI);
  const double angle=normal+std::atan2(rightRange-leftRange,localization_config::SONAR_SPACING_MM);
  return angle>robot_geometry::PI?angle-2*robot_geometry::PI:angle;
}
constexpr double RearHeadingStep(double innovationRad,bool storagePrecision=false) {
  const double errorDeg=innovationRad*180/robot_geometry::PI;
  const double deadband=storagePrecision?navigation_config::STORAGE_SONAR_HEADING_DEADBAND_DEG:navigation_config::SONAR_HEADING_DEADBAND_DEG;
  const double limit=storagePrecision?navigation_config::STORAGE_SONAR_HEADING_MAX_STEP_DEG:navigation_config::SONAR_HEADING_MAX_STEP_DEG;
  const double blend=storagePrecision?navigation_config::STORAGE_SONAR_HEADING_BLEND:navigation_config::SONAR_HEADING_BLEND;
  if (!std::isfinite(errorDeg) || std::fabs(errorDeg)<=deadband ||
      std::fabs(errorDeg)>navigation_config::SONAR_HEADING_MAX_DIFFERENCE_DEG) return 0;
  return std::max(-limit,std::min(limit,errorDeg*blend))*robot_geometry::PI/180;
}
constexpr double BackwardProgressMM(const RobotPose& start,const RobotPose& pose) {
  // Signed distance on the starting backward axis; side slip cannot finish it.
  return (pose.x_MM-start.x_MM)*std::sin(start.headingRad)-
      (pose.y_MM-start.y_MM)*std::cos(start.headingRad);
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
      (!point.requireSettledHeading || point.stop) && (!point.alignRearWallHeading || point.stop) &&
      std::isfinite(point.passHeadingToleranceDeg) && point.passHeadingToleranceDeg>=0 && point.passHeadingToleranceDeg<=180 &&
      (point.passHeadingToleranceDeg==0 || !point.stop) &&
      point.xMM>=0 && point.xMM<=localization_config::ARENA_WIDTH_MM &&
      point.yMM>=0 && point.yMM<=localization_config::ARENA_HEIGHT_MM &&
      point.headingDeg>=-180 && point.headingDeg<=180 &&
      (point.wallXMM==-1 || (point.wallXMM>=0 && point.wallXMM<=localization_config::ARENA_WIDTH_MM)) &&
      (point.wallYMM==-1 || (point.wallYMM>=0 && point.wallYMM<=localization_config::ARENA_HEIGHT_MM));
}
constexpr bool HeadingWithinTolerance(double actual,double target) {
  return std::isfinite(actual) && std::isfinite(target) &&
      std::cos(actual-target)>=std::cos(heading_control_config::HEADING_TOLERANCE_RAD);
}
constexpr bool ValidMission() {
  if (!ValidWaypoint(position_driver_config::INITIAL_POSITION) || position_driver_config::ROUTE_COUNT==0 ||
      position_driver_config::ROUTE_COUNT>navigation_config::MAX_INTERMEDIATE_POINTS) return false;
  for (const auto& point:position_driver_config::ROUTE) if (!ValidWaypoint(point)) return false;
  return true;
}
}
static_assert(navigation_detail::ValidMission(),"Waypoint poses/walls must be valid; a critical heading also requires stop=true");

struct MotionInput {
  RobotPose pose;
  double now, dt;
  bool healthy, startRequested, stopRequested;
  double yawRateRadps=0; // signed CCW gyro rate, independent of the arena yaw offset
};
class HeadingMotionControl {
 public:
  void Reset() { opposed_=commandTime_=0; direction_=0; holdRecheck_=0; integral_.Reset(); }
  void ResetIntegral() { integral_.Reset(); }
  double Request(double error,double oldYaw,double measuredYaw,double dt,
      double deadband=heading_control_config::HOLD_HEADING_DEADBAND_RAD,
      double gain=navigation_config::HEADING_KP,
      double maxYaw=heading_control_config::HOLD_HEADING_MAX_YAW_RADPS,double minYaw=0,
      double ki=navigation_config::HEADING_KI,double acceleration=heading_control_config::HOLD_YAW_ACCEL_RADPS2);
  std::string CheckFeedback(double previousRequest,double measuredYaw,double dt);
 private:
  double opposed_=0;
  double commandTime_=0;
  double holdRecheck_=0;
  int direction_=0;
  IntegralCorrection integral_;
};

struct NavigationInput {
  MotionInput motion;
  double forwardMMps=0,leftMMps=0;
  // Left IR, rear-left sonar, right IR, rear-right sonar (sensor-mount order).
  double rangeMM[4]={-1,-1,-1,-1},stamp[4]={-1,-1,-1,-1};
  bool valid[4]={false,false,false,false};
  bool driveOutputsZero=false; // producer must supply observed hardware state
  double stoppedSince=-1; // runtime-confirmed stop interval; no moving-acquired reference samples
  std::string healthIssue;
};
// A bounded speed alone can hide slow creep. Compare raw odometry to a fixed
// window anchor; cumulative position/yaw changes restart the entire quiet wait.
class StoppedPoseWindow {
 public:
  constexpr void Reset() { since_=lastTime_=-1; }
  static constexpr bool Within(const RobotPose& pose,const RobotPose& anchor) {
    const double dx=pose.x_MM-anchor.x_MM,dy=pose.y_MM-anchor.y_MM;
    return dx*dx+dy*dy<=navigation_config::STOP_POSE_POSITION_EPS_MM*navigation_config::STOP_POSE_POSITION_EPS_MM &&
        std::cos(pose.headingRad-anchor.headingRad)>=
            std::cos(navigation_config::STOP_POSE_HEADING_EPS_DEG*robot_geometry::PI/180);
  }
  constexpr bool Update(const RobotPose& pose,double now,bool stationary) {
    if (!stationary || !std::isfinite(now) || !std::isfinite(pose.x_MM) || !std::isfinite(pose.y_MM) ||
        !std::isfinite(pose.headingRad)) { Reset(); return false; }
    if (since_<0 || now<lastTime_ || !Within(pose,anchor_)) { anchor_=pose; since_=now; }
    lastTime_=now;
    return now-since_>=navigation_config::STOP_POSE_STABLE_S;
  }
 private:
  RobotPose anchor_={0,0,0};
  double since_=-1,lastTime_=-1;
};
struct PoseInitialization {
  // Numeric X/Y are WALL coordinates; -1 preserves that pose coordinate.
  double xMM=-1,yMM=-1,headingDeg=0;
  bool setHeading=false;
  bool useArea=false;
  RobotPose areaPose={0,0,0}; // approximate region, for choosing wall-facing rays only
  bool seedPosition=false; // explicit known placement, never an arrival reference
};
// Autonomous position I: no magnitude clamp. The vector controller decides
// whether integration is achievable; target crossing/arrival clear stored push.
class UnclampedPositionIntegral {
 public:
  constexpr void Reset() { errorSeconds_=previousError_=0; haveError_=false; }
  constexpr double Request(double error,double dt,bool integrate=true) {
    if (!std::isfinite(error) || !std::isfinite(dt) || dt<=0 ||
        dt>localization_config::AUTO_MAX_SAMPLE_GAP_S) { Reset(); return 0; }
    if (navigation_config::POSITION_KI==0 || std::fabs(error)<=navigation_config::POSITION_TOLERANCE_MM ||
        (haveError_ && error*previousError_<0)) errorSeconds_=0;
    previousError_=error; haveError_=true;
    if (integrate && navigation_config::POSITION_KI>0 &&
        std::fabs(error)>navigation_config::POSITION_TOLERANCE_MM) errorSeconds_+=error*dt;
    return navigation_config::POSITION_KP*error+navigation_config::POSITION_KI*errorSeconds_;
  }
  constexpr double ErrorSeconds() const { return errorSeconds_; }
 private:
  double errorSeconds_=0,previousError_=0;
  bool haveError_=false;
};
namespace navigation_detail {
constexpr ArenaPoint LimitSpeed(ArenaPoint request,double maximum,double minimum=0) {
  const double magnitude=std::hypot(request.x,request.y);
  if (magnitude<=wheel_drive_config::COMMAND_STOP_MMPS || maximum<=0) return {0,0};
  const double speed=std::min(maximum,std::max(minimum,magnitude));
  return {request.x*speed/magnitude,request.y*speed/magnitude};
}
constexpr ArenaPoint RampVelocity(ArenaPoint previous,ArenaPoint requested,double maximumChange) {
  const double dx=requested.x-previous.x,dy=requested.y-previous.y,change=std::hypot(dx,dy);
  const double fraction=change>0?std::min(1.0,std::max(0.0,maximumChange)/change):1;
  return {previous.x+fraction*dx,previous.y+fraction*dy};
}
// The same cap/ramp is used both to assess integration and to apply the result.
constexpr ArenaPoint PositionRamp(ArenaPoint request,ArenaPoint previous,double cap,double minimum,double dt,bool finalGoal) {
  const auto bounded=LimitSpeed(request,cap,minimum);
  const bool slowing=finalGoal && std::hypot(bounded.x,bounded.y)<std::hypot(previous.x,previous.y);
  const double acceleration=slowing?navigation_config::FINAL_DECEL_MMPS2:navigation_config::ACCEL_MMPS2;
  return RampVelocity(previous,bounded,acceleration*dt);
}
constexpr ArenaPoint PositionVelocityRequest(UnclampedPositionIntegral (&integrals)[2],ArenaPoint error,
    ArenaPoint previous,double cap,double minimum,double dt,bool finalGoal) {
  // Apply reversal/tolerance resets even when this sample cannot integrate.
  const ArenaPoint base={integrals[0].Request(error.x,dt,false),integrals[1].Request(error.y,dt,false)};
  auto nextX=integrals[0],nextY=integrals[1];
  ArenaPoint request={nextX.Request(error.x,dt),nextY.Request(error.y,dt)};
  const auto achievable=PositionRamp(request,previous,cap,minimum,dt,finalGoal);
  // Reject only I growth pushing farther beyond the actual cap/ramp. Changes
  // that release stored output remain allowed; no arbitrary I magnitude cap.
  if ((request.x-achievable.x)*(request.x-base.x)>1e-9) request.x=base.x;
  else integrals[0]=nextX;
  if ((request.y-achievable.y)*(request.y-base.y)>1e-9) request.y=base.y;
  else integrals[1]=nextY;
  return PositionRamp(request,previous,cap,minimum,dt,finalGoal);
}
constexpr double FinalSpeedLimit(double distance) {
  const double fraction=std::max(0.0,std::min(1.0,
      (distance-navigation_config::POSITION_TOLERANCE_MM)/
      (navigation_config::FINAL_SLOWDOWN_DISTANCE_MM-navigation_config::POSITION_TOLERANCE_MM)));
  const double smooth=fraction*fraction*(3-2*fraction);
  return navigation_config::FINAL_SPEED_MMPS+
      (navigation_config::SPEED_MMPS-navigation_config::FINAL_SPEED_MMPS)*smooth;
}
// Bound the shortcut by its swept rectangle at the current heading. Rotation
// and live range checks remain in LimitClearance. A veto restores direct tracking.
constexpr bool BlendClear(RobotPose pose,RobotPose aim) {
  using namespace arena_config;
  const double margin=robot_bounds_config::CLEARANCE_MM;
  const double west=std::min(pose.x_MM,aim.x_MM)-FootprintSupport(pose.headingRad,-1,0)-margin;
  const double east=std::max(pose.x_MM,aim.x_MM)+FootprintSupport(pose.headingRad,1,0)+margin;
  const double south=std::min(pose.y_MM,aim.y_MM)-FootprintSupport(pose.headingRad,0,-1)-margin;
  const double north=std::max(pose.y_MM,aim.y_MM)+FootprintSupport(pose.headingRad,0,1)+margin;
  if (west<0 || east>localization_config::ARENA_WIDTH_MM || south<DELIVERY_BAND_TOP_MM ||
      north>localization_config::ARENA_HEIGHT_MM) return false;
  if (east>DIVIDER_MIN_X_MM && west<DIVIDER_MAX_X_MM && south<DIVIDER_TOP_MM) return false;
  if (east>STORAGE_MIN_X_MM && west<STORAGE_MAX_X_MM && north>HORIZONTAL_WALL_NORTH_Y_MM) return false;
  return east<=HORIZONTAL_WALL_MIN_X_MM || west>=HORIZONTAL_WALL_MAX_X_MM ||
         north<=HORIZONTAL_WALL_SOUTH_Y_MM || south>=HORIZONTAL_WALL_NORTH_Y_MM;
}

// A virtual steering point never replaces the actual guide for arrival checks.
struct GuideBlend {
  ArenaPoint offset;
  double speedCap;
};
constexpr GuideBlend BlendGuide(ArenaPoint incoming,ArenaPoint outgoing,double distance,
                                double lookahead=navigation_config::WAYPOINT_BLEND_MM) {
  using namespace navigation_config;
  const GuideBlend direct{{0,0},SPEED_MMPS};
  const double a=std::hypot(incoming.x,incoming.y),b=std::hypot(outgoing.x,outgoing.y);
  const double tolerance=INTERMEDIATE_POSITION_TOLERANCE_MM;
  const double start=std::min(lookahead,0.5*std::min(a,b));
  const double lead=std::min(WAYPOINT_LEAD_MM,0.8*tolerance);
  if (start<=tolerance || lead<=0) return direct;

  const double cosine=std::max(-1.0,std::min(1.0,
      (incoming.x*outgoing.x+incoming.y*outgoing.y)/(a*b)));
  // Near reversals must reach the guide before changing direction.
  if (cosine < -0.70710678) return direct;
  const double t=std::max(0.0,std::min(1.0,(start-distance)/(start-tolerance)));
  const double shift=lead*t*t*(3-2*t);
  double cap=SPEED_MMPS;
  if (cosine<0.9999) {
    // A tangent arc with radius R misses the vertex by R*(sec(turn/2)-1).
    // Use that radius to budget corner speed and allow deceleration on entry.
    const double c=std::sqrt((1+cosine)/2),tanHalf=std::sqrt((1-cosine)/(1+cosine));
    const double radius=std::min(lead*c/(1-c),start/tanHalf);
    const double approach=std::max(0.0,distance-radius*tanHalf);
    const double cornerSquared=std::max(MIN_PASS_SPEED_MMPS*MIN_PASS_SPEED_MMPS,ACCEL_MMPS2*radius);
    cap=std::min(cap,std::sqrt(cornerSquared+2*ACCEL_MMPS2*approach));
  }
  return {{shift*outgoing.x/b,shift*outgoing.y/b},cap};
}

// Powered deceleration only. Neutral is commanded at the actual goal tolerance.
constexpr double BrakingLimit(double distance,double minimum) {
  using namespace navigation_config;
  const double available=std::max(0.0,distance-POSITION_TOLERANCE_MM);
  const double braking=std::sqrt(minimum*minimum+2*FINAL_DECEL_MMPS2*available);
  return std::min(SPEED_MMPS,std::max(minimum,std::min(FinalSpeedLimit(distance),braking)));
}
}
// Editable pose route with optional range-based XY odometry support.
class GoalNavigationRoutine {
 public:
  enum class State { Unreferenced, Reference, ReferenceReady, Ready, Driving,
    AligningHeading, SettlingHeading, Stopping, CapturingReference, CorrectionReady, Complete, Aborted, Fault };
  void Enter();
  bool InitializePose(const PoseInitialization& settings);
  bool StartGoal(RobotPose goal,const NavigationInput& in,const std::vector<RobotPose>& intermediates={},
      double wallXMM=-1,double wallYMM=-1,bool requireSettledHeading=false,
      const std::vector<double>& guideHeadingTolerancesRad={},bool refineRearHeading=false);
  bool StartHeadingAlignment(double headingRad,const NavigationInput& in,
      double maxYaw=navigation_config::MAX_YAW_RATE_RADPS,
      double acceleration=heading_control_config::HOLD_YAW_ACCEL_RADPS2);
  bool BeginStoppedReference(const NavigationInput& in,double wallXMM,double wallYMM);
  bool NeedsPositionCorrection() const { return state_==State::CorrectionReady; }
  void ConfirmPositionCorrection(); // called only after localization committed XY and optional yaw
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
      state_==State::Driving || state_==State::AligningHeading || state_==State::SettlingHeading ||
      state_==State::Stopping || state_==State::CapturingReference || NeedsPositionCorrection(); }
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
  double HeadingCorrectionRad() const { return headingCorrectionRad_; }
  const std::string& SonarHeadingStatus() const { return sonarHeadingStatus_; }
  const RobotPose& ControlPose() const { return controlPose_; }
  double Forward() const { return forward_; }
  double Left() const { return left_; }
  double Yaw() const { return yaw_; }
  double RemainingMM() const { return remaining_; }
  unsigned IntermediateCount() const { return route_.empty()?0:route_.size()-1; }
  unsigned LegIndex() const { return leg_; }
 private:
  void Stop() { forward_=left_=yaw_=0; }
  void ResetIntegrals() { xyIntegral_[0].Reset(); xyIntegral_[1].Reset(); heading_.ResetIntegral(); }
  void UpdateInitialReference(const NavigationInput& in);
  void UpdateHeading(NavigationInput& in,double previousYaw);
  void UpdateStoppedReference(const NavigationInput& in);
  void BeginHeadingCheck();
  void DriveRoute(const NavigationInput& in,double previousYaw);
  void AdvanceRoute(const NavigationInput& in);
  void CorrectFromWalls(NavigationInput& in,bool assist=true);
  void ClearRangeWindow();
  bool CollectStoppedRanges(const NavigationInput& in,double wallXMM,double wallYMM);
  bool PendingStoppedRanges(const NavigationInput& in,double wallXMM,double wallYMM) const;
  ArenaPoint ReferenceStopped(const NavigationInput& in,double wallXMM,double wallYMM,double since);
  struct WallEvidence { double stamp=-1, confidence=0; };
  bool StableWallBias(const NavigationInput& in,int axis,double& value,double wall=-1,double since=-1,
                      double headingDelta=0,WallEvidence* evidence=nullptr) const;
  void ReferenceRearHeading(const NavigationInput& in,double wallXMM,double wallYMM,double since);
  void LimitClearance(const NavigationInput& in);
  RobotPose SamplePose(double stamp) const;
  State state_=State::Unreferenced;
  bool referenced_=false;
  RobotPose goal_{0,0,0},requestedPose_{0,0,0},controlPose_{0,0,0};
  double remaining_=0,captureSince_=-1;
  StoppedPoseWindow stoppedPose_;
  unsigned correctedAxes_=0;
  double forward_=0,left_=0,yaw_=0;
  std::vector<RobotPose> route_;
  std::vector<double> guideHeadingTolerancesRad_;
  unsigned leg_=0;
  ArenaPoint legStart_={0,0};
  bool carryHeading_=false;
  bool transitHeadingActive_=false;
  bool finalToleranceActive_=false;
  bool requireSettledHeading_=false,alignmentOnly_=false;
  bool refineRearHeading_=false,rearHeadingReliable_=false;
  double rearWallHeadingRad_=0;
  unsigned rearHeadingRefinements_=0;
  double alignmentMaxYaw_=navigation_config::MAX_YAW_RATE_RADPS;
  double alignmentYawAccel_=heading_control_config::HOLD_YAW_ACCEL_RADPS2;
  double transitHeadingTarget_=0;
  double carriedHeading_=0,worldVX_=0,worldVY_=0;
  struct PoseSample { double time; RobotPose pose; };
  std::vector<PoseSample> history_;
  struct RangeWindow {
    double offset[3]={},range[3]={},stamp[3]={},wall[3]={};
    int axis[3]={-1,-1,-1};
    unsigned count=0,next=0;
  };
  RangeWindow ranges_[4];
  struct WallTrack { double stamp=-1, travel=0, turn=0; };
  WallTrack wallTrack_[2];
  double consumedStamp_[4]={-1,-1,-1,-1};
  double rangeOffset_[2]={0,0},goalWall_[2]={-1,-1};
  ArenaPoint positionCorrection_={0,0};
  double headingCorrectionRad_=0;
  std::string sonarHeadingStatus_="Waiting for a stopped wall reference";
  bool initialRequested_[2]={false,false};
  double initialWall_[2]={0,0},initialHeading_=0,initialReferenceSince_=-1;
  bool initialHeadingPending_=false,poseResetPending_=false,initialUseArea_=false,initialSeedPosition_=false;
  RobotPose initialArea_={0,0,0};
  HeadingMotionControl heading_;
  UnclampedPositionIntegral xyIntegral_[2];
  std::string status_="Enable Autonomous, then Run to initialize and follow the route";
  std::string initializationStatus_="Run initializes from the configured starting placement";
  std::string wallStatus_="Encoders + gyro; ranges support XY when usable";
};


// Seek in the configured direction until a fresh four-channel tape detection.
class TapeSearchController {
 public:
  enum class State { Idle, Approaching, Complete, Aborted, Fault };
  void Start(const RobotPose& pose,double now,double initialLeftDirection=-1);
  void Update(const MotionInput& motion,const LineReading& line,bool valid,double stamp);
  void Abort();
  State GetState() const { return state_; }
  bool Running() const { return state_==State::Approaching; }
  bool Found() const { return state_==State::Complete; }
  bool Fault() const { return state_==State::Fault; }
  double Left() const { return left_; }
  double Yaw() const { return yaw_; }
  const std::string& Status() const { return status_; }
  static constexpr bool AboveThreshold(const double (&volts)[4],double minimum,bool valid) {
    if (!valid) return false;
    for (int i=0;i<4;++i) {
      if (!std::isfinite(volts[i]) || volts[i]<0 || volts[i]>cobra_config::COBRA_REFERENCE_V+0.05 ||
          volts[i]<minimum) return false;
    }
    return true;
  }
  static constexpr bool Centered(const double (&volts)[4],bool valid) {
    return AboveThreshold(volts,position_driver_config::CENTER_DETECT_MIN_V,valid);
  }
  static constexpr bool SeesTape(const double (&volts)[4],bool valid) {
    if (!AboveThreshold(volts,0,valid)) return false;
    for (double value:volts) if (value>=position_driver_config::CENTER_DETECT_MIN_V) return true;
    return false;
  }
  static constexpr double LateralBalance(const double (&volts)[4]) {
    double levels[4]={};
    for (int i=0;i<4;++i) levels[i]=std::max(0.0,std::min(1.0,
        (volts[i]-cobra_config::COBRA_FLOOR_V[i])/(cobra_config::COBRA_TAPE_V[i]-cobra_config::COBRA_FLOOR_V[i])));
    return (levels[0]+levels[1]-levels[2]-levels[3])/2;
  }
 private:
  void Fail(const std::string& reason);
  RobotPose startPose_{0,0,0};
  HeadingMotionControl heading_;
  State state_=State::Idle;
  double started_=0,activeTime_=0,left_=0,yaw_=0;
  double UpdateSeekRamp(const LineReading& line,double oldLeft,double dt);
  double translationRamp_=0; // 0..1: shared floor to configured tape headroom
  double seekDirection_=-1; // body +left; initial search is robot-right
  bool tapeSeen_=false;
  std::string status_="Not started";
};

// Short robot-relative retreat: encoder distance + low PWM, no heading correction.
// No lateral position controller, moving wall bias or endpoint chasing.
class BackwardRetreatController {
 public:
  enum class State { Idle, Moving, Settling, Complete, Aborted, Fault };
  bool Start(const RobotPose& pose,double now);
  void Update(const MotionInput& motion,bool stationary);
  void Abort();
  bool Running() const { return state_==State::Moving || state_==State::Settling; }
  bool Complete() const { return state_==State::Complete; }
  bool Fault() const { return state_==State::Fault; }
  double Forward() const { return forward_; }
  double TravelMM() const { return travel_; }
  const std::string& Status() const { return status_; }
 private:
  void Fail(const std::string& reason);
  RobotPose startPose_={0,0,0};
  StoppedPoseWindow stoppedPose_;
  State state_=State::Idle;
  double started_=0,rampTime_=0,travel_=0,forward_=0;
  std::string status_="Retreat not started";
};
