#include "Autonomous.h"
#include <cmath>
#include <algorithm>


namespace {
bool Fresh(double now,double stamp,double stale) {
  return std::isfinite(stamp) && stamp>=0 && now>=stamp && now-stamp<=stale;
}
std::string MotionIssue(const NavigationInput& in) {
  const auto& m=in.motion;
  if (!std::isfinite(m.now) || !std::isfinite(m.dt) || m.dt<=0) return "Invalid control clock/interval";
  if (m.dt>localization_config::AUTO_MAX_SAMPLE_GAP_S) return "Control loop gap "+std::to_string(static_cast<int>(m.dt*1000))+
      " ms exceeds "+std::to_string(static_cast<int>(localization_config::AUTO_MAX_SAMPLE_GAP_S*1000))+" ms";
  if (!m.healthy) return in.healthIssue.empty()?"Odometry/IMU health check failed":in.healthIssue;
  if (!robot_geometry::Finite(m.pose)) return "Odometry pose is not finite";
  if (!std::isfinite(m.yawRateRadps)) return "IMU yaw-rate sample is not finite";
  if (!std::isfinite(in.forwardMMps) || !std::isfinite(in.leftMMps)) return "Odometry velocity is not finite";
  return {};
}
bool HealthyMotion(const NavigationInput& in) { return MotionIssue(in).empty(); }
bool UsableRange(const NavigationInput& in,int sensor) {
  const bool ir=sensor==0 || sensor==2;
  const double range=in.rangeMM[sensor];
  return in.valid[sensor] && Fresh(in.motion.now,in.stamp[sensor],ir?localization_config::SENSOR_STALE_S:
      localization_config::SONAR_READING_STALE_S) && std::isfinite(range) &&
      range>=(ir?localization_config::IR_MIN_RANGE_MM:localization_config::SONAR_MIN_RANGE_MM) &&
      range<=(ir?localization_config::IR_MAX_RANGE_MM:localization_config::SONAR_MAX_RANGE_MM);
}
struct RangeRay { double origin[2],direction[2]; };
RangeRay SensorRay(const RobotPose& pose,int sensor) {
  const auto mount=localization_config::RANGE_SENSOR_MOUNTS[sensor];
  const double angle=robot_geometry::ArenaAngle(pose.headingRad),co=std::cos(angle),si=std::sin(angle);
  const double beam=angle+robot_geometry::Radians(mount.beamAngleDeg);
  return {{pose.x_MM+co*mount.mountX_MM-si*mount.mountY_MM,pose.y_MM+si*mount.mountX_MM+co*mount.mountY_MM},
      {std::cos(beam),std::sin(beam)}};
}
}
void GoalNavigationRoutine::Enter() { *this=GoalNavigationRoutine{}; }
void GoalNavigationRoutine::Abort() { Stop(); poseResetPending_=false; state_=State::Aborted; status_="Stopped"; }
void GoalNavigationRoutine::Fail(const std::string& message) { Stop(); poseResetPending_=false; state_=State::Fault; status_=message; }
bool GoalNavigationRoutine::InitializePose(const PoseInitialization& settings) {
  if (IsRunning() && state_!=State::Reference && state_!=State::ReferenceReady) return false;
  Stop(); positionCorrection_={0,0}; referenced_=false; state_=State::Unreferenced;
  poseResetPending_=false; initialHeadingPending_=false;
  const auto reject=[this](const std::string& message) { status_=initializationStatus_=message; return false; };
  const double wall[2]={settings.xMM,settings.yMM};
  for (int i=0;i<2;++i) {
    const double limit=i==0?localization_config::ARENA_WIDTH_MM:localization_config::ARENA_HEIGHT_MM;
    if (!std::isfinite(wall[i]) || (wall[i]<0 && wall[i]!=-1) || wall[i]>limit)
      return reject("Wall coordinate must be -1 (keep) or inside arena");
    initialRequested_[i]=wall[i]>=0; initialWall_[i]=wall[i];
  }
  if (settings.setHeading && (!std::isfinite(settings.headingDeg) || settings.headingDeg<-180 || settings.headingDeg>180))
    return reject("Initial heading must be finite and between -180 and 180 degrees");
  initialHeadingPending_=settings.setHeading;
  initialHeading_=robot_geometry::Wrap(robot_geometry::Radians(settings.headingDeg));
  initialUseArea_=settings.useArea; initialArea_=settings.areaPose;
  initialSeedPosition_=settings.seedPosition;
  if (initialSeedPosition_ && !initialUseArea_) return reject("Known placement needs its configured pose");
  if (initialUseArea_ && !robot_geometry::Finite(initialArea_)) return reject("Starting area is not finite");
  for (auto& wallReference:walls_) wallReference=WallReference{};
  for (auto& offset:rangeOffset_) offset=0;
  history_.clear(); heading_.Reset(); state_=State::Reference;
  status_=initializationStatus_="Applying heading and selected wall references";
  return true;
}
void GoalNavigationRoutine::ConfirmReference() {
  if (!NeedsPoseReset()) return;
  controlPose_=requestedPose_; poseResetPending_=false; initialHeadingPending_=false;
  if (state_!=State::ReferenceReady) return;
  referenced_=true; state_=State::Ready; status_="Ready: "+initializationStatus_;
}
bool GoalNavigationRoutine::StartGoal(RobotPose goal,const NavigationInput& in,const std::vector<RobotPose>& intermediates) {
  if (IsRunning()) return false;
  if (!referenced_) { status_="Initialize pose first"; return false; }
  if (!HealthyMotion(in)) { status_="Cannot start: "+MotionIssue(in); return false; }
  if (!robot_geometry::Finite(goal) || goal.x_MM<0 || goal.y_MM<0 ||
      goal.x_MM>localization_config::ARENA_WIDTH_MM || goal.y_MM>localization_config::ARENA_HEIGHT_MM) {
    status_="Goal must be inside the arena with finite coordinates"; return false;
  }
  if (intermediates.size()>navigation_config::MAX_INTERMEDIATE_POINTS) {
    status_="Too many route guides"; return false;
  }
  for (const auto& point:intermediates) {
    if (!robot_geometry::Finite(point) || point.x_MM<0 || point.y_MM<0 ||
        point.x_MM>localization_config::ARENA_WIDTH_MM || point.y_MM>localization_config::ARENA_HEIGHT_MM) {
      status_="Route guides must be finite and inside the arena"; return false;
    }
  }
  std::vector<RobotPose> route=intermediates;
  goal.headingRad=robot_geometry::Wrap(goal.headingRad);
  // Consecutive goals retain a valid driving offset if that axis could not
  // receive a stationary global update at the preceding goal.
  const bool continuing=state_==State::Complete;
  if (!continuing) for (auto& offset:rangeOffset_) offset=0;
  const RobotPose start={in.motion.pose.x_MM+rangeOffset_[0],in.motion.pose.y_MM+rangeOffset_[1],in.motion.pose.headingRad};
  route.push_back(goal); route_=std::move(route); leg_=0; worldVX_=worldVY_=0;
  legStart_={start.x_MM,start.y_MM}; carryHeading_=transitHeadingActive_=false;
  finalToleranceActive_=false;
  transitHeadingTarget_=in.motion.pose.headingRad;
  goal_=goal; goal_.headingRad=robot_geometry::Wrap(goal_.headingRad);
  settled_=-1;
  remaining_=0; auto previous=start;
  for (auto p:route_) { remaining_+=std::hypot(p.x_MM-previous.x_MM,p.y_MM-previous.y_MM); previous=p; }
  heading_.Reset(); Stop(); state_=State::Driving;
  history_.clear(); positionCorrection_={0,0};
  controlPose_=start;
  for (int axis=0;axis<2;++axis) { rangeTarget_[axis]=0; rangeStamp_[axis]=-1; rangeSources_[axis]=0; }
  for (auto& stamp:consumedStamp_) stamp=-1;
  for (auto& time:wallTime_) time=-1;
  status_=route_.size()==1?"Direct goal: concurrent XY + yaw":"Manual pose route started";
  return true;
}
void GoalNavigationRoutine::AdvanceRoute(const NavigationInput& in) {
  const auto& m=in.motion; const ArenaPoint center={m.pose.x_MM,m.pose.y_MM};
  if (carryHeading_ && std::fabs(robot_geometry::Wrap(carriedHeading_-m.pose.headingRad))<=navigation_config::INTERMEDIATE_HEADING_TOLERANCE_RAD)
    carryHeading_=false;
  while (leg_+1<route_.size()) {
    const auto p=route_[leg_];
    const double dx=p.x_MM-legStart_.x,dy=p.y_MM-legStart_.y,length=std::hypot(dx,dy);
    const bool inPlace=length<navigation_config::MIN_SEGMENT_MM;
    const double radius=navigation_config::INTERMEDIATE_POSITION_TOLERANCE_MM;
    const double distance=std::hypot(p.x_MM-center.x,p.y_MM-center.y);
    const bool crossed=!inPlace && (center.x-p.x_MM)*dx+(center.y-p.y_MM)*dy>=0 &&
        std::fabs((center.x-p.x_MM)*dy-(center.y-p.y_MM)*dx)/length<=radius;
    if (distance>radius && !crossed) break;
    const double headingError=std::fabs(robot_geometry::Wrap(p.headingRad-m.pose.headingRad));
    if (inPlace && headingError>navigation_config::INTERMEDIATE_HEADING_TOLERANCE_RAD) break;
    if (!carryHeading_ && headingError>navigation_config::INTERMEDIATE_HEADING_TOLERANCE_RAD) {
      carryHeading_=true; carriedHeading_=p.headingRad;
    }
    legStart_={p.x_MM,p.y_MM}; ++leg_;
  }
}
void GoalNavigationRoutine::DriveRoute(const NavigationInput& in,double previousYaw) {
  const auto& m=in.motion; const ArenaPoint center={m.pose.x_MM,m.pose.y_MM};
  AdvanceRoute(in);
  remaining_=std::hypot(route_[leg_].x_MM-center.x,route_[leg_].y_MM-center.y);
  for (unsigned i=leg_+1;i<route_.size();++i)
    remaining_+=std::hypot(route_[i].x_MM-route_[i-1].x_MM,route_[i].y_MM-route_[i-1].y_MM);
  const double angle=robot_geometry::ArenaAngle(m.pose.headingRad),co=std::cos(angle),si=std::sin(angle);
  const bool intermediate=leg_+1<route_.size();
  // Begin the final commanded orientation on the final LEG, not after XY stops.
  const double target=intermediate?(carryHeading_?carriedHeading_:route_[leg_].headingRad):goal_.headingRad;
  const double headingError=robot_geometry::Wrap(target-m.pose.headingRad);
  const bool inPlace=intermediate && std::hypot(route_[leg_].x_MM-legStart_.x,route_[leg_].y_MM-legStart_.y)<navigation_config::MIN_SEGMENT_MM;
  if (!intermediate && remaining_<=navigation_config::FINAL_APPROACH_DISTANCE_MM) finalToleranceActive_=true;
  const bool finalTolerance=finalToleranceActive_;
  const double release=inPlace?navigation_config::INTERMEDIATE_HEADING_TOLERANCE_RAD:
      (finalTolerance?heading_control_config::HEADING_TOLERANCE_RAD:navigation_config::TRANSIT_HEADING_RELEASE_RAD);
  const double start=inPlace || finalTolerance?release:navigation_config::TRANSIT_HEADING_START_RAD;
  if (target!=transitHeadingTarget_) { transitHeadingTarget_=target; transitHeadingActive_=false; }
  if (!transitHeadingActive_ && std::fabs(headingError)>start) transitHeadingActive_=true;
  if (std::fabs(headingError)<=release) transitHeadingActive_=false;
  yaw_=transitHeadingActive_?heading_.Request(headingError,previousYaw,m.yawRateRadps,m.dt,
      release,navigation_config::TRANSIT_HEADING_KP,navigation_config::MAX_YAW_RATE_RADPS,navigation_config::MIN_YAW_RATE_RADPS):0;
  if (std::fabs(yaw_)<=wheel_drive_config::COMMAND_STOP_RADPS) transitHeadingActive_=false;
  if (!intermediate) {
    const double dx=goal_.x_MM-center.x,dy=goal_.y_MM-center.y;
    const double distance=std::hypot(dx,dy);
    // Same speed cap/acceleration as transit. This continuous stopping envelope
    // is physical end-point braking, not a reduced-speed goal mode or pulse task.
    const double available=std::max(0.0,distance-navigation_config::POSITION_TOLERANCE_MM);
    const double response=navigation_config::ACCEL_MMPS2*navigation_config::FINAL_BRAKE_RESPONSE_S;
    const double speed=std::min(navigation_config::SPEED_MMPS,
        std::sqrt(response*response+2*navigation_config::ACCEL_MMPS2*available)-response);
    const double wantedX=distance>0?dx*speed/distance:0,wantedY=distance>0?dy*speed/distance:0;
    const double change=std::hypot(wantedX-worldVX_,wantedY-worldVY_);
    const double gain=change>0?std::min(1.0,navigation_config::ACCEL_MMPS2*m.dt/change):1;
    worldVX_+=gain*(wantedX-worldVX_); worldVY_+=gain*(wantedY-worldVY_);
    forward_=co*worldVX_+si*worldVY_; left_=-si*worldVX_+co*worldVY_;
    status_="Final leg: continuous XY + yaw";
    return;
  }
  const auto p=route_[leg_]; const double distance=std::hypot(p.x_MM-center.x,p.y_MM-center.y);
  if (distance<=navigation_config::INTERMEDIATE_POSITION_TOLERANCE_MM) {
    worldVX_=worldVY_=0; status_="In-place turn "+std::to_string(leg_+1); return;
  }
  ArenaPoint carrot={p.x_MM,p.y_MM};
  const auto next=route_[leg_+1]; const double ox=next.x_MM-p.x_MM,oy=next.y_MM-p.y_MM,outgoing=std::hypot(ox,oy);
  const double cap=navigation_config::SPEED_MMPS;
  double cornerSpeed=navigation_config::MIN_PASS_SPEED_MMPS;
  if (outgoing>navigation_config::MIN_SEGMENT_MM) {
    const double ix=p.x_MM-legStart_.x,iy=p.y_MM-legStart_.y,incoming=std::hypot(ix,iy);
    const double cosine=incoming>navigation_config::MIN_SEGMENT_MM?std::max(-1.0,std::min(1.0,(ix*ox+iy*oy)/(incoming*outgoing))):1;
    cornerSpeed=std::max(cornerSpeed,cap*std::sqrt((1+cosine)/2));
    const double blend=std::min(std::min(navigation_config::CORNER_BLEND_MM,navigation_config::INTERMEDIATE_POSITION_TOLERANCE_MM),std::min(outgoing/2,
        std::max(0.0,navigation_config::LOOKAHEAD_MM-distance)));
    carrot={p.x_MM+ox*blend/outgoing,p.y_MM+oy*blend/outgoing};
  }
  double speed=std::min(cap,std::sqrt(cornerSpeed*cornerSpeed+2*navigation_config::ACCEL_MMPS2*
      std::max(0.0,distance-navigation_config::LOOKAHEAD_MM)));
  if (std::hypot(carrot.x-center.x,carrot.y-center.y)<navigation_config::MIN_SEGMENT_MM) carrot={p.x_MM,p.y_MM};
  const double carrotDistance=std::hypot(carrot.x-center.x,carrot.y-center.y);
  const double wantedX=(carrot.x-center.x)*speed/carrotDistance,wantedY=(carrot.y-center.y)*speed/carrotDistance;
  const double change=std::hypot(wantedX-worldVX_,wantedY-worldVY_);
  const double gain=change>0?std::min(1.0,navigation_config::ACCEL_MMPS2*m.dt/change):1;
  worldVX_+=gain*(wantedX-worldVX_); worldVY_+=gain*(wantedY-worldVY_);
  forward_=co*worldVX_+si*worldVY_; left_=-si*worldVX_+co*worldVY_;
  status_="Intermediate "+std::to_string(leg_+1)+"/"+std::to_string(IntermediateCount())+"; XY and heading";
}
RobotPose GoalNavigationRoutine::SamplePose(double stamp) const {
  for (unsigned i=1;i<history_.size();++i) if (stamp<=history_[i].time) {
    const auto& a=history_[i-1]; const auto& b=history_[i];
    const double fraction=(stamp-a.time)/(b.time-a.time);
    return {a.pose.x_MM+fraction*(b.pose.x_MM-a.pose.x_MM),a.pose.y_MM+fraction*(b.pose.y_MM-a.pose.y_MM),
        robot_geometry::Wrap(a.pose.headingRad+fraction*robot_geometry::Wrap(b.pose.headingRad-a.pose.headingRad))};
  }
  return history_.back().pose;
}
void GoalNavigationRoutine::CorrectFromWalls(NavigationInput& in) {
  const auto& m=in.motion;
  if (!history_.empty() && m.now<history_.back().time) history_.clear();
  if (!history_.empty() && m.now==history_.back().time) history_.back().pose=m.pose;
  else history_.push_back({m.now,m.pose});
  while (history_.size()>1 && history_[1].time<m.now-navigation_config::WALL_HISTORY_S) history_.erase(history_.begin());
  double sums[2]={},weights[2]={},stamp[2]={m.now,m.now};
  unsigned sources[2]={};
  for (int sensor=0;sensor<4;++sensor) {
    if (!UsableRange(in,sensor) || in.stamp[sensor]<=consumedStamp_[sensor]) continue;
    consumedStamp_[sensor]=in.stamp[sensor];
    if (in.stamp[sensor]<history_.front().time) continue;
    const auto sample=SamplePose(in.stamp[sensor]);
    const auto ray=SensorRay(sample,sensor);
    // Beams rotate with the chassis: use heading at acquisition, not a fixed
    // world-facing direction. The nearest known forward plane is the reference.
    int axis=-1; double predicted=1e9;
    const auto consider=[&](int a,double coordinate) {
      if (a<0 || std::fabs(ray.direction[a])<=1e-6) return;
      const double distance=(coordinate-ray.origin[a])/ray.direction[a];
      if (distance>0 && distance<predicted) { predicted=distance; axis=a; }
    };
    for (const auto& wall:walls_) {
      const bool horizontalFace=wall.axis==1 && arena_config::HORIZONTAL_WALL_REFERENCE_ENABLED &&
          (wall.coordinate==arena_config::HORIZONTAL_WALL_SOUTH_Y_MM || wall.coordinate==arena_config::HORIZONTAL_WALL_NORTH_Y_MM);
      if (!horizontalFace) consider(wall.axis,wall.coordinate); // known finite faces are checked below
    }
    consider(0,0); consider(0,localization_config::ARENA_WIDTH_MM);
    consider(1,0); consider(1,localization_config::ARENA_HEIGHT_MM);
    if (arena_config::HORIZONTAL_WALL_REFERENCE_ENABLED) {
      // A finite wall, not an infinite Y plane: a beam alongside its ends
      // must still reference the outer wall, with mount/heading at acquisition.
      for (const double face:{arena_config::HORIZONTAL_WALL_SOUTH_Y_MM,arena_config::HORIZONTAL_WALL_NORTH_Y_MM}) {
        if (std::fabs(ray.direction[1])<=1e-6) continue;
        const double distance=(face-ray.origin[1])/ray.direction[1];
        const double hitX=ray.origin[0]+distance*ray.direction[0];
        if (hitX>=arena_config::HORIZONTAL_WALL_MIN_X_MM && hitX<=arena_config::HORIZONTAL_WALL_MAX_X_MM)
          consider(1,face);
      }
    }
    if (axis<0 || std::fabs(predicted-in.rangeMM[sensor])>navigation_config::WALL_MAX_INNOVATION_MM) continue;
    const double weight=ray.direction[axis]*ray.direction[axis];
    sums[axis]+=weight*(predicted-in.rangeMM[sensor])*ray.direction[axis]; weights[axis]+=weight;
    stamp[axis]=std::min(stamp[axis],in.stamp[sensor]);
    sources[axis]|=1u<<sensor;
  }
  for (int axis=0;axis<2;++axis) if (weights[axis]>0) {
    wallTime_[axis]=m.now; rangeStamp_[axis]=stamp[axis]; rangeTarget_[axis]=sums[axis]/weights[axis]; rangeSources_[axis]=sources[axis];
    rangeOffset_[axis]+=std::max(-navigation_config::WALL_MAX_STEP_MM,std::min(navigation_config::WALL_MAX_STEP_MM,
        navigation_config::WALL_BLEND*(rangeTarget_[axis]-rangeOffset_[axis])));
  }
  // Guide driving with the range/encoder difference. Global encoder odometry
  // and its acquisition history stay untouched while the chassis moves.
  in.motion.pose.x_MM+=rangeOffset_[0]; in.motion.pose.y_MM+=rangeOffset_[1];
  const bool x=Fresh(m.now,wallTime_[0],localization_config::SONAR_READING_STALE_S);
  const bool y=Fresh(m.now,wallTime_[1],localization_config::SONAR_READING_STALE_S);
  wallStatus_=std::string("Wall support: X ")+(x?"active":"unavailable")+", Y "+(y?"active":"unavailable")+
      "; other motion uses encoder + gyro";
}
bool GoalNavigationRoutine::StationaryForReference(const NavigationInput& in) {
  return std::isfinite(in.stoppedSince) && in.stoppedSince>=0 && in.stoppedSince<=in.motion.now &&
      StationaryForReference(in.driveOutputsZero,in.forwardMMps,in.leftMMps,in.motion.yawRateRadps);
}
RobotPose GoalNavigationRoutine::ObserveDrivingPose(const NavigationInput& input) {
  NavigationInput in=input;
  positionCorrection_={0,0};
  if (HealthyMotion(in)) { CorrectFromWalls(in); controlPose_=in.motion.pose; }
  return controlPose_;
}
void GoalNavigationRoutine::Update(const NavigationInput& input) {
  NavigationInput in=input;
  positionCorrection_={0,0};
  const auto& m=in.motion; const double previousYaw=yaw_; Stop();
  if (m.stopRequested) { Abort(); return; }
  if (!IsRunning()) return;
  if (state_==State::Reference) {
    if (!HealthyMotion(in)) { status_=initializationStatus_="Reference waiting: "+MotionIssue(in); return; }
    if (!StationaryForReference(in)) {
      poseResetPending_=false;
      status_=initializationStatus_="Reference pending: waiting for chassis to stop"; return;
    }
    requestedPose_=m.pose;
    if (initialSeedPosition_) {
      if (initialRequested_[0]) requestedPose_.x_MM=initialArea_.x_MM;
      if (initialRequested_[1]) requestedPose_.y_MM=initialArea_.y_MM;
    }
    if (initialHeadingPending_) requestedPose_.headingRad=initialHeading_;
    poseResetPending_=initialHeadingPending_;
    const double h=requestedPose_.headingRad;
    const RobotPose seed=initialUseArea_?initialArea_:m.pose;
    const double seedCoordinate[2]={seed.x_MM,seed.y_MM};
    unsigned used=0;
    initializationStatus_.clear();
    static const char* names[4]={"left IR","rear sonar","right IR","front sonar"};
    for (int axis=0;axis<2;++axis) {
      int chosen=-1,facing=-1; double strongest=0,bestDirection=0,estimate=0;
      bool inconsistent=false;
      const double side=initialWall_[axis]>=seedCoordinate[axis]?1:-1;
      if (initialRequested_[axis]) for (int sensor=0;sensor<4;++sensor) {
        const auto ray=SensorRay({0,0,h},sensor);
        const double component=side*ray.direction[axis];
        if (component<navigation_config::REFERENCE_MIN_COMPONENT) continue;
        if (component>bestDirection) { facing=sensor; bestDirection=component; }
        if ((used&(1u<<sensor)) || !UsableRange(in,sensor) || in.stamp[sensor]<in.stoppedSince || component<=strongest) continue;
        const double value=initialWall_[axis]-ray.origin[axis]-in.rangeMM[sensor]*ray.direction[axis];
        const double limit=axis==0?localization_config::ARENA_WIDTH_MM:localization_config::ARENA_HEIGHT_MM;
        if (!std::isfinite(value) || value<0 || value>limit) continue;
        // A plausible voltage/echo alone does not identify the intended wall.
        // At a declared placement, reject divider/object returns far from it.
        if (initialSeedPosition_ && std::fabs(value-seedCoordinate[axis])>navigation_config::WALL_MAX_INNOVATION_MM) {
          inconsistent=true; continue;
        }
        strongest=component; chosen=sensor; estimate=value;
      }
      if (chosen>=0) {
        used|=1u<<chosen; walls_[chosen]={axis,initialWall_[axis]};
        if (axis==0) requestedPose_.x_MM=estimate; else requestedPose_.y_MM=estimate;
      }
      if (axis) initializationStatus_+="; ";
      initializationStatus_+=std::string(axis==0?"X ":"Y ")+(chosen>=0?"sensed (":
          (initialSeedPosition_ && initialRequested_[axis]?"preset (":"kept ("));
      initializationStatus_+=chosen>=0?names[chosen]:
          (!initialRequested_[axis]?"not requested":(inconsistent?"echo disagrees":
          (facing>=0?std::string(names[facing])+" unavailable":"no beam faces wall")));
      initializationStatus_+=")";

    }
    // Missing ranges never block travel or become corrections. Explicit known
    // placement uses its preset on unsensed axes; ordinary references keep XY.
    poseResetPending_=true; state_=State::ReferenceReady; status_="Pose reference ready"; return;
  }
  if (state_==State::ReferenceReady) return;
  const auto issue=MotionIssue(in);
  if (!issue.empty()) { Fail(issue+" - stopped"); return; }
  in.motion.dt=std::min(in.motion.dt,localization_config::AUTO_MAX_CONTROL_STEP_S);
  // Fresh ranges retarget this frame's remaining segment through the driving
  // pose. Keep the global waypoints fixed and preserve the velocity ramp.
  CorrectFromWalls(in);
  controlPose_=m.pose;
  remaining_=std::hypot(goal_.x_MM-m.pose.x_MM,goal_.y_MM-m.pose.y_MM);
  if (state_!=State::Driving) return;
  DriveRoute(in,previousYaw);
  const bool finalLeg=leg_+1==route_.size();
  const double positionError=std::hypot(goal_.x_MM-m.pose.x_MM,goal_.y_MM-m.pose.y_MM);
  const double headingError=std::fabs(robot_geometry::Wrap(goal_.headingRad-m.pose.headingRad));
  if (finalLeg && positionError<=navigation_config::POSITION_TOLERANCE_MM &&
      headingError<=heading_control_config::HEADING_TOLERANCE_RAD &&
      std::fabs(m.yawRateRadps)<=robot_geometry::Radians(heading_control_config::STATIONARY_YAW_DPS) &&
      std::hypot(in.forwardMMps,in.leftMMps)<=heading_control_config::STATIONARY_SPEED_MMPS &&
      std::hypot(worldVX_,worldVY_)<=heading_control_config::STATIONARY_SPEED_MMPS) {
    Stop(); worldVX_=worldVY_=0;
    if (!StationaryForReference(input)) { settled_=-1; status_="Stopping before final wall reference"; return; }
    if (settled_<0) settled_=m.now;
    status_="Goal pose reached; final settle";
    if (m.now-settled_>=navigation_config::FINAL_SETTLE_S) {
        // Only readings acquired during this stationary goal settle may be
        // committed to global odometry. Missing/invalid ranges do not gate it.
        double correction[2]={},pose[2]={m.pose.x_MM,m.pose.y_MM};
        for (int axis=0;axis<2;++axis) {
          bool usable=rangeSources_[axis]!=0;
          for (int sensor=0;sensor<4;++sensor) if ((rangeSources_[axis]&(1u<<sensor)) && !UsableRange(input,sensor)) usable=false;
          if (!usable || rangeStamp_[axis]<settled_ ||
              (input.stoppedSince>=0 && rangeStamp_[axis]<input.stoppedSince) ||
              !Fresh(m.now,rangeStamp_[axis],localization_config::SONAR_READING_STALE_S)) continue;
          correction[axis]=rangeTarget_[axis];
          pose[axis]+=correction[axis]-rangeOffset_[axis];
          rangeOffset_[axis]=rangeTarget_[axis]=0;
        }
        positionCorrection_={correction[0],correction[1]};
        for (auto& sample:history_) { sample.pose.x_MM+=correction[0]; sample.pose.y_MM+=correction[1]; }
        controlPose_={pose[0],pose[1],m.pose.headingRad};
        remaining_=std::hypot(goal_.x_MM-pose[0],goal_.y_MM-pose[1]);
        if (remaining_>navigation_config::POSITION_TOLERANCE_MM) {
          settled_=-1; status_="Range update: continuing XY + yaw"; return;
        }
        Stop(); state_=State::Complete; status_="Goal reached: within 10 mm / 1 deg";
    }
  } else settled_=-1;
}
