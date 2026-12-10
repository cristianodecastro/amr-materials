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
using navigation_detail::SensorRay;
using navigation_detail::KnownWall;
double Median3(const double (&values)[3]) {
  return values[0]+values[1]+values[2]-std::min(values[0],std::min(values[1],values[2]))-
      std::max(values[0],std::max(values[1],values[2]));
}
double KnownClearance(const RobotPose& pose) {
  const auto support=[&](double x,double y) { return navigation_detail::FootprintSupport(pose.headingRad,x,y); };
  double result=std::min(std::min(pose.x_MM-support(-1,0),localization_config::ARENA_WIDTH_MM-pose.x_MM-support(1,0)),
      std::min(pose.y_MM-support(0,-1),localization_config::ARENA_HEIGHT_MM-pose.y_MM-support(0,1)));
  if (pose.x_MM+support(1,0)>=arena_config::HORIZONTAL_WALL_MIN_X_MM &&
      pose.x_MM-support(-1,0)<=arena_config::HORIZONTAL_WALL_MAX_X_MM) {
    const double distance=pose.y_MM<arena_config::HORIZONTAL_WALL_SOUTH_Y_MM?
        arena_config::HORIZONTAL_WALL_SOUTH_Y_MM-pose.y_MM-support(0,1):
        pose.y_MM-arena_config::HORIZONTAL_WALL_NORTH_Y_MM-support(0,-1);
    result=std::min(result,distance);
  }
  return result;
}
}
void GoalNavigationRoutine::Enter() { *this=GoalNavigationRoutine{}; }
void GoalNavigationRoutine::Abort() { Stop(); ResetIntegrals(); positionCorrection_={0,0}; headingCorrectionRad_=0; poseResetPending_=false; state_=State::Aborted; status_="Stopped"; }
void GoalNavigationRoutine::Fail(const std::string& message) { Stop(); ResetIntegrals(); positionCorrection_={0,0}; headingCorrectionRad_=0; poseResetPending_=false; state_=State::Fault; status_=message; }
bool GoalNavigationRoutine::InitializePose(const PoseInitialization& settings) {
  if (IsRunning() && state_!=State::Reference && state_!=State::ReferenceReady) return false;
  Stop(); ResetIntegrals(); positionCorrection_={0,0}; referenced_=false; state_=State::Unreferenced;
  headingCorrectionRad_=0; sonarHeadingStatus_="Waiting for a stopped wall reference";
  poseResetPending_=false; initialHeadingPending_=false;
  initialReferenceSince_=-1;
  captureSince_=-1; stoppedPose_.Reset();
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
  for (auto& window:ranges_) window=RangeWindow{};
  for (auto& offset:rangeOffset_) offset=0;
  history_.clear(); heading_.Reset(); state_=State::Reference;
  status_=initializationStatus_="Applying heading and selected wall references";
  return true;
}
void GoalNavigationRoutine::ConfirmReference() {
  if (!NeedsPoseReset()) return;
  controlPose_=requestedPose_; poseResetPending_=false; initialHeadingPending_=false;
  headingCorrectionRad_=0;
  if (state_!=State::ReferenceReady) return;
  referenced_=true; state_=State::Ready; status_="Ready: "+initializationStatus_;
}
bool GoalNavigationRoutine::StartGoal(RobotPose goal,const NavigationInput& in,const std::vector<RobotPose>& intermediates,
    double wallXMM,double wallYMM,bool requireSettledHeading) {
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
  // Pass-through guides retain driving assistance; a stopped reference ends
  // that estimate and hands the next leg the explicitly committed global pose.
  const RobotPose start={in.motion.pose.x_MM+rangeOffset_[0],in.motion.pose.y_MM+rangeOffset_[1],in.motion.pose.headingRad};
  route.push_back(goal); route_=std::move(route); leg_=0; worldVX_=worldVY_=0;
  legStart_={start.x_MM,start.y_MM}; carryHeading_=transitHeadingActive_=false;
  finalToleranceActive_=false;
  transitHeadingTarget_=in.motion.pose.headingRad;
  goal_=goal; goal_.headingRad=robot_geometry::Wrap(goal_.headingRad);
  requireSettledHeading_=requireSettledHeading; alignmentOnly_=false;
  captureSince_=-1; stoppedPose_.Reset(); goalWall_[0]=wallXMM; goalWall_[1]=wallYMM;
  remaining_=0; auto previous=start;
  for (auto p:route_) { remaining_+=std::hypot(p.x_MM-previous.x_MM,p.y_MM-previous.y_MM); previous=p; }
  heading_.Reset(); ResetIntegrals(); Stop(); state_=State::Driving;
  history_.clear(); positionCorrection_={0,0}; headingCorrectionRad_=0;
  controlPose_=start;
  for (auto& window:ranges_) window=RangeWindow{};
  for (auto& stamp:consumedStamp_) stamp=-1;
  status_=route_.size()==1?"Direct goal: concurrent XY + yaw":"Manual pose route started";
  return true;
}
void GoalNavigationRoutine::BeginHeadingCheck() {
  Stop(); ResetIntegrals(); heading_.Reset(); worldVX_=worldVY_=0;
  stoppedPose_.Reset(); captureSince_=-1; ClearRangeWindow();
  headingCorrectionRad_=0;
  state_=State::SettlingHeading; status_="Critical heading: neutral, waiting for settled angle";
}
bool GoalNavigationRoutine::StartHeadingAlignment(double headingRad,const NavigationInput& in) {
  if (IsRunning()) return false;
  if (!referenced_) { status_="Initialize pose before heading alignment"; return false; }
  if (!HealthyMotion(in)) { status_="Cannot align heading: "+MotionIssue(in); return false; }
  if (!std::isfinite(headingRad)) { status_="Heading target must be finite"; return false; }
  goal_=in.motion.pose; goal_.headingRad=robot_geometry::Wrap(headingRad);
  goalWall_[0]=goalWall_[1]=-1; positionCorrection_={0,0};
  requireSettledHeading_=true; alignmentOnly_=true;
  BeginHeadingCheck(); return true;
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
    legStart_={p.x_MM,p.y_MM}; ++leg_; ResetIntegrals();
  }
}
ArenaPoint GoalNavigationRoutine::TranslationPI(double dx,double dy,double cap,double minimum,double dt) {
  const double distance=std::hypot(dx,dy);
  if (distance<=wheel_drive_config::COMMAND_STOP_MMPS || cap<=0) {
    xyIntegral_[0].Reset(); xyIntegral_[1].Reset(); return {0,0};
  }
  double error[2]={dx,dy},request[2]={};
  for (int axis=0;axis<2;++axis) {
    const double base=navigation_config::POSITION_KP*error[axis];
    const double componentCap=cap*std::fabs(error[axis])/distance;
    request[axis]=base+xyIntegral_[axis].Update(error[axis],dt,navigation_config::POSITION_KI,
        navigation_config::POSITION_I_LIMIT_MMPS,base,componentCap);
  }
  const double magnitude=std::hypot(request[0],request[1]);
  if (magnitude==0) return {0,0};
  const double speed=std::min(cap,std::max(minimum,magnitude));
  return {request[0]*speed/magnitude,request[1]*speed/magnitude};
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
  const bool narrow=KnownClearance(m.pose)<robot_bounds_config::CLEARANCE_MM+navigation_config::INTERMEDIATE_POSITION_TOLERANCE_MM;
  const double start=inPlace || finalTolerance?release:(narrow?
      std::min(navigation_config::INTERMEDIATE_HEADING_TOLERANCE_RAD,navigation_config::TRANSIT_HEADING_START_RAD):
      navigation_config::TRANSIT_HEADING_START_RAD);
  if (target!=transitHeadingTarget_) { transitHeadingTarget_=target; transitHeadingActive_=false; heading_.ResetIntegral(); }
  if (!transitHeadingActive_ && std::fabs(headingError)>start) transitHeadingActive_=true;
  if (std::fabs(headingError)<=release) transitHeadingActive_=false;
  yaw_=transitHeadingActive_?heading_.Request(headingError,previousYaw,m.yawRateRadps,m.dt,
      release,navigation_config::HEADING_KP,navigation_config::MAX_YAW_RATE_RADPS,navigation_config::MIN_YAW_RATE_RADPS):0;
  if (!transitHeadingActive_) heading_.ResetIntegral();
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
    const auto request=TranslationPI(dx,dy,speed,0,m.dt);
    const double wantedX=request.x,wantedY=request.y;
    const double change=std::hypot(wantedX-worldVX_,wantedY-worldVY_);
    const double gain=change>0?std::min(1.0,navigation_config::ACCEL_MMPS2*m.dt/change):1;
    worldVX_+=gain*(wantedX-worldVX_); worldVY_+=gain*(wantedY-worldVY_);
    forward_=co*worldVX_+si*worldVY_; left_=-si*worldVX_+co*worldVY_;
    status_="Final leg: continuous XY + yaw";
    return;
  }
  const auto p=route_[leg_]; const double distance=std::hypot(p.x_MM-center.x,p.y_MM-center.y);
  if (distance<=navigation_config::INTERMEDIATE_POSITION_TOLERANCE_MM) {
    xyIntegral_[0].Reset(); xyIntegral_[1].Reset();
    worldVX_=worldVY_=0; status_="In-place turn "+std::to_string(leg_+1); return;
  }
  ArenaPoint carrot={p.x_MM,p.y_MM};
  const auto next=route_[leg_+1]; const double ox=next.x_MM-p.x_MM,oy=next.y_MM-p.y_MM,outgoing=std::hypot(ox,oy);
  const double cap=navigation_config::SPEED_MMPS;
  double cornerSpeed=navigation_config::MIN_PASS_SPEED_MMPS;
  if (outgoing>navigation_config::MIN_SEGMENT_MM) {
    const double ix=p.x_MM-legStart_.x,iy=p.y_MM-legStart_.y,incoming=std::hypot(ix,iy);
    const double cosine=incoming>navigation_config::MIN_SEGMENT_MM?std::max(-1.0,std::min(1.0,(ix*ox+iy*oy)/(incoming*outgoing))):1;
    cornerSpeed=std::max(cornerSpeed,cap*std::sqrt(std::max(0.0,cosine)));
    const double blend=std::min(std::min(navigation_config::CORNER_BLEND_MM,navigation_config::INTERMEDIATE_POSITION_TOLERANCE_MM),std::min(outgoing/2,
        std::max(0.0,navigation_config::LOOKAHEAD_MM-distance)));
    carrot={p.x_MM+ox*blend/outgoing,p.y_MM+oy*blend/outgoing};
  }
  double speed=std::min(cap,std::sqrt(cornerSpeed*cornerSpeed+2*navigation_config::ACCEL_MMPS2*
      std::max(0.0,distance-navigation_config::LOOKAHEAD_MM)));
  if (std::hypot(carrot.x-center.x,carrot.y-center.y)<navigation_config::MIN_SEGMENT_MM) carrot={p.x_MM,p.y_MM};
  // Keep the existing planned pass speed. PI adjusts direction here; only the
  // final leg uses proportional speed reduction inside the braking envelope.
  const auto request=TranslationPI(carrot.x-center.x,carrot.y-center.y,speed,speed,m.dt);
  const double wantedX=request.x,wantedY=request.y;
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
void GoalNavigationRoutine::CorrectFromWalls(NavigationInput& in,bool assist) {
  const auto& m=in.motion;
  if (!history_.empty() && m.now<history_.back().time) history_.clear();
  if (!history_.empty() && m.now==history_.back().time) history_.back().pose=m.pose;
  else history_.push_back({m.now,m.pose});
  while (history_.size()>1 && history_[1].time<m.now-navigation_config::WALL_HISTORY_S) history_.erase(history_.begin());
  bool changed[2]={};
  for (int sensor=0;sensor<4;++sensor) {
    auto& window=ranges_[sensor];
    if (!UsableRange(in,sensor)) { window.count=0; continue; }
    if (in.stamp[sensor]<=consumedStamp_[sensor]) continue;
    consumedStamp_[sensor]=in.stamp[sensor];
    if (in.stamp[sensor]<history_.front().time) { window.count=0; continue; }
    const auto ray=SensorRay(SamplePose(in.stamp[sensor]),sensor);
    const auto hit=KnownWall(ray,assist?navigation_config::REFERENCE_MIN_COMPONENT:navigation_config::STOP_REFERENCE_MIN_COMPONENT);
    if (hit.axis<0 || std::fabs(hit.distance-in.rangeMM[sensor])>navigation_config::WALL_MAX_INNOVATION_MM) {
      window.count=0; continue;
    }
    if (window.count && (window.axis[0]!=hit.axis || window.wall[0]!=hit.wall)) window.count=0;
    if (!window.count) window.next=0;
    const unsigned slot=window.next;
    window.offset[slot]=(hit.distance-in.rangeMM[sensor])*ray.direction[hit.axis];
    window.range[slot]=in.rangeMM[sensor];
    window.stamp[slot]=in.stamp[sensor]; window.axis[slot]=hit.axis; window.wall[slot]=hit.wall;
    window.next=(slot+1)%3; window.count=std::min(3u,window.count+1);
    if (window.count==3) changed[hit.axis]=true;
  }
  bool supported[2]={};
  for (int axis=0;axis<2;++axis) {
    double bias=0; supported[axis]=StableWallBias(in,axis,bias);
    if (assist && supported[axis] && changed[axis]) rangeOffset_[axis]+=std::max(-navigation_config::WALL_MAX_STEP_MM,
        std::min(navigation_config::WALL_MAX_STEP_MM,navigation_config::WALL_BLEND*(bias-rangeOffset_[axis])));
  }
  // This is a bounded estimate of encoder bias, never integrated sensor velocity.
  in.motion.pose.x_MM+=rangeOffset_[0]; in.motion.pose.y_MM+=rangeOffset_[1];
  wallStatus_=std::string("Stable wall support: X ")+(supported[0]?"active":"encoder")+
      ", Y "+(supported[1]?"active":"encoder");
}
bool GoalNavigationRoutine::StableWallBias(const NavigationInput& in,int axis,double& value,double wall,double since,double headingDelta) const {
  double low=1e9,high=-1e9,total=0; unsigned count=0;
  double bestNormal=-1,bestValue=0;
  for (int sensor=0;sensor<4;++sensor) {
    const auto& window=ranges_[sensor];
    if (window.count<3 || window.axis[0]!=axis || !UsableRange(in,sensor)) continue;
    if (wall>=0 && window.wall[0]!=wall) continue;
    if (since>=0 && *std::min_element(window.stamp,window.stamp+3)<std::max(since,in.stoppedSince)) continue;
    double offsets[3]; bool consistent=true;
    for (int sample=0;sample<3;++sample) {
      offsets[sample]=window.offset[sample];
      if (headingDelta==0) continue;
      auto pose=SamplePose(window.stamp[sample]); pose.headingRad+=headingDelta;
      const auto ray=SensorRay(pose,sensor);
      const auto hit=KnownWall(ray,navigation_config::STOP_REFERENCE_MIN_COMPONENT);
      if (hit.axis!=axis || hit.wall!=window.wall[sample] ||
          std::fabs(hit.distance-window.range[sample])>navigation_config::WALL_MAX_INNOVATION_MM) { consistent=false; break; }
      offsets[sample]=(hit.distance-window.range[sample])*ray.direction[axis];
    }
    if (!consistent) continue;
    const double minimum=*std::min_element(offsets,offsets+3);
    const double maximum=*std::max_element(offsets,offsets+3);
    if (maximum-minimum>navigation_config::WALL_SAMPLE_SPREAD_MM) continue;
    const double candidate=Median3(offsets);
    low=std::min(low,candidate); high=std::max(high,candidate); total+=candidate; ++count;
    const double normal=std::fabs(SensorRay(in.motion.pose,sensor).direction[axis]);
    if (normal>bestNormal) { bestNormal=normal; bestValue=candidate; }
  }
  if (!count || high-low>navigation_config::WALL_SAMPLE_SPREAD_MM) return false;
  // Once stopped, prefer the most perpendicular consistent beam. A single
  // wall contributes only its normal coordinate, never tangent position/yaw.
  value=since>=0?bestValue:total/count; return true;
}
void GoalNavigationRoutine::ReferenceRearHeading(const NavigationInput& in,double wallXMM,double wallYMM,double since) {
  headingCorrectionRad_=0;
  const auto skip=[this](const char* reason) { sonarHeadingStatus_=reason; };
  if (!navigation_config::SONAR_HEADING_ENABLED) { skip("Disabled in RobotConfig.h"); return; }
  if (!StationaryForReference(in) || since<0 || history_.empty()) { skip("Waiting for settled wall samples"); return; }
  if (!UsableRange(in,1) || !UsableRange(in,3)) { skip("Skipped: need both rear echoes"); return; }
  const auto& left=ranges_[1]; const auto& right=ranges_[3];
  if (left.count<3 || right.count<3) { skip("Skipped: need three rear pairs"); return; }
  if (*std::max_element(left.range,left.range+3)-*std::min_element(left.range,left.range+3)>navigation_config::WALL_SAMPLE_SPREAD_MM ||
      *std::max_element(right.range,right.range+3)-*std::min_element(right.range,right.range+3)>navigation_config::WALL_SAMPLE_SPREAD_MM) {
    skip("Skipped: unstable rear distances"); return;
  }
  const auto lm=localization_config::RANGE_SENSOR_MOUNTS[1],rm=localization_config::RANGE_SENSOR_MOUNTS[3];
  if (std::fabs(lm.mountX_MM-rm.mountX_MM)>1e-6 || lm.beamAngleDeg!=180 || rm.beamAngleDeg!=180 ||
      std::fabs(lm.mountY_MM-rm.mountY_MM-localization_config::SONAR_SPACING_MM)>1e-6) {
    skip("Skipped: rear mounts not parallel"); return;
  }
  const int axis=left.axis[0]; const double wall=left.wall[0];
  if (axis<0 || (axis==0?wallXMM:wallYMM)!=wall) { skip("Skipped: no selected rear wall"); return; }
  double innovations[3]={}; int leftOrder[3]={0,1,2},rightOrder[3]={0,1,2};
  std::sort(leftOrder,leftOrder+3,[&left](int a,int b) { return left.stamp[a]<left.stamp[b]; });
  std::sort(rightOrder,rightOrder+3,[&right](int a,int b) { return right.stamp[a]<right.stamp[b]; });
  for (int pair=0;pair<3;++pair) {
    const int sample=leftOrder[pair],paired=rightOrder[pair];
    if (std::fabs(left.stamp[sample]-right.stamp[paired])>navigation_config::SONAR_HEADING_MAX_PAIR_SKEW_S) {
      skip("Skipped: rear pair timing"); return;
    }
    const double stamp[2]={left.stamp[sample],right.stamp[paired]};
    const double range[2]={left.range[sample],right.range[paired]};
    const int sensors[2]={1,3},slots[2]={sample,paired};
    for (int side=0;side<2;++side) {
      const auto& window=ranges_[sensors[side]];
      if (stamp[side]<std::max(since,in.stoppedSince) || range[side]>navigation_config::SONAR_HEADING_MAX_RANGE_MM ||
          window.axis[slots[side]]!=axis || window.wall[slots[side]]!=wall) { skip("Skipped: inconsistent rear wall"); return; }
      const auto ray=SensorRay(SamplePose(stamp[side]),sensors[side]);
      const auto hit=KnownWall(ray,navigation_config::STOP_REFERENCE_MIN_COMPONENT);
      if (hit.axis!=axis || hit.wall!=wall) { skip("Skipped: rear wall changed"); return; }
      // Keep the acoustic cone away from corners and the finite wall's ends.
      const double margin=robot_bounds_config::CLEARANCE_MM+range[side]*
          std::tan(robot_geometry::Radians(navigation_config::SONAR_HEADING_BEAM_HALF_ANGLE_DEG));
      const double tangent=ray.origin[1-axis]+hit.distance*ray.direction[1-axis];
      double low=0,high=axis==0?localization_config::ARENA_HEIGHT_MM:localization_config::ARENA_WIDTH_MM;
      if (axis==1 && wall!=0 && wall!=localization_config::ARENA_HEIGHT_MM) {
        low=arena_config::HORIZONTAL_WALL_MIN_X_MM; high=arena_config::HORIZONTAL_WALL_MAX_X_MM;
      }
      if (tangent<low+margin || tangent>high-margin) { skip("Skipped: rear beam near wall edge"); return; }
    }
    const auto ray=SensorRay(in.motion.pose,1);
    const double heading=navigation_detail::RearWallHeading(range[0],range[1],axis,ray.direction[axis]);
    const double tilt=std::atan2(range[1]-range[0],localization_config::SONAR_SPACING_MM);
    innovations[pair]=robot_geometry::Wrap(heading-in.motion.pose.headingRad);
    if (std::fabs(tilt)>robot_geometry::Radians(navigation_config::SONAR_HEADING_MAX_TILT_DEG) ||
        std::fabs(innovations[pair])>robot_geometry::Radians(navigation_config::SONAR_HEADING_MAX_DIFFERENCE_DEG)) {
      skip("Skipped: rear/gyro angle mismatch"); return;
    }
  }
  if (*std::max_element(innovations,innovations+3)-*std::min_element(innovations,innovations+3)>
      robot_geometry::Radians(navigation_config::SONAR_HEADING_MAX_SPREAD_DEG)) { skip("Skipped: unstable rear angle"); return; }
  const double innovation=Median3(innovations);
  headingCorrectionRad_=navigation_detail::RearHeadingStep(innovation);
  const auto degreeText=[](double radians) {
    const auto text=std::to_string(std::round(radians*1800/robot_geometry::PI)/10);
    return text.substr(0,text.find('.')+2);
  };
  sonarHeadingStatus_=degreeText(robot_geometry::Wrap(in.motion.pose.headingRad+innovation))+" deg / "+
      degreeText(headingCorrectionRad_)+" applied";
}
ArenaPoint GoalNavigationRoutine::ReferenceStopped(const NavigationInput& in,double wallXMM,double wallYMM,double since) {
  ArenaPoint correction={0,0};
  correctedAxes_=0;
  headingCorrectionRad_=0;
  if (!HealthyMotion(in) || !StationaryForReference(in)) return correction;
  ReferenceRearHeading(in,wallXMM,wallYMM,since);
  const double wall[2]={wallXMM,wallYMM};
  double* delta[2]={&correction.x,&correction.y};
  for (int axis=0;axis<2;++axis) {
    if (wall[axis]<0) continue;
    if (!StableWallBias(in,axis,*delta[axis],wall[axis],since,headingCorrectionRad_)) continue;
    correctedAxes_|=1u<<axis;
  }
  // Do not smuggle an uncommitted tangential driving bias into the next leg.
  // Only accepted wall-normal components enter global odometry; all other
  // coordinates stay at the raw stopped pose. Rear-pair yaw, when accepted,
  // is a separate bounded reference. Start the next observer fresh.
  for (auto& offset:rangeOffset_) offset=0;
  ClearRangeWindow();
  controlPose_={in.motion.pose.x_MM+correction.x,in.motion.pose.y_MM+correction.y,
      robot_geometry::Wrap(in.motion.pose.headingRad+headingCorrectionRad_)};
  return correction;
}
void GoalNavigationRoutine::ClearRangeWindow() {
  for (auto& window:ranges_) window=RangeWindow{};
  for (auto& stamp:consumedStamp_) stamp=-1;
  history_.clear();
}
bool GoalNavigationRoutine::BeginStoppedReference(const NavigationInput& in,double wallXMM,double wallYMM) {
  if (!referenced_ || NeedsPositionCorrection() || !HealthyMotion(in)) return false;
  Stop(); ResetIntegrals(); heading_.Reset(); worldVX_=worldVY_=0;
  positionCorrection_={0,0}; goalWall_[0]=wallXMM; goalWall_[1]=wallYMM;
  headingCorrectionRad_=0;
  alignmentOnly_=false;
  captureSince_=-1; stoppedPose_.Reset(); ClearRangeWindow();
  state_=State::Stopping; status_="Neutral: waiting for odometry pose to settle";
  return true;
}
bool GoalNavigationRoutine::PendingStoppedRanges(const NavigationInput& in,double wallXMM,double wallYMM) const {
  const double walls[2]={wallXMM,wallYMM};
  for (int axis=0;axis<2;++axis) {
    if (walls[axis]<0) continue;
    double bias=0;
    if (StableWallBias(in,axis,bias,walls[axis],captureSince_)) continue;
    // No usable view is not a reason to block the route. Cached valid views
    // do receive a short opportunity to produce NEW post-quiet samples.
    for (int sensor=0;sensor<4;++sensor) if (UsableRange(in,sensor)) {
      const auto hit=KnownWall(SensorRay(in.motion.pose,sensor),navigation_config::STOP_REFERENCE_MIN_COMPONENT);
      if (hit.axis==axis && hit.wall==walls[axis]) return true;
    }
  }
  return false;
}
bool GoalNavigationRoutine::CollectStoppedRanges(const NavigationInput& input,double wallXMM,double wallYMM) {
  if (!stoppedPose_.Update(input.motion.pose,input.motion.now,StationaryForReference(input))) {
    captureSince_=-1; ClearRangeWindow();
    status_="Neutral: waiting for odometry pose to settle"; return false;
  }
  if (captureSince_<0) { captureSince_=input.motion.now; ClearRangeWindow(); }
  NavigationInput samples=input;
  CorrectFromWalls(samples,false); // collect only; keep the driving bias frozen
  status_="Stopped pose stable: capturing fresh wall ranges";
  bool rearPending=false;
  if (navigation_config::SONAR_HEADING_ENABLED && UsableRange(input,1) && UsableRange(input,3)) {
    const auto a=KnownWall(SensorRay(input.motion.pose,1),navigation_config::STOP_REFERENCE_MIN_COMPONENT);
    const auto b=KnownWall(SensorRay(input.motion.pose,3),navigation_config::STOP_REFERENCE_MIN_COMPONENT);
    rearPending=a.axis>=0 && a.axis==b.axis && a.wall==b.wall &&
        (a.axis==0?wallXMM:wallYMM)==a.wall && (ranges_[1].count<3 || ranges_[3].count<3);
  }
  return (!PendingStoppedRanges(input,wallXMM,wallYMM) && !rearPending) ||
      input.motion.now-captureSince_>=navigation_config::FINAL_SETTLE_S;
}
void GoalNavigationRoutine::ConfirmPositionCorrection() {
  if (!NeedsPositionCorrection()) return;
  const bool updated=correctedAxes_!=0 || headingCorrectionRad_!=0;
  positionCorrection_={0,0}; headingCorrectionRad_=0; state_=State::Complete;
  status_=updated?"Stopped pose updated; next movement may start":"Stopped pose retained; no usable wall reference";
}
void GoalNavigationRoutine::LimitClearance(const NavigationInput& in) {
  const auto& pose=in.motion.pose;
  const double rawX=pose.x_MM-rangeOffset_[0],rawY=pose.y_MM-rangeOffset_[1];
  RobotPose observed=pose;
  // Clearance must not lag behind the smooth driving correction. Use the same
  // stable observations directly for a conservative geometry envelope only.
  for (int axis=0;axis<2;++axis) {
    double bias=0;
    if (StableWallBias(in,axis,bias)) {
      if (axis==0) observed.x_MM=rawX+bias; else observed.y_MM=rawY+bias;
    }
  }
  const double a=robot_geometry::ArenaAngle(pose.headingRad),co=std::cos(a),si=std::sin(a);
  double vx=co*forward_-si*left_,vy=si*forward_+co*left_;
  const double requestedVX=vx,requestedVY=vy;
  const double response=navigation_config::FINAL_BRAKE_RESPONSE_S;
  const double acceleration=navigation_config::ACCEL_MMPS2;
  const auto support=[&](double nx,double ny) {
    return std::max(navigation_detail::FootprintSupport(pose.headingRad,nx,ny),
        navigation_detail::FootprintSupport(pose.headingRad+yaw_*response,nx,ny));
  };
  const auto limit=[&](double nx,double ny,double centreDistance) {
    const double gap=std::max(0.0,centreDistance-support(nx,ny)-robot_bounds_config::CLEARANCE_MM);
    const double ar=acceleration*response;
    const double maximum=std::sqrt(ar*ar+2*acceleration*gap)-ar;
    const double toward=vx*nx+vy*ny;
    if (toward>maximum) { vx-=(toward-maximum)*nx; vy-=(toward-maximum)*ny; }
  };
  // A short raw return can protect the footprint without becoming an odometry reference.
  for (int sensor=0;sensor<4;++sensor) {
    if (!UsableRange(in,sensor) || history_.empty() || in.stamp[sensor]<history_.front().time) continue;
    const auto ray=SensorRay(SamplePose(in.stamp[sensor]),sensor);
    const double nx=ray.direction[0],ny=ray.direction[1];
    const double distance=navigation_detail::ProjectedRangeFromCentre(ray,in.rangeMM[sensor],rawX,rawY);
    limit(nx,ny,distance);
  }
  // Finite horizontal wall: keep sliding west/east until the full manipulator clears its end.
  const double xLow=std::min(pose.x_MM,observed.x_MM),xHigh=std::max(pose.x_MM,observed.x_MM);
  const double yLow=std::min(pose.y_MM,observed.y_MM),yHigh=std::max(pose.y_MM,observed.y_MM);
  const double left=xLow+std::min(0.0,vx*response)-support(-1,0);
  const double right=xHigh+std::max(0.0,vx*response)+support(1,0);
  if (right+robot_bounds_config::CLEARANCE_MM>=arena_config::HORIZONTAL_WALL_MIN_X_MM &&
      left-robot_bounds_config::CLEARANCE_MM<=arena_config::HORIZONTAL_WALL_MAX_X_MM) {
    if (pose.y_MM<arena_config::HORIZONTAL_WALL_SOUTH_Y_MM)
      limit(0,1,arena_config::HORIZONTAL_WALL_SOUTH_Y_MM-yHigh);
    else limit(0,-1,yLow-arena_config::HORIZONTAL_WALL_NORTH_Y_MM);
  }
  limit(-1,0,xLow); limit(1,0,localization_config::ARENA_WIDTH_MM-xHigh);
  limit(0,-1,yLow); limit(0,1,localization_config::ARENA_HEIGHT_MM-yHigh);
  // Translation may make room for rotation; do not swing the longer front into a wall.
  const double minimum=std::min(robot_bounds_config::CLEARANCE_MM,std::min(KnownClearance(pose),KnownClearance(observed)));
  const auto fits=[&](double factor) {
    const double h=pose.headingRad+yaw_*response*factor;
    return KnownClearance({pose.x_MM+vx*response,pose.y_MM+vy*response,h})>=minimum-1e-6 &&
        KnownClearance({observed.x_MM+vx*response,observed.y_MM+vy*response,h})>=minimum-1e-6;
  };
  if (yaw_!=0 && !fits(1)) {
    double low=0,high=1;
    for (int i=0;i<8;++i) { const double middle=(low+high)/2; if (fits(middle)) low=middle; else high=middle; }
    yaw_*=low;
    heading_.ResetIntegral();
  }
  if (std::fabs(vx-requestedVX)>1e-6) xyIntegral_[0].Reset();
  if (std::fabs(vy-requestedVY)>1e-6) xyIntegral_[1].Reset();
  forward_=co*vx+si*vy; left_=-si*vx+co*vy;
  worldVX_=vx; worldVY_=vy;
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
  const auto& m=in.motion; const double previousYaw=yaw_; Stop();
  if (m.stopRequested) { Abort(); return; }
  // Preserve the one pending update until the producer acknowledges its commit.
  if (NeedsPositionCorrection() || (state_==State::ReferenceReady && poseResetPending_)) return;
  positionCorrection_={0,0}; headingCorrectionRad_=0;
  if (!IsRunning()) return;
  if (state_==State::Reference) {
    if (!HealthyMotion(in)) { status_=initializationStatus_="Reference waiting: "+MotionIssue(in); return; }
    if (!StationaryForReference(in)) {
      poseResetPending_=false;
      initialReferenceSince_=-1;
      captureSince_=-1; stoppedPose_.Reset(); ClearRangeWindow();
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
    if (initialSeedPosition_) {
      if (initialReferenceSince_<0) {
        initialReferenceSince_=m.now; poseResetPending_=true;
        status_=initializationStatus_="Known placement set; collecting stable optional ranges";
        return;
      }
      if (!CollectStoppedRanges(input,initialWall_[0],initialWall_[1])) {
        poseResetPending_=false; initializationStatus_=status_; return;
      }
      const auto correction=ReferenceStopped(input,initialWall_[0],initialWall_[1],captureSince_);
      requestedPose_={input.motion.pose.x_MM+correction.x,input.motion.pose.y_MM+correction.y,
          robot_geometry::Wrap(input.motion.pose.headingRad+headingCorrectionRad_)};
      initializationStatus_="Start referenced: X="+std::to_string(static_cast<int>(std::round(requestedPose_.x_MM)))+
          ", Y="+std::to_string(static_cast<int>(std::round(requestedPose_.y_MM)))+"; missing ranges use preset";
      poseResetPending_=true; state_=State::ReferenceReady; status_="Pose reference ready"; return;
    }
    unsigned used=0;
    initializationStatus_.clear();
    static const char* names[4]={"left IR","rear-left sonar","right IR","rear-right sonar"};
    for (int axis=0;axis<2;++axis) {
      int chosen=-1,facing=-1; double strongest=0,bestDirection=0,estimate=0;
      const double side=initialWall_[axis]>=seedCoordinate[axis]?1:-1;
      if (initialRequested_[axis]) for (int sensor=0;sensor<4;++sensor) {
        const auto ray=SensorRay({0,0,h},sensor);
        const double component=side*ray.direction[axis];
        if (component<navigation_config::REFERENCE_MIN_COMPONENT) continue;
        if (axis==1 && arena_config::HORIZONTAL_WALL_REFERENCE_ENABLED &&
            (initialWall_[axis]==arena_config::HORIZONTAL_WALL_SOUTH_Y_MM ||
             initialWall_[axis]==arena_config::HORIZONTAL_WALL_NORTH_Y_MM)) {
          const auto full=SensorRay({seed.x_MM,seed.y_MM,h},sensor);
          const double distance=(initialWall_[axis]-full.origin[1])/full.direction[1];
          const double hitX=full.origin[0]+distance*full.direction[0];
          if (distance<=0 || hitX<arena_config::HORIZONTAL_WALL_MIN_X_MM || hitX>arena_config::HORIZONTAL_WALL_MAX_X_MM) continue;
        }
        if (component>bestDirection) { facing=sensor; bestDirection=component; }
        if ((used&(1u<<sensor)) || !UsableRange(in,sensor) || in.stamp[sensor]<in.stoppedSince || component<=strongest) continue;
        const double value=initialWall_[axis]-ray.origin[axis]-in.rangeMM[sensor]*ray.direction[axis];
        const double limit=axis==0?localization_config::ARENA_WIDTH_MM:localization_config::ARENA_HEIGHT_MM;
        if (!std::isfinite(value) || value<0 || value>limit) continue;
        strongest=component; chosen=sensor; estimate=value;
      }
      if (chosen>=0) {
        used|=1u<<chosen;
        if (axis==0) requestedPose_.x_MM=estimate; else requestedPose_.y_MM=estimate;
      }
      if (axis) initializationStatus_+="; ";
      initializationStatus_+=std::string(axis==0?"X ":"Y ")+(chosen>=0?"sensed (":"kept (");
      initializationStatus_+=chosen>=0?names[chosen]:
          (!initialRequested_[axis]?"not requested":(facing>=0?std::string(names[facing])+" unavailable":"no beam faces wall"));
      initializationStatus_+=")";

    }
    // Missing ranges never block travel or become corrections. Explicit known
    // placement uses its preset on unsensed axes; ordinary references keep XY.
    poseResetPending_=true; state_=State::ReferenceReady; status_="Pose reference ready"; return;
  }
  if (state_==State::ReferenceReady) return;
  const auto issue=MotionIssue(in);
  if (!issue.empty()) { Fail(issue+" - stopped"); return; }
  if (state_==State::AligningHeading) {
    // This is an explicit yaw-only movement BEFORE range capture, not a
    // correction made during/after the neutral localization transaction.
    CorrectFromWalls(in,false); controlPose_=m.pose;
    xyIntegral_[0].Reset(); xyIntegral_[1].Reset(); worldVX_=worldVY_=0;
    yaw_=heading_.Request(robot_geometry::Wrap(goal_.headingRad-m.pose.headingRad),previousYaw,m.yawRateRadps,
        std::min(m.dt,localization_config::AUTO_MAX_CONTROL_STEP_S),heading_control_config::HEADING_TOLERANCE_RAD,
        navigation_config::HEADING_KP,navigation_config::MAX_YAW_RATE_RADPS,navigation_config::MIN_YAW_RATE_RADPS);
    LimitClearance(in);
    status_="Critical heading: correcting yaw only before the next task";
    if (std::fabs(yaw_)<=wheel_drive_config::COMMAND_STOP_RADPS) BeginHeadingCheck();
    return;
  }
  if (state_==State::SettlingHeading) {
    Stop(); ResetIntegrals(); worldVX_=worldVY_=0; controlPose_=input.motion.pose;
    if (!stoppedPose_.Update(input.motion.pose,m.now,StationaryForReference(input))) {
      status_="Critical heading: neutral, waiting for settled angle"; return;
    }
    if (!navigation_detail::HeadingWithinTolerance(input.motion.pose.headingRad,goal_.headingRad)) {
      heading_.Reset(); state_=State::AligningHeading;
      status_="Critical heading outside tolerance: preparing yaw-only correction"; return;
    }
    if (alignmentOnly_) {
      state_=State::Complete; status_="Critical heading settled within tolerance; tape approach may start";
    } else BeginStoppedReference(input,goalWall_[0],goalWall_[1]);
    return;
  }
  if (state_==State::Stopping || state_==State::CapturingReference) {
    Stop(); ResetIntegrals(); worldVX_=worldVY_=0;
    controlPose_=input.motion.pose; // show raw odometry, not a moving sensor filter
    if (!CollectStoppedRanges(input,goalWall_[0],goalWall_[1])) {
      state_=captureSince_>=0?State::CapturingReference:State::Stopping; return;
    }
    positionCorrection_=ReferenceStopped(input,goalWall_[0],goalWall_[1],captureSince_);
    // The pending update is only normal to observed walls; keep unsupported
    // coordinates. Only the validated rear-pair reference may change yaw.
    controlPose_={input.motion.pose.x_MM+positionCorrection_.x,
        input.motion.pose.y_MM+positionCorrection_.y,robot_geometry::Wrap(input.motion.pose.headingRad+headingCorrectionRad_)};
    remaining_=std::hypot(goal_.x_MM-controlPose_.x_MM,goal_.y_MM-controlPose_.y_MM);
    state_=State::CorrectionReady; status_="Neutral: committing stopped pose update";
    return; // NEVER re-enter arrival driving because the reference changed XY
  }
  in.motion.dt=std::min(in.motion.dt,localization_config::AUTO_MAX_CONTROL_STEP_S);
  CorrectFromWalls(in);
  controlPose_=m.pose;
  remaining_=std::hypot(goal_.x_MM-m.pose.x_MM,goal_.y_MM-m.pose.y_MM);
  if (state_!=State::Driving) return;
  const double positionError=std::hypot(goal_.x_MM-m.pose.x_MM,goal_.y_MM-m.pose.y_MM);
  const double headingError=std::fabs(robot_geometry::Wrap(goal_.headingRad-m.pose.headingRad));
  DriveRoute(in,previousYaw);
  LimitClearance(in);
  const double a=robot_geometry::ArenaAngle(m.pose.headingRad),co=std::cos(a),si=std::sin(a);
  const double measuredX=co*in.forwardMMps-si*in.leftMMps,measuredY=si*in.forwardMMps+co*in.leftMMps;
  const double dx=goal_.x_MM-m.pose.x_MM,dy=goal_.y_MM-m.pose.y_MM;
  const double predictedError=std::hypot(dx-measuredX*navigation_config::FINAL_BRAKE_RESPONSE_S,
      dy-measuredY*navigation_config::FINAL_BRAKE_RESPONSE_S);
  const bool coastToGoal=dx*measuredX+dy*measuredY>0 && predictedError<=navigation_config::POSITION_TOLERANCE_MM;
  if (leg_+1==route_.size() && (positionError<=navigation_config::POSITION_TOLERANCE_MM || coastToGoal) &&
      headingError<=heading_control_config::HEADING_TOLERANCE_RAD) {
    if (requireSettledHeading_) BeginHeadingCheck();
    else BeginStoppedReference(input,goalWall_[0],goalWall_[1]);
  }
}
