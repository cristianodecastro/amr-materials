#include "TeleopControl.h"
#include "Autonomous.h"
#include <limits>

namespace {
constexpr double Abs(double x) { return x<0?-x:x; }
constexpr bool Near(double a,double b) { return Abs(a-b)<1e-7; }
// Check the inverse mapping at each measured speed and midway between samples.
constexpr bool CheckWheelCalibration() {
  for (int wheel=0;wheel<3;++wheel) {
    for (int sign=-1;sign<=1;sign+=2) {
      double speed=0,duty=0;
      for (const auto& row:wheel_drive_config::WHEEL_SAMPLES) {
        const double next=sign>0?row.ccw[wheel]:row.cw[wheel];
        if (!Near(WheelVelocityControl::Feedforward(wheel,sign,next),row.duty) ||
            !Near(WheelVelocityControl::Feedforward(wheel,sign,(speed+next)/2),(duty+row.duty)/2))
          return false;
        speed=next;
        duty=row.duty;
      }
    }
  }
  return true;
}
static_assert(CheckWheelCalibration(),"Check wheel direction and calibration interpolation");
constexpr bool Stopped(const TeleopDriveController& c) {
  return c.GetForwardMMps()==0 && c.GetLeftMMps()==0 && c.GetYawRateRadps()==0;
}
constexpr TeleopDriveController Armed() {
  TeleopDriveController c; c.Update(true,true,0,0,0,0.02); return c;
}
constexpr TeleopDriveController Settled(double x,double y,double turn=0) {
  auto c=Armed(); for (int i=0;i<120;++i) c.Update(true,true,x,y,turn,0.02); return c;
}
static_assert(localization_config::WHEEL_TITAN_PORT[0]==0 &&
              localization_config::WHEEL_TITAN_PORT[1]==1 &&
              localization_config::WHEEL_TITAN_PORT[2]==2,"Only M0/M1/M2 are drive motors");
constexpr bool ControlsUseCorrectBodyDirections() {
  return Settled(0,-1).GetForwardMMps()>0 && Settled(0,1).GetForwardMMps()<0 &&
      Settled(-1,0).GetLeftMMps()>0 && Settled(1,0).GetLeftMMps()<0 &&
      Settled(0,0,-1).GetYawRateRadps()>0 && Settled(0,0,1).GetYawRateRadps()<0;
}
static_assert(ControlsUseCorrectBodyDirections(),"Up/left move forward/left; right stick left turns CCW");
constexpr bool MappingMatchesIndependentNewGeometry() {
  for (int x=-1;x<=1;++x) for (int y=-1;y<=1;++y) for (int r=-1;r<=1;++r) {
    const auto c=Settled(x,y,r);
    const double f=c.GetForwardMMps(),l=c.GetLeftMMps(),w=c.GetYawRateRadps();
    const double expected[3]={-0.8660254037844386*f+0.5*l+159.74*w,
        -l+159.74*w,0.8660254037844386*f+0.5*l+159.74*w};
    for (int i=0;i<3;++i) if (!Near(drive_kinematics::WheelSpeedMMps(i,f,l,w),expected[i])) return false;
  }
  return true;
}
static_assert(MappingMatchesIndependentNewGeometry(),"M0 front-left, M1 rear, M2 front-right; positive yaw CCW");
constexpr bool TranslationAndRotationRemainIndependent() {
  auto c=Settled(-1,-1,1);
  if (!(c.GetForwardMMps()>0 && c.GetLeftMMps()>0 && c.GetYawRateRadps()<0)) return false;
  c.Update(true,true,0,0,1,0.02);
  if (c.GetForwardMMps()!=0 || c.GetLeftMMps()!=0 || c.GetYawRateRadps()>=0) return false;
  c=Settled(-1,-1,1); c.Update(true,true,-1,-1,0,0.02);
  return c.GetForwardMMps()>0 && c.GetLeftMMps()>0 && c.GetYawRateRadps()==0;
}
static_assert(TranslationAndRotationRemainIndependent(),"Translation and yaw run together and release independently");
constexpr bool NeutralEnableDisableAndDisconnect() {
  TeleopDriveController c;
  c.Update(true,true,0,-1,0,0.02);
  if (c.IsArmed() || !Stopped(c)) return false;
  c.Update(true,true,0,0,0,0.02); c.Update(true,true,0,-1,1,0.02);
  if (!c.IsArmed() || c.GetForwardMMps()<=0 || c.GetYawRateRadps()>=0) return false;
  c.Update(false,true,0,-1,1,0.02);
  if (c.IsArmed() || !Stopped(c)) return false;
  c.Update(true,true,0,0,0,0.02); c.Update(true,true,0,-1,1,0.02);
  c.Update(true,false,0,-1,1,0.02); return !c.IsArmed() && Stopped(c);
}
static_assert(NeutralEnableDisableAndDisconnect(),"Enable requires neutral sticks; Disable/disconnect stops and disarms");
constexpr bool InvalidInputsStop() {
  const double bad[3]={std::numeric_limits<double>::infinity(),std::numeric_limits<double>::quiet_NaN(),1.02};
  for (double v:bad) {
    auto c=Settled(0,-1,1); c.Update(true,true,v,0,0,0.02);
    if (c.IsArmed() || !Stopped(c)) return false;
    c=Settled(0,-1,1); c.Update(true,true,0,v,0,0.02);
    if (c.IsArmed() || !Stopped(c)) return false;
    c=Settled(0,-1,1); c.Update(true,true,0,0,v,0.02);
    if (c.IsArmed() || !Stopped(c)) return false;
  }
  return true;
}
static_assert(InvalidInputsStop(),"Invalid joystick values stop all drive requests");
constexpr bool ChassisSmoothingAndLimits() {
  auto c=Armed(); c.Update(true,true,-1,-1,1,0.02);
  if (!Near(std::hypot(c.GetForwardMMps(),c.GetLeftMMps()),8)) return false;
  if (!Near(c.GetYawRateRadps()*180/robot_geometry::PI,-0.9)) return false;
  const auto full=Settled(-1,-1,1);
  if (!Near(std::hypot(full.GetForwardMMps(),full.GetLeftMMps()),localization_config::TELEOP_SPEED_MMPS)) return false;
  c=Armed(); c.Update(true,true,0,-1,1,10);
  return Near(c.GetForwardMMps(),20) && Near(c.GetYawRateRadps()*180/robot_geometry::PI,-2.25);
}
static_assert(ChassisSmoothingAndLimits(),"Only chassis-level smoothing and operator speed limits remain");
constexpr bool WheelOutputIsProportionalAndNotEncoderCompensated() {
  WheelDriveController a,b;
  const double desired[3]={-120,-120,240}; double ca[3]={},cb[3]={};
  for (int tick=0;tick<35;++tick) {
    for (int i=0;i<3;++i) {
      // Installed raw counts increase opposite the CCW-positive wheel tangent.
      ca[i]-=desired[i]*0.02/localization_config::ENCODER_MM_PER_COUNT;
      cb[i]-=desired[i]*0.03/localization_config::ENCODER_MM_PER_COUNT;
    }
    a.Update(desired,ca,0.02,0.9); b.Update(desired,cb,0.02,0.9);
    if (a.HasFault() || b.HasFault()) return false;
    for (int i=0;i<3;++i) if (!Near(a.Output(i),desired[i]/localization_config::MAX_WHEEL_SPEED_MMPS) || !Near(a.Output(i),b.Output(i))) return false;
  }
  return Abs(b.MeasuredMMps(0))>Abs(a.MeasuredMMps(0));
}
static_assert(WheelOutputIsProportionalAndNotEncoderCompensated(),"No encoder compensation/trim/hold; final electrical floor is separate");
constexpr bool CommonSaturationAndFaultStops() {
  WheelDriveController c;
  const double desired[3]={2000,-1000,500},counts[3]={},zero[3]={};
  c.Update(desired,counts,0.02,0.25);
  if (!Near(c.Output(0),0.25) || !Near(c.Output(1),-0.125) || !Near(c.Output(2),0.0625)) return false;
  c.Update(zero,counts,0.02,0.25);
  if (c.Output(0)!=0 || c.Output(1)!=0 || c.Output(2)!=0) return false;
  const double request[3]={-120,-120,240};
  for (int tick=0;tick<75;++tick) c.Update(request,counts,0.02,0.9);
  return c.HasFault() && c.Output(0)==0 && c.Output(1)==0 && c.Output(2)==0;
}
static_assert(CommonSaturationAndFaultStops(),"Common electrical cap preserves ratios; neutral/fault stops all motors");
}

static_assert(lift_config::TITAN_PORT==3 && lift_config::UPPER_LIMIT_DIO==9 && lift_config::LOWER_LIMIT_DIO==8,
              "Lift is M3; upper DIO9; bottom DIO8, separate from the three drive motors");
static_assert(!lift_config::UPPER_ACTIVE_LEVEL && !lift_config::LOWER_ACTIVE_LEVEL,"Confirmed NO switches close to ground");
constexpr bool LiftDirectionAndLimitInterlocks() {
  LiftController lift;
  lift.Update(false,1,false,false,0,0); if (lift.Output()!=0) return false;
  // No neutral arming, 3-second cutoff or encoder-progress hold remains.
  lift.Update(true,1,false,false,0,0.02); if (lift.Output()!=lift_config::UP_OUTPUT) return false;
  lift.Update(true,1,false,false,0,30); if (lift.Output()!=lift_config::UP_OUTPUT) return false;
  lift.Update(true,1,true,false,100,30.02); if (lift.Output()!=0) return false;
  lift.Update(true,1,false,false,100,30.04); if (lift.Output()!=0) return false; // switch bounce
  lift.Update(true,-1,true,false,100,30.06); if (lift.Output()!=-lift_config::DOWN_OUTPUT) return false;
  lift.Update(true,-1,false,true,0,30.08); if (lift.Output()!=0) return false;
  lift.Update(true,1,false,true,0,30.10); if (lift.Output()!=lift_config::UP_OUTPUT) return false;
  lift.Update(true,1,true,true,0,30.12); if (lift.Output()!=0) return false;
  lift.Update(true,0,false,false,0,30.14); if (lift.Output()!=0) return false;
  lift.Update(true,-1,false,false,0,30.16); if (lift.Output()!=-lift_config::DOWN_OUTPUT) return false;
  lift.Update(false,-1,false,false,0,30.18); return lift.Output()==0;
}
static_assert(LiftDirectionAndLimitInterlocks(),"Continuous lift command in either mode; directional endpoints stop M3 but permit retreat");
static_assert(motor_output::LiftCalibrationTitanPercent(1,false,false)==static_cast<int>(std::floor(lift_config::CALIBRATION_UP_OUTPUT*100+1e-9)) &&
              motor_output::LiftCalibrationTitanPercent(-1,false,false)==-static_cast<int>(std::floor(lift_config::CALIBRATION_DOWN_OUTPUT*100+1e-9)),
              "Final M3 electrical commands must use the RobotConfig lift duties, not old values or the wheel floor");
static_assert(motor_output::LiftCalibrationTitanPercent(1,true,false)==0 && motor_output::LiftCalibrationTitanPercent(-1,false,true)==0 &&
              motor_output::LiftCalibrationTitanPercent(1,true,true)==0 && motor_output::LiftCalibrationTitanPercent(-1,true,true)==0 &&
              motor_output::LiftCalibrationTitanPercent(0,false,false)==0 && motor_output::LiftCalibrationTitanPercent(2,false,false)==0 &&
              motor_output::LiftCalibrationTitanPercent(1,false,true)>0 && motor_output::LiftCalibrationTitanPercent(-1,true,false)<0,
              "Final lift output stops at each respective limit, permits retreat, and rejects invalid directions");
static_assert(LiftController::LimitOutput(1,true,false)==0 && LiftController::LimitOutput(-1,false,true)==0 &&
              LiftController::LimitOutput(1,false,true)==lift_config::UP_OUTPUT &&
              LiftController::LimitOutput(-1,true,false)==-lift_config::DOWN_OUTPUT &&
              LiftController::LimitOutput(0,false,false)==0,
              "Hardware and both mode policies use the same confirmed positive-up limit guard");
constexpr bool LiftStrokeIsMeasuredNotAssumed() {
  LiftController lift;
  if (lift.HasStroke() || lift.HasLowerReference() || lift.StrokeCounts()!=-1) return false;
  lift.Update(false,0,false,true,100,0);
  lift.Update(false,0,false,true,100,0.2);
  if (!lift.HasLowerReference() || lift.FromBottom(250)!=150 || lift.FromBottom(50)!=-50 || lift.HasStroke()) return false;
  lift.Update(false,0,true,false,500,0.3);
  lift.Update(false,0,true,false,500,0.5);
  return lift.HasStroke() && lift.StrokeCounts()==400;
}
static_assert(LiftStrokeIsMeasuredNotAssumed(),"Confirmed upward-positive encoder; no assumed stroke or wheel-to-height conversion");
constexpr bool LiftCalibrationEndpointAndCancelContract() {
  LiftStrokeCalibration c;
  if (c.Complete() || c.StrokeCounts()!=-1 || !c.Start(0) || c.Direction()!=-1) return false;
  if (c.Start(0.01)) return false; // a second click cannot reset a running calibration
  c.Update(true,true,false,500,0.02); // starting at the top: retreat toward bottom
  if (c.Direction()!=-1) return false;
  c.Update(true,false,true,100,0.04);
  if (c.Direction()!=0 || c.StrokeCounts()!=-1) return false; // seek is not counted
  c.Abort();
  if (c.Running() || c.Complete() || c.Direction()!=0 || c.StrokeCounts()!=-1) return false;
  c.Start(1); c.Update(false,false,false,100,1.02);
  if (c.Running() || c.Direction()!=0) return false; // Disable/disconnect cancels
  c.Start(2); c.Update(true,true,true,100,2.02);
  if (c.Running() || c.Direction()!=0) return false;
  c.Start(3); c.Update(true,false,false,100,3+lift_config::CALIBRATION_TRAVEL_TIMEOUT_S);
  return !c.Running() && !c.Complete() && c.Direction()==0;
}

static_assert(LiftCalibrationEndpointAndCancelContract(),"Calibration excludes homing, stops at contact, cancels on loss of enable and bounds a missing-limit seek");
constexpr bool LiftCalibrationHomesThenRisesExactlyOnce() {
  LiftStrokeCalibration c;
  if (!c.Start(0) || c.Direction()!=-1) return false;
  c.Update(true,false,true,100,0.02);
  if (c.Direction()!=0) return false;
  c.Update(true,false,true,100,0.04);
  c.Update(true,false,true,100,0.04+lift_config::ENDPOINT_SETTLE_S+0.01);
  if (c.Direction()!=1 || c.Complete()) return false;
  c.Update(true,true,false,3906,1);
  if (c.Direction()!=0 || c.Complete()) return false;
  c.Update(true,true,false,3906,1.02);
  c.Update(true,true,false,3906,1.02+lift_config::ENDPOINT_SETTLE_S+0.01);
  if (!c.Complete() || c.Running() || c.Direction()!=0 || c.StrokeCounts()!=3806) return false;
  c.Update(true,false,false,3906,2); // releasing a switch cannot start a return/down leg
  return c.Complete() && c.Direction()==0;
}
static_assert(LiftCalibrationHomesThenRisesExactlyOnce(),"Calibration homes bottom, makes one upward stroke, and finishes stopped at top");
constexpr bool StartupUpperHomeUsesTimedBackoff() {
  LiftStrokeCalibration c;
  const double end=lift_config::STARTUP_TOP_BACKOFF_S;
  if (!c.Start(0,true) || c.Direction()!=-1) return false;
  c.Update(true,true,false,1000,0.02);
  c.Update(true,false,false,900,end-0.01);
  if (c.Direction()!=-1) return false;
  c.Update(true,false,false,900,end);
  if (c.Direction()!=0 || c.Complete()) return false;
  c.Update(true,false,false,900,end+0.02);
  c.Update(true,false,false,900,end+0.02+lift_config::ENDPOINT_SETTLE_S+0.01);
  if (c.Direction()!=1) return false;
  c.Update(true,true,false,1000,end+0.5);
  if (c.Direction()!=0) return false;
  c.Update(true,true,false,1000,end+0.52);
  c.Update(true,true,false,1000,end+0.52+lift_config::ENDPOINT_SETTLE_S+0.01);
  if (!c.Complete() || !c.UpperHomeOnly() || c.StrokeCounts()!=-1 || c.Direction()!=0) return false;
  LiftController lift;
  lift.ReferenceUpper(1000);
  if (!lift.HasLowerReference() || lift.HeightMM(1000)!=lift_config::TRAVEL_MM || lift.HasStroke()) return false;
  if (std::fabs(lift.HeightMM(900)-(lift_config::TRAVEL_MM-100*lift_config::MM_PER_ENCODER_COUNT))>1e-9) return false;
  // A real lower contact replaces the inferred zero and permits a measured span.
  const double bottom=1000-lift_config::FULL_STROKE_COUNTS;
  lift.ObserveEncoder(true,false,true,bottom,4);
  lift.ObserveEncoder(true,false,true,bottom,4+lift_config::ENDPOINT_SETTLE_S+0.01);
  if (!lift.HasStroke() || lift.HeightMM(bottom)!=0) return false;
  c.Start(5,true); c.Update(false,false,false,900,5.02);
  return !c.Running() && c.Direction()==0;
}
static_assert(StartupUpperHomeUsesTimedBackoff(),"Upper-start Auto calibration backs off for the configured time, returns to top, anchors 200mm and never invents a measured full stroke");
constexpr bool StartupBackoffRespectsAnEarlyLowerLimit() {
  LiftStrokeCalibration c;
  c.Start(0,true); c.Update(true,true,false,1000,0.02);
  c.Update(true,false,true,0,0.2);
  if (c.Direction()!=0) return false;
  c.Update(true,false,true,0,0.22);
  c.Update(true,false,true,0,0.22+lift_config::ENDPOINT_SETTLE_S+0.01);
  if (c.Direction()!=1) return false;
  c.Update(true,true,false,3806,0.6);
  c.Update(true,true,false,3806,0.62);
  c.Update(true,true,false,3806,0.62+lift_config::ENDPOINT_SETTLE_S+0.01);
  return c.Complete() && !c.UpperHomeOnly() && c.StrokeCounts()==3806 && c.Direction()==0;
}
static_assert(StartupBackoffRespectsAnEarlyLowerLimit(),"The lower switch stops timed backoff early; a real bottom/top cycle can still measure its full stroke");
constexpr bool CalibratedStrokeSurvivesStop() {
  LiftController c;
  c.SetCalibratedStroke(1000.5); c.Stop(); c.SetCalibratedStroke(-1);
  return c.HasStroke() && c.StrokeCounts()==1000.5;
}
static_assert(CalibratedStrokeSurvivesStop(),"Only a positive completed calibration replaces stroke; Stop retains the measured count span");
constexpr bool LiftHeightScaleAndZero() {
  LiftController c;
  if (c.HeightMM(100)!=-1) return false;
  c.ObserveEncoder(true,false,true,100,0);
  c.ObserveEncoder(true,false,true,100,0.2);
  return c.HasLowerReference() && c.HeightMM(100)==0 &&
      c.HeightMM(100+lift_config::FULL_STROKE_COUNTS)>lift_config::TRAVEL_MM-1e-9 &&
      c.HeightMM(100+lift_config::FULL_STROKE_COUNTS)<lift_config::TRAVEL_MM+1e-9;
}
static_assert(LiftHeightScaleAndZero(),"A stopped bottom visit establishes Z=0; 3806 raw counts represent 200 mm");
constexpr bool LiftPositionTaskGuardsAndEndpointStops() {
  LiftPositionController c;
  if (c.MoveTo(-1) || c.MoveTo(lift_config::TRAVEL_MM+1)) return false;
  c.MoveTo(100); c.Update(true,false,0,false,false,0.02);
  if (c.Active() || c.Output()!=0) return false; // absolute height needs a bottom reference
  c.MoveTo(100); c.Update(true,true,0,false,false,0.02);
  if (!c.Active() || c.Output()<lift_config::MIN_RUNNING_OUTPUT || c.Output()>lift_config::UP_OUTPUT) return false;
  c.Update(true,true,0,true,false,0.02); if (c.Output()!=0 || c.Active()) return false;
  c.MoveTo(50); c.Update(true,true,100,true,false,0.02); // retreat from upper limit
  if (c.Output()>-lift_config::MIN_RUNNING_OUTPUT || c.Output()<-lift_config::DOWN_OUTPUT) return false;
  c.Update(false,true,100,false,false,0.02); if (c.Active() || c.Output()!=0) return false;
  c.MoveTo(100); c.Update(true,true,100,false,false,0.02); if (c.Output()!=0) return false;
  c.Stop(); return !c.Active() && !c.Reached() && c.Output()==0;
}
static_assert(LiftPositionTaskGuardsAndEndpointStops(),"Height tasks require zero, use bounded ramp output, permit retreat and stop on limits/Disable/target");
constexpr bool LiftDefaultAndTolerance() {
  LiftPositionController c;
  if (c.TargetMM()!=lift_config::DEFAULT_HEIGHT_MM || c.Active() || c.Output()!=0) return false;
  const double middle=lift_config::TRAVEL_MM/2;
  c.MoveTo(middle);
  c.Update(true,true,middle-lift_config::POSITION_TOLERANCE_MM,false,false,0.02);
  if (c.Output()!=0) return false;
  c.Update(true,true,middle-lift_config::POSITION_TOLERANCE_MM-1,false,false,0.02);
  return c.Output()>0;
}
static_assert(LiftDefaultAndTolerance(),"Default upper target is inactive until requested; intermediate heights use the configured height tolerance");
constexpr bool LiftEndpointsRequireSwitches() {
  LiftPositionController c;
  c.MoveTo(lift_config::TRAVEL_MM);
  c.Update(true,true,lift_config::TRAVEL_MM,false,false,0.02);
  if (c.Output()<=0 || c.Reached()) return false; // encoder 200 alone is insufficient
  c.Update(true,true,lift_config::TRAVEL_MM+5,false,false,0.02);
  if (c.Output()<0 || c.Reached()) return false; // braking may coast, but never reverse or finish before contact
  c.Update(true,true,lift_config::TRAVEL_MM-5,true,false,0.02);
  if (c.Output()!=0) return false;
  c.Update(true,true,lift_config::TRAVEL_MM-5,false,false,0.02);
  if (c.Output()!=0 || c.Reached()) return false; // switch bounce cannot restart motor
  c.Stop(); c.MoveTo(0);
  c.Update(true,true,-5,false,false,0.02);
  if (c.Output()>=0 || c.Reached()) return false;
  c.Update(true,true,5,false,true,0.02);
  return c.Output()==0;
}
static_assert(LiftEndpointsRequireSwitches(),"Physical end targets require the matching switch, preserve direction despite encoder error, and stop on contact");
constexpr bool LiftUpperHeightReferenceIsContinuous() {
  LiftController c;
  c.ObserveEncoder(true,false,true,100,0);
  c.ObserveEncoder(true,false,true,100,0.2);
  const double upperRaw=100+lift_config::FULL_STROKE_COUNTS-50;
  c.ObserveEncoder(true,true,false,upperRaw,0.3);
  c.ObserveEncoder(true,true,false,upperRaw,0.5);
  if (c.HeightMM(upperRaw)!=lift_config::TRAVEL_MM) return false;
  c.ObserveEncoder(false,false,false,upperRaw-10,0.6);
  const double expected=lift_config::TRAVEL_MM-10*lift_config::MM_PER_ENCODER_COUNT;
  return c.HeightMM(upperRaw-10)>expected-1e-9 && c.HeightMM(upperRaw-10)<expected+1e-9;
}
static_assert(LiftUpperHeightReferenceIsContinuous(),"A stable upper switch defines 200 mm; leaving it preserves a continuous encoder-based height");
constexpr bool LiftUnreferencedJogLimitLatch() {
  LiftPositionController c;
  c.JogUnreferenced(true,1,false,false,0.02); if (c.Output()<=0) return false;
  c.JogUnreferenced(true,1,true,false,0.02); if (c.Output()!=0) return false;
  c.JogUnreferenced(true,1,false,false,0.02); if (c.Output()!=0) return false;
  c.JogUnreferenced(true,-1,true,false,0.02); if (c.Output()>=0) return false;
  c.JogUnreferenced(true,-1,false,true,0.02); if (c.Output()!=0) return false;
  c.JogUnreferenced(true,-1,false,false,0.02); if (c.Output()!=0) return false;
  c.Stop(); c.JogUnreferenced(true,1,false,true,0.02);
  return c.Output()>0;
}
static_assert(LiftUnreferencedJogLimitLatch(),"Switch bounce cannot restart a held unreferenced jog; retreat and release remain available");
static_assert(motor_output::LiftPositionTitanPercent(0,false,false)==0 &&
              motor_output::LiftPositionTitanPercent(0.01,false,false)==static_cast<int>(lift_config::MIN_RUNNING_OUTPUT*100) &&
              motor_output::LiftPositionTitanPercent(-0.01,false,false)==-static_cast<int>(lift_config::MIN_RUNNING_OUTPUT*100) &&
              motor_output::LiftPositionTitanPercent(1,false,false)==static_cast<int>(std::floor(lift_config::UP_OUTPUT*100+1e-9)) &&
              motor_output::LiftPositionTitanPercent(-1,false,false)==-static_cast<int>(std::floor(lift_config::DOWN_OUTPUT*100+1e-9)) &&
              motor_output::LiftPositionTitanPercent(0.2,true,false)==0 &&
              motor_output::LiftPositionTitanPercent(-0.2,false,true)==0,
              "Variable lift PWM retains the nonzero floor, independent caps, true zero and final physical switch guards");
static_assert(servo_config::FLEX_DIO[0]==11 && servo_config::PWM[0]==21 &&
              servo_config::FLEX_DIO[1]==10 && servo_config::PWM[1]==20,
              "Physical FlexDIO 11/10 maps to WPI PWM 21/20, not PWM 11/10");
constexpr bool ServoIndependentPressesAndModeGates() {
  ServoTeleopController c;
  c.Update(false,true,false,false,false); if (c.OutputEnabled(0) || c.OutputEnabled(1)) return false;
  c.Update(true,true,true,true,true); // buttons held across enable must first release
  if (c.TargetDegrees(0)!=0 || c.TargetDegrees(1)!=0) return false;
  c.Update(true,true,false,false,false);
  if (c.OutputEnabled(0) || c.OutputEnabled(1)) return false; // no initial home movement
  c.Update(true,true,true,true,false);
  if (c.TargetDegrees(0)!=15 || c.TargetDegrees(1)!=180 || !c.OutputEnabled(0) || !c.OutputEnabled(1)) return false;
  c.Update(true,true,true,true,false); if (c.TargetDegrees(0)!=15 || c.TargetDegrees(1)!=180) return false;
  c.Update(true,true,false,true,true); // R1 independent of held L1
  if (c.TargetDegrees(0)!=0) return false;
  c.Update(true,true,true,false,true); if (c.TargetDegrees(1)!=0) return false;
  c.Update(true,true,true,true,true); if (c.TargetDegrees(0)!=15) return false; // L1 independent of held R1
  c.Update(false,true,false,false,false); if (c.OutputEnabled(0) || c.OutputEnabled(1)) return false;
  c.Update(true,false,false,false,false); if (c.OutputEnabled(0) || c.OutputEnabled(1)) return false;
  c.Update(true,true,false,false,false);
  // Repeated L1 presses clamp at the configured mechanical command range.
  for (int i=0;i<30;++i) { c.Update(true,true,false,true,false); c.Update(true,true,false,false,false); }
  if (c.TargetDegrees(0)!=servo_config::MAX_DEG) return false;
  for (int i=0;i<30;++i) { c.Update(true,true,false,false,true); c.Update(true,true,false,false,false); }
  return c.TargetDegrees(0)==servo_config::MIN_DEG;
}
static_assert(ServoIndependentPressesAndModeGates(),"Triangle toggles; L1/R1 are independent edge steps, clamped and Teleop-gated");

// Pose coordinates and chosen path are calibration/configuration, not fixed
// test expectations: changing RobotConfig.h must not require editing checks.
constexpr bool ConfiguredRouteAndDetectionContract() {
  if (!navigation_detail::ValidMission()) return false;
  const double white[4]={0,0,0,0},partial[4]={0,0,0,4.998},invalid[4]={4.998,4.998,-1,4.998};
  return !TapeSearchController::Centered(white,true) && !TapeSearchController::Centered(partial,true) &&
      !TapeSearchController::Centered(invalid,true);
}
static_assert(ConfiguredRouteAndDetectionContract(),"Code-defined waypoints/route are valid; white, partial and invalid Cobra patterns cannot finish tape approach");
static_assert(position_driver_config::TAPE_STORAGE_1.stop && position_driver_config::TAPE_STORAGE_1.requireSettledHeading,
    "Tape storage requires the critical heading tolerance on the stopped robot before continuing");
static_assert(navigation_detail::HeadingWithinTolerance(-robot_geometry::PI/2+0.5*heading_control_config::HEADING_TOLERANCE_RAD,-robot_geometry::PI/2) &&
    !navigation_detail::HeadingWithinTolerance(-robot_geometry::PI/2+2*heading_control_config::HEADING_TOLERANCE_RAD,-robot_geometry::PI/2) &&
    navigation_detail::HeadingWithinTolerance(robot_geometry::PI,-robot_geometry::PI),
    "Critical heading uses the configured tolerance and handles +/-180 wrap");

constexpr bool IntegralLimitsAndResetContract() {
  IntegralCorrection oneStep,twoSteps;
  const double once=oneStep.Update(2,0.2,0.5,1,0,10);
  twoSteps.Update(2,0.1,0.5,1,0,10);
  if (std::fabs(once-twoSteps.Update(2,0.1,0.5,1,0,10))>1e-9) return false;
  IntegralCorrection limited;
  if (limited.Update(10,0.1,1,0.2,0,1)!=0.2) return false;
  if (limited.Update(-1,0.1,1,0.2,0,1)!=-0.1) return false; // reversal clears old I
  limited.Reset();
  // An actuator already capped by P must not keep winding up behind the cap.
  if (limited.Update(1,0.1,1,0.2,1,1)!=0 || limited.Update(1,0.1,1,0.2,1,1)!=0) return false;
  if (limited.Update(1,0.1,1,0.2,0,1)<=0) return false;
  if (limited.Update(1,0.1,0,0.2,0,1)!=0) return false; // KI=0 disables/clears I
  limited.Update(1,0.1,1,0.2,0,1);
  if (limited.Update(1,0,1,0.2,0,1)!=0) return false; // invalid dt clears I
  limited.Update(1,0.1,1,0.2,0,1);
  return limited.Update(0,0.1,1,0.2,0,1)==0; // zero error cannot retain drive
}
static_assert(IntegralLimitsAndResetContract(),"Integral uses elapsed seconds, stays bounded, rejects windup, and resets on reversal/neutral/invalid input");

constexpr bool PositionIntegralIsUnclamped() {
  UnclampedPositionIntegral one,two;
  const double combined=one.Request(100,0.2);
  two.Request(100,0.1);
  if (std::fabs(combined-two.Request(100,0.1))>1e-9) return false;
  UnclampedPositionIntegral accumulated;
  for (int sample=0;sample<1000;++sample) {
    const double request=accumulated.Request(100,0.1);
    const auto bounded=navigation_detail::LimitSpeed({request,request},navigation_config::SPEED_MMPS);
    if (std::hypot(bounded.x,bounded.y)>navigation_config::SPEED_MMPS+1e-9) return false;
  }
  if (accumulated.ErrorSeconds()<9999) return false;
  accumulated.Request(-100,0.1);
  if (!Near(accumulated.ErrorSeconds(),-10)) return false; // crossing clears old push
  accumulated.Request(5,0.1);
  if (accumulated.ErrorSeconds()!=0) return false; // inside tolerance: P only
  accumulated.Request(100,0.1,false);
  if (accumulated.ErrorSeconds()!=0) return false; // caller can freeze growth
  accumulated.Request(100,0.1);
  if (!Near(accumulated.ErrorSeconds(),10)) return false;
  accumulated.Request(100,0);
  if (accumulated.ErrorSeconds()!=0) return false;
  accumulated.Reset();
  return accumulated.ErrorSeconds()==0;
}
static_assert(PositionIntegralIsUnclamped(),"XY I has no magnitude clamp, but crossing/tolerance/invalid samples reset it and the vector controller can pause integration");

constexpr bool PositionIntegralRespectsSpeedAndRamp() {
  UnclampedPositionIntegral state[2];
  const auto capped=navigation_detail::PositionVelocityRequest(state,{1000,1000},{0,0},350,0,0.02,true);
  if (state[0].ErrorSeconds()!=0 || state[1].ErrorSeconds()!=0 ||
      std::hypot(capped.x,capped.y)>navigation_config::ACCEL_MMPS2*0.02+1e-9) return false;
  const auto accelerating=navigation_detail::PositionVelocityRequest(state,{100,0},{0,0},350,0,0.02,true);
  if (state[0].ErrorSeconds()!=0 || accelerating.x>navigation_config::ACCEL_MMPS2*0.02+1e-9) return false;
  // Fixed controller inputs, not a trajectory/robot dynamics simulation.
  const double proportional=navigation_config::POSITION_KP*100;
  const auto achievable=navigation_detail::PositionVelocityRequest(state,{100,0},{proportional,0},350,0,0.02,true);
  if (!Near(state[0].ErrorSeconds(),2) || achievable.x<=proportional) return false;
  navigation_detail::PositionVelocityRequest(state,{100,0},achievable,30,0,0.02,true);
  if (!Near(state[0].ErrorSeconds(),2)) return false; // shrinking final cap cannot wind up
  navigation_detail::PositionVelocityRequest(state,{-100,0},achievable,30,0,0.02,true);
  if (state[0].ErrorSeconds()!=0) return false; // overshoot clears old-side I
  state[0].Request(100,0.1);
  navigation_detail::PositionVelocityRequest(state,{5,0},{0,0},30,0,0.02,true);
  return state[0].ErrorSeconds()==0 && state[1].ErrorSeconds()==0;
}
static_assert(PositionIntegralRespectsSpeedAndRamp(),"XY I grows only when the cap/ramp can apply it and never carries old push across target/tolerance");

constexpr bool VelocityRampBoundsChangesAndReversals() {
  const auto target=navigation_detail::LimitSpeed({300,400},navigation_config::SPEED_MMPS);
  const auto once=navigation_detail::RampVelocity({0,0},target,6);
  const auto half=navigation_detail::RampVelocity({0,0},target,3);
  const auto twice=navigation_detail::RampVelocity(half,target,3);
  const auto reversal=navigation_detail::RampVelocity({50,0},{-50,0},10);
  return std::hypot(once.x,once.y)<=6+1e-9 && std::fabs(once.x-twice.x)<1e-9 &&
      std::fabs(once.y-twice.y)<1e-9 && reversal.x==40 && reversal.y==0;
}
static_assert(VelocityRampBoundsChangesAndReversals(),"A single vector ramp limits acceleration for diagonals and direction reversal without jumping signs");

constexpr bool FinalStoppingEnvelopeIsSmoothAndBounded() {
  const double tolerance=navigation_config::POSITION_TOLERANCE_MM;
  const double begin=navigation_config::FINAL_SLOWDOWN_DISTANCE_MM;
  if (navigation_detail::FinalSpeedLimit(tolerance)!=navigation_config::FINAL_SPEED_MMPS ||
      navigation_detail::FinalSpeedLimit(begin)!=navigation_config::SPEED_MMPS) return false;
  double previous=navigation_config::FINAL_SPEED_MMPS;
  for (int fraction=0;fraction<=100;++fraction) {
    const double limit=navigation_detail::FinalSpeedLimit(tolerance+(begin-tolerance)*fraction/100);
    if (limit<previous || limit<navigation_config::FINAL_SPEED_MMPS || limit>navigation_config::SPEED_MMPS) return false;
    previous=limit;
  }
  return navigation_config::FINAL_DECEL_MMPS2<navigation_config::ACCEL_MMPS2;
}
static_assert(FinalStoppingEnvelopeIsSmoothAndBounded(),"Stop-goal speed tapers continuously to the configured final speed with gentler deceleration");
static_assert(Near(navigation_detail::BrakingLimit(navigation_config::POSITION_TOLERANCE_MM,100),
                   std::min(navigation_config::SPEED_MMPS,std::max(100.0,navigation_config::FINAL_SPEED_MMPS))),
              "Powered approach ends at the attainable speed floor");
static_assert(navigation_detail::BrakingLimit(100,80)<=navigation_detail::BrakingLimit(350,80),
              "Approaching a goal cannot increase the braking speed limit");
static_assert(navigation_detail::BrakingLimit(2000,80)<=navigation_config::SPEED_MMPS,
              "A distant target cannot override the navigation speed limit");

constexpr bool GuideBlendGeometry() {
  using navigation_detail::BlendGuide;
  const auto corner=BlendGuide({400,0},{0,400},50,120);
  const auto mirrored=BlendGuide({-400,0},{0,-400},50,120);
  const auto disabled=BlendGuide({400,0},{0,400},50,0);
  const auto reverse=BlendGuide({400,0},{-400,0},50,120);
  const auto pivot=BlendGuide({0,0},{400,0},50,120);
  return corner.offset.x==0 && corner.offset.y>=0 &&
      corner.offset.y<=navigation_config::INTERMEDIATE_POSITION_TOLERANCE_MM &&
      Near(corner.offset.y,-mirrored.offset.y) && Near(corner.speedCap,mirrored.speedCap) &&
      disabled.offset.y==0 && disabled.speedCap==navigation_config::SPEED_MMPS &&
      reverse.offset.x==0 && pivot.offset.x==0;
}
static_assert(GuideBlendGeometry(),"Guide blending must respect tolerance, symmetry and pivots");
static_assert(navigation_detail::BlendClear({270,1660,-robot_geometry::PI/2},{290,1760,-robot_geometry::PI/2}),
              "Storage approach has room for a short lead");
static_assert(!navigation_detail::BlendClear({500,900,-robot_geometry::PI/2},{500,1020,-robot_geometry::PI/2}),
              "The manipulator must not cut through the horizontal wall");
static_assert(!navigation_detail::BlendClear({500,750,-robot_geometry::PI/2},{700,750,-robot_geometry::PI/2}),
              "The lower divider prevents a low shortcut");

constexpr bool MirroredMotionRouteAndFourStops() {
  using namespace position_driver_config;
  if (TAPE_STORAGE_1.xMM!=500 || TAPE_STORAGE_1.yMM!=1760 || TAPE_STORAGE_1.headingDeg!=-90 ||
      TAPE_STORAGE_3.xMM!=1500 || TAPE_STORAGE_3.yMM!=1760 || TAPE_STORAGE_3.headingDeg!=90 ||
      DELIVERY_SLOTS_RIGHT.xMM!=1700 || DELIVERY_SLOTS_RIGHT.yMM!=500 || DELIVERY_SLOTS_RIGHT.headingDeg!=90 ||
      DELIVERY_SLOTS_LEFT.xMM!=300 || DELIVERY_SLOTS_LEFT.yMM!=500 || DELIVERY_SLOTS_LEFT.headingDeg!=-90 ||
      RIGHT_CLEARANCE.xMM!=2000-LEFT_CLEARANCE.xMM || RIGHT_CLEARANCE.yMM!=LEFT_CLEARANCE.yMM ||
      RIGHT_CLEARANCE.headingDeg!=-LEFT_CLEARANCE.headingDeg) return false;
  const Waypoint stops[]={TAPE_STORAGE_1,DELIVERY_SLOTS_RIGHT,DELIVERY_SLOTS_LEFT,TAPE_STORAGE_3};
  unsigned next=0;
  for (const auto& point:ROUTE) if (point.stop) {
    if (next>=4 || point.xMM!=stops[next].xMM || point.yMM!=stops[next].yMM ||
        point.headingDeg!=stops[next].headingDeg) return false;
    ++next;
  }
  return next==4;
}
static_assert(MirroredMotionRouteAndFourStops(),"Route stops at ST1, DLR, DLL, ST3 in order; all other guides pass through and mirrored headings/walls are consistent");
static_assert(position_driver_config::LEFT_CLEARANCE.yMM==750 && position_driver_config::RIGHT_CLEARANCE.yMM==750 &&
    position_driver_config::LEFT_CLEARANCE.passHeadingToleranceDeg==10 &&
    position_driver_config::RIGHT_CLEARANCE.passHeadingToleranceDeg==10 &&
    position_driver_config::TAPE_STORAGE_1.alignRearWallHeading && position_driver_config::TAPE_STORAGE_3.alignRearWallHeading &&
    !position_driver_config::DELIVERY_SLOTS_RIGHT.alignRearWallHeading && !position_driver_config::DELIVERY_SLOTS_LEFT.alignRearWallHeading,
    "Clearance poses move down 50 mm and enforce 10 degrees; physical rear-wall refinement is scoped to ST1/ST3");
static_assert(std::fabs(navigation_detail::RearHeadingStep(3*robot_geometry::PI/180,true)-3*robot_geometry::PI/180)<1e-9 &&
    std::fabs(navigation_detail::RearHeadingStep(7*robot_geometry::PI/180,true))<=
        navigation_config::STORAGE_SONAR_HEADING_MAX_STEP_DEG*robot_geometry::PI/180+1e-9,
    "Validated storage references use the precision blend and retain their update cap");

constexpr bool NewTaskStopsHaveTwoAxisWallViews() {
  for (const auto& point:position_driver_config::ROUTE) if (point.stop) {
    const RobotPose pose={point.xMM,point.yMM,point.headingDeg*robot_geometry::PI/180};
    const double wall[2]={point.wallXMM,point.wallYMM}; bool observed[2]={false,false};
    for (int sensor=0;sensor<4;++sensor) {
      const auto hit=navigation_detail::KnownWall(navigation_detail::SensorRay(pose,sensor));
      const bool ir=sensor==0 || sensor==2;
      if (hit.axis<0 || hit.wall!=wall[hit.axis] ||
          hit.distance<(ir?localization_config::IR_MIN_RANGE_MM:localization_config::SONAR_MIN_RANGE_MM) ||
          hit.distance>(ir?localization_config::IR_MAX_RANGE_MM:localization_config::SONAR_MAX_RANGE_MM)) continue;
      observed[hit.axis]=true;
    }
    if (!observed[0] || !observed[1]) return false;
  }
  return true;
}
static_assert(NewTaskStopsHaveTwoAxisWallViews(),"Each motion-test stop has geometric X and Y wall references in range; physical beams must still be unobstructed");

constexpr bool AutoRampStartsIntendedWheelsTogether() {
  WheelDriveController automatic,manual;
  const double counts[3]={0,0,0},request[3]={-0.3,0.6,-0.3};
  automatic.UpdateAutonomous(request,counts,0.02,0.5);
  manual.Update(request,counts,0.02,0.5);
  if (!(automatic.Output(0)<0 && automatic.Output(1)>0 && automatic.Output(2)<0)) return false;
  if (manual.Output(0)!=0 || manual.Output(2)!=0) return false;
  double output[3]={automatic.Output(0),automatic.Output(1),automatic.Output(2)};
  const double floor=wheel_drive_config::MIN_RUNNING_OUTPUT;
  motor_output::PrepareAutonomousVector(output,0.5,floor);
  return std::fabs(std::fabs(output[1])-2*std::fabs(output[0]))<1e-9 &&
      std::fabs(output[0])>=floor-1e-9 && std::fabs(output[2])>=floor-1e-9;
}
static_assert(AutoRampStartsIntendedWheelsTogether(),"Small Auto ramps retain lateral wheel ratios and the global floor; Teleop neutral thresholds stay unchanged");

constexpr bool TapeDutyRampKeepsTranslationBounded() {
  const double cap=localization_config::TELEOP_MAX_MOTOR_OUTPUT;
  const double floor=wheel_drive_config::MIN_RUNNING_OUTPUT;
  if (!Near(floor,0.12)) return false;
  for (double direction:{-1.0,1.0}) {
    const auto minimum=motor_output::TapeTranslation(direction,1,0);
    const auto maximum=motor_output::TapeTranslation(direction,1+position_driver_config::SCAN_TRANSLATION_HEADROOM,0);
    if (!minimum.valid || !maximum.valid || minimum.leftMMps*direction<=0) return false;
    if (!Near(maximum.leftMMps/minimum.leftMMps,1+position_driver_config::SCAN_TRANSLATION_HEADROOM)) return false;
    for (double scale:{1.0,1.05,1.10}) for (double yaw:{-1.0,0.0,1.0}) {
      const auto request=motor_output::TapeTranslation(direction,scale,yaw);
      if (!request.valid || request.yawRadps*yaw<0 || Abs(request.yawRadps)>Abs(yaw)+1e-9) return false;
      // Yaw must never change the selected translation magnitude.
      const auto straight=motor_output::TapeTranslation(direction,scale,0);
      if (!Near(request.leftMMps,straight.leftMMps)) return false;
      double desired[3]={},counts[3]={};
      for (int i=0;i<3;++i) {
        desired[i]=drive_kinematics::WheelSpeedMMps(i,0,request.leftMMps,request.yawRadps);
        const double duty=desired[i]/localization_config::MAX_WHEEL_SPEED_MMPS;
        if (Abs(duty)<floor-1e-9 || Abs(duty)>cap+1e-9) return false;
      }
      WheelDriveController wheels;
      wheels.UpdateAutonomous(desired,counts,0.02,cap);
      for (int i=0;i<3;++i) {
        // Production tape path skips common-vector boosting after this mixer.
        if (!Near(wheels.Output(i),desired[i]/localization_config::MAX_WHEEL_SPEED_MMPS)) return false;
        const double actual=Abs(motor_output::WheelTitanPercent(i,wheels.Output(i),cap,floor))/100.0;
        if (actual<floor-1e-9 || actual>cap+1e-9) return false;
        if (yaw==0 && actual>2*floor*(1+position_driver_config::SCAN_TRANSLATION_HEADROOM)+0.01) return false;
      }
    }
    // No-yaw installed lateral geometry has a 1:2:1 pattern at both caps.
    for (int i=0;i<3;++i) {
      const double duty=Abs(drive_kinematics::WheelSpeedMMps(i,0,minimum.leftMMps,0)/localization_config::MAX_WHEEL_SPEED_MMPS);
      if (!Near(duty,(i==1?2:1)*floor)) return false;
    }
    const auto limited=motor_output::TapeTranslation(direction,1,-direction);
    if (!Near(limited.yawRadps,0)) return false;
  }
  return !motor_output::TapeTranslation(0,1,0).valid &&
      !motor_output::TapeTranslation(-1,1,0,2*floor-0.01).valid &&
      !motor_output::TapeTranslation(-1,1,std::numeric_limits<double>::quiet_NaN()).valid;
}
static_assert(TapeDutyRampKeepsTranslationBounded(),"Tape uses the shared 12% floor through final Titan IO; yaw cannot boost translation");

constexpr bool BackwardDutyRampHasNoLateralRequest() {
  const double floor=wheel_drive_config::MIN_RUNNING_OUTPUT;
  for (double scale:{1.0,1.05,1.10}) {
    const auto command=motor_output::BackwardTranslation(scale);
    if (!command.valid || command.forwardMMps>=0 || command.leftMMps!=0 || command.yawRadps!=0) return false;
    double desired[3]={},counts[3]={};
    for (int i=0;i<3;++i)
      desired[i]=drive_kinematics::WheelSpeedMMps(i,command.forwardMMps,0,0);
    WheelDriveController wheels;
    wheels.UpdateAutonomous(desired,counts,0.02,localization_config::TELEOP_MAX_MOTOR_OUTPUT);
    if (!Near(wheels.Output(0),floor*scale) || wheels.Output(1)!=0 ||
        !Near(wheels.Output(2),-floor*scale)) return false;
  }
  return !motor_output::BackwardTranslation(std::numeric_limits<double>::quiet_NaN()).valid;
}
static_assert(BackwardDutyRampHasNoLateralRequest(),"Retreat drives M0 and M2 equally and oppositely with M1 neutral");

// Construct reference points for the signed-distance checks below.
constexpr RobotPose BackwardGoal(const RobotPose& pose,double distance) {
  return {pose.x_MM+distance*std::sin(pose.headingRad),
          pose.y_MM-distance*std::cos(pose.headingRad),pose.headingRad};
}
constexpr bool BackwardProgressExcludesSidewaysAndForwardTravel() {
  for (double angle:{0.0,robot_geometry::PI/2,-robot_geometry::PI/2,robot_geometry::PI,0.4}) {
    const RobotPose start={1000,1000,angle};
    const auto backward=BackwardGoal(start,150);
    const auto forward=BackwardGoal(start,-40);
    const RobotPose side={start.x_MM-200*std::cos(angle),start.y_MM-200*std::sin(angle),angle};
    const RobotPose slipped={backward.x_MM+side.x_MM-start.x_MM,backward.y_MM+side.y_MM-start.y_MM,angle};
    if (!Near(navigation_detail::BackwardProgressMM(start,backward),150) ||
        !Near(navigation_detail::BackwardProgressMM(start,forward),-40) ||
        !Near(navigation_detail::BackwardProgressMM(start,side),0) ||
        !Near(navigation_detail::BackwardProgressMM(start,slipped),150)) return false;
  }
  return true;
}
static_assert(BackwardProgressExcludesSidewaysAndForwardTravel(),"Only signed encoder-odometry travel on the starting backward axis contributes to the 150 mm retreat");

constexpr bool TapeCenterAndRetreatGeometry() {
  const double white[4]={cobra_config::COBRA_FLOOR_V[0],cobra_config::COBRA_FLOOR_V[1],
      cobra_config::COBRA_FLOOR_V[2],cobra_config::COBRA_FLOOR_V[3]};
  const double allOnTape[4]={4.998,4.998,4.998,4.998};
  const double partial[4]={white[0],4.998,4.998,white[3]},invalid[4]={4.998,4.998,4.998,-1};
  const double below[4]={4.998,4.998,4.998,
      position_driver_config::CENTER_DETECT_MIN_V-0.01};
  const double atThreshold[4]={position_driver_config::CENTER_DETECT_MIN_V,
      position_driver_config::CENTER_DETECT_MIN_V,position_driver_config::CENTER_DETECT_MIN_V,
      position_driver_config::CENTER_DETECT_MIN_V};
  if (TapeSearchController::Centered(white,true) || TapeSearchController::Centered(partial,true) ||
      TapeSearchController::Centered(allOnTape,false) || TapeSearchController::Centered(invalid,true) ||
      !TapeSearchController::Centered(allOnTape,true) || !TapeSearchController::Centered(atThreshold,true) ||
      TapeSearchController::Centered(below,true)) return false;
  const double tapeLeft[4]={4.998,4.998,white[2],white[3]};
  const double tapeRight[4]={white[0],white[1],4.998,4.998};
  if (TapeSearchController::LateralBalance(tapeLeft)<=0 || TapeSearchController::LateralBalance(tapeRight)>=0 ||
      !TapeSearchController::SeesTape(tapeLeft,true) || TapeSearchController::SeesTape(invalid,true)) return false;
  // Algebraic frame checks only: no robot dynamics or trajectory simulation.
  const double distance=position_driver_config::BACKWARD_AFTER_TAPE_MM;
  for (double heading:{0.0,-90.0,90.0,180.0}) {
    const RobotPose start={1000,1000,heading*robot_geometry::PI/180};
    const double speed=std::fabs(motor_output::TapeTranslation(-1,1,0).leftMMps);
    const auto drive=motor_output::TapeTranslation(-1,1,0);
    const ArenaPoint request={drive.forwardMMps,drive.leftMMps};
    if (request.y!=-speed || request.x!=0) return false;
    const double angle=start.headingRad+robot_geometry::PI/2;
    const double worldX=std::cos(angle)*request.x-std::sin(angle)*request.y;
    const double worldY=std::sin(angle)*request.x+std::cos(angle)*request.y;
    // The fixed body-right request has the correct arena projection at every heading.
    if (std::fabs(worldX*std::cos(start.headingRad)+worldY*std::sin(start.headingRad)-speed)>1e-6) return false;
    const auto target=BackwardGoal(start,distance);
    if (std::fabs(std::hypot(target.x_MM-start.x_MM,target.y_MM-start.y_MM)-distance)>1e-6 ||
        target.headingRad!=start.headingRad) return false;
    if ((heading==0 && target.y_MM>=start.y_MM) || (heading==-90 && target.x_MM>=start.x_MM) ||
        (heading==90 && target.x_MM<=start.x_MM) || (heading==180 && target.y_MM<=start.y_MM)) return false;
  }
  return true;
}
static_assert(TapeCenterAndRetreatGeometry(),"Only the fresh full-black pattern finishes tape; partial tape guides recovery, and retreat stays robot-relative");
static_assert(position_driver_config::BACKWARD_AFTER_TAPE_MM==150,
    "Each storage tape task retreats 150 mm without an automatic Z target");
constexpr bool BothStorageTapeTasksAreMirrored() {
  using namespace position_driver_config;
  if (TapeSeekDirection(TAPE_STORAGE_1)!=-1 || TapeSeekDirection(TAPE_STORAGE_3)!=1 ||
      TapeSeekDirection(DELIVERY_SLOTS_RIGHT)!=0 || TapeSeekDirection(DELIVERY_SLOTS_LEFT)!=0) return false;
  const double a=TAPE_STORAGE_1.headingDeg*robot_geometry::PI/180,b=TAPE_STORAGE_3.headingDeg*robot_geometry::PI/180;
  const double x1=-std::cos(a)*TapeSeekDirection(TAPE_STORAGE_1),y1=-std::sin(a)*TapeSeekDirection(TAPE_STORAGE_1);
  const double x3=-std::cos(b)*TapeSeekDirection(TAPE_STORAGE_3),y3=-std::sin(b)*TapeSeekDirection(TAPE_STORAGE_3);
  if (std::fabs(x1)>1e-9 || std::fabs(x3)>1e-9 || y1>=0 || y3>=0) return false;
  const auto retreat1=BackwardGoal({TAPE_STORAGE_1.xMM,TAPE_STORAGE_1.yMM,a},BACKWARD_AFTER_TAPE_MM);
  const auto retreat3=BackwardGoal({TAPE_STORAGE_3.xMM,TAPE_STORAGE_3.yMM,b},BACKWARD_AFTER_TAPE_MM);
  return std::fabs(retreat1.x_MM-350)<1e-9 && std::fabs(retreat3.x_MM-1650)<1e-9;
}
static_assert(BothStorageTapeTasksAreMirrored(),"Only ST1/ST3 run tape tasks; their initial searches and 150mm backward retreats are physically mirrored");

constexpr bool MeasuredFootprintAndLeftCorridorFit() {
  const double eastHeading=-robot_geometry::PI/2;
  if (std::fabs(navigation_detail::FootprintSupport(eastHeading,1,0)-robot_bounds_config::FRONT_MM)>1e-9 ||
      std::fabs(navigation_detail::FootprintSupport(eastHeading,-1,0)-robot_bounds_config::REAR_MM)>1e-9 ||
      std::fabs(navigation_detail::FootprintSupport(eastHeading,0,1)-robot_bounds_config::LEFT_MM)>1e-9 ||
      std::fabs(navigation_detail::FootprintSupport(0,0,1)-robot_bounds_config::FRONT_MM)>1e-9) return false;
  const auto clear=position_driver_config::LEFT_CLEARANCE;
  const auto storage=position_driver_config::LEFT_STORAGE_APPROACH;
  for (double yawError:{-10.0,0.0,10.0}) {
    const double angle=(clear.headingDeg+yawError)*robot_geometry::PI/180;
    if (clear.xMM-navigation_detail::FootprintSupport(angle,-1,0)<robot_bounds_config::CLEARANCE_MM ||
        clear.xMM+navigation_detail::FootprintSupport(angle,1,0)+robot_bounds_config::CLEARANCE_MM>
            arena_config::HORIZONTAL_WALL_MIN_X_MM) return false;
  }
  return storage.xMM-navigation_detail::FootprintSupport(eastHeading,-1,0)>=robot_bounds_config::CLEARANCE_MM &&
      localization_config::ARENA_HEIGHT_MM-storage.yMM-navigation_detail::FootprintSupport(eastHeading,0,1)>=robot_bounds_config::CLEARANCE_MM;
}
static_assert(MeasuredFootprintAndLeftCorridorFit(),"Measured footprint fits left clearance at +/-10 degrees and the storage approach");

constexpr bool AutonomousNeutralWheelDoesNotCauseSteering() {
  const double floor=wheel_drive_config::MIN_RUNNING_OUTPUT;
  const int floorPercent=static_cast<int>(std::ceil(floor*100-1e-9));
  double forward[3]={0.02,0.0002,-0.02};
  motor_output::PrepareAutonomousVector(forward,0.9);
  if (forward[1]!=0 || motor_output::WheelTitanPercent(0,forward[0],0.9)!=-floorPercent ||
      motor_output::WheelTitanPercent(2,forward[2],0.9)!=floorPercent) return false;
  double lateral[3]={0.05,-0.1,0.05};
  motor_output::PrepareAutonomousVector(lateral,0.9);
  if (std::fabs(lateral[0]-floor)>1e-9 || std::fabs(lateral[1]+2*floor)>1e-9 ||
      std::fabs(lateral[2]-floor)>1e-9) return false;
  double yaw[3]={0.01,0.01,0.01};
  motor_output::PrepareAutonomousVector(yaw,0.9);
  for (double value:yaw) if (std::fabs(value-floor)>1e-9) return false;
  return true;
}
static_assert(AutonomousNeutralWheelDoesNotCauseSteering(),
              "Near-neutral Auto wheels stay off; forward, lateral and yaw retain the configured minimum and ratios");

constexpr bool GlobalFloorReachesFinalOutput() {
  const double turnFloor=wheel_drive_config::MIN_RUNNING_OUTPUT;
  double yaw[3]={0.001,0.001,0.001};
  motor_output::PrepareAutonomousVector(yaw,0.9,turnFloor);
  const int expected=static_cast<int>(std::ceil(turnFloor*100-1e-9));
  for (int wheel=0;wheel<3;++wheel) {
    if (std::fabs(yaw[wheel]-turnFloor)>1e-9 ||
        std::abs(motor_output::WheelTitanPercent(wheel,yaw[wheel],0.9))!=expected ||
        std::abs(motor_output::WheelTitanPercent(wheel,0.001,0.9))!=expected ||
        motor_output::WheelTitanPercent(wheel,0,0.9,turnFloor)!=0 ||
        motor_output::WheelTitanPercent(wheel,0.1,turnFloor-0.01,turnFloor)!=0) return false;
  }
  return true;
}
static_assert(GlobalFloorReachesFinalOutput(),"The 12% global floor reaches vector scaling and final Titan IO with no higher rotation/manual floor; neutral/caps still win");

// Mounts use body +X forward/+Y left, not the drawing's +Y forward/+X right.
constexpr bool RearAndSideSensorGeometry() {
  const auto left=localization_config::RANGE_SENSOR_MOUNTS[0];
  const auto rearLeft=localization_config::RANGE_SENSOR_MOUNTS[1];
  const auto right=localization_config::RANGE_SENSOR_MOUNTS[2];
  const auto rearRight=localization_config::RANGE_SENSOR_MOUNTS[3];
  return left.mountX_MM==-113 && left.mountY_MM==63 && left.beamAngleDeg==90 &&
      right.mountX_MM==-113 && right.mountY_MM==-63 && right.beamAngleDeg==-90 &&
      rearLeft.mountX_MM==-83 && rearLeft.mountY_MM==86.4 && rearLeft.beamAngleDeg==180 &&
      rearRight.mountX_MM==-83 && rearRight.mountY_MM==-86.4 && rearRight.beamAngleDeg==180 &&
      rearLeft.mountY_MM-rearRight.mountY_MM==172.8 &&
      localization_config::SONARS[0].triggerDio==2 && localization_config::SONARS[0].echoDio==3 &&
      localization_config::SONARS[1].triggerDio==0 && localization_config::SONARS[1].echoDio==1;
}
static_assert(RearAndSideSensorGeometry(),"Rear-left/right retain FlexDIO 2-3/0-1 and both offsets; side IRs include their rearward displacement");

// Static observations at the six configured task locations. This checks the
// production ray/wall functions analytically, without a moving robot model.
constexpr bool KnownCourtReferenceExamples() {
  const double halfPi=robot_geometry::PI/2;
  const RobotPose poses[]={{1000,900,-halfPi},{270,1750,-halfPi},{1700,1700,halfPi},
      {300,400,0},{1700,400,halfPi},{500,1760,-halfPi},
      {position_driver_config::DELIVERY_SLOTS_RIGHT.xMM,position_driver_config::DELIVERY_SLOTS_RIGHT.yMM,
          position_driver_config::DELIVERY_SLOTS_RIGHT.headingDeg*robot_geometry::PI/180},
      {position_driver_config::DELIVERY_SLOTS_LEFT.xMM,position_driver_config::DELIVERY_SLOTS_LEFT.yMM,
          position_driver_config::DELIVERY_SLOTS_LEFT.headingDeg*robot_geometry::PI/180}};
  const double walls[][2]={{0,1200},{0,2000},{2000,2000},{0,0},{2000,0},{0,2000},
      {position_driver_config::DELIVERY_SLOTS_RIGHT.wallXMM,position_driver_config::DELIVERY_SLOTS_RIGHT.wallYMM},
      {position_driver_config::DELIVERY_SLOTS_LEFT.wallXMM,position_driver_config::DELIVERY_SLOTS_LEFT.wallYMM}};
  // left IR, rear-left sonar, right IR, rear-right sonar; face-to-wall mm.
  const double expected[][4]={{237,917,837,917},{187,187,1687,187},{1637,217,237,217},
      {237,317,1637,317},{337,217,1537,217},{177,417,1697,417},
      {437,217,1437,217},{1437,217,437,217}};
  for (unsigned row=0;row<sizeof(poses)/sizeof(poses[0]);++row) {
    bool observable[2]={false,false};
    for (int sensor=0;sensor<4;++sensor) {
      const auto ray=navigation_detail::SensorRay(poses[row],sensor);
      const auto hit=navigation_detail::KnownWall(ray);
      if (hit.axis<0 || std::fabs(hit.distance-expected[row][sensor])>1e-6) return false;
      const bool ir=sensor==0 || sensor==2;
      const bool usable=hit.distance>=(ir?localization_config::IR_MIN_RANGE_MM:localization_config::SONAR_MIN_RANGE_MM) &&
          hit.distance<=(ir?localization_config::IR_MAX_RANGE_MM:localization_config::SONAR_MAX_RANGE_MM);
      if (usable && hit.wall==walls[row][hit.axis]) observable[hit.axis]=true;
    }
    if (!observable[0] || !observable[1]) return false;
  }
  // Near the centre, north-facing side IR sees beyond its useful range when
  // its ray misses the finite horizontal wall. It must not invent a reference.
  const auto outside=navigation_detail::KnownWall(navigation_detail::SensorRay({1500,900,-halfPi},0));
  return outside.axis==1 && outside.wall==2000 && outside.distance>localization_config::IR_MAX_RANGE_MM;
}
static_assert(KnownCourtReferenceExamples(),"Known task poses have X/Y wall views within sensor range; the finite wall must not extend across the court");

constexpr bool ObliqueRearReferenceAndClearanceGeometry() {
  const double heading=30*robot_geometry::PI/180;
  for (int sensor:{1,3}) {
    const auto ray=navigation_detail::SensorRay({500,700,heading},sensor);
    const auto hit=navigation_detail::KnownWall(ray,navigation_config::STOP_REFERENCE_MIN_COMPONENT);
    const double lateral=sensor==1?86.4:-86.4;
    const double measured=(720-83*std::cos(heading)-lateral*std::sin(heading))/std::cos(heading);
    const double correction=-ray.origin[1]-measured*ray.direction[1];
    if (hit.axis!=1 || hit.wall!=0 || std::fabs(correction-20)>1e-6) return false;
    // Moving references deliberately require a more perpendicular beam.
    if (navigation_detail::KnownWall(ray).axis!=-1) return false;
  }
  for (double degrees:{0.0,-90.0,90.0,180.0,30.0}) {
    const RobotPose pose={500,700,degrees*robot_geometry::PI/180};
    for (int sensor=0;sensor<4;++sensor) {
      const auto ray=navigation_detail::SensorRay(pose,sensor);
      const bool ir=sensor==0 || sensor==2;
      const double distance=navigation_detail::ProjectedRangeFromCentre(ray,250,pose.x_MM,pose.y_MM);
      if (std::fabs(distance-(250+(ir?63:83)))>1e-6) return false;
      const double support=navigation_detail::FootprintSupport(pose.headingRad,ray.direction[0],ray.direction[1]);
      if (std::fabs(support-200)>1e-6) return false;
    }
  }
  return true;
}
static_assert(ObliqueRearReferenceAndClearanceGeometry(),"Both rear lateral offsets affect oblique references; clearance uses the sensor face plus 83/63 mm, at every heading");

constexpr bool RearWallHeadingSignsAndLimits() {
  const double pi=robot_geometry::PI,spacing=localization_config::SONAR_SPACING_MM;
  for (int axis=0;axis<2;++axis) for (int side:{-1,1}) {
    const double normal=axis==0?(side<0?-pi/2:pi/2):(side<0?0:pi);
    for (double degrees:{-10.0,-3.0,0.0,3.0,10.0}) {
      const double angle=degrees*pi/180;
      const double estimate=navigation_detail::RearWallHeading(600,600+spacing*std::tan(angle),axis,side);
      if (std::fabs(std::sin(estimate-normal-angle))>1e-9 || std::cos(estimate-normal-angle)<0) return false;
      // Common stand-off/depth changes cannot create an angle difference.
      const double farther=navigation_detail::RearWallHeading(1000,1000+spacing*std::tan(angle),axis,side);
      if (std::fabs(estimate-farther)>1e-9) return false;
    }
  }
  const double maxError=navigation_config::SONAR_HEADING_MAX_DIFFERENCE_DEG*pi/180;
  const double limit=navigation_config::SONAR_HEADING_MAX_STEP_DEG*pi/180;
  return navigation_detail::RearHeadingStep(0)==0 &&
      navigation_detail::RearHeadingStep(0.5*navigation_config::SONAR_HEADING_DEADBAND_DEG*pi/180)==0 &&
      navigation_detail::RearHeadingStep(maxError+pi/180)==0 &&
      std::fabs(navigation_detail::RearHeadingStep(maxError))<=limit &&
      std::fabs(navigation_detail::RearHeadingStep(-maxError))<=limit &&
      navigation_detail::RearHeadingStep(maxError)>=0 && navigation_detail::RearHeadingStep(-maxError)<=0;
}
static_assert(RearWallHeadingSignsAndLimits(),"Rear range difference has correct CCW sign against all walls, handles +/-180, ignores common range and obeys bounded correction/deadband");

static_assert(GoalNavigationRoutine::StationaryForReference(true,0,0,0) &&
              !GoalNavigationRoutine::StationaryForReference(false,0,0,0) &&
              !GoalNavigationRoutine::StationaryForReference(true,heading_control_config::STATIONARY_SPEED_MMPS+1,0,0) &&
              !GoalNavigationRoutine::StationaryForReference(true,0,heading_control_config::STATIONARY_SPEED_MMPS+1,0) &&
              !GoalNavigationRoutine::StationaryForReference(true,0,0,(heading_control_config::STATIONARY_YAW_DPS+1)*robot_geometry::PI/180) &&
              !GoalNavigationRoutine::StationaryForReference(true,std::numeric_limits<double>::infinity(),0,0),
              "A global reference requires zero chassis PWM plus finite stationary encoder translation and gyro yaw");

constexpr bool QuietPoseWindowRejectsCreep() {
  const RobotPose pose={500,700,robot_geometry::PI};
  StoppedPoseWindow quiet;
  const double interval=navigation_config::STOP_POSE_STABLE_S;
  if (quiet.Update(pose,0,true) || quiet.Update(pose,interval/2,true)) return false;
  if (!quiet.Update(pose,interval+0.001,true)) return false;
  const RobotPose creep={pose.x_MM+1.1*navigation_config::STOP_POSE_POSITION_EPS_MM,pose.y_MM,pose.headingRad};
  if (quiet.Update(creep,interval+0.02,true)) return false;
  if (quiet.Update(creep,2*interval+0.03,false)) return false; // power or motion resets the clock
  if (quiet.Update(creep,3*interval+0.04,true)) return false;
  const RobotPose wrapped={pose.x_MM,pose.y_MM,-robot_geometry::PI};
  if (!StoppedPoseWindow::Within(pose,wrapped)) return false;
  const RobotPose rotated={pose.x_MM,pose.y_MM,
      pose.headingRad+2*navigation_config::STOP_POSE_HEADING_EPS_DEG*robot_geometry::PI/180};
  return !StoppedPoseWindow::Within(pose,rotated);
}
static_assert(QuietPoseWindowRejectsCreep(),"Wall capture needs a full quiet raw-pose window, not merely a low speed sample");
