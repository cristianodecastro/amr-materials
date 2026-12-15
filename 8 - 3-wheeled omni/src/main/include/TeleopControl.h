#pragma once

#include <cmath>
#include <algorithm>
#include "RobotConfig.h"

// Shared Teleop/Autonomous lift policy. Positive output and increasing counts
// mean UP. End switches stop only M3, never the omni drive.
class LiftController {
 public:
  constexpr void Stop() {
    output_=0; blockedUp_=blockedDown_=false; status_="Lift stopped";
  }
  static constexpr double LimitOutput(int direction,bool upper,bool lower) {
    if ((upper && lower) || (direction>0 && upper) || (direction<0 && lower)) return 0;
    return direction>0?lift_config::UP_OUTPUT:(direction<0?-lift_config::DOWN_OUTPUT:0);
  }
  constexpr void Update(bool allowed,int direction,bool upper,bool lower,double count,double now) {
    const bool stopped=output_==0;
    output_=0;
    ObserveEncoder(stopped,upper,lower,count,now);
    if (!allowed) { Stop(); status_="Disabled/disconnected: lift stopped"; return; }
    if (upper && lower) { Stop(); status_="Both lift limits pressed: lift stopped"; return; }
    if (!direction) { Stop(); return; }
    // Endpoint contact cannot restart the same held command if the switch bounces.
    // Release the command or request retreat to clear this directional latch.
    if (direction>0) { blockedDown_=false; if (upper) blockedUp_=true; }
    else { blockedUp_=false; if (lower) blockedDown_=true; }
    if ((direction>0 && blockedUp_) || (direction<0 && blockedDown_)) {
      status_=direction>0?"Upper limit reached":"Bottom limit reached"; return;
    }
    output_=LimitOutput(direction,upper,lower);
    status_=direction>0?"Lift moving up":"Lift moving down";
  }
  constexpr void ObserveEncoder(bool stopped,bool upper,bool lower,double count,double now) {
    if (Finite(count) && Finite(now) && !(upper && lower)) {
      if (Observe(lower,stopped,count,now,lowerStable_,lowerRaw_,haveLower_)) { upperAnchor_=false; lowerInferred_=false; }
      if (Observe(upper,stopped,count,now,upperStable_,upperRaw_,haveUpper_)) upperAnchor_=true;
      previousObservedCount_=count;
    } else lowerStable_=upperStable_=-1;
  }
  constexpr double Output() const { return output_; }
  constexpr int Direction() const { return output_>0?1:(output_<0?-1:0); }
  constexpr const char* Status() const { return status_; }
  constexpr bool HasLowerReference() const { return haveLower_; }
  constexpr bool HasStroke() const { return calibratedStroke_>0 || (haveLower_ && !lowerInferred_ && haveUpper_ && upperRaw_>lowerRaw_); }
  constexpr double FromBottom(double raw) const { return haveLower_?raw-lowerRaw_:-1; }
  constexpr double HeightMM(double raw) const {
    if (!haveLower_) return -1;
    // Each real endpoint reanchors height; the configured mm/count slope stays
    // fixed. Moving away from top remains continuous instead of snapping back
    // to a bottom-only estimate after the upper switch releases.
    return upperAnchor_?lift_config::TRAVEL_MM+(raw-upperRaw_)*lift_config::MM_PER_ENCODER_COUNT:
        FromBottom(raw)*lift_config::MM_PER_ENCODER_COUNT;
  }
  constexpr double StrokeCounts() const { return calibratedStroke_>0?calibratedStroke_:(HasStroke()?upperRaw_-lowerRaw_:-1); }
  constexpr void SetCalibratedStroke(double counts) { if (Finite(counts) && counts>0) calibratedStroke_=counts; }
  constexpr void ReferenceUpper(double raw) {
    if (!Finite(raw)) return;
    upperRaw_=raw; haveUpper_=true; upperAnchor_=true;
    if (!haveLower_ || lowerInferred_) {
      // The short startup cycle does not visit bottom. Use the user-measured
      // 3806-count course for the numeric zero without claiming a new stroke measurement.
      lowerRaw_=raw-lift_config::FULL_STROKE_COUNTS; haveLower_=true; lowerInferred_=true;
    }
  }
 private:
  static constexpr bool Finite(double x) { return x==x && x>-1e15 && x<1e15; }
  constexpr bool Observe(bool pressed,bool stopped,double raw,double now,double& since,double& reference,bool& known) {
    if (!pressed || !stopped) { since=-1; return false; }
    if (since<0 || raw!=previousObservedCount_) since=now;
    if (now-since>=lift_config::ENDPOINT_SETTLE_S) { reference=raw; known=true; return true; }
    return false;
  }
  double output_=0,calibratedStroke_=-1;
  double lowerRaw_=0,upperRaw_=0,lowerStable_=-1,upperStable_=-1,previousObservedCount_=0;
  bool blockedUp_=false,blockedDown_=false,haveLower_=false,haveUpper_=false,upperAnchor_=false,lowerInferred_=false;
  const char* status_="Lift stopped";
};

// Normal Z control, independent of chassis/IMU. Calibration bypasses this ramp.
class LiftPositionController {
 public:
  constexpr void Stop() {
    active_=reached_=havePosition_=endpointContact_=false; output_=ramp_=velocity_=settledFor_=0; blockedJog_=0; status_="Lift stopped";
    integral_.Reset();
  }
  constexpr void StopAt(double height) {
    Stop();
    if (Finite(height)) target_=height<0?0:(height>lift_config::TRAVEL_MM?lift_config::TRAVEL_MM:height);
  }
  constexpr bool MoveTo(double target) {
    if (!Finite(target) || target<0 || target>lift_config::TRAVEL_MM) {
      Stop(); status_="Lift target outside configured travel"; return false;
    }
    if (active_ && target==target_ && !reached_ && !endpointContact_) return true;
    target_=target; active_=true; reached_=endpointContact_=false; settledFor_=0; status_="Moving to lift height";
    integral_.Reset();
    return true;
  }
  constexpr void Update(bool allowed,bool referenced,double position,bool upper,bool lower,double dt) {
    if (!allowed) { Stop(); return; }
    if (!active_) { output_=ramp_=0; integral_.Reset(); return; }
    if (!referenced || !Finite(position)) { Stop(); status_="Home lift first: calibrate or jog down"; return; }
    if (!StepValid(dt)) { Stop(); status_="Invalid lift control interval"; return; }
    if (upper && lower) { Stop(); status_="Both lift limits pressed"; return; }
    const double step=dt>lift_config::MAX_CONTROL_STEP_S?lift_config::MAX_CONTROL_STEP_S:dt;
    const bool topTarget=target_==lift_config::TRAVEL_MM,bottomTarget=target_==0;
    const bool endpointPressed=(topTarget && upper) || (bottomTarget && lower);
    if (endpointPressed) endpointContact_=true;
    if (endpointContact_) {
      // Stop on first contact and never restart into a bouncing end switch.
      output_=ramp_=velocity_=0; havePosition_=false;
      integral_.Reset();
      settledFor_=endpointPressed?settledFor_+step:0;
      reached_=endpointPressed && settledFor_>=lift_config::POSITION_SETTLE_S;
      status_=reached_?"Lift endpoint reached":(topTarget?"Upper switch contacted":"Bottom switch contacted");
      return;
    }
    if (havePosition_) {
      const double sample=(position-previousPosition_)/dt;
      velocity_+=step/(lift_config::VELOCITY_FILTER_S+step)*(sample-velocity_);
    }
    previousPosition_=position; havePosition_=true;
    const double measuredError=target_-position;
    // Encoder tolerance cannot complete a physical endpoint task, or reverse
    // it merely because the estimated height has crossed 0/200 before contact.
    const double endpointError=lift_config::POSITION_TOLERANCE_MM+1;
    const double error=topTarget?(measuredError>endpointError?measuredError:endpointError):
        (bottomTarget?(measuredError<-endpointError?measuredError:-endpointError):measuredError);
    if (!topTarget && !bottomTarget && Abs(error)<=lift_config::POSITION_TOLERANCE_MM) {
      output_=ramp_=0; settledFor_+=step;
      integral_.Reset();
      status_="Lift settling at target";
      if (settledFor_>=lift_config::POSITION_SETTLE_S) {
        reached_=true; status_="Lift target reached";
      }
      return;
    }
    settledFor_=0; reached_=false;
    if ((error>0 && upper) || (error<0 && lower)) {
      Stop(); status_=error>0?"Upper limit reached":"Bottom limit reached"; return;
    }
    // Velocity feedback damps approach; it never commands travel away from the
    // target just to brake. I is bounded and freezes against the duty cap.
    const double base=lift_config::POSITION_KP*error-lift_config::VELOCITY_KD*velocity_;
    const double cap=error>0?lift_config::UP_OUTPUT:lift_config::DOWN_OUTPUT;
    double desired=base+integral_.Update(error,step,lift_config::POSITION_KI,
        lift_config::POSITION_I_LIMIT_OUTPUT,base,cap);
    if (desired*error<=0) { desired=0; integral_.Reset(); }
    ApplyRamp(desired,step,upper,lower);
    status_="Moving to lift height";
  }
  // Unreferenced manual jogging permits finding bottom without inventing Z=0.
  constexpr void JogUnreferenced(bool allowed,int direction,bool upper,bool lower,double dt) {
    active_=reached_=false; havePosition_=false;
    integral_.Reset();
    if (!allowed || !StepValid(dt) || !direction || (upper && lower)) { Stop(); return; }
    if (blockedJog_!=direction) blockedJog_=0;
    if ((direction>0 && upper) || (direction<0 && lower)) blockedJog_=direction;
    if (blockedJog_==direction) {
      output_=ramp_=0; status_=direction>0?"Upper limit reached":"Bottom limit reached"; return;
    }
    const double step=dt>lift_config::MAX_CONTROL_STEP_S?lift_config::MAX_CONTROL_STEP_S:dt;
    ApplyRamp(direction>0?lift_config::UP_OUTPUT:-lift_config::DOWN_OUTPUT,step,upper,lower);
    status_="Jogging: find bottom to zero height";
  }
  constexpr bool Active() const { return active_; }
  constexpr bool Reached() const { return reached_; }
  constexpr double TargetMM() const { return target_; }
  constexpr double Output() const { return output_; }
  constexpr const char* Status() const { return status_; }
 private:
  static constexpr double Abs(double x) { return x<0?-x:x; }
  static constexpr bool Finite(double x) { return x==x && x>-1e15 && x<1e15; }
  static constexpr bool StepValid(double dt) { return Finite(dt) && dt>0 && dt<=0.5; }
  constexpr void ApplyRamp(double desired,double dt,bool upper,bool lower) {
    const double cap=desired>=0?lift_config::UP_OUTPUT:lift_config::DOWN_OUTPUT;
    if (Abs(desired)>cap) desired=desired>0?cap:-cap;
    if (desired!=0 && Abs(desired)<lift_config::MIN_RUNNING_OUTPUT)
      desired=desired>0?lift_config::MIN_RUNNING_OUTPUT:-lift_config::MIN_RUNNING_OUTPUT;
    // Reverse through a true zero; minimum electrical duty must not trap a
    // decelerating internal ramp at 15% forever.
    const bool reversing=ramp_*desired<0;
    const double toward=reversing?0:desired;
    const double rate=Abs(toward)<Abs(ramp_)?lift_config::OUTPUT_FALL_PER_S:lift_config::OUTPUT_RISE_PER_S;
    const double change=rate*dt;
    if (ramp_<toward) ramp_=ramp_+change<toward?ramp_+change:toward;
    else if (ramp_>toward) ramp_=ramp_-change>toward?ramp_-change:toward;
    output_=ramp_;
    if (desired==0 || reversing) {
      if (Abs(output_)<lift_config::MIN_RUNNING_OUTPUT) output_=0;
    } else if (output_!=0 && Abs(output_)<lift_config::MIN_RUNNING_OUTPUT)
      output_=output_>0?lift_config::MIN_RUNNING_OUTPUT:-lift_config::MIN_RUNNING_OUTPUT;
    if ((upper && output_>0) || (lower && output_<0) || (upper && lower)) output_=ramp_=0;
  }
  double target_=lift_config::DEFAULT_HEIGHT_MM,output_=0,ramp_=0,velocity_=0,previousPosition_=0,settledFor_=0;
  bool active_=false,reached_=false,havePosition_=false,endpointContact_=false;
  IntegralCorrection integral_;
  int blockedJog_=0;
  const char* status_="Lift stopped";
};
// Constant-PWM calibration: full bottom/top home, or the automatic upper-switch shortcut.
class LiftStrokeCalibration {
 public:
  enum class State { Idle,SeekBottom,BottomSettle,TopBackoff,BackoffSettle,Up,TopSettle,Done,Stopped };
  constexpr bool Start(double now,bool fromUpper=false) {
    if (Running() || !Finite(now)) return false;
    strokeCounts_=-1; baseline_=0; shortTopCycle_=fromUpper; upperReleased_=false;
    Enter(fromUpper?State::TopBackoff:State::SeekBottom,now);
    status_=fromUpper?"Startup upper home: down for configured backoff time":"Homing down at constant calibration PWM";
    return true;
  }
  constexpr void Abort() {
    if (Running()) { state_=State::Stopped; status_="Lift calibration cancelled"; }
  }
  constexpr void Update(bool allowed,bool upper,bool lower,double raw,double now) {
    if (!Running()) return;
    if (!allowed) { Abort(); return; }
    if (!Finite(raw) || !Finite(now)) { Fail("Calibration stopped: invalid encoder/time"); return; }
    if (upper && lower) { Fail("Calibration stopped: both lift limits pressed"); return; }
    const bool settling=state_==State::BottomSettle || state_==State::BackoffSettle || state_==State::TopSettle;
    const double timeout=settling?lift_config::CALIBRATION_SETTLE_TIMEOUT_S:lift_config::CALIBRATION_TRAVEL_TIMEOUT_S;
    if (now<stateSince_ || now-stateSince_>=timeout) {
      Fail(settling?"Calibration stopped: endpoint did not settle":"Calibration stopped: limit not reached within travel timeout"); return;
    }
    if (shortTopCycle_ && !upper) upperReleased_=true;
    if (state_==State::TopBackoff) {
      if (lower) {
        shortTopCycle_=false; // actual bottom contact permits a real full-stroke measurement
        Enter(State::BottomSettle,now); status_="Bottom limit ended startup backoff early";
      } else if (now-stateSince_>=lift_config::STARTUP_TOP_BACKOFF_S) {
        Enter(State::BackoffSettle,now); status_="Startup backoff complete; settling before return";
      }
    } else if (state_==State::SeekBottom && lower) {
      Enter(State::BottomSettle,now); status_="Bottom reached; establishing zero";
    } else if (state_==State::Up && upper) {
      if (shortTopCycle_ && !upperReleased_) { Fail("Upper switch did not release during startup backoff"); return; }
      Enter(State::TopSettle,now); status_="Upper reached; settling encoder";
    } else if (settling) {
      const bool pressed=state_==State::TopSettle?upper:(state_==State::BottomSettle?lower:true);
      if (!pressed) stableSince_=-1;
      else {
        if (stableSince_<0 || raw!=previousRaw_) stableSince_=now;
        if (now-stableSince_>=lift_config::ENDPOINT_SETTLE_S) {
          if (state_==State::BottomSettle || state_==State::BackoffSettle) {
            if (shortTopCycle_ && !upperReleased_) { Fail("Upper switch did not release during startup backoff"); return; }
            baseline_=raw;
            Enter(State::Up,now); status_="Returning up at constant calibration PWM";
          } else {
            if (!shortTopCycle_) {
              const double span=raw-baseline_;
              if (span<=0) { Fail("Calibration stopped: upward encoder delta must be positive"); return; }
              strokeCounts_=span;
            }
            state_=State::Done;
            status_=shortTopCycle_?"Upper limit re-homed; configured course retained":"Calibration complete at upper limit";
          }
        }
      }
    }
    previousRaw_=raw;
  }
  constexpr bool Running() const { return state_==State::SeekBottom || state_==State::BottomSettle ||
      state_==State::TopBackoff || state_==State::BackoffSettle || state_==State::Up || state_==State::TopSettle; }
  constexpr bool Complete() const { return state_==State::Done; }
  constexpr bool UpperHomeOnly() const { return Complete() && shortTopCycle_; }
  constexpr int Direction() const { return state_==State::Up?1:((state_==State::SeekBottom || state_==State::TopBackoff)?-1:0); }
  constexpr double StrokeCounts() const { return Complete()?strokeCounts_:-1; }
  constexpr const char* Status() const { return status_; }
 private:
  static constexpr bool Finite(double x) { return x==x && x>-1e15 && x<1e15; }
  constexpr void Enter(State state,double now) { state_=state; stateSince_=now; stableSince_=-1; }
  constexpr void Fail(const char* status) { state_=State::Stopped; status_=status; }
  State state_=State::Idle;
  double strokeCounts_=-1,baseline_=0,previousRaw_=0,stateSince_=0,stableSince_=-1;
  bool shortTopCycle_=false,upperReleased_=false;
  const char* status_="Calibration not started";
};
// Keep each button's press independent. Held buttons produce one action, not
// a repeating step. Release after enable/reconnect before accepting a press.
class ServoTeleopController {
 public:
  constexpr void Update(bool allowed,bool present,bool triangle,bool l1,bool r1) {
    enabled_=allowed && present;
    if (!enabled_) { Disarm(); return; }
    if (!triangle) triangleArmed_=true;
    if (!l1) l1Armed_=true;
    if (!r1) r1Armed_=true;
    if (triangleArmed_ && triangle && !previousTriangle_) {
      triangleActive_=!triangleActive_;
      targets_[1]=triangleActive_?servo_config::TRIANGLE_DEG:servo_config::HOME_DEG;
      commanded_[1]=true;
    }
    const int steps=(l1Armed_ && l1 && !previousL1_?1:0)-(r1Armed_ && r1 && !previousR1_?1:0);
    if (steps) {
      targets_[0]+=steps*servo_config::STEP_DEG;
      if (targets_[0]<servo_config::MIN_DEG) targets_[0]=servo_config::MIN_DEG;
      if (targets_[0]>servo_config::MAX_DEG) targets_[0]=servo_config::MAX_DEG;
      commanded_[0]=true;
    }
    previousTriangle_=triangle; previousL1_=l1; previousR1_=r1;
  }
  constexpr void Disarm() {
    enabled_=triangleArmed_=l1Armed_=r1Armed_=false;
    previousTriangle_=previousL1_=previousR1_=false;
  }
  constexpr bool OutputEnabled(int i) const { return enabled_ && i>=0 && i<2 && commanded_[i]; }
  constexpr double TargetDegrees(int i) const { return i>=0 && i<2?targets_[i]:servo_config::HOME_DEG; }
 private:
  bool enabled_=false,triangleActive_=false,triangleArmed_=false,l1Armed_=false,r1Armed_=false;
  bool previousTriangle_=false,previousL1_=false,previousR1_=false,commanded_[2]={false,false};
  double targets_[2]={servo_config::HOME_DEG,servo_config::HOME_DEG};
};
namespace motor_output {
// Titan's CAN command is a whole percentage. Raw capped quantization.
inline constexpr int TitanPercent(double output,double cap) {
  if (!std::isfinite(output) || !std::isfinite(cap) || cap<=0 || cap>1) return 0;
  const int maximum=static_cast<int>(std::floor(cap*100+1e-9));
  const int wanted=static_cast<int>(std::round(std::min(cap,std::fabs(output))*100));
  const int percent=std::min(maximum,wanted);
  return output<0?-percent:percent;
}
// Fixed calibration PWM bypasses the normal running floor; limits still win.
inline constexpr int LiftCalibrationTitanPercent(int direction,bool upper,bool lower) {
  if ((direction!=1 && direction!=-1) || (upper && lower) ||
      (direction>0 && upper) || (direction<0 && lower)) return 0;
  const double duty=direction>0?lift_config::CALIBRATION_UP_OUTPUT:-lift_config::CALIBRATION_DOWN_OUTPUT;
  return TitanPercent(duty,std::fabs(duty));
}
// Normal position control may request a smaller duty than the direction cap.
// Calibration still uses LiftCalibrationTitanPercent's constant configured duty.
inline constexpr int LiftPositionTitanPercent(double output,bool upper,bool lower) {
  if (!std::isfinite(output) || output==0 || (upper && lower) ||
      (output>0 && upper) || (output<0 && lower)) return 0;
  const double cap=output>0?lift_config::UP_OUTPUT:lift_config::DOWN_OUTPUT;
  const double magnitude=std::max(std::fabs(output),lift_config::MIN_RUNNING_OUTPUT);
  return TitanPercent(output>0?magnitude:-magnitude,cap);
}
// One electrical boundary for Teleop and Autonomous: preserve true zero,
// enforce the minimum running duty, then apply wiring polarity. The cap wins:
// if it cannot supply the minimum, stop instead of sending an unusable duty.
inline constexpr int WheelTitanPercent(int wheel,double output,double cap,double runningFloor=wheel_drive_config::MIN_RUNNING_OUTPUT) {
  if (wheel<0 || wheel>=localization_config::WHEEL_COUNT) return 0;
  if (!std::isfinite(output) || output==0 || !std::isfinite(cap) || cap<=0 || cap>1) return 0;
  if (!std::isfinite(runningFloor) || runningFloor<=0 || runningFloor>1) return 0;
  const int minimum=static_cast<int>(std::ceil(runningFloor*100-1e-9));
  const int maximum=static_cast<int>(std::floor(cap*100+1e-9));
  if (maximum<minimum) return 0;
  const double magnitude=std::max(std::fabs(output),minimum/100.0);
  return TitanPercent((output<0?-magnitude:magnitude)*localization_config::WHEEL_MOTOR_SIGN[wheel],cap);
}
inline double TitanSetArgument(int percent) {
  if (percent==0) return 0;
  const double magnitude=std::nextafter(std::fabs(percent)/100.0,1.0);
  return percent<0?-magnitude:magnitude;
}
// Autonomous low-speed vectors must keep their wheel ratios where possible:
// e.g. at a 12% floor lateral travel needs 12/24/12 to preserve its ratios. Bound
// the common increase to VECTOR_PEAK_FLOOR_MULTIPLIER * floor so a tiny wheel cannot boost a
// larger command all the way to the electrical cap. Teleop does not call this.
static_assert(wheel_drive_config::AUTO_NEUTRAL_WHEEL_RATIO>=0 && wheel_drive_config::AUTO_NEUTRAL_WHEEL_RATIO<0.5,
              "Autonomous neutral-wheel ratio must preserve the 1:2 lateral wheel pattern");
inline constexpr void PrepareAutonomousVector(double (&output)[3],double cap,double runningFloor=wheel_drive_config::MIN_RUNNING_OUTPUT) {
  double smallest=1,peak=0;
  for (double x:output) {
    if (!std::isfinite(x)) { for (auto& v:output) v=0; return; }
    peak=std::max(peak,std::fabs(x));
  }
  if (peak==0 || !std::isfinite(cap) || cap<=0) return;
  if (!std::isfinite(runningFloor) || runningFloor<=0 || runningFloor>1) { for (auto& x:output) x=0; return; }
  // Keep approximately neutral wheels off BEFORE common floor scaling; e.g.
  // a nearly cancelled wheel must not become an active minimum-duty wheel. This is a
  // shared vector rule, not a port-specific trim. Teleop never calls it.
  for (auto& x:output) {
    if (std::fabs(x)<wheel_drive_config::AUTO_NEUTRAL_WHEEL_RATIO*peak) x=0;
    if (std::fabs(x)>0) smallest=std::min(smallest,std::fabs(x));
  }
  const double floor=runningFloor;
  const double allowed=std::min(cap,std::max(peak,wheel_drive_config::VECTOR_PEAK_FLOOR_MULTIPLIER*floor));
  const double scale=std::max(1.0,std::min(floor/smallest,allowed/peak));
  for (auto& x:output) x*=scale;
}
}

namespace drive_kinematics {
// All inputs use body +X forward, +Y left, positive yaw CCW. Angles below
// are wheel CENTRE positions; velocity is projected onto each CCW tangent.
inline constexpr double WheelSpeedMMps(int wheel,double forward,double left,double yawRate) {
  const double a=localization_config::WHEEL_ANGLE_DEG[wheel]*robot_geometry::PI/180;
  return -std::sin(a)*forward+std::cos(a)*left+
      localization_config::WHEEL_CENTER_RADIUS_MM[wheel]*yawRate;
}
// Subtract gyro rotation before solving the same tangent projections for XY.
inline bool BodyDisplacement(const double (&wheelMM)[3],double gyroTurn,double& forward,double& left) {
  double xx=0,xy=0,yy=0,bx=0,by=0;
  for (int i=0;i<3;++i) {
    const double a=localization_config::WHEEL_ANGLE_DEG[i]*robot_geometry::PI/180;
    const double x=-std::sin(a),y=std::cos(a);
    const double d=wheelMM[i]-localization_config::WHEEL_CENTER_RADIUS_MM[i]*gyroTurn;
    xx+=x*x; xy+=x*y; yy+=y*y; bx+=x*d; by+=y*d;
  }
  const double determinant=xx*yy-xy*xy;
  if (!std::isfinite(determinant) || std::fabs(determinant)<1e-8) return false;
  forward=(yy*bx-xy*by)/determinant;
  left=(xx*by-xy*bx)/determinant;
  return std::isfinite(forward) && std::isfinite(left);
}
// Count-increment odometry: displacement never depends on an assumed update
// frequency. Actual dt is used only for velocity display and sample checks.
class EncoderGyroOdometry {
 public:
  double HeadingOffsetRad() const { return offset_; }
  void Reset(RobotPose pose,const double (&counts)[3],double yawDeg) {
    pose_=pose; pose_.headingRad=robot_geometry::Wrap(pose.headingRad);
    offset_=robot_geometry::Wrap(pose_.headingRad-robot_geometry::Radians(yawDeg));
    forwardSpeed_=leftSpeed_=0;
    healthy_=robot_geometry::Finite(pose_) && std::isfinite(yawDeg);
    for (int i=0;i<3;++i) { previous_[i]=counts[i]; healthy_=healthy_ && std::isfinite(counts[i]); }
    faultReason_=healthy_?"OK":"Invalid odometry reset";
  }
  bool Update(const double (&counts)[3],double yawDeg,double gyroRateDps,double dt) {
    healthy_=false;
    forwardSpeed_=leftSpeed_=0;
    if (!std::isfinite(dt) || dt<=0) return Reject("Invalid odometry interval");
    if (dt>localization_config::AUTO_MAX_SAMPLE_GAP_S) return Reject("Odometry sample gap exceeds configured limit");
    if (!std::isfinite(yawDeg) || !std::isfinite(gyroRateDps)) return Reject("IMU yaw/rate sample is not finite");
    double wheel[3];
    for (int i=0;i<3;++i) {
      wheel[i]=(counts[i]-previous_[i])*localization_config::WHEEL_ENCODER_SIGN[i]*
          localization_config::ENCODER_MM_PER_COUNT;
      if (!std::isfinite(wheel[i])) return Reject("Encoder sample is not finite");
      if (std::fabs(wheel[i])/dt>wheel_drive_config::MAX_PLAUSIBLE_SPEED_FACTOR*localization_config::MAX_WHEEL_SPEED_MMPS) return Reject("Encoder jump/out-of-range speed");
    }
    const double heading=robot_geometry::Wrap(robot_geometry::Radians(yawDeg)+offset_);
    const double turn=robot_geometry::Wrap(heading-pose_.headingRad);
    double forward=0,left=0;
    if (!BodyDisplacement(wheel,turn,forward,left)) return Reject("Invalid wheel geometry/displacement");
    const double midpoint=robot_geometry::ArenaAngle(pose_.headingRad+turn/2);
    // Exact constant-twist arc integration; sinc tends to one for straight travel.
    const double arc=std::fabs(turn)<1e-8?1.0:std::sin(turn/2)/(turn/2);
    pose_.x_MM+=arc*(std::cos(midpoint)*forward-std::sin(midpoint)*left);
    pose_.y_MM+=arc*(std::sin(midpoint)*forward+std::cos(midpoint)*left);
    pose_.headingRad=heading;
    for (int i=0;i<3;++i) previous_[i]=counts[i];
    forwardSpeed_=forward/dt; leftSpeed_=left/dt;
    healthy_=robot_geometry::Finite(pose_);
    faultReason_=healthy_?"OK":"Odometry pose is not finite";
    return healthy_;
  }
  void CorrectPosition(double dx,double dy) {
    if (std::isfinite(dx) && std::isfinite(dy)) { pose_.x_MM+=dx; pose_.y_MM+=dy; }
  }
  void CorrectHeading(double delta) {
    if (!std::isfinite(delta)) return;
    // Update pose AND gyro-to-arena offset together. The next unchanged IMU
    // sample must not appear as physical rotation or fictitious XY movement.
    pose_.headingRad=robot_geometry::Wrap(pose_.headingRad+delta);
    offset_=robot_geometry::Wrap(offset_+delta);
  }
  const RobotPose& Pose() const { return pose_; }
  bool Healthy() const { return healthy_; }
  const char* FaultReason() const { return faultReason_; }
  double ForwardSpeed() const { return forwardSpeed_; }
  double LeftSpeed() const { return leftSpeed_; }
 private:
  bool Reject(const char* reason) { faultReason_=reason; return false; }
  RobotPose pose_{0,0,0};
  double previous_[3]={},offset_=0,forwardSpeed_=0,leftSpeed_=0;
  bool healthy_=false;
  const char* faultReason_="Not initialized";
};

// Preserve the pre-revision manual pose display. This estimate is observational:
// Teleop steering never consumes it, and Autonomous never reads this state.
class TeleopPoseTelemetry {
 public:
  double HeadingOffsetRad() const { return offset_; }
  void SetPosition(double x,double y) { pose_.x_MM=x; pose_.y_MM=y; }
  void Reset(RobotPose pose,const double (&counts)[3],double yawDeg,double ax,double ay) {
    pose_=pose; offset_=robot_geometry::Wrap(pose.headingRad-robot_geometry::Radians(yawDeg));
    worldX_=worldY_=forwardSpeed_=leftSpeed_=0;
    const bool accel=ValidAcceleration(ax,ay);
    biasX_=accel?ax:0; biasY_=accel?ay:0;
    healthy_=robot_geometry::Finite(pose) && std::isfinite(yawDeg);
    for (int i=0;i<3;++i) { previous_[i]=counts[i]; healthy_=healthy_ && std::isfinite(counts[i]); }
  }
  bool Update(const double (&counts)[3],double yawDeg,double rateDps,double ax,double ay,double dt) {
    namespace c=teleop_odometry_config;
    healthy_=false;
    if (!std::isfinite(dt) || dt<=0 || dt>localization_config::MAX_CONTROL_GAP_S ||
        !std::isfinite(yawDeg) || !std::isfinite(rateDps)) return false;
    double wheel[3],maximum=0;
    for (int i=0;i<3;++i) {
      wheel[i]=(counts[i]-previous_[i])*localization_config::WHEEL_ENCODER_SIGN[i]*localization_config::ENCODER_MM_PER_COUNT;
      const double speed=std::fabs(wheel[i])/dt;
      if (!std::isfinite(speed) || speed>wheel_drive_config::MAX_PLAUSIBLE_SPEED_FACTOR*localization_config::MAX_WHEEL_SPEED_MMPS) return false;
      maximum=std::max(maximum,speed);
    }
    double forward=0,left=0;
    if (!BodyDisplacement(wheel,0,forward,left)) return false;
    const double oldHeading=pose_.headingRad;
    const double prediction=robot_geometry::Wrap(oldHeading+robot_geometry::Radians(rateDps)*dt);
    const double yaw=robot_geometry::Wrap(robot_geometry::Radians(yawDeg)+offset_);
    pose_.headingRad=robot_geometry::Wrap(prediction+c::YAW_AHRS_CORRECTION*robot_geometry::Wrap(yaw-prediction));
    const bool stationary=maximum<=c::ENCODER_STATIONARY_MMPS && std::fabs(rateDps)<=c::GYRO_STATIONARY_DPS;
    const bool accel=ValidAcceleration(ax,ay);
    double dx=accel?ax-biasX_:0,dy=accel?ay-biasY_:0;
    if (stationary && accel) {
      const double gain=dt/(c::ACCEL_BIAS_TRACK_TAU_S+dt);
      biasX_+=gain*dx; biasY_+=gain*dy; dx=ax-biasX_; dy=ay-biasY_;
    }
    const double accelX=std::fabs(dx)<c::ACCEL_DEADBAND_G?0:dx*c::GRAVITY_MM_PER_S2;
    const double accelY=std::fabs(dy)<c::ACCEL_DEADBAND_G?0:dy*c::GRAVITY_MM_PER_S2;
    const double accelAngle=robot_geometry::ArenaAngle(offset_);
    const double predictedX=worldX_+(std::cos(accelAngle)*accelX-std::sin(accelAngle)*accelY)*dt;
    const double predictedY=worldY_+(std::sin(accelAngle)*accelX+std::cos(accelAngle)*accelY)*dt;
    const double midpoint=robot_geometry::ArenaAngle(oldHeading+0.5*robot_geometry::Wrap(pose_.headingRad-oldHeading));
    const double encoderX=(std::cos(midpoint)*forward-std::sin(midpoint)*left)/dt;
    const double encoderY=(std::sin(midpoint)*forward+std::cos(midpoint)*left)/dt;
    const double weight=accel?std::pow(c::ACCEL_VELOCITY_BLEND,dt/localization_config::CONTROL_PERIOD_S):0;
    double correctionX=weight*(predictedX-encoderX),correctionY=weight*(predictedY-encoderY);
    const double correction=std::hypot(correctionX,correctionY);
    if (correction>c::ACCEL_MAX_VELOCITY_CORRECTION_MMPS) {
      correctionX*=c::ACCEL_MAX_VELOCITY_CORRECTION_MMPS/correction;
      correctionY*=c::ACCEL_MAX_VELOCITY_CORRECTION_MMPS/correction;
    }
    worldX_=stationary?0:encoderX+correctionX; worldY_=stationary?0:encoderY+correctionY;
    pose_.x_MM+=worldX_*dt; pose_.y_MM+=worldY_*dt;
    const double angle=robot_geometry::ArenaAngle(pose_.headingRad);
    forwardSpeed_=std::cos(angle)*worldX_+std::sin(angle)*worldY_;
    leftSpeed_=-std::sin(angle)*worldX_+std::cos(angle)*worldY_;
    for (int i=0;i<3;++i) previous_[i]=counts[i];
    healthy_=robot_geometry::Finite(pose_); return healthy_;
  }
  const RobotPose& Pose() const { return pose_; }
  bool Healthy() const { return healthy_; }
  double ForwardSpeed() const { return forwardSpeed_; }
  double LeftSpeed() const { return leftSpeed_; }
 private:
  static bool ValidAcceleration(double x,double y) {
    return std::isfinite(x) && std::isfinite(y) && std::hypot(x,y)<=teleop_odometry_config::ACCEL_MAX_PLAUSIBLE_G;
  }
  RobotPose pose_{0,0,0};
  double previous_[3]={},offset_=0,worldX_=0,worldY_=0,biasX_=0,biasY_=0,forwardSpeed_=0,leftSpeed_=0;
  bool healthy_=false;
};

// All wheel requests share one denominator, preserving the combined
// translation/rotation vector when any motor saturates. Zero rejects input.
inline constexpr double OutputDenominator(const double (&wheelSpeed)[3],
                                           double maxOutput) {
  if (!std::isfinite(maxOutput) || maxOutput <= 0.0 ||
      !std::isfinite(localization_config::MAX_WHEEL_SPEED_MMPS) ||
      localization_config::MAX_WHEEL_SPEED_MMPS <= 0.0) return 0.0;
  if (maxOutput > 1.0) maxOutput = 1.0;
  double largest = localization_config::MAX_WHEEL_SPEED_MMPS;
  for (int wheel = 0; wheel < 3; ++wheel) {
    if (!std::isfinite(wheelSpeed[wheel])) return 0.0;
    const double required = std::fabs(wheelSpeed[wheel]) / maxOutput;
    if (required > largest) largest = required;
  }
  return largest;
}

}  // namespace drive_kinematics

namespace motor_output {
// Tape/retreat ramps use normalized requests before per-wheel calibration.
// Fit yaw into the available wheel headroom instead of boosting the whole
// translation vector to rescue one wheel below the shared running floor.
struct SlowDriveRequest {
  bool valid=false;
  double forwardMMps=0,leftMMps=0,yawRadps=0;
};
inline constexpr SlowDriveRequest SlowTranslation(double forwardDirection,double leftDirection,
    double scale,double requestedYaw,double headroom,
    double cap=localization_config::TELEOP_MAX_MOTOR_OUTPUT) {
  if (!std::isfinite(forwardDirection) || !std::isfinite(leftDirection) ||
      !std::isfinite(scale) || !std::isfinite(requestedYaw) || !std::isfinite(headroom) || headroom<0 ||
      !std::isfinite(cap) || cap<=0 || cap>1 ||
      (forwardDirection==0 && leftDirection==0)) return {};
  const double floor=wheel_drive_config::MIN_RUNNING_OUTPUT;
  double smallest=1e9;
  for (int i=0;i<3;++i) {
    const double coefficient=std::fabs(drive_kinematics::WheelSpeedMMps(i,forwardDirection,leftDirection,0));
    if (coefficient>=1e-6) smallest=std::min(smallest,coefficient);
  }
  if (smallest==1e9) return {};
  scale=std::max(1.0,std::min(1+headroom,scale));
  const double speed=floor/smallest*scale*localization_config::MAX_WHEEL_SPEED_MMPS;
  const double forward=forwardDirection*speed,left=leftDirection*speed;
  double low=-1e6,high=1e6;
  for (int i=0;i<3;++i) {
    const double base=drive_kinematics::WheelSpeedMMps(i,forward,left,0)/localization_config::MAX_WHEEL_SPEED_MMPS;
    const double yawSlope=localization_config::WHEEL_CENTER_RADIUS_MM[i]/localization_config::MAX_WHEEL_SPEED_MMPS;
    if (!std::isfinite(yawSlope) || yawSlope<=0 || std::fabs(base)>cap+1e-9) return {};
    // Only wheels participating in translation need a minimum duty.
    const bool neutral=std::fabs(base)<1e-6;
    const double minimum=neutral?-cap:(base>0?floor:-cap);
    const double maximum=neutral?cap:(base>0?cap:-floor);
    low=std::max(low,(minimum-base)/yawSlope);
    high=std::min(high,(maximum-base)/yawSlope);
  }
  if (low>high+1e-9) return {};
  // Tiny trigonometric roundoff at the exact floor is neutral yaw, not reversal.
  low=std::min(0.0,low); high=std::max(0.0,high);
  return {true,forward,left,std::max(low,std::min(high,requestedYaw))};
}
inline constexpr SlowDriveRequest TapeTranslation(double direction,double scale,double requestedYaw,
    double cap=localization_config::TELEOP_MAX_MOTOR_OUTPUT) {
  if (!std::isfinite(direction)) return {};
  return SlowTranslation(0,direction<0?-1:(direction>0?1:0),scale,requestedYaw,
      position_driver_config::SCAN_TRANSLATION_HEADROOM,cap);
}
// The retreat commands only backward translation. M1 stays neutral.
inline constexpr SlowDriveRequest BackwardTranslation(double scale) {
  return SlowTranslation(-1,0,scale,0,position_driver_config::RETREAT_TRANSLATION_HEADROOM);
}
}  // namespace motor_output

// Driver translation and rotation requests.
// Pure manual-drive logic, shared by the robot and compile-time regression
// checks. Inputs are Driver Station values; outputs are speed requests.
class TeleopDriveController {
 public:
  constexpr void Update(bool motionAllowed, bool connected, double rawX,
                        double rawY, double rawRightX, double dt) {
    if (!connected) {
      Stop("Controller inputs missing - check connection/axes", true);
      return;
    }
    if (!Finite(rawX) || !Finite(rawY) || !Finite(rawRightX) ||
        Abs(rawX) > localization_config::DRIVER_MAX_VALID_AXIS || Abs(rawY) > localization_config::DRIVER_MAX_VALID_AXIS || Abs(rawRightX) > localization_config::DRIVER_MAX_VALID_AXIS ||
        !Finite(dt) || dt < 0.0) {
      Stop("Invalid controller input or timing", true);
      return;
    }
    if (!motionAllowed) {
      Stop("Disabled - select and enable Teleoperated mode", true);
      return;
    }
    const double deadband = localization_config::DRIVER_STICK_DEADBAND;
    if (!(deadband >= 0.0 && deadband < 1.0) ||
        !Positive(localization_config::TELEOP_SPEED_MMPS) ||
        !Positive(localization_config::TELEOP_ACCELERATION_MMPS2) ||
        !Positive(localization_config::TELEOP_MAX_MOTOR_OUTPUT) ||
        localization_config::TELEOP_MAX_MOTOR_OUTPUT > 1.0 ||
        !Positive(localization_config::TELEOP_MAX_YAW_RATE_DPS) ||
        !Positive(localization_config::TELEOP_YAW_ACCELERATION_DPS2) ||
        Abs(localization_config::TELEOP_YAW_SIGN) != 1.0 ||
        Abs(localization_config::DRIVER_RIGHT_X_SIGN) != 1.0 ||
        Abs(localization_config::DRIVER_LEFT_X_SIGN) != 1.0 ||
        Abs(localization_config::DRIVER_LEFT_Y_SIGN) != 1.0) {
      Stop("Invalid teleop configuration", true);
      return;
    }
    const double rawMagnitude = Max(Abs(rawX), Abs(rawY));
    if (!armed_) {
      if (rawMagnitude > deadband || Abs(rawRightX) > deadband) {
        Stop("Center both sticks to arm", true);
        return;
      }
      armed_ = true;
    }
    const double x=Abs(rawX)<=deadband?0:rawX;
    const double y=Abs(rawY)<=deadband?0:rawY;
    const double magnitude=std::hypot(x,y);
    const double seconds = Clamp(dt, 0.0, localization_config::TELEOP_MAX_CONTROL_STEP_S);
    if (magnitude <= deadband) {
      // Neutral translation stops immediately; right-stick rotation is independent.
      forward_MMps_ = 0.0;
      left_MMps_ = 0.0;
    } else {
      const double speed = (Min(1.0, magnitude) - deadband) /
          (1.0 - deadband) * localization_config::TELEOP_SPEED_MMPS;
      const double targetForward = y *
          localization_config::DRIVER_LEFT_Y_SIGN / magnitude * speed;
      const double targetLeft = -x *
          localization_config::DRIVER_LEFT_X_SIGN / magnitude * speed;
      // Limit total vector acceleration, so diagonal starts and direction
      // changes have the same acceleration limit as straight movement.
      const double deltaForward=targetForward-forward_MMps_;
      const double deltaLeft=targetLeft-left_MMps_;
      const double delta=std::hypot(deltaForward,deltaLeft);
      const double step = localization_config::TELEOP_ACCELERATION_MMPS2 * seconds;
      const double fraction=delta>step && delta>0.0?step/delta:1.0;
      forward_MMps_+=deltaForward*fraction;
      left_MMps_+=deltaLeft*fraction;
    }
    // Right stick right = CW, left = CCW. Deflection controls yaw speed.
    const double rotation = Abs(rawRightX)<=deadband?0.0:
        -localization_config::DRIVER_RIGHT_X_SIGN*(rawRightX<0?-1.0:1.0)*
        (Min(1.0,Abs(rawRightX))-deadband)/(1.0-deadband);
    if (rotation == 0.0) {
      yawRate_Radps_ = 0.0;
    } else {
      const double targetYaw = rotation * localization_config::TELEOP_YAW_SIGN *
          localization_config::TELEOP_MAX_YAW_RATE_DPS *
          robot_geometry::PI / 180.0;
      const double step = localization_config::TELEOP_YAW_ACCELERATION_DPS2 *
          robot_geometry::PI / 180.0 * seconds;
      yawRate_Radps_=Approach(yawRate_Radps_,targetYaw,step);
    }
    const bool translating = magnitude > deadband;
    status_ = rotation != 0
        ? (translating ? "Driving and rotating" : "Rotating - right stick")
        : (translating ? "Driving - left stick translation"
                       : "Ready - left stick drive / right stick rotate");
  }

  constexpr bool IsArmed() const { return armed_; }
  constexpr double GetForwardMMps() const { return forward_MMps_; }
  constexpr double GetLeftMMps() const { return left_MMps_; }
  constexpr double GetYawRateRadps() const { return yawRate_Radps_; }
  constexpr const char* GetStatus() const { return status_; }

 private:
  static constexpr double Abs(double x) { return x < 0.0 ? -x : x; }
  static constexpr double Min(double a, double b) { return a < b ? a : b; }
  static constexpr double Max(double a, double b) { return a > b ? a : b; }
  static constexpr double Clamp(double x, double low, double high) {
    return Min(high, Max(low, x));
  }
  static constexpr double Approach(double value,double target,double step) {
    return Abs(target-value)<=step?target:value+Clamp(target-value,-step,step);
  }
  static constexpr bool Finite(double x) {
    return std::isfinite(x) && x >= -1.0e15 && x <= 1.0e15;
  }
  static constexpr bool Positive(double x) { return Finite(x) && x > 0.0; }
  constexpr void Stop(const char* status, bool disarm) {
    forward_MMps_ = left_MMps_ = yawRate_Radps_ = 0.0;
    if (disarm) armed_ = false;
    status_ = status;
  }

  bool armed_ = false;
  double forward_MMps_ = 0.0;
  double left_MMps_ = 0.0;
  double yawRate_Radps_ = 0.0;
  const char* status_ = "Waiting for Control Station";
};

enum class WheelDriveContext { Autonomous, Teleop };

// One instance per wheel. Compare the encoder displacement over the last two
// intervals with the requests actually active during those same intervals.
// At 50 Hz this is a rolling 40 ms estimate, refreshed every control frame.
class WheelVelocityControl {
 public:
  void Reset() { *this=WheelVelocityControl{}; }

  // Select the wheel direction before applying electrical polarity. Straight
  // travel uses opposite curves for M0 and M2 even when chassis yaw is zero.
  static constexpr double Feedforward(int wheel,int sign,double speed) {
    double previousSpeed=0,previousDuty=0;
    for (const auto& row:wheel_drive_config::WHEEL_SAMPLES) {
      const double nextSpeed=sign>0?row.ccw[wheel]:row.cw[wheel];
      if (speed<=nextSpeed) {
        const double fraction=(speed-previousSpeed)/(nextSpeed-previousSpeed);
        return previousDuty+fraction*(row.duty-previousDuty);
      }
      previousSpeed=nextSpeed;
      previousDuty=row.duty;
    }
    // Above the last sample keep the measured offset and the nominal slope.
    return previousDuty+(speed-previousSpeed)/localization_config::MAX_WHEEL_SPEED_MMPS;
  }

  double Regulate(int wheel,double request,double counts,double dt,double cap) {
    using namespace wheel_drive_config;
    using namespace localization_config;
    if (request==0 || cap<MIN_RUNNING_OUTPUT) {
      Reset();
      return 0;
    }
    const int sign=request>0?1:-1;
    // Recover velocity from the normalized mixer output. Apply the measured
    // duty before adding the bounded encoder correction below.
    const double target=std::max(MIN_WHEEL_SPEED_MMPS,std::fabs(request)*MAX_WHEEL_SPEED_MMPS);
    const double base=std::min(cap,std::max(MIN_RUNNING_OUTPUT,Feedforward(wheel,sign,target)));
    if (sign!=direction_ || !(dt>0 && dt<=MAX_SAMPLE_S)) Reset();

    double correction=0;
    if (direction_!=0) {
      const double travel=(counts-lastCounts_)*WHEEL_ENCODER_SIGN[wheel]*ENCODER_MM_PER_COUNT*sign;
      const double errorMM=lastTarget_*dt-travel;
      if (previousDt_>0) {
        const double error=(previousErrorMM_+errorMM)/(previousDt_+dt);
        const double low=std::max(-MAX_FEEDBACK,MIN_RUNNING_OUTPUT-base);
        const double high=std::min(MAX_FEEDBACK,cap-base);
        const double p=VELOCITY_KP*error;
        // Integrate only one tick of the overlapping window. Freeze the
        // integral when the correction would push further into saturation.
        const double candidate=integral_+VELOCITY_KI*error*dt;
        if ((error>0 && p+candidate<=high) || (error<0 && p+candidate>=low))
          integral_=candidate;
        correction=std::max(low,std::min(high,p+integral_));
      }
      previousErrorMM_=errorMM;
      previousDt_=dt;
    }
    direction_=sign;
    lastCounts_=counts;
    lastTarget_=target;
    return sign*(base+correction);
  }

 private:
  int direction_=0;
  double lastCounts_=0,lastTarget_=0,previousErrorMM_=0,previousDt_=0,integral_=0;
};
// Both modes use the same proportional mixer; only the chassis request is ramped.
class WheelDriveController {
 public:
  constexpr void UpdateAutonomous(const double (&desired)[3],const double (&counts)[3],double dt,double maxOutput) {
    // Position integration already used the real elapsed interval. After a
    // bounded late sample, rebaseline only this speed/direction monitor so
    // accumulated counts are not divided by a fictitious 20 ms interval.
    if (!fault_ && Finite(dt) && dt>wheel_drive_config::MAX_SAMPLE_S && dt<=localization_config::AUTO_MAX_SAMPLE_GAP_S) {
      Reset(); Update(desired,counts,localization_config::CONTROL_PERIOD_S,maxOutput,true);
    } else Update(desired,counts,dt,maxOutput,true);
  }
  constexpr void Reset() { *this=WheelDriveController{}; }
  constexpr void Update(const double (&desired)[3],const double (&counts)[3],double dt,double maxOutput,bool autonomous=false) {
    if (fault_) return;
    if (!Finite(dt) || dt<=0 || dt>wheel_drive_config::MAX_SAMPLE_S ||
        !Finite(maxOutput) || maxOutput<=0 || maxOutput>1) {
      Fault("Invalid drive timing/output limit",-1); return;
    }
    double peak=0;
    for (int i=0;i<3;++i) {
      if (!Finite(desired[i]) || !Finite(counts[i])) { Fault("Invalid encoder or wheel request",i); return; }
      if (Abs(desired[i])>peak) peak=Abs(desired[i]);
    }
    if (peak<=wheel_drive_config::ZERO_SPEED_MMPS) { Reset(); return; }
    const double denominator=drive_kinematics::OutputDenominator(desired,maxOutput);
    if (!(denominator>0)) { Fault("Invalid wheel normalization",-1); return; }

    const double scale=localization_config::MAX_WHEEL_SPEED_MMPS/denominator;
    sampleElapsed_+=dt;
    const bool observe=baseline_ && sampleElapsed_+1e-9>=wheel_drive_config::SPEED_WINDOW_S;
    const double alpha=sampleElapsed_/(wheel_drive_config::SPEED_FILTER_S+sampleElapsed_);
    double wanted[3]={};
    for (int i=0;i<3;++i) {
      if (!baseline_) previousCounts_[i]=counts[i];
      if (observe) {
        const double measured=(counts[i]-previousCounts_[i])*localization_config::WHEEL_ENCODER_SIGN[i]*
            localization_config::ENCODER_MM_PER_COUNT/sampleElapsed_;
        if (!Finite(measured) || Abs(measured)>wheel_drive_config::MAX_PLAUSIBLE_SPEED_FACTOR*localization_config::MAX_WHEEL_SPEED_MMPS) {
          Fault("Encoder jump/out-of-range speed",i); return;
        }
        measured_[i]+=alpha*(measured-measured_[i]); previousCounts_[i]=counts[i];
      }
      // Auto ramps start their intended wheels together. The displayed-speed
      // zero threshold must not discard a 1:2 ramp's slower wheels individually.
      const double neutral=autonomous?wheel_drive_config::COMMAND_STOP_MMPS:wheel_drive_config::ZERO_SPEED_MMPS;
      target_[i]=Abs(desired[i])<=neutral?0:desired[i]*scale;
      wanted[i]=target_[i]==0?0:desired[i]/denominator;
    }
    if (!baseline_ || observe) sampleElapsed_=0;
    baseline_=true;
    for (int i=0;i<3;++i) output_[i]=wanted[i];
    for (int i=0;i<3;++i) {
      const double request=target_[i];
      const int direction=Abs(request)<=wheel_drive_config::ZERO_SPEED_MMPS?0:(request>0?1:-1);
      if (direction!=direction_[i]) {
        stallTime_[i]=wrongDirectionTime_[i]=directionTime_[i]=0; direction_[i]=direction;
      }
      if (direction==0) continue;
      directionTime_[i]=direction*Output(i)>0?directionTime_[i]+dt:0;
      const bool stalled=Abs(request)>=wheel_drive_config::STALL_REQUEST_MMPS &&
          Abs(measured_[i])<wheel_drive_config::STALL_MEASURED_MMPS &&
          direction*Output(i)>=wheel_drive_config::STALL_OUTPUT;
      stallTime_[i]=stalled?stallTime_[i]+dt:0;
      const bool backwards=directionTime_[i]>wheel_drive_config::DIRECTION_GRACE_S &&
          direction*measured_[i]< -wheel_drive_config::STALL_REQUEST_MMPS;
      wrongDirectionTime_[i]=backwards?wrongDirectionTime_[i]+dt:0;
      if (stallTime_[i]>=wheel_drive_config::STALL_TIMEOUT_S) { Fault("Wheel stalled/encoder not changing",i); return; }
      if (wrongDirectionTime_[i]>=wheel_drive_config::WRONG_DIRECTION_TIMEOUT_S) { Fault("Encoder direction mismatch",i); return; }
    }
    status_="Wheel mixer and encoder monitoring active";
  }
  constexpr double Output(int i) const {
    return i>=0 && i<3?output_[i]:0;
  }
  constexpr double MeasuredMMps(int i) const { return i>=0 && i<3?measured_[i]:0; }
  constexpr bool HasFault() const { return fault_; }
  constexpr int FaultWheel() const { return faultWheel_; }
  constexpr const char* Status() const { return status_; }
 private:
  static constexpr double Abs(double x) { return x<0?-x:x; }
  static constexpr bool Finite(double x) { return std::isfinite(x) && x>=-1e15 && x<=1e15; }
  constexpr void Fault(const char* message,int wheel) {
    fault_=true; faultWheel_=wheel; status_=message;
    for (int i=0;i<3;++i) output_[i]=0;
  }
  double previousCounts_[3]={},measured_[3]={},target_[3]={},output_[3]={};

  double stallTime_[3]={},wrongDirectionTime_[3]={},directionTime_[3]={};
  int direction_[3]={};
  bool baseline_=false,fault_=false;
  double sampleElapsed_=0;
  int faultWheel_=-1;
  const char* status_="Stopped";
};
