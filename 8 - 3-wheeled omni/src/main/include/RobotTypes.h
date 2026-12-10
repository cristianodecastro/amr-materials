#pragma once

#include <cmath>

// Shared PI state: stores the I contribution in output units, not raw error.
// Conditional integration prevents windup against the caller's output cap.
class IntegralCorrection {
 public:
  constexpr void Reset() { value_=previousError_=0; haveError_=false; }
  constexpr double Update(double error,double dt,double ki,double limit,double base,double cap) {
    if (!Finite(error) || !Finite(dt) || !Finite(ki) || !Finite(limit) || !Finite(base) || !Finite(cap) ||
        dt<=0 || dt>0.5 || ki<=0 || limit<=0 || cap<=0 || error==0) { Reset(); return 0; }
    if (haveError_ && error*previousError_<0) value_=0;
    previousError_=error; haveError_=true;
    const double sum=value_+ki*error*dt;
    const double candidate=sum>limit?limit:(sum<-limit?-limit:sum);
    const double change=candidate-value_;
    // Freeze only the change pushing farther into saturation; allow unwinding.
    if (!((base+candidate>cap && change>0) || (base+candidate<-cap && change<0))) value_=candidate;
    return value_;
  }
 private:
  static constexpr bool Finite(double x) { return x==x && x>-1e15 && x<1e15; }
  double value_=0,previousError_=0;
  bool haveError_=false;
};

// Shared units, geometry and sensor readings.
struct RobotPose { double x_MM; double y_MM; double headingRad; };
struct ArenaPoint { double x; double y; };
// Code-defined route point. -1 means no reference for that wall axis.
struct Waypoint {
  const char* name;
  double xMM,yMM,headingDeg;
  bool stop;
  double wallXMM,wallYMM;
  bool requireSettledHeading;
  double passHeadingToleranceDeg; // 0 keeps an unconstrained pass-through heading
  bool alignRearWallHeading; // validated rear-pair reference followed by physical yaw alignment
  constexpr Waypoint(const char* label,double x,double y,double heading,bool isStop=true,double wallX=-1,double wallY=-1,
      bool settledHeading=false,double passHeadingTolerance=0,bool alignRearWall=false)
      :name(label),xMM(x),yMM(y),headingDeg(heading),stop(isStop),wallXMM(wallX),wallYMM(wallY),requireSettledHeading(settledHeading),
       passHeadingToleranceDeg(passHeadingTolerance),alignRearWallHeading(alignRearWall) {}
};
struct RangeSensorMount { double mountX_MM,mountY_MM,beamAngleDeg; };
struct SonarConfig { int triggerDio,echoDio; const char* name; };

namespace robot_geometry {
static constexpr double PI = 3.14159265358979323846;
inline double Wrap(double a) { return std::atan2(std::sin(a), std::cos(a)); }
inline double Radians(double degrees) { return degrees * PI / 180.0; }
// Arena yaw zero is NORTH; Cartesian trigonometry zero is east.
// Body +X remains robot-forward. Positive yaw remains CCW in both frames.
inline double ArenaAngle(double headingRad) { return Wrap(headingRad+PI/2); }
inline bool Finite(const RobotPose& p) {
  return std::isfinite(p.x_MM) && std::isfinite(p.y_MM) && std::isfinite(p.headingRad);
}
}

struct IrReading {
  double voltage=-1,distanceMM=-1;
  bool valid=false; // plausible in-range measurement, not proof of a connected sensor
};

struct LineReading {
  double volts[4] = {-1,-1,-1,-1};
  bool communicationValid = false; // a fresh I2C read completed successfully
};
