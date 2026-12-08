#pragma once

#include <cmath>

// Shared units, geometry and sensor readings.
struct RobotPose { double x_MM; double y_MM; double headingRad; };
struct ArenaPoint { double x; double y; };
// Code-defined route point. -1 means no reference for that wall axis.
struct Waypoint {
  const char* name;
  double xMM,yMM,headingDeg;
  bool stop;
  double wallXMM,wallYMM;
  constexpr Waypoint(const char* label,double x,double y,double heading,bool isStop=true,double wallX=-1,double wallY=-1)
      :name(label),xMM(x),yMM(y),headingDeg(heading),stop(isStop),wallXMM(wallX),wallYMM(wallY) {}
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
