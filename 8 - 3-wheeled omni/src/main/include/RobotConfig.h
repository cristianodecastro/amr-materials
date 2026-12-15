#pragma once
#include "RobotTypes.h"

// Configuration only. Route first, CONTROLLER GAINS AND FILTERS next,
// then hardware, limits and tolerances. All units are mm unless stated otherwise.

// EDIT HERE FIRST. Units: mm and degrees. Heading 0=north, -90=east, +90=west.
// For each waypoint: name, X, Y, heading, stop, X-wall, Y-wall.
// Wall -1 keeps that odometry axis. Requested initial axes start from the
// configured pose, then use consistent readings. stop=false is a transit guide.
// Final optional fields: settled-heading required, pass-heading tolerance (deg),
// and rear-wall physical heading refinement. 0 disables a pass-heading constraint.
namespace position_driver_config {
// Mirror across X=1000 mm. North-zero/CCW-positive yaw changes sign.
constexpr Waypoint Mirrored(Waypoint point,const char* name) {
  return {name,2000-point.xMM,point.yMM,-point.headingDeg,point.stop,
      point.wallXMM>=0?2000-point.wallXMM:-1,point.wallYMM,point.requireSettledHeading,
      point.passHeadingToleranceDeg,point.alignRearWallHeading};
}
// A crossing may be traversed in either direction without duplicating its XY.
constexpr Waypoint Facing(Waypoint point,double heading) { point.headingDeg=heading; return point; }

static constexpr Waypoint START={"Start",1000,900,-90,true,0,1200};
static constexpr Waypoint TAPE_STORAGE_1={"ST1 - Tape storage 1",500,1760,-90,true,0,2000,true,0,true};
static constexpr Waypoint TAPE_STORAGE_3=Mirrored(TAPE_STORAGE_1,"ST3 - Tape storage 3");
static constexpr Waypoint DELIVERY_SLOTS_RIGHT={"DLR - Delivery slots right",1700,500,90,true,2000,0,true};
static constexpr Waypoint DELIVERY_SLOTS_LEFT=Mirrored(DELIVERY_SLOTS_RIGHT,"DLL - Delivery slots left");

// Clearance turn poses are 100 mm below their previous Y=850 row.
// Court test: heading can lag during cross-court travel; keep this policy until explicitly retuned.
static constexpr double CLEARANCE_HEADING_TOLERANCE_DEG=10;
static constexpr Waypoint LEFT_CLEARANCE={"Left clearance",270,750,-90,false,0,-1,false,CLEARANCE_HEADING_TOLERANCE_DEG};
static constexpr Waypoint RIGHT_CLEARANCE=Mirrored(LEFT_CLEARANCE,"Right clearance");
// Stay outside the horizontal wall until at storage Y, then approach on one axis.
static constexpr Waypoint LEFT_STORAGE_APPROACH={"Left storage approach",LEFT_CLEARANCE.xMM,TAPE_STORAGE_1.yMM,-90,false};
static constexpr Waypoint RIGHT_STORAGE_APPROACH=Mirrored(LEFT_STORAGE_APPROACH,"Right storage approach");
// Keep the central crossing row at Y=900, above the lower divider, facing along X.
static constexpr Waypoint LEFT_CROSSING={"Left crossing",500,900,-90,false};
static constexpr Waypoint RIGHT_CROSSING=Mirrored(LEFT_CROSSING,"Right crossing");
// Finish large heading changes below the horizontal wall, away from outer walls.
static constexpr Waypoint LEFT_DELIVERY_APPROACH={"Left delivery approach",500,DELIVERY_SLOTS_LEFT.yMM,-90,false};
static constexpr Waypoint RIGHT_DELIVERY_APPROACH=Mirrored(LEFT_DELIVERY_APPROACH,"Right delivery approach");

// Only the four named task poses stop. All intervening guides are pass-through.
static constexpr Waypoint INITIAL_POSITION=START;
static constexpr bool SET_INITIAL_HEADING=true;
static constexpr Waypoint ROUTE[]={
    LEFT_CLEARANCE,LEFT_STORAGE_APPROACH,TAPE_STORAGE_1,
    LEFT_STORAGE_APPROACH,LEFT_CLEARANCE,Facing(RIGHT_CROSSING,-90),
    RIGHT_DELIVERY_APPROACH,DELIVERY_SLOTS_RIGHT,
    RIGHT_CROSSING,Facing(LEFT_CROSSING,90),LEFT_DELIVERY_APPROACH,DELIVERY_SLOTS_LEFT,
    LEFT_CROSSING,Facing(RIGHT_CROSSING,-90),RIGHT_DELIVERY_APPROACH,
    RIGHT_CLEARANCE,RIGHT_STORAGE_APPROACH,TAPE_STORAGE_3};
static constexpr unsigned ROUTE_COUNT=sizeof(ROUTE)/sizeof(ROUTE[0]);
// Storage tasks run on arrival, then retreat before continuing ROUTE.
// initialLeftDirection: -1=robot-right; +1=robot-left. The mirrored search
// approaches the corresponding tape from the same arena side at ST1 and ST3.
struct TapeTask { Waypoint position; double initialLeftDirection; };
static constexpr TapeTask TAPE_TASKS[]={{TAPE_STORAGE_1,-1},{TAPE_STORAGE_3,1}};
static constexpr bool AUTO_START_TAPE_TASKS=true; // false retains the Next task button at each storage
constexpr double TapeSeekDirection(const Waypoint& position) {
  for (const auto& task:TAPE_TASKS)
    if (position.xMM==task.position.xMM && position.yMM==task.position.yMM && position.headingDeg==task.position.headingDeg)
      return task.initialLeftDirection;
  return 0; // no tape task at delivery/clearance positions
}
// 0.10 allows a 10% increase in the slow translation speed request.
// Calibrated PWM varies by wheel and direction to track that request.
static constexpr double SCAN_TRANSLATION_HEADROOM=0.10;
// Seconds from minimum to the upper cap; larger values soften acceleration.
// Seeing partial tape returns the ramp toward minimum while seeking continuously.
static constexpr double SCAN_TRANSLATION_RAMP_S=2.0;
// Ignore small left/right reflectance differences when selecting recovery direction.
static constexpr double SCAN_BALANCE_DEADBAND=0.10;
// Tape yaw can run with translation and uses the normal heading gains.
static constexpr double SCAN_MAX_YAW_RATE_DPS=3;
static constexpr double SCAN_YAW_ACCEL_DPS2=6;
static constexpr double SCAN_MAX_TRAVEL_MM=300,SCAN_TIMEOUT_S=20;
// All four channels at/above this voltage trigger an immediate stop. Lowering
// catches tape sooner; 4.5 V avoids requiring the former ~4.948 V near saturation.
static constexpr double CENTER_DETECT_MIN_V=4.50;
static_assert(CENTER_DETECT_MIN_V>0 && CENTER_DETECT_MIN_V<=5,
    "Tape detection threshold must be inside the sensor voltage range");
static_assert(SCAN_TRANSLATION_HEADROOM>=0 && SCAN_TRANSLATION_HEADROOM<=1 &&
    SCAN_TRANSLATION_RAMP_S>0 && SCAN_BALANCE_DEADBAND>=0 && SCAN_BALANCE_DEADBAND<1 &&
    SCAN_MAX_YAW_RATE_DPS>0 && SCAN_YAW_ACCEL_DPS2>0 &&
    SCAN_MAX_TRAVEL_MM>0 && SCAN_TIMEOUT_S>0,
    "Tape approach headroom, ramp, travel/time bounds and yaw limits must be valid");
// Retreat relative to robot heading immediately when all four channels detect tape; Z stays unchanged.
static constexpr double BACKWARD_AFTER_TAPE_MM=150;
// Retreat uses the tape's low-duty profile, without an XY PI controller or yaw correction.
// Increase headroom for more speed; increase ramp time for gentler acceleration.
static constexpr double RETREAT_TRANSLATION_HEADROOM=SCAN_TRANSLATION_HEADROOM;
static constexpr double RETREAT_TRANSLATION_RAMP_S=SCAN_TRANSLATION_RAMP_S;
// Abort only if encoder travel cannot finish within this interval.
static constexpr double RETREAT_TIMEOUT_S=20;
static_assert(BACKWARD_AFTER_TAPE_MM>0 && RETREAT_TRANSLATION_HEADROOM>=0 &&
    RETREAT_TRANSLATION_HEADROOM<=1 && RETREAT_TRANSLATION_RAMP_S>0 &&
    RETREAT_TIMEOUT_S>0,
    "Retreat distance/ramp/timeout must be valid");
}

// ============================================================================
// CONTROLLER GAINS AND FILTERS -- edit gains HERE, not in the controller .cpp.
// Each constant is defined once. The same namespaces reopen below for IO/limits.
// Change one coefficient at a time. KP increases response to position/angle error;
// damping reduces the command while already moving toward the target. Larger
// filter times smooth measurements more but also delay the observed response.
// Speed/PWM caps, minimum duties, ramps and tolerances remain in their named
// sections below; a gain cannot override those limits or the drive PWM floor.
// KI multiplies accumulated error * control-interval seconds. Increasing it addresses
// persistent error more strongly, but too much can cause overshoot. XY I has
// no magnitude cap; integration pauses behind speed/acceleration limits.
// XY I resets on stop, task/leg changes, tolerance or invalid control data.
// Integral terms affect motor requests, never the gyro angle.
// ============================================================================

// AUTONOMOUS XY AND HEADING: route travel, final approach, tape heading, retreat.
namespace navigation_config {
// XY speed per mm of error (1/s); raise for stronger position correction.
static constexpr double POSITION_KP=1.5;
// XY error accumulation (1/s^2); raise for persistent error, at risk of overshoot.
static constexpr double POSITION_KI=0.02;
// XY integral has no magnitude clamp. It pauses while speed/ramp limited and
// resets on target crossing, within position tolerance, and between motion phases.

// Angle-error gain (1/s); lower for gentler turning, higher for stronger turning.
static constexpr double HEADING_KP=0.5;
// Heading error accumulation (1/s^2); higher removes persistent error but can overshoot.
static constexpr double HEADING_KI=0.01;
// Heading integral cap (deg/s); increasing matters only when HEADING_KI > 0.
static constexpr double HEADING_I_LIMIT_DPS=10;
// Derived integral cap in rad/s; tune HEADING_I_LIMIT_DPS, not this conversion.
static constexpr double HEADING_I_LIMIT_RADPS=HEADING_I_LIMIT_DPS*robot_geometry::PI/180;

// Time for a reliable moving reference to remove about 63% of the residual.
static constexpr double WALL_BLEND_TAU_S=0.24;
// Lower the correction rate if acquiring a wall causes a visible jerk.
static constexpr double WALL_CORRECTION_MMPS=60;
// Rear-sonar heading reference weight (0..1); lower trusts each stopped check less.
static constexpr double SONAR_HEADING_BLEND=0.5;
// Storage final alignment trusts a fully validated rear-wall observation more strongly.
static constexpr double STORAGE_SONAR_HEADING_BLEND=1.0;
}

// HEADING RATE CONTRIBUTIONS: temporarily off for the angle-only experiment.
// Gyro measurements remain real for odometry, stop detection and fault checks.
namespace heading_control_config {
// Yaw-rate damping; 0 removes rate feedback. Raise to add damping (formerly 0.35).
static constexpr double HOLD_YAW_RATE_DAMPING=0;
// Rate-based coast horizon (s); 0 disables that predictor. Raise to release power
// earlier when turning toward the target (formerly 0.18).
static constexpr double HOLD_BRAKE_RESPONSE_S=0;
}

// Z LIFT: shared normal positioning; fixed-duty calibration bypasses these gains.
namespace lift_config {
// Lift PWM fraction per mm of error; higher commands more effort for the same error.
static constexpr double POSITION_KP=0.015;
// Lift PWM fraction per mm-second; higher helps persistent height error but may overshoot.
static constexpr double POSITION_KI=0.001;
// Lift integral cap in PWM fraction; 0.05 permits five extra percentage points.
static constexpr double POSITION_I_LIMIT_OUTPUT=0.05;
// Lift speed damping (PWM per mm/s); higher releases effort sooner during approach.
static constexpr double VELOCITY_KD=0.001;
// Lift velocity filter time (s); higher smooths speed more but adds damping delay.
static constexpr double VELOCITY_FILTER_S=0.08;
}

// Calibrate all autonomous driving including alignment, tape and retreat.
// Teleop and the raw spin measurement always bypass calibration and feedback.
namespace wheel_drive_config {
static constexpr bool VELOCITY_FEEDBACK=true;
// Duty per mm/s of wheel error. 30 mm/s adds about one PWM percentage point.
static constexpr double VELOCITY_KP=0.00035;
// Duty per accumulated mm. Leave off until steady-state errors are measured.
static constexpr double VELOCITY_KI=0.0;
// Limit PI authority in either direction, even under a persistent speed error.
static constexpr double MAX_FEEDBACK=0.05;
static_assert(VELOCITY_KP>=0 && VELOCITY_KI>=0 && MAX_FEEDBACK>=0 && MAX_FEEDBACK<=1,
              "Invalid wheel velocity gains");
// Wheel-speed filter time (s); higher steadies the display but adds monitoring lag.
static constexpr double SPEED_FILTER_S=0.060;
}

// TELEOP POSE DISPLAY ONLY: these do not steer or feed autonomous odometry.
namespace teleop_odometry_config {
// Acceleration-predicted velocity weight (0..1); higher adds accelerometer influence/noise.
static constexpr double ACCEL_VELOCITY_BLEND=0.15;
// Stationary accelerometer-bias filter time (s); higher adapts to bias more slowly.
static constexpr double ACCEL_BIAS_TRACK_TAU_S=0.75;
// Displayed yaw correction weight (0..1); higher tracks navX yaw more quickly.
static constexpr double YAW_AHRS_CORRECTION=0.25;
}
static_assert(navigation_config::POSITION_KP>0 && navigation_config::POSITION_KI>=0 &&
    navigation_config::HEADING_KP>0 &&
    navigation_config::HEADING_KI>=0 && navigation_config::HEADING_I_LIMIT_DPS>0 &&
    lift_config::POSITION_KP>0 && lift_config::POSITION_KI>=0 && lift_config::POSITION_I_LIMIT_OUTPUT>0,
    "PI gains need KP > 0, KI >= 0; heading/lift need positive I limits");
// ====================== END CONTROLLER GAINS AND FILTERS =====================

// Measured centre-to-outside distances, independent of wheel/sensor offsets.
namespace robot_bounds_config {
static constexpr double FRONT_MM=370,LEFT_MM=200,REAR_MM=200,RIGHT_MM=200;
static constexpr double CLEARANCE_MM=30;
}

// Known wall used by range assistance; the centre square is only floor tape.
namespace arena_config {
// Controls range association only; the wall still constrains the footprint.
static constexpr bool HORIZONTAL_WALL_REFERENCE_ENABLED=true;
static constexpr double HORIZONTAL_WALL_MIN_X_MM=700,HORIZONTAL_WALL_MAX_X_MM=1300;
static constexpr double HORIZONTAL_WALL_SOUTH_Y_MM=1200,HORIZONTAL_WALL_NORTH_Y_MM=1220;
// Only used to veto shortcuts. These zones are not sensor reference faces.
static constexpr double STORAGE_MIN_X_MM=885,STORAGE_MAX_X_MM=1115;
static constexpr double DELIVERY_BAND_TOP_MM=230;
static constexpr double DIVIDER_MIN_X_MM=985,DIVIDER_MAX_X_MM=1015,DIVIDER_TOP_MM=600;
}

// On-demand USB still photos; no colour-processing or continuous capture.
namespace camera_config {
static constexpr int DEVICE=0,WIDTH=640,HEIGHT=480,FPS=15,PREVIEW_FPS=1;
static constexpr double WARMUP_S=0.30,REQUEST_TIMEOUT_S=8.0;
static constexpr const char* CAPTURE_DIRECTORY="/home/pi/SkillsChallenge/captures";
}

namespace localization_config {
static constexpr bool TELEOP_DRIVE_ENABLED=true;
static constexpr int DRIVER_JOYSTICK_PORT=0;
static constexpr int DRIVER_LEFT_X_AXIS=0,DRIVER_LEFT_Y_AXIS=1,DRIVER_RIGHT_X_AXIS=2;
static constexpr double DRIVER_LEFT_X_SIGN=1,DRIVER_LEFT_Y_SIGN=-1,DRIVER_RIGHT_X_SIGN=1;
static constexpr double DRIVER_STICK_DEADBAND=0.12;
static constexpr double DRIVER_MAX_VALID_AXIS=1.01,TELEOP_MAX_CONTROL_STEP_S=0.050;
// Operator speed/acceleration limits, not individual motor corrections.
static constexpr double TELEOP_ACCELERATION_MMPS2=400;
static constexpr double TELEOP_MAX_MOTOR_OUTPUT=0.90;
static constexpr double TELEOP_MAX_YAW_RATE_DPS=90;
static constexpr double TELEOP_YAW_ACCELERATION_DPS2=45;
static constexpr double TELEOP_YAW_SIGN=1;
static constexpr int TITAN_CAN_ID=42,TITAN_MOTOR_FREQUENCY_HZ=15600;
static constexpr int WHEEL_COUNT=3;
// Top view: M0 upper-left, M1 rear/bottom, M2 upper-right. M3 is the Z lift.
static constexpr int WHEEL_TITAN_PORT[WHEEL_COUNT]={0,1,2};
static constexpr const char* WHEEL_NAME[WHEEL_COUNT]={"Front left","Rear","Front right"};
// Body +X is forward (TOP of supplied picture), +Y is left; yaw is CCW.
// Picture radial angles 150/270/30 become 60/180/300 in this body frame.
static constexpr double WHEEL_ANGLE_DEG[WHEEL_COUNT]={60,180,300};
// Wiring polarity only: canonical positive wheel travel follows the CCW tangent.
// Installed motors run opposite that tangent for positive Titan electrical duty
// (confirmed by reversed forward/left/CCW Teleop tests), in BOTH drive modes.
static constexpr double WHEEL_MOTOR_SIGN[WHEEL_COUNT]={-1,-1,-1};
// Encoder wiring is independent: passive CW rolling increases all raw counts.
// Convert once to the canonical CCW-tangent convention used by odometry/monitoring.
static constexpr double WHEEL_ENCODER_SIGN[WHEEL_COUNT]={-1,-1,-1};
static constexpr double WHEEL_CENTER_RADIUS_MM[WHEEL_COUNT]={159.74,159.74,159.74};
static constexpr double WHEEL_RADIUS_MM=51;
static constexpr double ENCODER_COUNTS_PER_OUTPUT_REV=1464; // 6 * 61 * quadrature 4
static constexpr double ENCODER_MM_PER_COUNT=2*robot_geometry::PI*WHEEL_RADIUS_MM/ENCODER_COUNTS_PER_OUTPUT_REV;
static constexpr double MAVERICK_MAX_NO_LOAD_RPM=112;
static constexpr double MAX_WHEEL_SPEED_MMPS=2*robot_geometry::PI*WHEEL_RADIUS_MM*MAVERICK_MAX_NO_LOAD_RPM/60;
// Retain the requested half-speed chassis limit; no wheel trim or distance scale.
static constexpr double TELEOP_SPEED_MMPS=MAX_WHEEL_SPEED_MMPS/2;
static constexpr double CONTROL_PERIOD_S=0.020,MAX_CONTROL_GAP_S=0.10;
// navX completes its initial yaw-offset phase AFTER IsCalibrating clears.
// Nonblocking startup-only quiet interval; source SPI/IMU rates are unchanged.
static constexpr double IMU_INITIAL_YAW_SETTLE_S=2.1,IMU_SAMPLE_STALE_S=0.20;
// Autonomous can integrate a bounded late sample using the real elapsed time.
// Controller ramps use a capped step; Teleop keeps its original timing limits.
static constexpr double AUTO_MAX_SAMPLE_GAP_S=0.50,AUTO_MAX_CONTROL_STEP_S=0.04;
static constexpr double ARENA_WIDTH_MM=2000,ARENA_HEIGHT_MM=2000;


// Measured from the geometric XY centre. In the top view: +Y is forward,
// +X is right. The controller mount frame is +X forward, +Y left instead.
static constexpr double SONAR_REARWARD_MM=83;
static constexpr double SONAR_SPACING_MM=172.8;
static constexpr double IR_REARWARD_MM=113;
static constexpr double IR_LATERAL_MM=63;
static_assert(SONAR_SPACING_MM>0 && SONAR_REARWARD_MM>=0 && IR_REARWARD_MM>=0 && IR_LATERAL_MM>=0,
    "Sensor spacing must be positive and mount distances nonnegative");
// Navigation order: left IR, rear-left sonar, right IR, rear-right sonar.
// Each entry is {body forward mm, body left mm, beam CCW deg from forward}.
// Both sonars point rearward; the IR beams point outward to their own side.
static constexpr RangeSensorMount RANGE_SENSOR_MOUNTS[4]={
  {-IR_REARWARD_MM,IR_LATERAL_MM,90},{-SONAR_REARWARD_MM,SONAR_SPACING_MM/2,180},
  {-IR_REARWARD_MM,-IR_LATERAL_MM,-90},{-SONAR_REARWARD_MM,-SONAR_SPACING_MM/2,180}};
static constexpr int SONAR_COUNT=2;
// FlexDIO: even channel = trigger (A), odd channel = echo (B).
// The relocated sonar keeps its existing wiring. No forward-facing sonar remains.
static constexpr SonarConfig SONARS[SONAR_COUNT]={{2,3,"Rear left"},{0,1,"Rear right"}};
static constexpr double SONAR_PING_SPACING_S=0.040,SONAR_ECHO_SETTLE_S=0.060;
static constexpr double SONAR_MIN_RANGE_MM=20,SONAR_MAX_RANGE_MM=4000,SONAR_READING_STALE_S=0.350;
// Sharp GP2Y0A21YK analog voltage: VMX Analog In 0 left, 1 right.
static constexpr int IR_COUNT=2,IR_ANALOG_CHANNEL[IR_COUNT]={0,1};
static constexpr double IR_MIN_RANGE_MM=100,IR_MAX_RANGE_MM=800,IR_MAX_INPUT_V=5;
static constexpr double SENSOR_UPDATE_PERIOD_S=0.050,SENSOR_STALE_S=0.200;
}

namespace lift_config {
static constexpr int TITAN_PORT=3,UPPER_LIMIT_DIO=9,LOWER_LIMIT_DIO=8;
// Confirmed NO switches: pressing closes signal to ground.
static constexpr bool UPPER_ACTIVE_LEVEL=false,LOWER_ACTIVE_LEVEL=false;
// Maximum normal position/jog duties.
// Edit duties directly: 0.40 = 40%. PWM is not regulated speed.
static constexpr double UP_OUTPUT=0.40;
static constexpr double DOWN_OUTPUT=0.30;
// Calibration only: one seek to bottom, then one full upward stroke.
static constexpr double CALIBRATION_UP_OUTPUT=0.28,CALIBRATION_DOWN_OUTPUT=0.2;
// Automatic startup from an already pressed upper switch: short down/up re-home.
static constexpr double STARTUP_TOP_BACKOFF_S=1.5;
static_assert(STARTUP_TOP_BACKOFF_S>0,"Startup top backoff duration must be positive");
static_assert(CALIBRATION_UP_OUTPUT>0 && CALIBRATION_UP_OUTPUT<=1 &&
              CALIBRATION_DOWN_OUTPUT>0 && CALIBRATION_DOWN_OUTPUT<=1,
              "Calibration duties must be above zero and at most 1.0");
static_assert(UP_OUTPUT>0 && UP_OUTPUT<=1 && DOWN_OUTPUT>0 && DOWN_OUTPUT<=1,
              "Lift UP_OUTPUT and DOWN_OUTPUT must be above zero and at most 1.0 (100%)");
static constexpr double ENDPOINT_SETTLE_S=0.10;
// Calibration-only watchdogs; no time restriction is added to Teleop lifting.
static constexpr double CALIBRATION_TRAVEL_TIMEOUT_S=60,CALIBRATION_SETTLE_TIMEOUT_S=5;
// User-measured Z travel; independent of wheel encoders and gear calculations.
static constexpr double FULL_STROKE_COUNTS=3806,TRAVEL_MM=200;
static constexpr double DEFAULT_HEIGHT_MM=TRAVEL_MM;
static constexpr bool CALIBRATE_ON_FIRST_AUTONOMOUS=true;
static constexpr double MM_PER_ENCODER_COUNT=TRAVEL_MM/FULL_STROKE_COUNTS;
// Normal height gains/filter are in CONTROLLER GAINS AND FILTERS above.
static constexpr double POSITION_TOLERANCE_MM=1.0,POSITION_SETTLE_S=0.15;
static constexpr double MIN_RUNNING_OUTPUT=0.15;
static constexpr double OUTPUT_RISE_PER_S=0.8,OUTPUT_FALL_PER_S=1.6;
static constexpr double MAX_CONTROL_STEP_S=0.05;
static_assert(FULL_STROKE_COUNTS>0 && TRAVEL_MM>0 && MIN_RUNNING_OUTPUT>0 &&
              DEFAULT_HEIGHT_MM>=0 && DEFAULT_HEIGHT_MM<=TRAVEL_MM &&
              MIN_RUNNING_OUTPUT<=UP_OUTPUT && MIN_RUNNING_OUTPUT<=DOWN_OUTPUT,
              "Lift scale must be positive and running floor must fit both duty caps");

}

namespace servo_config {
// Order: manual L1/R1, Triangle toggle. Physical FlexDIO != WPI PWM address.
static constexpr int FLEX_DIO[2]={11,10},PWM[2]={21,20};
static constexpr int TRIANGLE_BUTTON=4,L1_BUTTON=5,R1_BUTTON=6;
static constexpr double HOME_DEG=0,TRIANGLE_DEG=180,STEP_DEG=15;
// Installed Studica positional servo API: 0..300 degrees, 500..2500 us.
static constexpr double MIN_DEG=0,MAX_DEG=300;
}

namespace wheel_drive_config {
// Global drive PWM floor: navigation XY/yaw, tape and Teleop all use this value.
// Controllers may ramp down to it; exact zero stays off. Lift tuning is separate.
static constexpr double MIN_RUNNING_OUTPUT=0.12;
static_assert(MIN_RUNNING_OUTPUT>0 && MIN_RUNNING_OUTPUT<=1,"Drive PWM floor must be in (0,1]");
static constexpr double VECTOR_PEAK_FLOOR_MULTIPLIER=2;
// Autonomous only: do not turn near-neutral cancellation into the running PWM.
static constexpr double AUTO_NEUTRAL_WHEEL_RATIO=0.10; // fraction of largest wheel request
static constexpr double COMMAND_STOP_MMPS=0.01,COMMAND_STOP_RADPS=0.0001;
static constexpr double MAX_PLAUSIBLE_SPEED_FACTOR=3;
static constexpr double SPEED_WINDOW_S=0.060,MAX_SAMPLE_S=0.10;
static constexpr double ZERO_SPEED_MMPS=0.5;
static constexpr double STALL_REQUEST_MMPS=20,STALL_MEASURED_MMPS=3,STALL_OUTPUT=0.12,STALL_TIMEOUT_S=1;
static constexpr double DIRECTION_GRACE_S=0.30,WRONG_DIRECTION_TIMEOUT_S=0.25;

// One press per measurement, first CCW then CW. No feedback during this test.
static constexpr int SPIN_PERCENT[]={12,15,20,25,30,35,40};
static constexpr double SPIN_SETTLE_S=0.6,SPIN_MEASURE_S=0.8;

// Brake test: one robot-relative straight run per press, on clear floor.
static constexpr double BRAKE_TEST_SPEEDS_MMPS[]={160,220,280};
static constexpr double BRAKE_TEST_ACCEL_MMPS2=300;
static constexpr double BRAKE_TEST_SETTLE_S=0.35,BRAKE_TEST_SAMPLE_S=0.20;
static constexpr double BRAKE_TEST_STILL_S=0.25,BRAKE_TEST_COAST_TIMEOUT_S=2;
static constexpr double BRAKE_TEST_MAX_TRAVEL_MM=400,BRAKE_TEST_MAX_SIDE_MM=60;
static constexpr double BRAKE_TEST_MAX_TURN_DEG=10;
static_assert(BRAKE_TEST_ACCEL_MMPS2>0 && BRAKE_TEST_SAMPLE_S>0 && BRAKE_TEST_STILL_S>0,
              "Invalid brake test configuration");

// Spin measurements in mm/s. Changing future test steps must not relabel these.
struct WheelSample {
  double duty;
  double ccw[3],cw[3];  // Magnitudes for M0, M1, M2 in each group
};
// Manual choice: neither characterization recorded the voltage under load.
// False selects the earlier session. Spin tests always bypass these tables.
static constexpr bool USE_FULL_BATTERY_SAMPLES=true;
static constexpr WheelSample EARLIER_SAMPLES[]={
  // PWM    CCW M0     M1     M2     CW M0     M1     M2
  {0.12, { 65.1,  63.7,  60.2}, { 67.0,  67.3,  62.2}},
  {0.15, { 78.0,  79.6,  74.1}, { 80.1,  76.3,  72.3}},
  {0.20, {107.8, 107.0,  97.7}, {109.7, 108.1, 100.1}},
  {0.25, {136.8, 137.3, 126.4}, {136.8, 133.0, 127.0}},
  {0.30, {160.4, 160.2, 149.5}, {161.2, 157.8, 153.2}},
  {0.35, {201.3, 195.9, 186.8}, {188.5, 186.3, 181.8}},
  {0.40, {226.5, 224.6, 218.9}, {215.1, 206.9, 204.7}}
};
// Full battery. Average repeat readings at CW 12/15/20% and CCW 40%.
static constexpr WheelSample FULL_BATTERY_SAMPLES[]={
  // PWM        CCW M0      M1      M2      CW M0      M1      M2
  {0.12, { 70.90,  72.20,  67.00}, { 71.15,  70.60,  66.50}},
  {0.15, { 83.50,  84.60,  79.30}, { 84.70,  82.20,  79.20}},
  {0.20, {111.90, 114.10, 104.80}, {114.05, 113.25, 103.90}},
  {0.25, {145.50, 143.90, 133.70}, {137.20, 134.30, 129.50}},
  {0.30, {169.20, 166.60, 158.30}, {167.40, 165.50, 159.50}},
  {0.35, {196.40, 196.20, 186.60}, {195.70, 192.20, 189.50}},
  {0.40, {227.65, 229.95, 220.55}, {227.10, 222.20, 220.20}}
};
static constexpr const auto& WHEEL_SAMPLES=USE_FULL_BATTERY_SAMPLES?FULL_BATTERY_SAMPLES:EARLIER_SAMPLES;
template <unsigned N>
constexpr bool ValidWheelSamples(const WheelSample (&samples)[N]) {
  WheelSample previous{};
  for (const auto& row:samples) {
    if (!(row.duty>previous.duty && row.duty<=1)) return false;
    for (int i=0;i<3;++i)
      if (!(row.ccw[i]>previous.ccw[i] && row.cw[i]>previous.cw[i])) return false;
    previous=row;
  }
  return true;
}
static_assert(ValidWheelSamples(EARLIER_SAMPLES) && ValidWheelSamples(FULL_BATTERY_SAMPLES),
              "Wheel calibration must increase in duty and speed");

// Lowest shared turning speed at the measured floor. Fall back to the
// original nominal minimum if the electrical floor is changed independently.
constexpr double MinimumWheelSpeed() {
  const auto& first=WHEEL_SAMPLES[0];
  if (MIN_RUNNING_OUTPUT!=first.duty) return MIN_RUNNING_OUTPUT*localization_config::MAX_WHEEL_SPEED_MMPS;
  double speed=0;
  for (int i=0;i<3;++i) {
    if (first.ccw[i]>speed) speed=first.ccw[i];
    if (first.cw[i]>speed) speed=first.cw[i];
  }
  return speed;
}
static constexpr double MIN_WHEEL_SPEED_MMPS=MinimumWheelSpeed();
// Mixer units are fractions of nominal no-load speed. Electrical duty is
// clamped separately, after the measured speed-to-PWM conversion.
static constexpr double MIXER_FLOOR=VELOCITY_FEEDBACK?
    MIN_WHEEL_SPEED_MMPS/localization_config::MAX_WHEEL_SPEED_MMPS:MIN_RUNNING_OUTPUT;
}

namespace yaw_stability_config {
// Auto only. A zero-rate observation requires ALL wheels unchanged, neutral
// electrical outputs, quiet acceleration and small raw yaw increments.
static constexpr bool ENABLED=true;
static constexpr double CONFIRM_STILL_S=1.0,MAX_RAW_RATE_DPS=0.5,MAX_LINEAR_ACCEL_G=0.02;
static constexpr double MAX_RAW_STEP_DEG=0.10,RAW_NOISE_ALLOWANCE_DEG=0.05;
static constexpr double ENCODER_COUNT_EPSILON=0;
}

// Observational manual-mode pose display; never steers Teleop or feeds Auto.
namespace teleop_odometry_config {
static constexpr double ACCEL_DEADBAND_G=0.005;
static constexpr double ACCEL_MAX_PLAUSIBLE_G=0.5;
static constexpr double ENCODER_STATIONARY_MMPS=3,GYRO_STATIONARY_DPS=0.5;
static constexpr double ACCEL_MAX_VELOCITY_CORRECTION_MMPS=20;
static constexpr double GRAVITY_MM_PER_S2=9806.65;
}

namespace cobra_config {
static constexpr double COBRA_REFERENCE_V=5;
static constexpr int COBRA_I2C_ADDRESS=0x48;
// Authoritative measured references: CH0 leftmost to CH3 rightmost.
static constexpr double COBRA_FLOOR_V[4]={2.172852,1.005859,1.257324,2.868652};
static constexpr double COBRA_TAPE_V[4]={4.997559,4.997559,4.997559,4.997559};
}

namespace heading_control_config {
static constexpr double FINAL_HEADING_TOLERANCE_DEG=0.85;
static constexpr double HEADING_TOLERANCE_RAD=FINAL_HEADING_TOLERANCE_DEG*robot_geometry::PI/180;
static constexpr double STATIONARY_SPEED_MMPS=8,STATIONARY_YAW_DPS=0.5;
static constexpr double HOLD_HEADING_DEADBAND_DEG=FINAL_HEADING_TOLERANCE_DEG;
static constexpr double HOLD_HEADING_DEADBAND_RAD=HOLD_HEADING_DEADBAND_DEG*robot_geometry::PI/180;
static constexpr double HOLD_YAW_ACCEL_DPS2=90; // Auto heading only; Teleop keeps its own ramp
static constexpr double HOLD_YAW_ACCEL_RADPS2=HOLD_YAW_ACCEL_DPS2*robot_geometry::PI/180;
// Minimum neutral recheck interval after releasing turn power (s); longer reduces rapid retries.
static constexpr double HOLD_RECHECK_S=0.060;
static constexpr double HOLD_RECHECK_WINDOW_DEG=2,HOLD_HEADING_MAX_YAW_DPS=20;
static constexpr double HOLD_RECHECK_WINDOW_RAD=HOLD_RECHECK_WINDOW_DEG*robot_geometry::PI/180;
static constexpr double HOLD_HEADING_MAX_YAW_RADPS=HOLD_HEADING_MAX_YAW_DPS*robot_geometry::PI/180;
static constexpr double YAW_DIRECTION_ERROR_DEG=5,YAW_DIRECTION_CHECK_MIN_DPS=0.1;
static constexpr double YAW_DIRECTION_ERROR_RAD=YAW_DIRECTION_ERROR_DEG*robot_geometry::PI/180;
static constexpr double YAW_DIRECTION_CHECK_MIN_RADPS=YAW_DIRECTION_CHECK_MIN_DPS*robot_geometry::PI/180;
// Motor inertia and cached IMU samples can briefly oppose a NEW yaw request.
static constexpr double YAW_RESPONSE_SETTLE_S=0.30;
}

// Navigation limits/tolerances. Gains are in the single tuning section above.
namespace navigation_config {
// FINAL POSE
static constexpr double POSITION_TOLERANCE_MM=10;
// Maximum fresh-range collection time AFTER the pose becomes quiet. Finish
// sooner when the requested wall samples are ready; invalid ranges are skipped.
static constexpr double FINAL_SETTLE_S=0.65,FINAL_APPROACH_DISTANCE_MM=200;
// Before sampling, require neutral drive + existing speed/rate checks AND a
// raw odometry pose staying within these bounds for the full quiet interval.
// Smaller epsilons reject more residual drift; longer quiet time adds latency.
static constexpr double STOP_POSE_STABLE_S=0.15,STOP_POSE_POSITION_EPS_MM=1.0;
static constexpr double STOP_POSE_HEADING_EPS_DEG=0.10;
// Stationary beams may be oblique (up to ~45 deg from the wall normal).
// Prefer the most perpendicular consistent beam. Moving assistance keeps its
// stricter REFERENCE_MIN_COMPONENT below. No forced turn occurs during capture.
static constexpr double STOP_REFERENCE_MIN_COMPONENT=0.70;
// Footprint protection has a separate lookahead from the goal coast estimate.
static constexpr double CLEARANCE_RESPONSE_S=0.18;
// TRANSLATION
static constexpr double SPEED_MMPS=350,ACCEL_MMPS2=300;
// Stop-goal speed envelope only; pass-through guides retain the normal speed cap.
// A larger distance starts the gentle final deceleration earlier.
static constexpr double FINAL_SLOWDOWN_DISTANCE_MM=350;
// End of the requested speed envelope; the shared electrical PWM floor still applies.
static constexpr double FINAL_SPEED_MMPS=30;
// Maximum requested slowing rate near a stop goal (mm/s^2); lower is gentler.
static constexpr double FINAL_DECEL_MMPS2=150;
static_assert(WALL_BLEND_TAU_S>0 && WALL_CORRECTION_MMPS>0,"Invalid wall response");
static_assert(FINAL_SLOWDOWN_DISTANCE_MM>POSITION_TOLERANCE_MM && FINAL_SPEED_MMPS>0 &&
    FINAL_SPEED_MMPS<=SPEED_MMPS && FINAL_DECEL_MMPS2>0,
    "Final stopping envelope must fit the position tolerance and global speed limit");
// TRANSIT HEADING: hysteresis prevents repeated small corrections.
static constexpr double TRANSIT_HEADING_START_DEG=12,TRANSIT_HEADING_RELEASE_DEG=6;
// Autonomous rotation tuning, shared by navigation and tape heading correction.
// Teleop retains its own 90 deg/s setting. These also apply on the final leg.
static constexpr double MAX_YAW_RATE_DPS=120;
static constexpr double MAX_YAW_RATE_RADPS=MAX_YAW_RATE_DPS*robot_geometry::PI/180;
// Optional minimum yaw request. Keep zero to preserve the acceleration ramp.
static constexpr double MIN_YAW_RATE_DPS=0;
static constexpr double MIN_YAW_RATE_RADPS=MIN_YAW_RATE_DPS*robot_geometry::PI/180;
static constexpr double TRANSIT_HEADING_START_RAD=TRANSIT_HEADING_START_DEG*robot_geometry::PI/180;
static constexpr double TRANSIT_HEADING_RELEASE_RAD=TRANSIT_HEADING_RELEASE_DEG*robot_geometry::PI/180;
// INTERMEDIATE POSES / SMOOTHING
static constexpr double INTERMEDIATE_POSITION_TOLERANCE_MM=25,MIN_PASS_SPEED_MMPS=120;
// Start steering toward the outgoing leg this far before an intermediate guide.
// Zero restores direct guide tracking and disables corner speed planning.
static constexpr double WAYPOINT_BLEND_MM=120;
// Maximum shift of the steering target. Keep it inside the guide acceptance circle.
static constexpr double WAYPOINT_LEAD_MM=20;
static_assert(WAYPOINT_BLEND_MM>=0 && WAYPOINT_LEAD_MM>=0,"Invalid waypoint blending distances");
static constexpr double INTERMEDIATE_HEADING_TOLERANCE_DEG=10;
static constexpr double INTERMEDIATE_HEADING_TOLERANCE_RAD=INTERMEDIATE_HEADING_TOLERANCE_DEG*robot_geometry::PI/180;
static constexpr double MIN_SEGMENT_MM=1;
static constexpr unsigned MAX_INTERMEDIATE_POINTS=32;
// Conservative wall association and complementary XY correction, Auto only.
static constexpr double WALL_MAX_INNOVATION_MM=100;
// Cap elapsed time on reacquisition. Keep the last offset through gaps.
static constexpr double WALL_MAX_INTERVAL_S=0.12;
static constexpr double WALL_CARRY_MM=350,WALL_CARRY_DEG=30,WALL_CARRY_S=2;
static constexpr double WALL_HISTORY_S=0.6,REFERENCE_MIN_COMPONENT=0.95;
// Three independent observations must agree before ranges steer the driving pose.
static constexpr double WALL_SAMPLE_SPREAD_MM=20;
static_assert(WALL_MAX_INTERVAL_S>0 && WALL_SAMPLE_SPREAD_MM>0 && WALL_HISTORY_S>0,
              "Wall timing and measurement spread must be positive");
// Rear-pair yaw references are optional, stopped-only, and never gate movement.
static constexpr bool SONAR_HEADING_ENABLED=true;
// Reject large gyro/sonar disagreements rather than guessing the correct wall/angle.
static constexpr double SONAR_HEADING_MAX_DIFFERENCE_DEG=8;
// Maximum change of the arena heading per stopped reference; no physical turn.
static constexpr double SONAR_HEADING_MAX_STEP_DEG=2;
// Ignore small residuals to avoid repeatedly adding sonar noise to the heading.
static constexpr double SONAR_HEADING_DEADBAND_DEG=0.5;
// Require near-perpendicular observations for a dependable planar-wall echo.
static constexpr double SONAR_HEADING_MAX_TILT_DEG=15;
// Three independent paired angle estimates must agree within this spread.
static constexpr double SONAR_HEADING_MAX_SPREAD_DEG=1.5;
// Staggered pings are not simultaneous; allow their normal ~0.1 s separation.
static constexpr double SONAR_HEADING_MAX_PAIR_SKEW_S=0.15;
// Narrow the normal sonar range specifically for angle references.
static constexpr double SONAR_HEADING_MAX_RANGE_MM=1500;
// Assumed half-width of the documented 15-degree beam, for wall-end clearance.
static constexpr double SONAR_HEADING_BEAM_HALF_ANGLE_DEG=7.5;
// ST1/ST3 only: bound each reference update while allowing a few-degree correction.
static constexpr double STORAGE_SONAR_HEADING_MAX_STEP_DEG=5;
// Accepted storage measurements update the frame fully; the configured goal window avoids unnecessary turns.
static constexpr double STORAGE_SONAR_HEADING_DEADBAND_DEG=0;
// Require tighter agreement of the three stopped rear-pair angle estimates.
static constexpr double STORAGE_SONAR_HEADING_MAX_SPREAD_DEG=1.0;
// At most this many physical yaw refinements; unavailable sonar never blocks arrival.
static constexpr unsigned STORAGE_SONAR_HEADING_MAX_REFINEMENTS=2;
static_assert(STORAGE_SONAR_HEADING_BLEND>0 && STORAGE_SONAR_HEADING_BLEND<=1 &&
    STORAGE_SONAR_HEADING_MAX_STEP_DEG>0 && STORAGE_SONAR_HEADING_DEADBAND_DEG>=0 &&
    STORAGE_SONAR_HEADING_DEADBAND_DEG<heading_control_config::FINAL_HEADING_TOLERANCE_DEG &&
    STORAGE_SONAR_HEADING_MAX_SPREAD_DEG>0 && STORAGE_SONAR_HEADING_MAX_REFINEMENTS>0,
    "Storage rear-wall refinement settings must be valid");
static_assert(SONAR_HEADING_BLEND>=0 && SONAR_HEADING_BLEND<=1 && SONAR_HEADING_MAX_STEP_DEG>0 &&
    SONAR_HEADING_DEADBAND_DEG>=0 && SONAR_HEADING_DEADBAND_DEG<SONAR_HEADING_MAX_DIFFERENCE_DEG &&
    SONAR_HEADING_MAX_TILT_DEG>0 && SONAR_HEADING_MAX_TILT_DEG<45 && SONAR_HEADING_MAX_SPREAD_DEG>0 &&
    SONAR_HEADING_MAX_PAIR_SKEW_S>0 && SONAR_HEADING_MAX_RANGE_MM>=localization_config::SONAR_MIN_RANGE_MM &&
    SONAR_HEADING_MAX_RANGE_MM<=localization_config::SONAR_MAX_RANGE_MM &&
    SONAR_HEADING_BEAM_HALF_ANGLE_DEG>0 && SONAR_HEADING_BEAM_HALF_ANGLE_DEG<45,
    "Rear-sonar heading reference weights, gates and range must be valid");
}
