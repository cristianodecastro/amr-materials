#pragma once
#include "RobotTypes.h"

// Configuration only. Route first, CONTROLLER GAINS AND FILTERS next,
// then hardware, limits and tolerances. All units are mm unless stated otherwise.

// EDIT HERE FIRST. Units: mm and degrees. Heading 0=north, -90=east, +90=west.
// For each waypoint: name, X, Y, heading, stop, X-wall, Y-wall.
// Wall -1 keeps that odometry axis. Requested initial axes start from the
// configured pose, then use consistent readings. stop=false is a transit guide.
namespace position_driver_config {
static constexpr Waypoint START          ={"Start",             1000, 900,-90,true,    0,1200};
static constexpr Waypoint STORAGE_LEFT   ={"Storage left",       270,1750,-90,true,    0,2000};
static constexpr Waypoint STORAGE_RIGHT  ={"Storage right",     1700,1700, 90,true, 2000,2000};
static constexpr Waypoint DELIVERY_LEFT  ={"Delivery left",      300, 400,  0,true,    0,   0};
static constexpr Waypoint DELIVERY_RIGHT ={"Delivery right",    1700, 400, 90,true, 2000,   0};
static constexpr Waypoint ST1            ={"ST1",                500,1760,-90,true,    0,2000};
static constexpr Waypoint INTERMEDIATE_LEFT ={"Intermediate left", 500,900,-90,false};
static constexpr Waypoint INTERMEDIATE_RIGHT={"Intermediate right",1500,900,-90,false};
static constexpr Waypoint WEST_CLEARANCE ={"West clearance",     270, 900,-90,false,   0,  -1};

// Choose initial placement and the exact route. No hidden route generation.
static constexpr Waypoint INITIAL_POSITION=START;
static constexpr bool SET_INITIAL_HEADING=true; // false keeps the current gyro frame
static constexpr Waypoint ROUTE[]={WEST_CLEARANCE,STORAGE_LEFT,ST1};
static constexpr unsigned ROUTE_COUNT=sizeof(ROUTE)/sizeof(ROUTE[0]);
// After ROUTE, wait for Next task before scanning and centring on tape.
static constexpr double SCAN_SPEED_MMPS=60,SCAN_ACCEL_MMPS2=80;
static constexpr double SCAN_CROSS_MAX_MMPS=30,SCAN_CROSS_DEADBAND_MM=10;
static constexpr double SCAN_MAX_TRAVEL_MM=300,SCAN_TIMEOUT_S=20;
static constexpr double TAPE_BLACK_LEVEL=0.55;
static constexpr unsigned TAPE_CHANNEL_MASK=0xF;
static constexpr double CENTER_MIN_SPEED_MMPS=30;
static constexpr double CENTER_LEVEL_TOLERANCE=0.10,CENTER_OUTER_CONTRAST=0.20;
static constexpr double CENTER_SETTLE_S=0.30,TAPE_LOST_S=0.40;
// Automatic follow-up after centring: retreat first, then lower the lift.
static constexpr double BACKWARD_AFTER_TAPE_MM=150,LIFT_AFTER_TAPE_MM=10;
}

// ============================================================================
// CONTROLLER GAINS AND FILTERS -- edit gains HERE, not in the controller .cpp.
// Each constant is defined once. The same namespaces reopen below for IO/limits.
// Change one coefficient at a time. KP increases response to position/angle error;
// damping reduces the command while already moving toward the target. Larger
// filter times smooth measurements more but also delay the observed response.
// Speed/PWM caps, minimum duties, ramps and tolerances remain in their named
// sections below; a gain cannot override those limits or the 15% drive floor.
// No integral (KI) gain is used by these controllers.
// ============================================================================

// AUTONOMOUS HEADING: used during route travel, final approach and retreat.
namespace navigation_config {
// Units: (rad/s)/rad = 1/s. Larger = stronger yaw correction; reduce if hunting.
// Final and transit heading corrections share this gain (not Teleop).
static constexpr double TRANSIT_HEADING_KP=1.5;
// Fraction 0..1 of a new stable wall-bias observation accepted per update.
// Larger = faster sensor assistance, more sensitivity to noise. Still bounded
// by WALL_MAX_STEP_MM; global odometry is only corrected while stopped.
static constexpr double WALL_BLEND=0.25;
}

// HEADING HOLD: tape tasks use this KP; navigation supplies its own KP above.
namespace heading_control_config {
// Units: 1/s. Larger = stronger correction toward the held tape-task heading.
static constexpr double HOLD_HEADING_KP=2.4;
// Dimensionless yaw-rate damping shared by navigation and tape heading control:
// yaw request = KP * angle error(rad) - damping * measured yaw rate(rad/s).
// Larger = less drive while already turning toward the goal; too large can
// release power too early. This does not steer Teleop.
static constexpr double HOLD_YAW_RATE_DAMPING=0.65;
}

// NEXT TASK: tape centring after the position route (Navigation tab).
namespace position_driver_config {
// Units: (mm/s)/mm = 1/s. Holds the forward coordinate during sideways scanning.
// Larger = stronger cross-track correction, capped by SCAN_CROSS_MAX_MMPS.
static constexpr double SCAN_CROSS_KP=1;
// Units: mm/s per normalized four-channel tape-balance error.
// Larger = faster lateral centring; too large may oscillate across the tape.
// CENTER_MIN_SPEED_MMPS and SCAN_SPEED_MMPS bound the resulting request.
static constexpr double CENTER_KP_MMPS=100;
}

// STANDALONE TAPE TESTS: Sensing tab, separate from Next task.
namespace position_control_config {
// Units: 1/s. Tape-test XY approach speed starts from distance error(mm) * KP.
// Larger = faster approach, subject to braking, acceleration and speed limits.
// The route/retreat controller uses a braking envelope, not this XY KP.
static constexpr double POSITION_KP=1.5;
// Seconds. Filters measured chassis speed used for tape-test waypoint braking.
static constexpr double VELOCITY_FILTER_S=0.08;
}
namespace tape_test_config {
// Units: mm/s per normalized CH1-minus-CH2 black-level difference.
// Larger = stronger centring corrections; the tape-test min/max speeds apply.
static constexpr double CENTER_KP_MMPS=100;
}

// Z LIFT: shared normal height control in Teleop and Autonomous; calibration
// uses fixed duties instead and is unaffected by these gains.
namespace lift_config {
// PWM fraction per mm of height error (0.015 = 1.5 percentage points per mm).
// Larger = stronger position correction, still capped by UP/DOWN_OUTPUT.
static constexpr double POSITION_KP=0.015;
// PWM fraction per (mm/s). Output = POSITION_KP * error - VELOCITY_KD * speed.
// Larger = more damping while approaching the requested height.
static constexpr double VELOCITY_KD=0.001;
// Seconds. Filters encoder-derived lift speed before applying the damping.
static constexpr double VELOCITY_FILTER_S=0.08;
}

// DRIVE SPEED DISPLAY/MONITORING: encoders do not trim individual wheel PWM.
namespace wheel_drive_config {
// Seconds. Larger = steadier measured wheel speed, with more monitoring lag.
static constexpr double SPEED_FILTER_S=0.060;
}

// TELEOP POSE DISPLAY ONLY: these do not steer motors or feed Autonomous XY/yaw.
namespace teleop_odometry_config {
// Fraction 0..1 weighting the acceleration-predicted velocity versus encoders
// at the nominal control period. Larger = more accelerometer influence/noise.
static constexpr double ACCEL_VELOCITY_BLEND=0.15;
// Seconds. Larger = slower tracking of accelerometer bias while stationary.
static constexpr double ACCEL_BIAS_TRACK_TAU_S=0.75;
// Fraction 0..1 correcting the displayed gyro-rate prediction toward navX yaw
// each update. Larger = faster tracking of the reported absolute yaw.
static constexpr double YAW_AHRS_CORRECTION=0.25;
}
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


static constexpr double FRONT_SENSOR_OFFSET_MM=171.6,REAR_SENSOR_OFFSET_MM=173;
static constexpr double LEFT_SENSOR_OFFSET_MM=60,RIGHT_SENSOR_OFFSET_MM=60;
static constexpr RangeSensorMount RANGE_SENSOR_MOUNTS[4]={
  {0,LEFT_SENSOR_OFFSET_MM,90},{-REAR_SENSOR_OFFSET_MM,0,180},
  {0,-RIGHT_SENSOR_OFFSET_MM,-90},{FRONT_SENSOR_OFFSET_MM,0,0}};
static constexpr int SONAR_COUNT=2;
// FlexDIO: even channel = trigger (A), odd channel = echo (B).
// Keep logical order front/rear for the dashboard and wall references.
static constexpr SonarConfig SONARS[SONAR_COUNT]={{2,3,"Front"},{0,1,"Rear"}};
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
static constexpr double FRONT_SONAR_CLEAR_HEIGHT_MM=120;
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
// Encoders monitor motion only. They never trim/boost/hold an individual wheel.
// Installed drivetrain cannot reliably move below this electrical duty.
// Applies to all nonzero drive commands in both modes; zero still means stop.
static constexpr double MIN_RUNNING_OUTPUT=0.15;
static constexpr double VECTOR_PEAK_FLOOR_MULTIPLIER=2;
// Autonomous only: do not turn near-neutral wheel cancellation into 15% PWM.
static constexpr double AUTO_NEUTRAL_WHEEL_RATIO=0.10; // fraction of largest wheel request
static constexpr double COMMAND_STOP_MMPS=0.01,COMMAND_STOP_RADPS=0.0001;
static constexpr double MAX_PLAUSIBLE_SPEED_FACTOR=3;
static constexpr double SPEED_WINDOW_S=0.060,MAX_SAMPLE_S=0.10;
static constexpr double ZERO_SPEED_MMPS=0.5;
static constexpr double STALL_REQUEST_MMPS=20,STALL_MEASURED_MMPS=3,STALL_OUTPUT=0.12,STALL_TIMEOUT_S=1;
static constexpr double DIRECTION_GRACE_S=0.30,WRONG_DIRECTION_TIMEOUT_S=0.25;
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
static constexpr double FINAL_HEADING_TOLERANCE_DEG=1;
static constexpr double HEADING_TOLERANCE_RAD=FINAL_HEADING_TOLERANCE_DEG*robot_geometry::PI/180;
static constexpr double STATIONARY_SPEED_MMPS=8,STATIONARY_YAW_DPS=0.5;
static constexpr double HOLD_HEADING_DEADBAND_DEG=0.25;
static constexpr double HOLD_HEADING_DEADBAND_RAD=HOLD_HEADING_DEADBAND_DEG*robot_geometry::PI/180;
static constexpr double HOLD_YAW_ACCEL_DPS2=180;
static constexpr double HOLD_YAW_ACCEL_RADPS2=HOLD_YAW_ACCEL_DPS2*robot_geometry::PI/180;
static constexpr double HOLD_BRAKE_RESPONSE_S=0.18,HOLD_RECHECK_S=0.060;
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
static constexpr double FINAL_SETTLE_S=0.65,FINAL_APPROACH_DISTANCE_MM=200;
// Only the heading tolerance tightens in the final window. Translation has the
// same cap and acceleration, with a continuous physical stopping envelope.
static constexpr double FINAL_BRAKE_RESPONSE_S=0.18;
// TRANSLATION
static constexpr double SPEED_MMPS=350,ACCEL_MMPS2=300;
// TRANSIT HEADING: hysteresis prevents repeated small corrections.
static constexpr double TRANSIT_HEADING_START_DEG=12,TRANSIT_HEADING_RELEASE_DEG=6;
// Navigation-only rotation tuning. Teleop retains 90 deg/s; tape retains its
// separate 20 deg/s default. These values also apply on the final leg.
static constexpr double MAX_YAW_RATE_DPS=120;
static constexpr double MAX_YAW_RATE_RADPS=MAX_YAW_RATE_DPS*robot_geometry::PI/180;
// Breakaway yaw floor, not a motor trim. Zero/braking/tolerance bypass it.
static constexpr double MIN_YAW_RATE_DPS=40;
static constexpr double MIN_YAW_RATE_RADPS=MIN_YAW_RATE_DPS*robot_geometry::PI/180;
static constexpr double TRANSIT_HEADING_START_RAD=TRANSIT_HEADING_START_DEG*robot_geometry::PI/180;
static constexpr double TRANSIT_HEADING_RELEASE_RAD=TRANSIT_HEADING_RELEASE_DEG*robot_geometry::PI/180;
// INTERMEDIATE POSES / SMOOTHING
static constexpr double INTERMEDIATE_POSITION_TOLERANCE_MM=25,MIN_PASS_SPEED_MMPS=120;
static constexpr double INTERMEDIATE_HEADING_TOLERANCE_DEG=10;
static constexpr double INTERMEDIATE_HEADING_TOLERANCE_RAD=INTERMEDIATE_HEADING_TOLERANCE_DEG*robot_geometry::PI/180;
static constexpr double LOOKAHEAD_MM=100,CORNER_BLEND_MM=25;
static constexpr double MIN_SEGMENT_MM=1;
static constexpr unsigned MAX_INTERMEDIATE_POINTS=32;
// Conservative wall association and complementary XY correction, Auto only.
static constexpr double WALL_MAX_INNOVATION_MM=100,WALL_MAX_STEP_MM=5;
static constexpr double WALL_HISTORY_S=0.6,REFERENCE_MIN_COMPONENT=0.95;
// Three independent observations must agree before ranges steer the driving pose.
static constexpr double WALL_SAMPLE_SPREAD_MM=20;
}
// Stop/settle XY controller retained for the tape approach. Navigation's
// continuous final-leg tuning lives in navigation_config above.
namespace position_control_config {
static constexpr double POSITION_TOLERANCE_MM=navigation_config::POSITION_TOLERANCE_MM;
static constexpr double MIN_APPROACH_MMPS=120;
static constexpr double NEAR_TARGET_MM=60,CAPTURE_RADIUS_RATIO=0.7;
static constexpr double BRAKE_RESPONSE_S=0.18;
static constexpr double CORRECTION_MAX_S=0.50,CORRECTION_REST_S=0.18,WAYPOINT_SETTLE_S=0.30;
}
// Explicit-start corner reference and tape approach. Arena +X east, +Y north.
namespace tape_test_config {
static constexpr double START_HEADING_DEG=0; // north, under the new arena convention
static constexpr ArenaPoint TARGET_FROM_LEFT={220,500},TARGET_FROM_RIGHT={580,500};
static constexpr double LEFT_WALL_X_MM=0,REAR_WALL_Y_MM=0;
static constexpr double DRIVE_SPEED_MMPS=localization_config::TELEOP_SPEED_MMPS;
static constexpr double DRIVE_ACCEL_MMPS2=localization_config::TELEOP_ACCELERATION_MMPS2;
static constexpr double DRIVE_TIMEOUT_S=35;
static constexpr double SCAN_SPEED_MMPS=60,SCAN_ACCEL_MMPS2=80,CENTER_MIN_SPEED_MMPS=30;
static constexpr double SCAN_MAX_TRAVEL_MM=300,SCAN_TIMEOUT_S=20,TAPE_ACQUIRE_LEVEL=0.40;
static constexpr double CENTER_BLACK_MIN=0.55,CENTER_LEVEL_TOLERANCE=0.10,CENTER_VOLTAGE_TOLERANCE_V=0.20;
static constexpr double CENTER_OUTER_CONTRAST=0.20,TAPE_SETTLE_S=0.30,TAPE_LOST_S=0.40;
static constexpr double NO_PROGRESS_TIMEOUT_S=2,PROGRESS_MM=2;
static constexpr double PROGRESS_EFFORT_MMPS=20,REFERENCE_NORMAL_COMPONENT=0.98;
}
