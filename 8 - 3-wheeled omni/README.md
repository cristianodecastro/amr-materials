# Project 8: three-wheel omni robot

Standalone WPILib 2020 / Studica VMX-pi project. Project 7 is a separate reference project and is not modified or required.

## Installed drive

Top view, with robot-forward toward the TOP of the supplied wheel diagram:

| Titan port and encoder | Wheel | Radial position in body frame |
| --- | --- | --- |
| M0 | Front-left / picture upper-left | 60 degrees |
| M1 | Rear / picture bottom | 180 degrees |
| M2 | Front-right / picture upper-right | 300 degrees |

M3 is the Z lift, with its own Titan encoder and upper/lower FlexDIO switches. Its Teleop D-pad controls, height tasks, repeatable warm-up calibration and diagnostics are on the Manipulator tab, together with both restored Studica servos.

Body coordinates are +X forward, +Y left; positive rotation is counterclockwise. The picture instead draws +Y toward the robot front. Picture angles 150/270/30 degrees therefore become body angles 60/180/300 degrees. Arena coordinates remain +X east and +Y north. Heading zero is NORTH (+Y), +90 degrees is west, -90 degrees is east, and +/-180 degrees is south. Tape tests start north; Navigation accepts a supplied starting heading. Arena yaw is converted to Cartesian angles only for trigonometry; raw gyro yaw remains a reset-relative reference.

Wheel diameter is 102 mm. The center-to-wheel-center distance L is 159.74 mm for all three tangent wheels. This is the rotational moment arm, not the wheel radius. Encoders use 1464 counts per wheel revolution, giving approximately 0.218881455 mm/count. No external gearing is configured.

For body forward speed f, left speed l, and CCW yaw rate w (rad/s), tangent wheel speeds in mm/s are:

- M0: -sqrt(3)/2 * f + 0.5 * l + L * w
- M1: -l + L * w
- M2: +sqrt(3)/2 * f + 0.5 * l + L * w

Positive canonical wheel speed follows the CCW tangent arrows in the diagram. The installed motors require negative Titan electrical duty for that direction: `WHEEL_MOTOR_SIGN={-1,-1,-1}`. This polarity is applied once at the final hardware output, equally in Teleop and Autonomous. The dashboard PWM shows the signed electrical duty, so its sign can differ from the canonical wheel-speed request. Wiring polarity entries in RobotConfig.h are signs only, not motor trims.

Motor polarity does not determine encoder wiring polarity. The corrected physical observation is that manually rolling the whole chassis CLOCKWISE increases all three raw encoder counts. Therefore `WHEEL_ENCODER_SIGN={-1,-1,-1}` converts them to the CCW-positive wheel convention. This conversion is applied once in autonomous odometry, Teleop pose telemetry and the shared wheel-speed/direction monitor; hardware and dashboard encoder counts remain raw. If wiring changes, repeat the Disabled rolling check: during CCW motion, decreasing raw counts require -1 and increasing raw counts require +1. The gyro remains CCW-positive.

Commands and encoder odometry use the same geometry. Odometry subtracts gyro rotation from each wheel's travel and integrates nominal encoder distance with reset-relative gyro heading. The former 180-degree layout offset, reversed yaw multiplier and empirical 0.9555 odometry scale are removed.

The mixer produces proportional wheel requests with common saturation. At the final Titan output, every nonzero drive command has a **15% minimum electrical duty**, configured by `wheel_drive_config::MIN_RUNNING_OUTPUT`. This applies to translation, rotation and heading correction in Teleop, tape tests and navigation. A deliberately stationary wheel, neutral command, Stop, Disable or fault still produces exactly zero. If an output cap is below 15%, the output is zero rather than exceeding the cap. CAN duties are rounded to whole percentages; the Navigation PWM readouts display the actual electrical duty, so they show zero or at least 15% in magnitude. The floor can change wheel-speed ratios at low requests, so it is a breakaway setting, not a calibrated speed guarantee.

Autonomous now applies a bounded common scaling before the final floor. For example, a small lateral request needs wheel magnitudes 15/30/15 to preserve zero yaw; independently flooring all three to 15 changes the chassis direction. The common scaling preserves ratios where possible and never raises an already larger command above its existing peak just to satisfy a nearly cancelled wheel. Its increased peak is bounded to 30% (or the lower electrical cap). The final per-wheel 15% rule still applies. Teleop does not use this new common scaling, and encoder readings never apply motor trims.

Before this Auto-only scaling, wheel requests below **AUTO_NEUTRAL_WHEEL_RATIO=0.10** of the largest wheel request are now set to true zero. A tiny transverse correction must not turn a nearly stationary wheel into a 15% steering input. For example, duty requests 0.02 / 0.0002 / -0.02 produce 15% / 0 / -15% canonical duty, rather than boosting the main pair to 30% and the almost-neutral wheel to 15%. Lateral 1:2:1 and pure-rotation vectors remain active, with the normal PWM floor. This is a shared near-cancellation rule, not an individual wheel trim; Teleop does not use it. Its threshold is editable in wheel_drive_config.

There are no individual motor trims, early-wheel holds or extra wheel-output ramps. Chassis limits remain half the estimated no-load wheel speed, 90% maximum electrical output, 400 mm/s^2 translation acceleration, and 90 deg/s rotation with 45 deg/s^2 acceleration. Chassis braking still reaches a true zero, which bypasses the running-duty floor.

## Four-tab dashboard and position driver (P8-r54)

Exactly four custom tabs are published, each within **8 columns x 4 rows**:

| Tab | Purpose |
| --- | --- |
| Navigation | Separate X, Y and theta numeric displays; M0/M1/M2 raw counts / measured mm/s / actual PWM; compiled route/initialization displays; Initialize/Run/Stop |
| Manipulator | Lift height/target/error/PWM, limits, calibration, height commands, both servo angles/enabled states |
| Sensing | Sonar/IR distances and validity, front-reference clearance, IMU/odometry readiness, Cobra voltage/tape state, left/right tape tests |
| Camera | Take photo, capture status, last still preview, filename, size, count |

The robot no longer publishes Motion, Storage test, Lift, Servos or Tape test tabs. Startup clears stale NetworkTables entries; an existing desktop Shuffleboard layout can still retain obsolete local tabs. Reopen with a fresh layout if needed. Boot and both operating modes select Navigation.

Teleop is unchanged: center sticks to arm, left stick translates including diagonals, right stick rotates, D-pad jogs the lift. Triangle toggles FlexDIO 10 between 0/180 degrees; L1/R1 independently step FlexDIO 11 by +15/-15 degrees. Disabled/Test cannot drive actuators. **The first Autonomous enable now deliberately calibrates the lift.**

### Route and initial placement: edit the first section of RobotConfig.h

The beginning of **RobotConfig.h** now contains named **Waypoint** values and the route. Position IDs, configuration enums, parallel pose/wall arrays, source/destination matrix and string parsers have been removed. The remaining sections contain active hardware and controller settings. Speeds, gains, PWM floors, sensor conversions, lift/servo behavior and camera acquisition settings are retained.

Each waypoint row has these fields:

| Field | Meaning |
| --- | --- |
| name | Name shown on Navigation |
| X, Y | Robot-center coordinates in mm |
| heading | Degrees: 0 north, -90 east, +90 west |
| stop | true = task stop; false = pass-through guide |
| X-wall, Y-wall | Global obstacle coordinates for optional stopped references; -1 skips that axis |

Existing named values are **START**, **STORAGE_LEFT**, **STORAGE_RIGHT**, **DELIVERY_LEFT**, **DELIVERY_RIGHT**, **ST1**, **INTERMEDIATE_LEFT**, **INTERMEDIATE_RIGHT**, and **WEST_CLEARANCE**. Their poses retain the previous numerical values. Shared data types are in RobotTypes.h; RobotConfig.h contains settings, not lookup/selection algorithms.

Choose **INITIAL_POSITION=START** (or another named waypoint) and edit its row as needed. On an explicit **Initialize**, the robot must physically be at that configured placement. Once stopped, it installs that pose as the X/Y baseline and refines eligible axes with valid, consistent wall readings. An unobserved axis uses the configured placement, rather than retaining an estimate from a previous run. Ordinary arrival references remain incremental: they never reset the robot to a named pose.

An explicitly skipped axis (wall coordinate **-1**) is the exception: it keeps its current coordinate even during Initialize. Thus X-only/Y-only initialization remains independent. Preset fallback applies to requested axes whose readings are unavailable or inconsistent.

**SET_INITIAL_HEADING=true** makes Initialize assign INITIAL_POSITION.headingDeg with a gyro-relative offset. This is now the default, preventing a stale heading frame after repositioning. Set it false to preserve the existing gyro-derived arena heading. The gyro sampling period and continuous yaw processing are unchanged.

At Start the robot faces east/-90 degrees. The **left IR observes the horizontal wall at Y=1200**, so center Y = 1200 - left range - 60 mm. The **rear sonar observes the west wall at X=0**, so center X = rear range + 173 mm. A valid left IR cannot supply X at that heading.

### Optional references never block travel because a range is absent

Press **Initialize** while Disabled, or use Run in enabled Autonomous. The robot still must be measured stopped before any global reference: zero chassis PWM, stationary encoder translation and gyro yaw, with fresh readings acquired after the stop.

Every available requested axis is corrected independently. If rear sonar is invalid or stale, explicit initialization uses the configured X baseline, a usable left IR can still refine Y, and initialization completes. If every range is unusable, it uses the configured placement without claiming a sensor correction. For example, status can show **X preset (rear sonar unavailable); Y sensed (left IR)**. A return must also agree with the declared placement within **navigation_config::WALL_MAX_INNOVATION_MM=100**. In-range returns from an internal divider/object cannot move the initial pose far from Start. Disagreement keeps the preset and reports **echo disagrees**, without blocking travel. Ordinary non-seeding references still keep their unobserved coordinates unchanged.

Valid rear-sonar samples acquired later continue to assist the driving pose as the robot approaches a wall. This assistance remains bounded and checked against known wall geometry, with the actual acquisition heading and sensor mount taken into account. It does not commit global odometry during motion. Global range corrections remain limited to stopped reference/arrival phases.

The configured initial placement must be reasonably close to the physical placement: an unavailable sensor cannot measure an unknown coordinate. After manually putting the robot back at Start, press **Initialize** before **Run**. Check the separate numeric displays, rather than the route-name field: X should be near 1000 mm, Y near 900 mm and theta -90 degrees. Run without a new Initialize continues from the existing localization/reference; it does not assume a physical relocation occurred.

### Build the exact route

Inside **position_driver_config**, the current route is:

    static constexpr Waypoint INITIAL_POSITION=START;
    static constexpr bool SET_INITIAL_HEADING=true;
    static constexpr Waypoint ROUTE[]={WEST_CLEARANCE,STORAGE_LEFT,ST1};
    static constexpr bool TAPE_AFTER_ROUTE=false;

Change waypoint rows to edit numerical coordinates. Add, remove or reorder waypoint names in ROUTE to change the path. For one destination, use a single entry such as ROUTE[]={STORAGE_LEFT}. There is no hidden route generation: include all guides needed for clearance. For example, a cross-court transfer can explicitly use INTERMEDIATE_LEFT, INTERMEDIATE_RIGHT, DELIVERY_RIGHT. Build and deploy after edits.

A stop=false point becomes a continuous guide before the next stop=true point, using relaxed 25 mm / 10 degree transit guidance. The last route point is always treated as the final stop, even when its stop flag is false. Named stops use 10 mm / 1 degree with simultaneous XY/rotation and optional stopped references. The route must contain 1..32 finite in-arena points; compile-time validation lives with the navigation controller rather than filling the configuration header with lookup functions.

Navigation remains display-only for configuration. **Initialize / Run / Stop** are its only action inputs. The displayed route includes code-defined names and poses. Current **X (mm)**, **Y (mm)** and **Theta (deg)** remain separate numeric fields, with motor counts/speed/PWM retained. The four custom tabs and compact 8 x 4 layout are unchanged.

Run while Autonomous is enabled executes the compiled route, automatically applying initialization first if needed. Run during first-enable lift startup remains queued until calibration and sonar clearance finish. Repeated Run while travelling does not restart it. Stop, Disable or mode change cancels without automatic resume. Manipulator, Sensing and Camera buttons retain their existing scope.

### Tape tasks under Sensing

**position_driver_config::TAPE_AFTER_ROUTE** is false by default; change it in the header to enable the final tape search. **Tape at end** on Navigation is a read-only indicator. When enabled, after the final pose/reference the position driver scans robot-right, holding its actual arrival heading and cross-track position. At ST1 heading -90 this is arena south/-Y. It stops on the first fresh valid black-tape reading on any enabled Cobra channel, takes an optional stopped reference and remains stopped. It does not center tape or pick up pieces.

Defaults in **position_driver_config**: 60 mm/s, 80 mm/s^2, 300 mm or 20 seconds of valid scanning, black threshold 0.55, CH0..CH3 mask 0xF. Invalid Cobra data commands zero and waits; it cannot declare success. There is no fixed ST1 X/heading in the search controller.

Sensing also has **Tape from left / Tape from right / Stop tape** for the existing corner reference, approach to (220,500)/(580,500) and inward CH1/CH2 centering. Stop tape cancels a standalone task or active end-of-route scan; Navigation Stop cancels the position sequence. Choose one task at a time.

### First-enable lift calibration and front-sonar clearance

First Autonomous enable after program startup automatically seeks bottom at **-5% PWM**, then makes **one upward stroke at +5% PWM** and finishes at the upper switch. It retains the default 200 mm target without another traverse. The chassis stays stopped through calibration and until the lift clears the front sonar. A Navigation Run pressed during startup is retained and begins after this sequence finishes.

Successful startup is remembered for the current program run, so later Autonomous enables do not repeat it. An interrupted unfinished startup retries on the next Autonomous enable. A calibration fault does not loop automatically: use **Manipulator / Calibrate lift**, then Run again. Manual calibration remains available and cancels an active XY task.

Front sonar can support moving range feedback or stopped references only at height **>=120 mm minus the existing 1 mm Z tolerance**, therefore **>=119 mm**. Unknown height excludes it unless the physical upper switch proves the lift is at the top. Bottom/conflicting switches exclude it.

Visibility is checked at ping time, echo read and current control update. An obstructed cached echo cannot become usable merely because the lift was raised afterward; a fresh clear acquisition is required. Sensing still shows raw sonar distance/echo validity separately from **Front ref clear**, which indicates lift visibility. Other sensors remain usable. Settings are in **lift_config**: **CALIBRATE_ON_FIRST_AUTONOMOUS**, **FRONT_SONAR_CLEAR_HEIGHT_MM**, **POSITION_TOLERANCE_MM**, duties and default height.

Navigation does not operate the servos or pick up pieces. Normal lift/XY tasks may run together; calibration owns a chassis stop.

### Sensor support and photos

Sonars use FlexDIO 2/3 front and 0/1 rear, even trigger/odd echo. IR uses Analog In 0 left and 1 right, retaining the Sharp x2 conversion and 60 mm offsets. Front sonar offset is 171.6 mm; rear 173 mm. Cobra analog J1 remains on I2C, CH0 leftmost through CH3 rightmost, with the supplied fixed white/black calibration.

Fresh valid ranges assist a separate driving pose while moving. Global odometry references require zero chassis PWM, encoder body speed <=8 mm/s and gyro yaw <=0.5 deg/s. Optional stopped arrival references wait 0.25 seconds and accept post-stop/post-stage samples. Unobserved arrival axes preserve odometry; explicit initialization uses its configured baseline for requested axes. No sensor-required travel veto is added.

Camera acquisition remains on demand. Take photo opens USB only for capture, closes it before PNG encoding and holds the last still preview at 1 fps without new USB acquisition. Images retain their 180-degree correction and save to /home/pi/SkillsChallenge/captures; copy them to C:\Users\LENOVO\Pictures\CameraServer on the PC. Photos never enable motion.

## Navigation control and tuning

Final named stops use 10 mm / 1 degree and a stationary settle. Guides use relaxed tolerances and continuous lookahead; translation and rotation overlap. The following motion/heading settings are unchanged by the dashboard consolidation.

During transit, heading correction starts above **12 degrees** of error and releases near **6 degrees**. The yaw cap is **120 deg/s throughout Navigation** (previously 90), and heading gain is **1.0** (previously 0.8), for faster goal rotation. Teleop retains 90 deg/s and tape retains its own limit. Active Navigation yaw requests have a **40 deg/s minimum**, with exact zero retained for tolerance, braking/coasting and hold recheck. The minimum bypasses the ineffective lowest part of the yaw ramp; ramping continues above it. A pure turn requests about 19% electrical duty with this geometry. Tape and Teleop do not receive this new minimum. The heading gain stays **1.0 throughout Navigation**, including the goal: the former 1.2 approach gain and separate 2.4-gain final-turn handoff are removed. On the final leg the target is the actual goal heading, so a large requested turn starts during travel. Within the last **200 mm**, only the heading tolerance tightens to **1 degree**; it stays tight for the rest of the run, avoiding threshold chatter if sensor offsets change the remaining distance. XY and yaw remain concurrent. Sensor-based global XY correction is still committed only during the stopped final settle.

Translation retains the same **350 mm/s cap** and **300 mm/s^2 acceleration**. There is no reduced-speed goal mode, mandatory XY-stop-then-turn, or timed brake/settle/correction-pulse cycle in Navigation. A continuous stopping-distance envelope accounts for the remaining distance, acceleration and **0.18 s brake response**; physical braking to stop within 10 mm is retained. The final 0.3 s settle happens only once both XY and heading meet their tolerances. The existing 15% nonzero motor-output floor remains. The route is defined by your intermediate poses: no automatic obstacle detour or collision-veto layer remains. Place the poses so the segments, corner blends and turns have room for the robot and manipulator.

### Motion tuning in one header

Edit **`src/main/include/RobotConfig.h`** for all motion tuning. The index at its top identifies each section. Angles intended for tuning are specified in degrees; their radian constants are derived automatically.

| Section | Main settings |
| --- | --- |
| `navigation_config` | Translation speed/acceleration; 25 mm intermediate and 10 mm final tolerances; lookahead/corner blend; 12/6 degree transit hysteresis; transit gain; 200 mm tolerance-tightening distance; constant heading gain; continuous final-braking response; final settle duration; range blend/step limits |
| `heading_control_config` | Final 1 degree tolerance; yaw speed/acceleration; rate damping; coasting prediction; heading recheck; stationary thresholds |
| `position_control_config` | Tape-test XY gain, speed, braking, capture radius, filtering and correction/rest/settle times (Navigation does not use these pulse phases) |
| `wheel_drive_config` | PWM floor; bounded common output scaling; neutral thresholds; encoder speed, stall and direction thresholds |
| `localization_config` | Wheel geometry/count conversion; sensor mounts; control/sample timing; Teleop speeds, acceleration and stick deadband |
| `tape_test_config` | Tape approach targets, speed/acceleration, scan/centering settings and task limits |

The tape-test XY controller reads `position_control_config`; Navigation uses its own continuous final-leg settings in `navigation_config`. Moving existing Teleop values into named constants preserves their previous defaults. No motion gain, speed limit or tolerance needs a source-file edit.

### Sensor geometry and driving feedback

This first version uses the four known outer arena walls plus the additional reference planes entered at initialization. It is sensor-assisted localization against known coordinates; it does not learn unknown obstacles as a SLAM system.

The unused restricted-region table has been removed. The court drawing remains the placement reference; the route is explicit and must clear the physical structures. Only the horizontal wall faces used by live range assistance remain in arena_config.

The horizontal wooden wall below the upper region is separate from that restricted region. Its finite reference uses X=700..1300 mm (600 mm centred on X=1000), with faces Y=1200/1220 mm. These remain editable estimates based on the drawing and the user's approximate confirmation. `HORIZONTAL_WALL_REFERENCE_ENABLED` is now **true**. Only beams that intersect its actual span can reference it; beams passing its ends can still reference outer walls. The usual valid/fresh-reading and discrepancy checks apply, including sensor mount offsets and acquisition-time heading. This adds no sensor-required stop or clearance failure.

Sensor mounts in the body frame (+X forward, +Y left) remain:

| Sensor | Body offset (forward, left), mm | Beam angle from body-forward |
| --- | --- | --- |
| Left IR | (0, 60) | +90 degrees |
| Rear sonar | (-173, 0) | 180 degrees |
| Right IR | (0, -60) | -90 degrees |
| Front sonar | (171.6, 0) | 0 degrees |

Every beam stays perpendicular to its robot side. For arena heading `h`, the Cartesian rotation is `h + 90 degrees`. Both the mount offset and beam direction are rotated with that angle. For a known plane X=Xw, the inferred center is `Xw - rotated_mount_x - range * beam_x`; Y uses the corresponding Y components. Multiple readings of one axis use squared beam-component weights.

A short pose history supplies the heading/position at acquisition time, including the sonar ping time. Oblique readings and readings during rotation can contribute; there is no near-normal-heading or low-yaw-rate requirement. Exactly parallel beams cannot observe the perpendicular axis.

A reading must have a valid flag, finite in-range value and fresh timestamp. IR validity uses the existing final doubled distance (100-800 mm); sonar validity is 20-4000 mm. Cached readings are consumed once. A reading more than 100 mm from the predicted known-wall range is not associated with that wall and is silently skipped; a valid return from an unrelated object must not redefine the global position. None of these range checks stops motion.

While driving, the accepted sensor/encoder discrepancy updates a separate offset, blended by 25% and limited to 5 mm per new update per axis. The controller uses **encoder pose + range offset**. For example, at heading 0 a rear reading of 277 mm plus its 173 mm mount offset indicates center Y=450 mm. If encoder Y is 500 mm, driving feedback gradually incorporates the -50 mm difference. Encoder distance, wheel calibration, gyro reference and global odometry are not rewritten during travel.

Navigation shows sensor-assisted pose while driving/searching and global odometry while initializing/stopped. When readings are missing or invalid, the route continues from encoders/gyro and the last accepted driving offset; invalid values never become zero-distance corrections.

### Stopped goal update

After the normal goal pose/heading check and a 0.3-second stationary settle, only range estimates acquired during that settle and still supported by fresh valid sensor data may be committed to global XY odometry. There is no extra sensor-residual gate and no requirement that every sensor be available. If the resulting position is outside the 10 mm tolerance, the normal position controller makes the final correction. Otherwise the goal completes. Unavailable ranges are skipped, not treated as task failures.

The same valid selected ranges may establish global X/Y during explicit initialization before travel. No covariance machinery, motor trims or empirical odometry scales are added.

### Remaining stops and validation

The retained navigation protections are explicit Stop/Disable/disconnect, unavailable or invalid gyro/odometry/control data, and the existing hardware motor/encoder fault checks. Malformed/nonfinite settings are rejected before starting. There is no navigation task deadline, progress watchdog, scene-feasibility error, recovery failure or sensor-required travel gate.

The bounded late-sample handling remains: autonomous odometry preserves encoder travel through intervals up to 500 ms, while controller ramps use at most a 40 ms step. Larger/unusable feedback gaps remain control-data faults during travel. Sensor initialization can recover an old odometry health fault by resetting it, while retaining IMU/Control Station/clock checks. Old drive faults do not prevent a sensor-only reference; they remain checked before driving. Teleop driving behavior, camera capture, project 7 and build/vendor configuration are unchanged. Raw/reference/drift values remain available through Localization accessors; the compact dashboard shows controlled heading. The first value is the CCW-signed AHRS yaw; the second is the stored arena-heading offset; the third is the separately tracked stationary drift correction. Goal changes and range corrections never write raw yaw or the arena offset. Explicit numeric-heading initialization, mode synchronization, and the first ready sample after startup/reconnection establish an offset; the goal controller reads heading. This makes physical turning, a changed reference, and sensor drift distinguishable.  The r40 zero-motion correction below stabilizes the autonomous control heading while rest is supported by wheel/output/acceleration observations; it does not recalibrate the IMU.

`Navigation.cpp` now contains route following, reference initialization and range support. `Autonomous.cpp` retains the shared heading/position and tape controllers. `LocalNavigation.cpp` and its planner/map classes are deleted. Existing component-check source covers beam/mount projections, invalid readings, stopped correction, control transitions and timing; motion-model simulation code has been removed. No simulations are run after the user's prohibition. Validation for this revision is compilation/build checks; physical behavior must be evaluated on the robot.

### Yaw drift investigation and calibration (P8-r37)

The base autonomous arena heading is `wrap(-AHRS.GetYaw() + arena_offset)`. With r40 stationary stabilization enabled, it is `wrap(-AHRS.GetYaw() - stationary_correction + arena_offset)`. The minus sign converts VMX clockwise-positive yaw to our CCW-positive convention; the offset maps the current sensor yaw to the arena heading requested at initialization. There is no elapsed-time term or gyro-rate integration in this autonomous angle, no goal-dependent offset, and no accelerometer yaw correction. A constant offset cannot create a steadily increasing angle. AHRS GetYaw is already the board's processed/integrated yaw, not a raw gyro-rate reading.

The installed navX 3.1.413 sources in the local Gradle cache were inspected: AHRS GetYaw applies only its own yaw-zero offset; GetRate delegates to ContinuousAngleTracker, whose implementation returns a sample angle increment rather than dividing by sample time. The project's timestamp-based YawRateEstimator is therefore retained. Its output is used for rate damping, not added into autonomous yaw. The legacy Teleop pose observer is unchanged; it does not feed Autonomous.

The user observed about 20 degrees in five minutes with Autonomous enabled: approximately 4 degrees/minute. Without observing the raw-yaw/offset pair and actual motor outputs, this does not by itself distinguish sensor drift from physical turning driven by heading correction. It is higher than the roughly 1 degree/minute typical yaw drift documented for this VMX generation. No hard-coded drift-rate integration, magnetometer substitution or repeated ZeroYaw is introduced. The r40 stationary correction is conditional on zero-motion observations and remains separately visible.

Code changes:

- Sample yaw and its board timestamp together once per normal control cycle, then share that cached yaw/rate between odometry, control and dashboard. Reject a packet if its timestamp changes while reading it; do not mix two sensor updates.
- Do not use pre-calibration constructor readings as the final arena reference. Wait nonblockingly for startup calibration and a 2.1-second initial yaw-offset settling interval with fresh packets, then synchronize the existing arena heading once. The control period and AHRS/SPI configuration remain unchanged.
- The settling guard is startup/reconnect-only; it does not run at goals or each time the motors stop. It does not certify that factory calibration or physical mounting is correct. Neither IsMoving nor IsRotating gates readiness. The r37 IsMoving condition could continually restart the settling timer and keep IMU ready false indefinitely; r39 removes that condition. Readiness now requires connection, completed sensor calibration, fresh packets, and a fixed 2.1-second grace period. Freshness accepts a change in either the sensor timestamp or received-update counter. Gyro status distinguishes disconnected, calibrating, stale stream, and settling states.
- The stationary correction remains internal; Navigation displays controlled heading and Sensing displays IMU ready. Detailed raw-yaw/reference/correction and IMU status remain available through code accessors without extra dashboard tiles.

Physical verification and recovery:

1. Disable the robot. Mount VMX securely and horizontally, with its yaw axis vertical (or configure the documented OmniMount orientation if mounted differently). Avoid touching or moving it during startup calibration.
2. Wait for IMU ready and then keep it fully still for at least another 15 seconds. VMX's documented on-the-fly gyro calibration begins after about 8 seconds of stillness and takes another 7-8 seconds. This corrects gyro bias; it does not restore an arena reference lost to earlier drift.
3. Initialize the desired arena heading. Enable Autonomous and let automatic lift startup finish without pressing Run or a tape-task button. Check all three Navigation PWM readings are zero, then compare controlled heading over 30-60 seconds. Detailed raw-yaw/offset diagnosis requires temporary code instrumentation. No robot-model simulation is involved.
4. A changing raw yaw with fixed offset and zero outputs indicates a sensor/calibration/mounting issue. A changing offset indicates a reference/reset event. Nonzero outputs mean heading control may be physically turning the robot and are a different test condition.
5. If raw yaw still drifts significantly, perform the VMX factory calibration described by Studica: while Disabled, hold CAL for at least 10 seconds, release it, confirm the CAL LED briefly flashes, and press RESET. Keep the board level and completely still through calibration and the initial yaw-offset phase. Reconnect/reinitialize the arena pose afterward. Do not treat Initialize pose or ZeroYaw as gyro-bias calibration.

Primary references: [Studica VMX orientation, calibration and navXUI](https://docs.wsr.studica.com/en/latest/docs/VMX/navx.html), [VMX-pi yaw drift](https://pdocs.kauailabs.com/vmx-pi/guidance/yaw-drift/), and [navX AHRS API](https://www.kauailabs.com/public_files/navx-mxp/apidocs/java/com/kauailabs/navx/frc/AHRS.html). The VMX documentation is used for this board's calibration timing rather than Generation 2 navX2 specifications.
### Stationary heading stabilization and minimum rotation (P8-r40)

All tuning remains in RobotConfig.h: `navigation_config::MIN_YAW_RATE_DPS=40` and `yaw_stability_config` for zero-motion confirmation. These changes apply to Autonomous; Teleop controls and its pose algorithm are unchanged.

Autonomous odometry does not integrate a rate into its yaw. It reads the processed navX yaw. The remaining small change can already be present in that processed value. The new StationaryYawCorrection uses a zero-angular-motion observation to subtract incremental apparent yaw changes only after all three raw encoder counts have stayed unchanged, all three actual PWM outputs are exactly zero, world linear acceleration is below 0.02 g, and raw yaw is slowly varying for one second. The average raw change is limited to 0.5 deg/s, with 0.05 degree noise allowance and a 0.10 degree maximum single-frame jump. A window is used so ordinary yaw quantization does not restart confirmation every packet.

Any motor output, encoder movement, acceleration, large yaw step, invalid sample or excessive interval immediately stops updating the correction. While moving, the accumulated correction is held constant and the full measured yaw changes pass through; no constant bias rate is integrated during motion. The yaw-rate feedback is zero only while the zero-motion observation is active. Raw AHRS yaw is not modified, the arena reference remains separately defined, and readiness does not depend on this stabilization feature. Set `yaw_stability_config::ENABLED=false` to disable it.

This is an explicit stationary-heading observation, not proof that the IMU has been calibrated. It assumes the robot is resting on the court with working encoders. If lifted/carried or the encoders are disconnected, a very slow physical rotation may be indistinguishable from drift; disable stabilization for those conditions. Real manual rolling rotation is detected through the wheel counts, subject to encoder resolution. Drift during active motion still requires proper sensor calibration or an independent heading reference.

The controlled angle is raw yaw minus stationary correction plus arena reference. The compact Navigation tab displays that controlled heading, without extra diagnostic tiles or a task gate. No simulations are executed; physical smoothness and the 40 deg/s breakaway setting require evaluation on the installed robot.
## Lift height, warm-up and servos

| Component | Physical connection | Software/control |
| --- | --- | --- |
| Z lift motor and encoder | Titan M3 and encoder port 3 | Positive duty raises; raw counts increase |
| Upper switch, NO to GND | FlexDIO 9 | DigitalInput(9), pressed = LOW; blocks Up |
| Bottom switch, NO to GND | FlexDIO 8 | DigitalInput(8), pressed = LOW; blocks Down; establishes Z=0 |
| Triangle servo | FlexDIO 10 | Studica Servo PWM 20, Triangle toggles commanded 0/180 degrees |
| L1/R1 servo | FlexDIO 11 | Studica Servo PWM 21, L1 +15 degrees / R1 -15 degrees per press |

Servo behavior is retained: independent button edges, no X/Circle servo actions, manual range 0..300 degrees, and no initial home motion before the first accepted button action. Release each control after enable/reconnect before its next press acts. Servo PWM is offline outside enabled Teleop with a connected controller. Targets persist in RAM across mode changes. VMX physical FlexDIO and WPI PWM numbers differ: see [Studica addressing](https://docs.wsr.studica.com/en/latest/docs/VMX/wpi-channel-addressing.html). The IRs remain on the separate Analog Input 0/1 header.

### Height reference and scale

The supplied mechanism measurement is **3806 raw Titan counts for approximately 200 mm** of vertical travel. Height is calculated as:

`height_mm = (current_raw_count - bottom_raw_count) * 200.0 / 3806.0`

Bottom is **0 mm**, top height is nominally **200 mm**, and the conversion is about **0.0525486 mm/count**. There is no wheel-distance conversion or quadrature division. Configuration is together in `RobotConfig.h::lift_config`: `FULL_STROKE_COUNTS=3806`, `TRAVEL_MM=200`, and derived `MM_PER_ENCODER_COUNT`.

A bottom reference is needed before accepting an absolute height task. It is obtained from the repeatable calibration button or by jogging down to the bottom switch and letting the encoder settle at zero output for `ENDPOINT_SETTLE_S=0.10`. **Zero known** then turns true. Until referenced, **Height mm** shows `--` and an absolute height request is rejected without motion. Manual unreferenced D-pad jogging remains available to find bottom. Bottom observations use the actual prior M3 hardware command and stable counts, including during Disabled. No raw encoder reset is performed.

Height zero and diagnostic calibration counts are held in RAM across Stop/Disable/mode changes; they are lost when the program restarts. The physical 200/3806 scale is compiled from the header. A stable stopped upper-switch reading anchors height to 200 mm, and a stable bottom-switch reading anchors it to 0 mm. Height then uses the same slope relative to the most recently observed endpoint, preserving continuity as the switch releases. A measured warm-up span is diagnostic and does not silently replace that scale.

### Repeatable warm-up calibration

The **Manipulator** tab has **Calibrate lift**, usable whenever needed during enabled **Teleop or Autonomous** with Control Station attached. A press while Disabled/Test/disconnected is consumed without queuing later motion. Calibration can run without a joystick. Mode changes, Disable, Stop lift or Control Station loss cancel it with no automatic resume.

The routine moves down until the bottom switch establishes zero, then moves up **once** until the upper switch is hit. If already at bottom, the downward seek is skipped by the limit guard. Calibration finishes at the upper **200 mm** position, with no return-to-bottom cycle and no additional raising move.

Calibration bypasses position feedback, the normal ramp and the 15% running floor. It uses **CALIBRATION_UP_OUTPUT=0.05 (+5%)** and **CALIBRATION_DOWN_OUTPUT=0.05 (-5%)**, directly editable in RobotConfig.h. Normal position/jog caps remain **UP_OUTPUT=0.40 / DOWN_OUTPUT=0.30**. Constant PWM does not guarantee identical mechanical velocity under different loads.

At contact the corresponding hardware limit immediately commands zero on the next normal update. At bottom, the routine waits for the switch and encoder to remain stable for 0.10 s before starting the upward stroke. At top, it settles in the same way and completes. The single upward count span is retained as a diagnostic; there are no repeated samples or averaging arrays. It does not replace the user-supplied 3806-count height scale. **Calibration** displays the current phase or completion status.

Calibration stops XY motion and cancels active navigation/tape tasks. Navigation Run during automatic startup is queued; other XY starts and normal height/jog inputs are ignored while it runs. Servo controls retain their normal enabled-Teleop gating. After a Teleop calibration, center the drive sticks to rearm driving. A repeat press does not reset a running calibration. Navigation Stop cancels automatic startup/calibration; Stop lift always cancels lift motion. Both switches pressed, invalid encoder/time, a nonpositive measured traverse, missing endpoint within `CALIBRATION_TRAVEL_TIMEOUT_S=60`, or failure to settle within `CALIBRATION_SETTLE_TIMEOUT_S=5` stop the calibration; these watchdogs do not impose a timed cutoff on ordinary lifting.

### Normal position control

The default target is `lift_config::DEFAULT_HEIGHT_MM=200`, also used automatically after calibration. Program startup alone does not move the lift. First Autonomous enable calibrates and returns it to the upper switch; Teleop enable alone does not move it. Enter **Target mm** (0..200), then press **Go to height**. The same field shows a height accepted from autonomous code. Edits in the field are pending until Go is pressed; they do not alter a running target by themselves. **Go 0** and **Go top** are height-target shortcuts; normal 200 mm tasks complete only with the upper switch hit; 0 mm tasks likewise seek the bottom switch. Encoder tolerance alone never completes these endpoint tasks. Intermediate targets use the 1 mm tolerance.

The controller uses position error and filtered measured Z velocity:

`desired_pwm = POSITION_KP * (target_mm - current_mm) - VELOCITY_KD * measured_mm_per_s`

Defaults: `POSITION_KP=0.015` (+25% from 0.012), `VELOCITY_KD=0.001`, `VELOCITY_FILTER_S=0.08`. The increase is in the error-to-PWM gain for normal height moves; velocity damping and constant calibration duties are unchanged. Velocity feedback damps approach and cannot command travel away from the target merely to brake. No integral term, motor trim, external dynamic model or motion simulation is used.

Output is capped at the directly configured **40% upward / 30% downward**. Its internal PWM ramp rises at `OUTPUT_RISE_PER_S=0.8` and falls at `OUTPUT_FALL_PER_S=1.6`. A reversal ramps through zero. The physical nonzero duty floor is `MIN_RUNNING_OUTPUT=0.15`; starting a motor therefore includes the necessary 15% breakaway step. Actual electrical output is zero or at least 15%, and the output caps always apply. Calibration uses its fixed duty path instead of this variable output path.

For intermediate heights, within `POSITION_TOLERANCE_MM=1.0`, M3 commands zero. After `POSITION_SETTLE_S=0.15` inside tolerance, **At height** becomes true. A normal intermediate-height task remains active while enabled and resumes correction if height drifts outside tolerance. At an endpoint, first contact stops and latches M3 against switch bounce; At height becomes true after the matching switch remains pressed for the settle interval. Encoder height that has crossed 0/200 cannot reverse an endpoint task away from its still-unhit switch. A new target, Stop, or an explicit reissued endpoint command clears the contact latch. No constant gravity-compensation torque is assumed. **Stop lift**, Disable, mode change or Control Station loss cancels the target; re-enabling does not restart it. The physical limit switches override both fixed and variable outputs in the final hardware methods, stop only M3, and permit retreat. Both pressed stop either direction.

Teleop D-pad Up/Down uses the same ramped height controller toward the top/zero while held once referenced. Releasing cancels that jog and sends zero; the displayed target follows the stopped height. Before zero is known, D-pad jogging uses a bounded PWM ramp with directional limit protection. Normal lifting and XY driving may run together; only the calibration sequence takes ownership of the chassis stop.

Autonomous routines can request a normal height with:

```cpp
SetLiftTargetMM(100.0); // accepted target is also shown in Manipulator / Target mm
```

The method returns false if the mode is not attached/enabled Teleop or an Autonomous session, calibration is running, zero is unknown, or the target is outside travel. `StartAutonomousLift(+1/-1)` is retained as an Autonomous-only shortcut for top/zero height. It now uses the position controller. `StopAutonomousLift()` cancels lift motion and calibration. First-enable lift initialization gates XY startup; later height tasks are independent of the position queue.

### First physical evaluation

1. Deploy project 8 and check **Manipulator / Lift status**. While Disabled, verify the two pressed indicators match the actual switches.
2. Enable Teleop and press **Calibrate lift**, or enable Autonomous for its automatic first calibration. Confirm the downward seek uses -5%, the single upward stroke uses +5%, and each endpoint contact stops M3. Zero known becomes true at bottom; calibration completes at top with the displayed target at 200 mm. At height becomes true after the upper switch settles.
3. Enter **50 mm**, press Go to height, and observe height/error/PWM. Check that PWM changes during acceleration and approach, then reaches zero within the configured tolerance. Evaluate other heights only after confirming the first controlled move behaves correctly.
4. Test Stop lift and Disable during a move, and confirm manual D-pad release stops the lift. Verify the opposite direction can retreat from an active limit.

The measured 200 mm travel is approximate. The gains, ramp rates, breakaway duty and tolerance are initial hardware-test settings rather than a claim of demonstrated precision. Debug/Release compilation and compile-time policy checks cover the scale/zero, target bounds, reference requirement, output caps/floor, directional limits, retreat, cancellation and calibration watchdogs. No robot simulation, deployment or physical motor test is executed by the coding agent. Project 7 and build/vendor configuration remain unchanged.
