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

Body coordinates are +X forward, +Y left; positive rotation is counterclockwise. The picture instead draws +Y toward the robot front. Picture angles 150/270/30 degrees therefore become body angles 60/180/300 degrees. Arena coordinates remain +X east and +Y north. Heading zero is NORTH (+Y), +90 degrees is west, -90 degrees is east, and +/-180 degrees is south. Navigation accepts a supplied starting heading. Arena yaw is converted to Cartesian angles only for trigonometry; raw gyro yaw remains a reset-relative reference.

Wheel diameter is 102 mm. The center-to-wheel-center distance L is 159.74 mm for all three tangent wheels. This is the rotational moment arm, not the wheel radius. Encoders use 1464 counts per wheel revolution, giving approximately 0.218881455 mm/count. No external gearing is configured.

For body forward speed f, left speed l, and CCW yaw rate w (rad/s), tangent wheel speeds in mm/s are:

- M0: -sqrt(3)/2 * f + 0.5 * l + L * w
- M1: -l + L * w
- M2: +sqrt(3)/2 * f + 0.5 * l + L * w

Positive canonical wheel speed follows the CCW tangent arrows in the diagram. The installed motors require negative Titan electrical duty for that direction: `WHEEL_MOTOR_SIGN={-1,-1,-1}`. This polarity is applied once at the final hardware output, equally in Teleop and Autonomous. The dashboard PWM shows the signed electrical duty, so its sign can differ from the canonical wheel-speed request. Wiring polarity entries in RobotConfig.h are signs only, not motor trims.

Motor polarity does not determine encoder wiring polarity. The corrected physical observation is that manually rolling the whole chassis CLOCKWISE increases all three raw encoder counts. Therefore `WHEEL_ENCODER_SIGN={-1,-1,-1}` converts them to the CCW-positive wheel convention. This conversion is applied once in autonomous odometry, Teleop pose telemetry and the shared wheel-speed/direction monitor; hardware and dashboard encoder counts remain raw. If wiring changes, repeat the Disabled rolling check: during CCW motion, decreasing raw counts require -1 and increasing raw counts require +1. The gyro remains CCW-positive.

Commands and encoder odometry use the same geometry. Odometry subtracts gyro rotation from each wheel's travel and integrates nominal encoder distance with reset-relative gyro heading. The former 180-degree layout offset, reversed yaw multiplier and empirical 0.9555 odometry scale are removed.

The mixer produces proportional wheel requests with common saturation. At the final Titan output, **XY/mixed Autonomous motion and all Teleop motion retain a 20% minimum electrical duty**, configured by **wheel_drive_config::MIN_RUNNING_OUTPUT**. **Autonomous rotation-only corrections use 15%**, configured by **AUTO_ROTATION_MIN_RUNNING_OUTPUT**, to reduce the electrical step when starting a small turn. This includes line-alignment heading corrections when translation is neutral. The selected floor is used at both common vector scaling and the final Titan conversion, so one stage cannot silently restore 20%. A deliberately stationary wheel, neutral command, Stop, Disable or fault still produces exactly zero. If an output cap cannot supply the selected minimum, output is zero. CAN duties are rounded to whole percentages; the Navigation PWM readouts display the actual electrical duty. The floor can change wheel-speed ratios at low requests, so it is a breakaway setting, not a calibrated speed guarantee.

Autonomous applies bounded common scaling before the final floor. For example, a small lateral request needs wheel magnitudes 20/40/20 to preserve zero yaw; independently flooring all three to 20 changes the chassis direction. The common scaling preserves ratios where possible and never raises an already larger command above its existing peak just to satisfy a nearly cancelled wheel. The increased peak is bounded by twice the selected running floor or the existing larger request, subject to the electrical cap. Teleop does not use this common scaling, and encoder readings never apply motor trims.

Before this Auto-only scaling, wheel requests below **AUTO_NEUTRAL_WHEEL_RATIO=0.10** of the largest wheel request are now set to true zero. A tiny transverse correction must not turn a nearly stationary wheel into a 20% steering input. For example, duty requests 0.02 / 0.0002 / -0.02 produce 20% / 0 / -20% canonical duty, rather than boosting the main pair to 40% and the almost-neutral wheel to 20%. Lateral 1:2:1 and pure-rotation vectors remain active, with the normal PWM floor. This is a shared near-cancellation rule, not an individual wheel trim; Teleop does not use it. Its threshold is editable in wheel_drive_config.

There are no individual motor trims, early-wheel holds or extra wheel-output ramps. Chassis limits remain half the estimated no-load wheel speed, 90% maximum electrical output, 400 mm/s^2 translation acceleration, and 90 deg/s rotation with 45 deg/s^2 acceleration. Chassis braking still reaches a true zero, which bypasses the running-duty floor.

## Four-tab dashboard and position driver (P8-r60)

Exactly four custom tabs are published, each within **8 columns x 4 rows**:

| Tab | Purpose |
| --- | --- |
| Navigation | Separate X, Y and theta numeric displays; M0/M1/M2 raw counts / measured mm/s / actual PWM; compiled route/initialization displays; Initialize/Run/Stop |
| Manipulator | Lift height/target/error/PWM, limits, calibration, height commands, both servo angles/enabled states |
| Sensing | Sonar/IR distances and validity, front-reference clearance, IMU/odometry readiness, Cobra voltage/tape state and line-alignment status |
| Camera | Take photo, capture status, last still preview, filename, size, count |

Only Navigation, Manipulator, Sensing and Camera are published. Startup clears stale NetworkTables entries; an existing desktop Shuffleboard layout can still retain obsolete local tabs. Reopen with a fresh layout if needed. Boot and both operating modes select Navigation.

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

Existing named values are **START**, **STORAGE_LEFT**, **STORAGE_RIGHT**, **DELIVERY_LEFT**, **DELIVERY_RIGHT**, **TS1** (Tape storage 1), **INTERMEDIATE_LEFT**, **INTERMEDIATE_RIGHT**, and **WEST_CLEARANCE**. Their poses retain the previous numerical values. Shared data types are in RobotTypes.h; RobotConfig.h contains settings, not lookup/selection algorithms.

Choose **INITIAL_POSITION=START** (or another named waypoint) and edit its row as needed. Every new **Run** initializes automatically; the robot must physically be at that configured placement. Once stopped, it installs that pose as the X/Y baseline and refines eligible axes with valid, consistent wall readings. An unobserved axis uses the configured placement, rather than retaining an estimate from a previous run. Ordinary arrival references remain incremental: they never reset the robot to a named pose.

An explicitly skipped axis (wall coordinate **-1**) is the exception: it keeps its current coordinate even during automatic initialization. Thus X-only/Y-only initialization remains independent. Preset fallback applies to requested axes whose readings are unavailable or inconsistent.

**SET_INITIAL_HEADING=true** makes Run initialization assign INITIAL_POSITION.headingDeg with a gyro-relative offset. This is now the default, preventing a stale heading frame after repositioning. Set it false to preserve the existing gyro-derived arena heading. The gyro sampling period and continuous yaw processing are unchanged.

At Start the robot faces east/-90 degrees. The **left IR observes the horizontal wall at Y=1200**, so center Y = 1200 - left range - 60 mm. The **rear sonar observes the west wall at X=0**, so center X = rear range + 173 mm. A valid left IR cannot supply X at that heading.

### Optional references never block travel because a range is absent

Press **Run** in enabled Autonomous. The former Initialize button is now Next task; initialization is automatic at the start of each new Run. The robot still must be measured stopped before any global reference: zero chassis PWM, stationary encoder translation and gyro yaw, with fresh readings acquired after the stop.

Every requested axis is handled independently. Explicit initialization first installs the configured placement, then waits for the raw pose to become quiet before collecting optional readings. Capture finishes as soon as the usable requested wall observations are ready, with **0.65 seconds maximum collection time**. A correction requires three fresh, consistent observations of the requested wall, agreeing with the placement within **navigation_config::WALL_MAX_INNOVATION_MM=100**. If rear sonar is invalid or stale, the configured X baseline remains; a usable left IR can still refine Y. Missing or inconsistent ranges do not extend this collection window or block travel. A wall coordinate of -1 keeps that axis unchanged, including during the initial placement reset. Ordinary non-seeding references also keep their unobserved coordinates unchanged.

Valid rear-sonar samples acquired later continue to assist the driving pose as the robot approaches a wall. This assistance remains bounded and checked against known wall geometry, with the actual acquisition heading and sensor mount taken into account. It does not commit global odometry during motion. Global range corrections remain limited to stopped reference/arrival phases.

The configured initial placement must be reasonably close to the physical placement: an unavailable sensor cannot measure an unknown coordinate. After manually putting the robot back at Start, enable Autonomous and press **Run**. Check the separate numeric displays, rather than the route-name field: X should be near 1000 mm, Y near 900 mm and theta -90 degrees. Every accepted new Run installs the configured starting placement and optional stopped references before driving. Do not press Run to continue from an arbitrary location: update INITIAL_POSITION to match the actual starting placement first.

### Build the exact route

Inside **position_driver_config**, the current route is:

    static constexpr Waypoint INITIAL_POSITION=START;
    static constexpr bool SET_INITIAL_HEADING=true;
    static constexpr Waypoint ROUTE[]={WEST_CLEARANCE,STORAGE_LEFT,TS1};

Change waypoint rows to edit numerical coordinates. Add, remove or reorder waypoint names in ROUTE to change the path. For one destination, use a single entry such as ROUTE[]={STORAGE_LEFT}. There is no hidden route generation: include all guides needed for clearance. For example, a cross-court transfer can explicitly use INTERMEDIATE_LEFT, INTERMEDIATE_RIGHT, DELIVERY_RIGHT. Build and deploy after edits. Navigation status displays the current guide's name and coordinates, advancing to the destination when that leg begins.

A stop=false point becomes a continuous guide before the next stop=true point, using relaxed 25 mm / 10 degree transit guidance. The last route point is always treated as the final stop, even when its stop flag is false. Named stops use 10 mm / 1 degree for arrival capture with simultaneous XY/rotation, then perform a separate neutral reference handoff. A reference changes the estimated pose, not the physical robot; it never restarts the arrival controller merely because the corrected estimate falls outside tolerance. The route must contain 1..32 finite in-arena points; compile-time validation lives with the navigation controller rather than filling the configuration header with lookup functions.

Navigation remains display-only for configuration. **Next task / Run / Stop** are its only action inputs. Next ready indicates that the route is complete and Next task can start the follow-up. The displayed route includes code-defined names and poses. Current **X (mm)**, **Y (mm)** and **Theta (deg)** remain separate numeric fields, with motor counts/speed/PWM retained. The four custom tabs and compact 8 x 4 layout are unchanged.

Run while Autonomous is enabled executes the compiled route, automatically applying initialization first on every new run. Run during first-enable lift startup remains queued until calibration and sonar clearance finish. Repeated Run while travelling does not restart it. Stop, Disable or mode change cancels without automatic resume. Manipulator, Sensing and Camera buttons retain their existing scope.

### Measured body bounds and the left corridor (P8-r55)

**robot_bounds_config** contains measured centre-to-outside distances: **front 370 mm, left 200 mm, rear 200 mm, right 200 mm**. They are distinct from wheel-centre radius and sensor-face offsets. The initial clearance allowance is **30 mm** and is editable beside those dimensions.

| Point | Pose X,Y,heading | Nominal body-to-wall gaps at -90 degrees |
| --- | --- | --- |
| West clearance | (270,900,-90) | 70 mm to west wall; front tip 60 mm west of horizontal-wall end |
| Storage left | (270,1750,-90) | 70 mm to west wall and 50 mm to north wall |
| TS1 (Tape storage 1) | (500,1760,-90), retained | 40 mm to north wall |

At Storage left, an unobstructed **rear sonar should read approximately 97 mm** (270-173), and **left IR approximately 190 mm** (2000-1750-60). At West clearance the left beam passes outside the horizontal wall's finite span; the outer north wall is beyond the IR's rated/configured range. An invalid left IR there is not a motion failure.

Every navigation update projects the asymmetric footprint using the gyro-relative heading. Approach speed is limited against the outer walls, the finite horizontal wall, and fresh valid sensor returns. The controller restricts the velocity component toward an obstacle while retaining tangent travel. At the wall end, it keeps moving along the clearance leg until the whole front overhang has room. Combined translation/rotation is retained; a short lookahead also limits a turn that would swing the longer front into a known wall.

For clearance, a conservative envelope covers both the smoothly corrected driving pose and the direct stable wall observations. This avoids relying on the slower bias filter alone while approaching a wall.

The corner-speed calculation is changed: a 90-degree corner now uses the existing **120 mm/s pass-speed setting**, rather than approximately 247 mm/s. Straight segments retain their 350 mm/s cap. A nearby footprint clearance also enables heading correction above 10 degrees rather than the usual 12, releasing at the usual 6 degrees; final heading tolerance remains 1 degree.

These are command-side clearance/braking limits, not a physical collision-free guarantee or a simulated robot model. The 20% active PWM floor is retained, and real slip, coast response and distance calibration still need on-robot evaluation.

### Line alignment after the position route

After the compiled route finishes at TS1, the chassis stays stopped and Navigation displays **Next ready**. Press **Next task** once to search and centre on the line. Early/repeated presses are not queued and cannot skip route stages. Run and Next task move the robot only in enabled Autonomous. Navigation Stop, Disable or a mode change cancels the sequence without automatic resumption.

The scan moves **only robot-right**, directly requesting a negative robot-left velocity independent of arena heading. At TS1 heading -90 this is arena south/-Y; at heading 0 it is arena east/+X. Optional forward cross-track correction cannot reverse the lateral component. The old signed tape-balance controller could deliberately move left when some channels became darker; that direction reversal is removed. The observed arrival pattern remains **all four raw voltages near their black reference: 4.997559 V, shown as 4.998 V**. Each must be within **CENTER_BLACK_TOLERANCE_V=0.05 V** of its own supplied reference. White, partial coverage and invalid data cannot complete the task. Once all four match, all drive commands, including heading hold, become neutral. A matching pattern must remain fresh for 0.30 seconds while measured motion is stopped.

The single tape PI now controls **rightward speed only**, using the nonnegative coverage deficit **1 minus the weakest normalized black level**. Partial coverage on the left or right cannot change its sign. Before tape is visible it uses the configured scan speed; on partial coverage PI adjusts speed within the existing minimum/cap. The obsolete directional-contrast and tape-loss-delay settings are removed. The existing distance/time limits still apply. Full saturation confirms tape coverage under the whole array; positions within a saturated patch cannot be distinguished by these voltages alone.

After centring, an optional stopped wall reference is applied once. The robot then moves **150 mm backward relative to its actual heading**, preserving that heading; at -90 degrees this decreases arena X. The existing navigation acceleration, 10 mm/1 degree final tolerances, sensor support and 20% active PWM floor remain in use. Only after retreat completes does it command the lift to **10 mm**, using its existing encoder height controller, 1 mm tolerance and limit-switch stops. Completion waits for the lift controller to reach the height.

Edit **BACKWARD_AFTER_TAPE_MM** and **LIFT_AFTER_TAPE_MM** beside the route in RobotConfig.h to change these follow-ups. Other centring parameters are alongside them. The Manipulator target field shows the automatic 10 mm command. Stop cancels both chassis motion and any lift motion owned by this sequence; a manual manipulator command during its lift stage cancels that stage before taking over. Servos are not commanded by this sequence.

The first-enable lift calibration remains unchanged. Before tape scanning, a previously lowered lift is raised to the existing 120 mm front-sonar clearance height if necessary; it remains raised during the retreat.

Defaults in **position_driver_config**: search/centre cap 60 mm/s, acceleration 80 mm/s^2, centre minimum request 30 mm/s, 300 mm or 20 seconds of valid scanning, black threshold 0.55, CH0..CH3 mask 0xF. Invalid Cobra data commands zero and waits; it cannot declare success. There is no fixed TS1 X/heading in the search controller.

Sensing displays sensor values and read-only **Line alignment** status. Navigation **Next task** is the single line-alignment entry point, and Navigation **Stop** cancels the sequence. The old standalone left/right approaches, their XY controller, duplicated centring gains and dashboard buttons have been removed.

### First-enable lift calibration and front-sonar clearance

First Autonomous enable after program startup automatically seeks bottom using **CALIBRATION_DOWN_OUTPUT**, then makes **one upward stroke using CALIBRATION_UP_OUTPUT** and finishes at the upper switch. It retains the default 200 mm target without another traverse. The chassis stays stopped through calibration and until the lift clears the front sonar. A Navigation Run pressed during startup is retained and begins after this sequence finishes.

Successful startup is remembered for the current program run, so later Autonomous enables do not repeat it. An interrupted unfinished startup retries on the next Autonomous enable. A calibration fault does not loop automatically: use **Manipulator / Calibrate lift**, then Run again. Manual calibration remains available and cancels an active XY task.

Front sonar can support moving range feedback or stopped references only at height **>=120 mm minus the existing 1 mm Z tolerance**, therefore **>=119 mm**. Unknown height excludes it unless the physical upper switch proves the lift is at the top. Bottom/conflicting switches exclude it.

Visibility is checked at ping time, echo read and current control update. An obstructed cached echo cannot become usable merely because the lift was raised afterward; a fresh clear acquisition is required. Sensing still shows raw sonar distance/echo validity separately from **Front ref clear**, which indicates lift visibility. Other sensors remain usable. Settings are in **lift_config**: **CALIBRATE_ON_FIRST_AUTONOMOUS**, **FRONT_SONAR_CLEAR_HEIGHT_MM**, **POSITION_TOLERANCE_MM**, duties and default height.

Navigation does not operate the servos or pick up pieces. Normal lift/XY tasks may run together; calibration owns a chassis stop.

### Sensor support and photos

Sonars use FlexDIO 2/3 front and 0/1 rear, even trigger/odd echo. IR uses Analog In 0 left and 1 right, retaining the Sharp x2 conversion and 60 mm offsets. Front sonar offset is 171.6 mm; rear 173 mm. Cobra analog J1 remains on I2C, CH0 leftmost through CH3 rightmost, with the supplied fixed white/black calibration.

Three consistent independent range observations assist a separate driving pose while moving. Global references require zero chassis PWM, encoder body speed <=8 mm/s and gyro yaw <=0.5 deg/s, plus a quiet raw-odometry pose window. Named arrivals commit only samples acquired after that window completes. Missing ranges do not block the route. Explicit known-placement initialization and its -1 axis-skip behavior are retained.

Camera acquisition remains on demand. Take photo opens USB only for capture, closes it before PNG encoding and holds the last still preview at 1 fps without new USB acquisition. Images retain their 180-degree correction and save to /home/pi/SkillsChallenge/captures; copy them to C:\Users\LENOVO\Pictures\CameraServer on the PC. Photos never enable motion.

## Navigation control and tuning

Final named stops use 10 mm / 1 degree and a stationary settle. Guides use relaxed tolerances and continuous lookahead; translation and rotation overlap. The following motion/heading settings are unchanged by the dashboard consolidation.

During transit, heading correction starts above **12 degrees** of error and releases near **6 degrees**. The yaw cap is **120 deg/s throughout Navigation**. Shared heading gains remain **HEADING_KP=1.0**, **HEADING_KI=0.02**, with measured-rate damping **0.35**. **MIN_YAW_RATE_DPS remains zero**. The remaining electrical step is reduced by the **15% Auto rotation-only floor**, while the shared heading acceleration is reduced from **180 to 90 deg/s^2**. Translation/mixed motion and Teleop still use the 20% floor. Physical step-free motion cannot be inferred from a smooth velocity request when a breakaway duty remains in use. Teleop keeps its own 90 deg/s cap and 45 deg/s^2 ramp. Line alignment uses the shared heading gains/damping with its separate cap. On the final leg the target is the actual goal heading, so a large requested turn starts during travel. Within the last **200 mm**, only the heading tolerance tightens to **1 degree**; it stays tight for the rest of the run, avoiding threshold chatter if sensor offsets change the remaining distance. XY and yaw remain concurrent. Sensor-based global XY correction is still committed only during the stopped final settle.

Translation retains the **350 mm/s cap**, **300 mm/s^2 acceleration** and **0.18 s brake response**. Near the final pose, measured encoder velocity predicts where coasting after neutral will end. The controller now sends neutral before requiring a stationary measurement; the old order could keep motors above the 20% floor while waiting for an unattainable powered speed below 8 mm/s.

Once arrival is captured, the controller latches neutral and clears its ramps/integrals. It waits for the measured stop and a quiet raw pose, then starts a new range window. It applies eligible goal-wall corrections once, with the chassis still neutral, and waits for localization to acknowledge the update. It does **not** resume the same position task if the corrected pose differs from the original goal. The scheduler releases the next movement only after this handoff completes. Intermediate guides do not receive this stop behavior. There is no timed travel deadline, planner worker, or recovery-failure state.

### Motion tuning in one header

Edit **`src/main/include/RobotConfig.h`** for all motion tuning. The index at its top identifies each section. Angles intended for tuning are specified in degrees; their radian constants are derived automatically.

| Section | Main settings |
| --- | --- |
| `navigation_config` | Translation speed/acceleration; 25 mm intermediate and 10 mm final tolerances; lookahead/corner blend; 12/6 degree transit hysteresis; transit gain; 200 mm tolerance-tightening distance; constant heading gain; continuous final-braking response; final settle duration; range blend/step limits |
| `heading_control_config` | Final 1 degree tolerance; yaw speed/acceleration; rate damping; coasting prediction; heading recheck; stationary thresholds |
| `wheel_drive_config` | PWM floor; bounded common output scaling; neutral thresholds; encoder speed, stall and direction thresholds |
| `localization_config` | Wheel geometry/count conversion; sensor mounts; control/sample timing; Teleop speeds, acceleration and stick deadband |
| **position_driver_config** | Compiled route, scan/cross-track limits, one tape-centering Kp/Ki pair, retreat distance and subsequent lift target |

All active feedback gains are together under **CONTROLLER GAINS AND FILTERS** near the top of RobotConfig.h. There is one heading Kp/Ki pair and one tape-coverage Kp/Ki pair. Scan cross-track control holds the forward coordinate; it is a different error from the black-coverage deficit used to adjust rightward speed.

| Feedback loop | Kp | Ki | Maximum integral contribution |
| --- | ---: | ---: | ---: |
| Navigation X/Y | 1.5 1/s | 0.02 1/s^2 | 10 mm/s per axis |
| Shared heading | 1.0 1/s | 0.02 1/s^2 | 10 deg/s |
| Tape coverage | 100 mm/s per deficit unit | 10 mm/s per deficit-unit-second | 15 mm/s |
| Scan cross-track | 1.0 1/s | 0.10 1/s^2 | 10 mm/s |
| Lift height | 0.015 PWM fraction/mm | 0.001 PWM fraction/(mm*s) | 0.05 PWM fraction |

The I term accumulates error using the bounded control interval in seconds, freezes when it would push farther into output saturation, and resets on error reversal, target change, stop, reaching tolerance or invalid input. Clearance limiting also clears the affected navigation integral. KI=0 explicitly disables a loop's integral for tuning. The existing damping, velocity ramps, braking limits, neutral commands, 20% drive floor and endpoint switches retain priority. Integral state affects motor requests only and never changes the IMU heading or localization offsets.

Navigation X/Y calculates a bounded PI velocity request inside its existing acceleration/braking envelope; guide pass speed remains enabled. Heading and lift retain their measured-rate damping, making those loops PI with velocity feedback. The confirmed softer navigation tuning is reflected in the table above; line alignment uses the same heading pair.

Teleop chassis sticks directly request velocities and calibration directly requests constant duties; they are not position-error feedback controllers. No artificial integrator or per-wheel encoder trim is added to those paths. Sensor filters/blends also remain estimation coefficients rather than PID controllers. Normal lift positioning uses the same PI/velocity controller in both modes.

These are bounded initial Ki settings, not gains verified against the physical robot. Tune one loop at a time using the header comments. No motion gain, speed limit or tolerance needs a source-file edit.

### Rebuilt sensor assistance

The motion estimate remains encoder count increments plus reset-relative gyro yaw. No accelerometer velocity is integrated into autonomous X/Y, and no sensor-derived angular correction is added to heading.

The replacement range observer uses only finite known surfaces: the four arena walls and the horizontal wall spanning X=700..1300 at Y=1200/1220. Explicit initialization also checks that a selected horizontal-wall beam actually intersects its span. The previous persistent, potentially infinite reference planes are removed.

| Sensor | Body offset forward,left mm | Beam from body-forward |
| --- | --- | --- |
| Left IR | (0,60) | +90 deg |
| Rear sonar | (-173,0) | 180 deg |
| Right IR | (0,-60) | -90 deg |
| Front sonar | (171.6,0) | 0 deg |

A short raw-odometry history supplies the pose/heading at acquisition, including sonar ping time. The mount and beam are rotated by arena heading +90 degrees. For X-wall referencing, centre X = wall X - rotated mount X - range times beam X; Y uses the corresponding components.

Moving assistance requires fresh valid ranges, a wall-normal beam component >=0.95, and agreement with the expected wall range within **WALL_MAX_INNOVATION_MM=100**. Each sensor keeps three independent observations of the same wall. Their inferred encoder biases must agree within **WALL_SAMPLE_SPREAD_MM=20**; the median is used. Sensors observing the same axis must also agree. A stopped reference accepts a component >=**STOP_REFERENCE_MIN_COMPONENT=0.70** (about 45 degrees from the normal), preferring the most perpendicular consistent sensor. Oblique readings use the acquisition-time heading and rotated sensor mount. Glancing, noisy, contradictory, stale or invalid data are ignored without a task fault.

The accepted value estimates an absolute encoder-position bias. It is never integrated as sensor velocity. New independent observations adjust this separate driving offset with the existing 25% blend and at most 5 mm per update; cached values cannot accumulate corrections. The controller uses encoder pose plus that bias while moving. Loss of a range leaves the established bias and encoder/gyro tracking available.

Fresh short returns may still limit motion toward a physical obstacle, even if they are not accepted as an odometry reference. Their clearance calculation uses acquisition-time geometry and current encoder travel. It does not mix corrected world pose with an uncorrected sensor hit-point frame, nor write global X/Y.

### One stopped goal reference

Only the named destination's configured X-wall/Y-wall can commit global odometry at arrival. The neutral phase requires the raw encoder/gyro pose to stay within **STOP_POSE_POSITION_EPS_MM=1.0** and **STOP_POSE_HEADING_EPS_DEG=0.10** of a fixed window anchor for **STOP_POSE_STABLE_S=0.15**. The existing output, measured translation and yaw-rate checks must also pass. Cumulative creep restarts that wait, so a series of individually small changes cannot masquerade as a settled pose.

Only then are old range windows discarded and three independent new observations collected. **FINAL_SETTLE_S=0.65** is now a maximum collection duration, not a mandatory delay; IR-only references can complete sooner. A loss of pose stability discards that capture and returns to the neutral quiet wait. Unavailable ranges are skipped and inconsistent returns are never committed.

A wall constrains only its normal coordinate: an X-wall observation can change X while keeping Y, and a Y-wall observation can change Y while keeping X. Two independently observed perpendicular walls can constrain both axes. A single range cannot establish along-wall position or yaw; gyro heading is preserved. The beam's actual heading is included in the distance projection. No extra turn is commanded to force a perpendicular reading after stopping; configure the approach and goal heading in the route.

The moving sensor-assistance offset is frozen during the neutral phase. After collection, only accepted normal corrections are prepared for localization; the auxiliary driving bias is discarded rather than silently carrying an uncommitted tangent offset into the next leg. Global X/Y are updated once while the chassis is neutral, then explicitly acknowledged. Pending corrections cannot be replaced by later samples or bypassed by a new goal. The scheduler starts the next leg on a later control tick, including the retreat after tape centring. The corrected estimate may expose an arrival error outside 10 mm; it is reported honestly and does not trigger an automatic corrective movement.

No covariance filter, motor trim, distance multiplier, SLAM map, or motion-model simulation is added. Configuration remains in RobotConfig.h, task behavior in Navigation.cpp, and raw encoder/gyro integration is retained.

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
3. Set the desired initial heading in RobotConfig.h. Enable Autonomous and let automatic lift startup finish without pressing Run or Next task. Check all three Navigation PWM readings are zero, then compare controlled heading over 30-60 seconds. Detailed raw-yaw/offset diagnosis requires temporary code instrumentation. No robot-model simulation is involved.
4. A changing raw yaw with fixed offset and zero outputs indicates a sensor/calibration/mounting issue. A changing offset indicates a reference/reset event. Nonzero outputs mean heading control may be physically turning the robot and are a different test condition.
5. If raw yaw still drifts significantly, perform the VMX factory calibration described by Studica: while Disabled, hold CAL for at least 10 seconds, release it, confirm the CAL LED briefly flashes, and press RESET. Keep the board level and completely still through calibration and the initial yaw-offset phase. Reconnect/reinitialize the arena pose afterward. Do not treat pose initialization or ZeroYaw as gyro-bias calibration.

Primary references: [Studica VMX orientation, calibration and navXUI](https://docs.wsr.studica.com/en/latest/docs/VMX/navx.html), [VMX-pi yaw drift](https://pdocs.kauailabs.com/vmx-pi/guidance/yaw-drift/), and [navX AHRS API](https://www.kauailabs.com/public_files/navx-mxp/apidocs/java/com/kauailabs/navx/frc/AHRS.html). The VMX documentation is used for this board's calibration timing rather than Generation 2 navX2 specifications.
### Heading correction and stationary stabilization (P8-r40)

All tuning remains in RobotConfig.h: `navigation_config::MIN_YAW_RATE_DPS=0`, `heading_control_config::HOLD_YAW_RATE_DAMPING=0.35` and `yaw_stability_config` for zero-motion confirmation. The yaw-rate changes affect Autonomous and line alignment; Teleop stick control and its pose algorithm are unchanged.

Autonomous odometry does not integrate a rate into its yaw. It reads the processed navX yaw. The remaining small change can already be present in that processed value. The new StationaryYawCorrection uses a zero-angular-motion observation to subtract incremental apparent yaw changes only after all three raw encoder counts have stayed unchanged, all three actual PWM outputs are exactly zero, world linear acceleration is below 0.02 g, and raw yaw is slowly varying for one second. The average raw change is limited to 0.5 deg/s, with 0.05 degree noise allowance and a 0.10 degree maximum single-frame jump. A window is used so ordinary yaw quantization does not restart confirmation every packet.

Any motor output, encoder movement, acceleration, large yaw step, invalid sample or excessive interval immediately stops updating the correction. While moving, the accumulated correction is held constant and the full measured yaw changes pass through; no constant bias rate is integrated during motion. The yaw-rate feedback is zero only while the zero-motion observation is active. Raw AHRS yaw is not modified, the arena reference remains separately defined, and readiness does not depend on this stabilization feature. Set `yaw_stability_config::ENABLED=false` to disable it.

This is an explicit stationary-heading observation, not proof that the IMU has been calibrated. It assumes the robot is resting on the court with working encoders. If lifted/carried or the encoders are disconnected, a very slow physical rotation may be indistinguishable from drift; disable stabilization for those conditions. Real manual rolling rotation is detected through the wheel counts, subject to encoder resolution. Drift during active motion still requires proper sensor calibration or an independent heading reference.

The controlled angle is raw yaw minus stationary correction plus arena reference. The compact Navigation tab displays that controlled heading, without extra diagnostic tiles or a task gate. No simulations are executed; physical smoothness with ramped low yaw commands and the selected 15%/20% motor-duty floors still requires evaluation on the installed robot.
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

Calibration bypasses position feedback, the normal ramp and the 15% running floor. It uses **CALIBRATION_UP_OUTPUT=0.28 (+28%)** and **CALIBRATION_DOWN_OUTPUT=0.20 (-20%)**, directly editable in RobotConfig.h; this controller change does not alter those configured duties. Normal position/jog caps remain **UP_OUTPUT=0.40 / DOWN_OUTPUT=0.30**. Constant PWM does not guarantee identical mechanical velocity under different loads.

At contact the corresponding hardware limit immediately commands zero on the next normal update. At bottom, the routine waits for the switch and encoder to remain stable for 0.10 s before starting the upward stroke. At top, it settles in the same way and completes. The single upward count span is retained as a diagnostic; there are no repeated samples or averaging arrays. It does not replace the user-supplied 3806-count height scale. **Calibration** displays the current phase or completion status.

Calibration stops XY motion and cancels active navigation/tape tasks. Navigation Run during automatic startup is queued; other XY starts and normal height/jog inputs are ignored while it runs. Servo controls retain their normal enabled-Teleop gating. After a Teleop calibration, center the drive sticks to rearm driving. A repeat press does not reset a running calibration. Navigation Stop cancels automatic startup/calibration; Stop lift always cancels lift motion. Both switches pressed, invalid encoder/time, a nonpositive measured traverse, missing endpoint within `CALIBRATION_TRAVEL_TIMEOUT_S=60`, or failure to settle within `CALIBRATION_SETTLE_TIMEOUT_S=5` stop the calibration; these watchdogs do not impose a timed cutoff on ordinary lifting.

### Normal position control

The default target is `lift_config::DEFAULT_HEIGHT_MM=200`, also used automatically after calibration. Program startup alone does not move the lift. First Autonomous enable calibrates and returns it to the upper switch; Teleop enable alone does not move it. Enter **Target mm** (0..200), then press **Go to height**. The same field shows a height accepted from autonomous code. Edits in the field are pending until Go is pressed; they do not alter a running target by themselves. **Go 0** and **Go top** are height-target shortcuts; normal 200 mm tasks complete only with the upper switch hit; 0 mm tasks likewise seek the bottom switch. Encoder tolerance alone never completes these endpoint tasks. Intermediate targets use the 1 mm tolerance.

The controller uses position error and filtered measured Z velocity:

`desired_pwm = POSITION_KP * (target_mm - current_mm) - VELOCITY_KD * measured_mm_per_s`

Normal height defaults: **POSITION_KP=0.015**, **POSITION_KI=0.001**, **POSITION_I_LIMIT_OUTPUT=0.05**, **VELOCITY_KD=0.001**, **VELOCITY_FILTER_S=0.08**. The bounded I term helps persistent height error while velocity feedback damps approach. Tolerance, limits, stop, calibration and manual jogging clear integral state. Constant-duty calibration remains outside the PI loop. No motor trim, external dynamic model or motion simulation is used.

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
