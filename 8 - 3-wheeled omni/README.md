# Project 8: three-wheel omni robot

Standalone WPILib 2020 / Studica VMX-pi project. Project 7 is a separate reference project and is not modified or required.

## Installed drive

Top view, with robot-forward toward the TOP of the supplied wheel diagram:

| Titan port and encoder | Wheel | Radial position in body frame |
| --- | --- | --- |
| M0 | Front-left / picture upper-left | 60 degrees |
| M1 | Rear / picture bottom | 180 degrees |
| M2 | Front-right / picture upper-right | 300 degrees |

M3 is the Z lift, with its own Titan encoder and upper/lower FlexDIO switches. Its Teleop D-pad controls, height tasks, repeatable warm-up calibration and diagnostics are on the Lift tab. The two restored Studica servos have a separate Servos tab.

Body coordinates are +X forward, +Y left; positive rotation is counterclockwise. The picture instead draws +Y toward the robot front. Picture angles 150/270/30 degrees therefore become body angles 60/180/300 degrees. Arena coordinates remain +X east and +Y north. Heading zero is NORTH (+Y), +90 degrees is west, -90 degrees is east, and +/-180 degrees is south. Tape tests start north; Navigation accepts a supplied starting heading. Arena yaw is converted to Cartesian angles only for trigonometry; raw gyro yaw remains a reset-relative reference.

Wheel diameter is 102 mm. The center-to-wheel-center distance L is 159.74 mm for all three tangent wheels. This is the rotational moment arm, not the wheel radius. Encoders use 1464 counts per wheel revolution, giving approximately 0.218881455 mm/count. No external gearing is configured.

For body forward speed f, left speed l, and CCW yaw rate w (rad/s), tangent wheel speeds in mm/s are:

- M0: -sqrt(3)/2 * f + 0.5 * l + L * w
- M1: -l + L * w
- M2: +sqrt(3)/2 * f + 0.5 * l + L * w

Positive canonical wheel speed follows the CCW tangent arrows in the diagram. The installed motors require negative Titan electrical duty for that direction: `WHEEL_MOTOR_SIGN={-1,-1,-1}`. This polarity is applied once at the final hardware output, equally in Teleop and Autonomous. The dashboard PWM shows the signed electrical duty, so its sign can differ from the canonical wheel-speed request. Wiring polarity entries in RobotConfig.h are signs only, not motor trims.

Motor polarity does not determine encoder wiring polarity. The corrected physical observation is that manually rolling the whole chassis CLOCKWISE increases all three raw encoder counts. Therefore `WHEEL_ENCODER_SIGN={-1,-1,-1}` converts them to the CCW-positive wheel convention. This conversion is applied once in autonomous odometry, Teleop pose telemetry and the shared wheel-speed/direction monitor; hardware and dashboard encoder counts remain raw. If wiring changes, repeat the Disabled rolling check: during CCW motion, decreasing raw counts require -1 and increasing raw counts require +1. The gyro remains CCW-positive.

Commands and encoder odometry use the same geometry. Odometry subtracts gyro rotation from each wheel's travel and integrates nominal encoder distance with reset-relative gyro heading. The former 180-degree layout offset, reversed yaw multiplier and empirical 0.9555 odometry scale are removed.

The mixer produces proportional wheel requests with common saturation. At the final Titan output, every nonzero drive command has a **15% minimum electrical duty**, configured by `wheel_drive_config::MIN_RUNNING_OUTPUT`. This applies to translation, rotation and heading correction in Teleop, tape tests and navigation. A deliberately stationary wheel, neutral command, Stop, Disable or fault still produces exactly zero. If an output cap is below 15%, the output is zero rather than exceeding the cap. CAN duties are rounded to whole percentages; the Motion PWM tiles display the actual electrical duty, so they show zero or at least 15% in magnitude. The floor can change wheel-speed ratios at low requests, so it is a breakaway setting, not a calibrated speed guarantee.

Autonomous now applies a bounded common scaling before the final floor. For example, a small lateral request needs wheel magnitudes 15/30/15 to preserve zero yaw; independently flooring all three to 15 changes the chassis direction. The common scaling preserves ratios where possible and never raises an already larger command above its existing peak just to satisfy a nearly cancelled wheel. Its increased peak is bounded to 30% (or the lower electrical cap). The final per-wheel 15% rule still applies. Teleop does not use this new common scaling, and encoder readings never apply motor trims.

There are no individual motor trims, early-wheel holds or extra wheel-output ramps. Chassis limits remain half the estimated no-load wheel speed, 90% maximum electrical output, 400 mm/s^2 translation acceleration, and 90 deg/s rotation with 45 deg/s^2 acceleration. Chassis braking still reaches a true zero, which bypasses the running-duty floor.

## Active controls and dashboard

- Enable Teleoperated mode in Studica Control Station and center both sticks to arm. Left stick translates, including diagonals; right stick left/right rotates CCW/CW. There is no gyro steering in Teleop.
- Disabled, disconnected, and Test modes cannot drive the motors. Lift height/calibration tasks require an explicit request; enabling a mode or starting XY navigation alone never requests lift motion.
- Lift tab: current/target height, error, Go/Stop, two-cycle calibration progress, end switches and M3 counts/PWM. Servos tab: commanded angles and PWM enabled states for Triangle and L1/R1. See the test procedure below.
- Motion tab: drive status, enabled/gamepad/IMU/odometry indicators, compact pose/gyro values, and three aligned motor columns with counts, speed and PWM. No task-start controls.
- Navigation tab: starting area, wall X/Y, start heading, Initialize, saved destination, goal pose, Go/Stop, current pose, remaining distance, and guides/override. All pose setup and goal controls live here once.
- Tape test tab: left/right approaches and Stop, status, pose, CH1/CH2 voltages and difference, scan distance, rear sonar and left IR. CH0/CH3 remain on Sensing.
- Sensing tab: front/rear sonar and left/right IR distances with validity, Cobra CH0..CH3 voltage/tape state, and Cobra/gyro readiness. No tape-task status or commands.
- Camera tab: press **Take photo** for a fresh USB image. The camera opens only during the request, closes before PNG encoding, and the preview holds the last image (repeated at 1 fps without USB acquisition). Captures retain the 180-degree orientation correction and are saved under `/home/pi/SkillsChallenge/captures`. Copy them to `C:\Users\LENOVO\Pictures\CameraServer` on the PC. Photo capture works independently of drive mode and never enables motion.
- On Tape test, select and enable Autonomous, then click one tape approach. Both use the existing rear-sonar/left-IR corner reference, then (220,500) or (580,500) mm, then scan inward to center CH1/CH2 on tape. Translation and heading correction may run simultaneously. Completion tolerances are 10 mm and 1 degree.
- Invalid/stale sensor values are not used for referencing. Reference requests wait for a measured stationary chassis and post-stop readings. Cobra search waits stopped when its tape readings are invalid; Stop and Disable still abort motion.

Sonars use FlexDIO 2/3 front and 0/1 rear (even trigger, odd echo). IR sensors use VMX Analog In 0 left and 1 right. The requested IR x2 conversion and 60 mm left/right center offsets are retained. Front sonar offset is 171.6 mm; rear sonar offset is 173 mm. Cobra analog J1 remains on VMX I2C; fixed supplied white/black references are authoritative, CH0 leftmost to CH3 rightmost.

Basic teleoperated driving and on-demand photo capture are retained. The inactive project-7 arena mission/planner, simple tasks, colour classification/calibration, Cobra recapture/file persistence, and obsolete lift/servo code are removed. The M3 lift and basic Teleop servo controls are reintroduced independently as described below. Build and vendor configuration remain unchanged.

## Start -> Storage left -> ST1 tape test (P8-r50)

Place the robot at **Start (1000,900,-90 degrees)**, physically facing arena **+X/east**. Heading 0 degrees remains north (+Y); -90 is east. Deploy project 8, reopen Shuffleboard, select and enable Autonomous in Studica Control Station, then open **Storage test** and press **Run storage test**. A press while Disabled or Teleop does not queue a later start. Stop, Disable or a mode change cancels the run; it never resumes automatically. Another start while running is ignored.

The fixed sequence is:

1. Stop and reference at Start, using usable rear-sonar readings of the **west wall X=0**, and left-IR readings of the **south face of the horizontal wall Y=1200**. These physical wall views must be unobstructed. The declared Start X/Y/heading is installed only after a measured stop, as the known placement baseline; available stopped wall readings refine X/Y.
2. Go directly from Start to **West clearance (300,900,-90)**, then to **Storage left (300,1700,-90)**. The collinear Intermediate left (500,900,-90) is omitted from this test; its shared preset remains available for other transfers. The clearance pose keeps the east-pointing front manipulator west of the horizontal wall before travelling north; it is in `storage_test_config::WEST_CLEARANCE`.
3. Stop and reference at Storage left using rear sonar to **X=0** and left IR to the **north outer wall Y=2000**. Continue directly to **ST1 (500,1760,-90)** and take the same stopped wall references there.
4. Keep facing **+X at -90 degrees** and scan **robot-right**, which at this heading means **arena -Y/south**. Default requested scan speed is 60 mm/s, with an 80 mm/s^2 ramp and the existing drive PWM floor. Actual low-speed motion must be evaluated on the robot. A small bounded X correction holds the scan corridor using the sensor-assisted driving pose, with 10 mm deadband, gain 1.0 and 30 mm/s cap. This does not write global odometry during scanning.
5. Stop on the **first fresh, valid normalized black-tape reading on any enabled Cobra channel CH0..CH3**. The configured black threshold is 0.55 and channel mask is 0xF. Equal white values do not count as tape. This test does not centre the line or continue to pickup. After stopping, take a final optional wall reference and remain stopped. The detected channel is displayed.

The scan is bounded to 300 mm or 20 seconds of valid-data scanning. Without valid fresh Cobra data it sends zero motion and waits; invalid data cannot declare tape found. The lift task is cancelled when this XY-only sequence starts, and the routine does not command servos or a pickup. Lift calibration cancels the storage sequence. A storage-test Stop also stops lift/servo outputs.

All new positions/limits are in `RobotConfig.h`: the named `GOALS`, shared `INTERMEDIATES`, and `storage_test_config`. ST1 is also selectable in ordinary Navigation. Its default incoming/outgoing routes use Storage left and West clearance where needed to keep the east-facing manipulator out of the horizontal wall; the shared left/right guide coordinates are unchanged. The specific storage-test route is fixed from header values rather than affected by unrelated pending Navigation edits.

**Storage test** stays within 8 columns x 4 rows: Run/Stop, stage/status, driving pose, Auto enabled, tape found/channel, four Cobra voltages, scan distance, and wall-support/reference status. During travel, the pose is the sensor-assisted driving pose. In stopped reference phases it shows global odometry. The wall tile reports active live support while moving and which stopped axes were used/kept afterward.

### Moving support versus stopped references

Sensor assistance remains active during the Storage-left/ST1 legs **and the tape scan**. Fresh, valid, in-range measurements are matched against known walls using the gyro-relative heading and rotated sensor mounts. Innovation filtering rejects inconsistent wall matches. Accepted range/encoder differences update a separate bounded driving offset; invalid or missing measurements do not block waypoint travel or overwrite pose coordinates. The controller still relies on encoders and gyro where a usable wall reference is unavailable.

Global odometry is changed by a range reference **only while stopped**: all three chassis PWM commands must be zero, encoder-derived translation must be at most 8 mm/s, and gyro yaw rate at most 0.5 degrees/s. These are the existing stationary thresholds in `heading_control_config`. The storage routine waits for a 0.25-second confirmed stopped interval and accepts only readings acquired after both that stop began and the reference stage began. These conditions gate the reference itself, not motion between positions. Axes without an eligible stopped reference are kept unchanged.

The same stop/sample-age rule now applies to ordinary Navigation initialization, final-goal odometry commits, and the older corner tape test's reference. A pending reference while moving waits without applying a reset. Navigation's final settle stops the command before checking the measured stop; driving assistance remains independent. Start heading is assigned once from the declared placement with a relative gyro offset; later storage references preserve that heading offset and never copy raw yaw into the arena pose.

Validation uses Debug/Release builds, compile-time detection/route/stationary-policy checks, and static dashboard bounds/overlap checks. No robot simulation, deployment, or physical actuation is performed by the coding agent. Project 7 is unchanged.

## Compact dashboard layout (P8-r50)

Every tab stays within **8 columns x 4 rows**, with no overlapping widgets. Buttons are one row high, ordinary values use two columns, and short boolean indicators use one. Servo controls occupy only six columns and one row. After deploying, reopen Shuffleboard to load the revised widget names and positions; the robot clears stale dashboard metadata at startup.

Task controls are retained: Navigation keeps initialization, saved/custom goals and editable guides in the same tab; Lift keeps target entry, Go/Stop, calibration and top/bottom shortcuts. Diagnostic copies, static instruction tiles, IR voltage tiles, redundant Cobra booleans and the extra fifth rows are removed. Motion keeps all three motors' encoder, measured-speed and actual commanded-PWM readings.

Read-only values use practical precision: whole encoder counts/PWM percentages, one decimal for height/range/heading, and three for Cobra voltage. Invalid range/unknown lift height shows `--` next to its validity/reference indicator. Each Cobra tile combines voltage with black/white, invalid or unknown state. These are display formats only; controllers keep their original samples, units, gains and tolerances. Editable goal/height entries keep their numeric types and precision. Preset wall text only loses redundant trailing zeroes, without changing its former numeric precision.

Navigation combines current X/Y/heading/remaining distance in one readout, leaving room for full-width goal-number fields. Camera keeps Take photo, status, a 4:3-shaped last-photo preview, short saved filename, count and dimensions; capture remains on demand and the actual save directory is unchanged. All detailed servo operation and calibration instructions remain in this README instead of filling dashboard tiles.

## Sensor-supported navigation (P8-r41 MVP)

Navigation follows your editable intermediate poses and final goal. Encoder counts and reset-relative gyro heading remain the basic motion estimate. Valid range readings provide a small position offset to guide driving; they do not veto a route or generate recovery faults. The obstacle map, grid searches, automatic detours, staging/recovery controller and planning worker have been deleted.

### Initialize and select a goal on Navigation

All initialization and goal controls share the **Navigation** tab, within an 8-column, 5-row grid. The old Pose setup/Initialization tabs and fixed per-sensor wall fields are removed. Motion contains drive diagnostics, Tape test contains tape tasks, Sensing contains raw sensor diagnostics, and Camera contains photos. Boot and entering Autonomous select Navigation; Teleop selects Motion. A saved Shuffleboard layout may retain obsolete tabs/widgets; close them or use a fresh layout after deployment.

1. Connect Control Station and keep the robot **Disabled**. Initialization is also available in enabled Autonomous and never drives motors; enabled Teleop rejects it.
2. Select the approximate **Start area**, independently of Saved goal. This supplies default wall coordinates and a route source, never actual measured X/Y. It does not overwrite the heading field. **Current pose** uses existing odometry to determine the wall side when no named area applies.
3. Enter **Wall X mm or -** and **Wall Y mm or -**. A number is the global coordinate of the wall being observed, NOT the desired robot-center coordinate. For example X=0 is the west wall, X=2000 the east wall, Y=0 the south wall, Y=2000 the north wall; Y=1200 can reference the horizontal wall from its south side. '-' preserves that robot-pose axis.
4. Enter **Start heading deg or -**. A numeric value sets arena heading on the next normal control update using an offset against the latest gyro sample; this does not physically rotate the robot. '-' keeps the existing gyro-derived arena heading and its offset. Sampling period, IMU configuration and control-loop clock are unchanged; no gyro-zero operation or blocking wait is introduced.
5. Press **Initialize**. Each requested wall axis independently selects a valid, fresh, in-range sensor whose rotated beam faces that wall. The sensor offset is rotated using the requested/current heading. The strongest normal component is used; a sensor cannot supply both independent axes. The starting area is only an approximate wall-side hint. Ensure the selected beam sees the actual wall, with no storage/delivery object obstructing it.
6. Watch the combined status and current X/Y/Heading. Numeric heading and available axes apply immediately in that update even if another requested axis is waiting for a valid return. Invalid/stale readings never reset an axis. The robot remains stopped until requested wall references complete. Press Go only after Referenced is true and Autonomous is enabled.

| Wall X | Wall Y | Heading | Initialization result |
| --- | --- | --- | --- |
| Number | - | - | Correct X from that wall; preserve Y and gyro frame |
| - | Number | - | Correct Y from that wall; preserve X and gyro frame |
| - | - | Number | Set heading only; preserve X/Y |
| Number | Number | Number or - | Reference both axes using entered/current heading |
| - | - | - | Leave all pose components unchanged |

For **Delivery left physically facing -90 degrees**, use X=0, Y=0 and heading=-90 to reference the west wall with the **rear sonar** and south wall with the **right IR**. With rear range 127 mm and right IR range 340 mm, the center becomes X=127+173=300 mm and Y=340+60=400 mm. For Y-only referencing, use X='-', Y=0; X is retained exactly. For X-only, use X=0, Y='-'; Y is retained exactly. Heading '-' does not copy raw gyro yaw into the arena frame or re-zero its offset.

At heading 0 (north), west X=0 selects left IR and south Y=0 selects rear sonar. At heading +90 (west), east X=2000 selects rear sonar and north Y=2000 selects right IR. Changing the heading therefore changes the selected sensors automatically, unlike the removed fixed profiles. `navigation_config::REFERENCE_MIN_COMPONENT` controls the minimum wall-normal beam component (default 0.70).

The pose math for a selected axis is `center = wall_coordinate - rotated_sensor_offset - range * beam_component`. '-' means retain current odometry on that axis, even when physically relocating the robot; it does not infer a missing coordinate from the area's nominal pose. Reference both axes when both coordinates need to be established.

A completed reference survives enabling Autonomous. Returning to Start is ordinary navigation and does not reset pose. Changing Starting area while idle clears the reference and loads that area's default wall coordinates; pressing Initialize again is required. Selecting destinations does not require repeated initialization after arrival. To reference another physical orientation, change the heading field explicitly before Initialize.

### Route and controls

On **Navigation**, choose **Goal** or **Custom** and edit final X/Y/heading. Named goals use the configured default guides when **Edit route** is off. To override, enable that toggle and enter zero or more **Guides x,y,deg; ...** as `x,y,heading; x,y,heading`; only an explicitly edited empty list requests direct travel. Custom destinations always use the edited list. Old `x,y` entries inherit the preceding heading. Up to 32 intermediate poses are supported. All distances are millimeters; headings are degrees.

Heading zero is north (+Y); +90 is west, -90 east and +/-180 south. There are six named poses:

| Saved goal | X (mm) | Y (mm) | Heading (deg) |
| --- | --- | --- | --- |
| Storage right (formerly Top right) | 1700 | 1700 | 90 |
| Storage left | 300 | 1700 | -90 |
| Delivery right | 1700 | 400 | 90 |
| Delivery left | 300 | 400 | 0 |
| Start | 1000 | 900 | -90 |
| ST1 (Storage tape 1) | 500 | 1760 | -90 |

Initialize once at the actual starting pose. After **Goal reached**, choose any of the other named goals and press **Go to goal** again. Returning to **Start** is ordinary navigation: selecting it does not reset odometry or gyro. Consecutive moves retain the sensor-assisted driving offset on any axis that could not receive a stationary global update at the preceding arrival.

Two shared intermediate poses are defined once in `navigation_config::INTERMEDIATES` in `RobotConfig.h`: **Intermediate left `(500,900,-90)`** and **Intermediate right `(1500,900,-90)`**. `ROUTES` contains their IDs, rather than repeated coordinates; rows are sources and columns are destinations in the `GOALS` order above.

- Storage and delivery on the same side connect directly, in either direction.
- Transfers between sides use the source-side intermediate, then the destination-side intermediate.
- Transfers between Start and another goal use that goal's side intermediate.
- Selecting the current goal has no intermediates.

For example, Storage left to Delivery right uses Intermediate left, Intermediate right, then Delivery right. Storage left to Delivery left is direct. Delivery right to Start uses Intermediate right, then Start. All intermediate headings are -90 degrees. These remain pass-through poses with relaxed tolerances and simultaneous rotation/translation, without mandatory in-place turns. The dashboard still permits editing, adding or removing intermediate poses per transfer. Physical clearance must be evaluated on the robot.

The named starting area remains the route source across Ready, Stop, Disable and enable. At a successful named arrival, the source becomes the destination captured when Go was pressed, even if the dashboard selection changed during travel. Manual/custom cases use the nearest named position within 75 mm only when no named source is known. **From area** shows this source. Unknown sources do not silently generate direct named transfers: select and initialize a starting area or explicitly use an edited route.

At Go, default guides are built directly from `RobotConfig.h`, rather than trusting a possibly empty text widget. **Start to Storage right** therefore captures `1500,900,-90` before the final `1700,1700,90` pose. The guide field shows the route; enable Edit route to override it. The former Ready-only source selection could fall back to Current pose after a state change and produce an empty/direct route; named source identity no longer depends on that state or the 75 mm fallback.

Final X/Y/heading edits belong to the selected destination. Edited-guide drafts belong to the current source–destination pair. Both survive switching selections until the program restarts; durable defaults are in `navigation_config::GOALS` and `ROUTES` in `RobotConfig.h`. The override toggle resets off when the source/destination pair changes: enable it again to use that pair's draft. Changing a selection or editing a field during travel does not change the active captured route.

Press **Go to goal** to snapshot the selected route. Intermediates use a 25 mm passing radius/cross-track corridor and relaxed 10 degree heading guidance. A 100 mm lookahead, up to 25 mm corner blending and a continuous acceleration ramp smooth transitions. An explicitly requested in-place turn still rotates there. On the final leg, the goal heading is commanded while XY travel continues. There is no separate final-heading state. Completion still requires **10 mm / 1 degree** and a stationary settle.

Every control update recalculates the remaining segment, lookahead direction, distance and velocity request from the latest sensor-assisted driving pose. A valid range discrepancy can therefore change the robot's path to the next fixed waypoint without stopping, resetting the route or changing the final goal. The final leg uses the same continuous vector/ramp update rather than timed XY correction pulses.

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

The updated drawing's written restricted-region dimensions are recorded in `arena_config`: upper 230 x 780 mm, bottom band 2000 x 230 mm, and lower central strip 30 x 370 mm. The divider centreline is X=1000 mm; the lower strip spans X=985..1015 mm. Start is now X=1000 mm, as requested for the storage test. These are scene descriptions, not new route vetoes or obstacles inferred from floor tape.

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

On Navigation, **X/Y** shows the sensor-assisted pose used for control after referencing, and the global pose during initialization. Motion's X/Y remains the global odometry pose. When readings are missing or invalid, the route continues from encoders/gyro and the last accepted driving offset; invalid values never become zero-distance corrections.

### Stopped goal update

After the normal goal pose/heading check and a 0.3-second stationary settle, only range estimates acquired during that settle and still supported by fresh valid sensor data may be committed to global XY odometry. There is no extra sensor-residual gate and no requirement that every sensor be available. If the resulting position is outside the 10 mm tolerance, the normal position controller makes the final correction. Otherwise the goal completes. Unavailable ranges are skipped, not treated as task failures.

The same valid selected ranges may establish global X/Y during explicit initialization before travel. No covariance machinery, motor trims or empirical odometry scales are added.

### Remaining stops and validation

The retained navigation protections are explicit Stop/Disable/disconnect, unavailable or invalid gyro/odometry/control data, and the existing hardware motor/encoder fault checks. Malformed/nonfinite settings are rejected before starting. There is no navigation task deadline, progress watchdog, scene-feasibility error, recovery failure or sensor-required travel gate.

The bounded late-sample handling remains: autonomous odometry preserves encoder travel through intervals up to 500 ms, while controller ramps use at most a 40 ms step. Larger/unusable feedback gaps remain control-data faults during travel. Sensor initialization can recover an old odometry health fault by resetting it, while retaining IMU/Control Station/clock checks. Old drive faults do not prevent a sensor-only reference; they remain checked before driving. Teleop driving behavior, camera capture, project 7 and build/vendor configuration are unchanged. Motion displays **Yaw raw,ref,drift deg**, without task controls. The first value is the CCW-signed AHRS yaw; the second is the stored arena-heading offset; the third is the separately tracked stationary drift correction. Goal changes and range corrections never write raw yaw or the arena offset. Explicit numeric-heading initialization, mode synchronization, and the first ready sample after startup/reconnection establish an offset; the goal controller reads heading. This makes physical turning, a changed reference, and sensor drift distinguishable. Raw-yaw changes remain visible. The r40 zero-motion correction below stabilizes the autonomous control heading while rest is supported by wheel/output/acceleration observations; it does not recalibrate the IMU.

`Navigation.cpp` now contains route following, reference initialization and range support. `Autonomous.cpp` retains the shared heading/position and tape controllers. `LocalNavigation.cpp` and its planner/map classes are deleted. Existing component-check source covers beam/mount projections, invalid readings, stopped correction, control transitions and timing; motion-model simulation code has been removed. No simulations are run after the user's prohibition. Validation for this revision is compilation/build checks; physical behavior must be evaluated on the robot.

### Yaw drift investigation and calibration (P8-r37)

The base autonomous arena heading is `wrap(-AHRS.GetYaw() + arena_offset)`. With r40 stationary stabilization enabled, it is `wrap(-AHRS.GetYaw() - stationary_correction + arena_offset)`. The minus sign converts VMX clockwise-positive yaw to our CCW-positive convention; the offset maps the current sensor yaw to the arena heading requested at initialization. There is no elapsed-time term or gyro-rate integration in this autonomous angle, no goal-dependent offset, and no accelerometer yaw correction. A constant offset cannot create a steadily increasing angle. AHRS GetYaw is already the board's processed/integrated yaw, not a raw gyro-rate reading.

The installed navX 3.1.413 sources in the local Gradle cache were inspected: AHRS GetYaw applies only its own yaw-zero offset; GetRate delegates to ContinuousAngleTracker, whose implementation returns a sample angle increment rather than dividing by sample time. The project's timestamp-based YawRateEstimator is therefore retained. Its output is used for rate damping, not added into autonomous yaw. The legacy Teleop pose observer is unchanged; it does not feed Autonomous.

The user observed about 20 degrees in five minutes with Autonomous enabled: approximately 4 degrees/minute. Without observing the raw-yaw/offset pair and actual motor outputs, this does not by itself distinguish sensor drift from physical turning driven by heading correction. It is higher than the roughly 1 degree/minute typical yaw drift documented for this VMX generation. No hard-coded drift-rate integration, magnetometer substitution or repeated ZeroYaw is introduced. The r40 stationary correction is conditional on zero-motion observations and remains separately visible.

Code changes:

- Sample yaw and its board timestamp together once per normal control cycle, then share that cached yaw/rate between odometry, control and dashboard. Reject a packet if its timestamp changes while reading it; do not mix two sensor updates.
- Do not use pre-calibration constructor readings as the final arena reference. Wait nonblockingly for startup calibration and a 2.1-second initial yaw-offset settling interval with fresh packets, then synchronize the existing arena heading once. The control period and AHRS/SPI configuration remain unchanged.
- The settling guard is startup/reconnect-only; it does not run at goals or each time the motors stop. It does not certify that factory calibration or physical mounting is correct. Neither IsMoving nor IsRotating gates readiness. The r37 IsMoving condition could continually restart the settling timer and keep IMU ready false indefinitely; r39 removes that condition. Readiness now requires connection, completed sensor calibration, fresh packets, and a fixed 2.1-second grace period. Freshness accepts a change in either the sensor timestamp or received-update counter. Gyro status distinguishes disconnected, calibrating, stale stream, and settling states.
- Motion retains raw yaw and the arena reference and adds the separate stationary correction. Sensing now includes Gyro status: calibration/settling/ready state, measured yaw rate in deg/s, and sensor temperature. The raw value is uncorrected by this project except for its CCW sign. It remains visible if the board itself drifts.

Physical verification and recovery:

1. Disable the robot. Mount VMX securely and horizontally, with its yaw axis vertical (or configure the documented OmniMount orientation if mounted differently). Avoid touching or moving it during startup calibration.
2. Wait for IMU ready and then keep it fully still for at least another 15 seconds. VMX's documented on-the-fly gyro calibration begins after about 8 seconds of stillness and takes another 7-8 seconds. This corrects gyro bias; it does not restore an arena reference lost to earlier drift.
3. Initialize the desired arena heading. Enable Autonomous without pressing Go or a tape-task button. Check that all three Motion PWM values are zero. Record raw yaw, stored offset, arena heading and Gyro status, then compare after 30-60 seconds. No robot-model simulation is involved.
4. A changing raw yaw with fixed offset and zero outputs indicates a sensor/calibration/mounting issue. A changing offset indicates a reference/reset event. Nonzero outputs mean heading control may be physically turning the robot and are a different test condition.
5. If raw yaw still drifts significantly, perform the VMX factory calibration described by Studica: while Disabled, hold CAL for at least 10 seconds, release it, confirm the CAL LED briefly flashes, and press RESET. Keep the board level and completely still through calibration and the initial yaw-offset phase. Reconnect/reinitialize the arena pose afterward. Do not treat Initialize pose or ZeroYaw as gyro-bias calibration.

Primary references: [Studica VMX orientation, calibration and navXUI](https://docs.wsr.studica.com/en/latest/docs/VMX/navx.html), [VMX-pi yaw drift](https://pdocs.kauailabs.com/vmx-pi/guidance/yaw-drift/), and [navX AHRS API](https://www.kauailabs.com/public_files/navx-mxp/apidocs/java/com/kauailabs/navx/frc/AHRS.html). The VMX documentation is used for this board's calibration timing rather than Generation 2 navX2 specifications.
### Stationary heading stabilization and minimum rotation (P8-r40)

All tuning remains in RobotConfig.h: `navigation_config::MIN_YAW_RATE_DPS=40` and `yaw_stability_config` for zero-motion confirmation. These changes apply to Autonomous; Teleop controls and its pose algorithm are unchanged.

Autonomous odometry does not integrate a rate into its yaw. It reads the processed navX yaw. The remaining small change can already be present in that processed value. The new StationaryYawCorrection uses a zero-angular-motion observation to subtract incremental apparent yaw changes only after all three raw encoder counts have stayed unchanged, all three actual PWM outputs are exactly zero, world linear acceleration is below 0.02 g, and raw yaw is slowly varying for one second. The average raw change is limited to 0.5 deg/s, with 0.05 degree noise allowance and a 0.10 degree maximum single-frame jump. A window is used so ordinary yaw quantization does not restart confirmation every packet.

Any motor output, encoder movement, acceleration, large yaw step, invalid sample or excessive interval immediately stops updating the correction. While moving, the accumulated correction is held constant and the full measured yaw changes pass through; no constant bias rate is integrated during motion. The yaw-rate feedback is zero only while the zero-motion observation is active. Raw AHRS yaw is not modified, the arena reference remains separately defined, and readiness does not depend on this stabilization feature. Set `yaw_stability_config::ENABLED=false` to disable it.

This is an explicit stationary-heading observation, not proof that the IMU has been calibrated. It assumes the robot is resting on the court with working encoders. If lifted/carried or the encoders are disconnected, a very slow physical rotation may be indistinguishable from drift; disable stabilization for those conditions. Real manual rolling rotation is detected through the wheel counts, subject to encoder resolution. Drift during active motion still requires proper sensor calibration or an independent heading reference.

Motion's three yaw values are raw / arena reference / stationary correction; the controlled angle is raw minus correction plus reference. Sensing's Gyro status adds 'stationary correction' when this observation is active. There is no extra dashboard tab or task gate. No simulations are executed; physical smoothness and the 40 deg/s breakaway setting require evaluation on the installed robot.
## Lift height, warm-up and servos (P8-r50)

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

The **Lift** tab has **Calibrate lift**, usable whenever needed during enabled **Teleop or Autonomous** with Control Station attached. A press while Disabled/Test/disconnected is consumed without queuing later motion. Calibration can run without a joystick. Mode changes, Disable, Stop lift or Control Station loss cancel it with no automatic resume.

The routine finds bottom first, then runs **two complete bottom -> upper -> bottom cycles** to establish zero, then automatically uses the normal ramped height controller to return to the default **200 mm** upper height. Thus there are two upward and two downward traversals; the initial bottom seek is an additional unmeasured homing movement if needed. Each traverse reaches the real switch. This exercises the mechanism through its first two full lifts before normal height tasks.

Calibration bypasses position feedback and the normal ramp. It applies the header's fixed **UP_OUTPUT=0.40 (+40%)** and **DOWN_OUTPUT=0.30 (-30%)**. Those values remain directly editable, with no multiplier. Constant PWM does not guarantee identical mechanical velocity under different loads.

At contact the corresponding hardware limit immediately commands zero on the next normal control update. The routine then waits for the switch to remain pressed and encoder counts to stay unchanged for 0.10 s before reversing. It records two upward and two downward positive count deltas. **Calibration passes** shows progress out of 4; Calibration status reports completion. The four-traversal average remains internal and is omitted from the compact operator panel. The initial seek is excluded. The sample average does not change the user-supplied 3806-count height scale.

Calibration stops XY motion and cancels active navigation/tape tasks. New XY starts and normal height/jog inputs are ignored while it runs. Servo controls retain their normal enabled-Teleop gating. After a Teleop calibration, center the drive sticks to rearm driving. A repeat press does not reset a running calibration. The navigation/tape Stop buttons also cancel calibration. Both switches pressed, invalid encoder/time, a nonpositive measured traverse, missing endpoint within `CALIBRATION_TRAVEL_TIMEOUT_S=60`, or failure to settle within `CALIBRATION_SETTLE_TIMEOUT_S=5` stop the calibration; these watchdogs do not impose a timed cutoff on ordinary lifting.

### Normal position control

The default target is `lift_config::DEFAULT_HEIGHT_MM=200`, also used automatically after calibration. Initializing the program or enabling a mode alone does not start a lift task. Enter **Target mm** (0..200), then press **Go to height**. The same field shows a height accepted from autonomous code. Edits in the field are pending until Go is pressed; they do not alter a running target by themselves. **Go 0** and **Go top** are height-target shortcuts; normal 200 mm tasks complete only with the upper switch hit; 0 mm tasks likewise seek the bottom switch. Encoder tolerance alone never completes these endpoint tasks. Intermediate targets use the 1 mm tolerance.

The controller uses position error and filtered measured Z velocity:

`desired_pwm = POSITION_KP * (target_mm - current_mm) - VELOCITY_KD * measured_mm_per_s`

Defaults: `POSITION_KP=0.015` (+25% from 0.012), `VELOCITY_KD=0.001`, `VELOCITY_FILTER_S=0.08`. The increase is in the error-to-PWM gain for normal height moves; velocity damping and constant calibration duties are unchanged. Velocity feedback damps approach and cannot command travel away from the target merely to brake. No integral term, motor trim, external dynamic model or motion simulation is used.

Output is capped at the directly configured **40% upward / 30% downward**. Its internal PWM ramp rises at `OUTPUT_RISE_PER_S=0.8` and falls at `OUTPUT_FALL_PER_S=1.6`. A reversal ramps through zero. The physical nonzero duty floor is `MIN_RUNNING_OUTPUT=0.15`; starting a motor therefore includes the necessary 15% breakaway step. Actual electrical output is zero or at least 15%, and the output caps always apply. Calibration uses its fixed duty path instead of this variable output path.

For intermediate heights, within `POSITION_TOLERANCE_MM=1.0`, M3 commands zero. After `POSITION_SETTLE_S=0.15` inside tolerance, **At height** becomes true. A normal intermediate-height task remains active while enabled and resumes correction if height drifts outside tolerance. At an endpoint, first contact stops and latches M3 against switch bounce; At height becomes true after the matching switch remains pressed for the settle interval. Encoder height that has crossed 0/200 cannot reverse an endpoint task away from its still-unhit switch. A new target, Stop, or an explicit reissued endpoint command clears the contact latch. No constant gravity-compensation torque is assumed. **Stop lift**, Disable, mode change or Control Station loss cancels the target; re-enabling does not restart it. The physical limit switches override both fixed and variable outputs in the final hardware methods, stop only M3, and permit retreat. Both pressed stop either direction.

Teleop D-pad Up/Down uses the same ramped height controller toward the top/zero while held once referenced. Releasing cancels that jog and sends zero; the displayed target follows the stopped height. Before zero is known, D-pad jogging uses a bounded PWM ramp with directional limit protection. Normal lifting and XY driving may run together; only the calibration sequence takes ownership of the chassis stop.

Autonomous routines can request a normal height with:

```cpp
SetLiftTargetMM(100.0); // accepted target is also shown in Lift / Target mm
```

The method returns false if the mode is not attached/enabled Teleop or an Autonomous session, calibration is running, zero is unknown, or the target is outside travel. `StartAutonomousLift(+1/-1)` is retained as an Autonomous-only shortcut for top/zero height. It now uses the position controller. `StopAutonomousLift()` cancels lift motion and calibration. No automatic lift sequence is attached to XY navigation.

### First physical evaluation

1. Deploy project 8 and check **Lift status P8-r50**. While Disabled, verify the two pressed indicators match the actual switches.
2. Enable Teleop or Autonomous, press **Calibrate lift**, and let both full cycles finish. Confirm each contact stops M3, constant movement duties are +40/-30, Calibration passes reaches 4/4 and Zero known is true. It then raises with the normal controller to the default 200 mm target; At height becomes true once the upper switch is pressed and settled.
3. Enter **50 mm**, press Go to height, and observe height/error/PWM. Check that PWM changes during acceleration and approach, then reaches zero within the configured tolerance. Evaluate other heights only after confirming the first controlled move behaves correctly.
4. Test Stop lift and Disable during a move, and confirm manual D-pad release stops the lift. Verify the opposite direction can retreat from an active limit.

The measured 200 mm travel is approximate. The gains, ramp rates, breakaway duty and tolerance are initial hardware-test settings rather than a claim of demonstrated precision. Debug/Release compilation and compile-time policy checks cover the scale/zero, target bounds, reference requirement, output caps/floor, directional limits, retreat, cancellation and calibration watchdogs. No robot simulation, deployment or physical motor test is executed by the coding agent. Project 7 and build/vendor configuration remain unchanged.
