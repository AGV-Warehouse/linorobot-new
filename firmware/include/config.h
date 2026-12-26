#ifndef CONFIG_H
#define CONFIG_H

// ---------------------------------------------------------------------------
// Robot geometry -- measured on the real robot (chassis is 550mm x 550mm).
// ---------------------------------------------------------------------------
#define WHEEL_DIAMETER       0.120     // meters, measured
// Effective track, calibrated 2026-10-22 (TESTING.md §19): tape-measured
// center-to-center is 0.37921 m, but with it wheel odometry over-reported
// in-place rotation by 4.5% vs SLAM scan matching (893.8 vs 855.4 deg over
// ~2.4 turns at 0.4 rad/s; IMU agreed with SLAM within 1%). The tire contact
// patch makes the effective track wider than the measured one.
#define LR_WHEELS_DISTANCE   0.3963    // meters, effective (see above)

// ---------------------------------------------------------------------------
// CubeMars actuators (MIT mode over CAN): AKH70-16 on this branch, AK10-9
// before (MOTOR_MODEL below). IDs/gains were set on the AK10-9s with the
// known-good bench-test sketch (teensy41_can1_can3_test.ino).
//
// MOTOR1 = LEFT wheel, MOTOR2 = RIGHT wheel. CAN IDs and command frame IDs
// are per motor model, in the MOTOR_MODEL block below.
// ---------------------------------------------------------------------------

// Direction: +1.0 means "positive wheel velocity pushes the robot forward".
// On a mirrored left/right drivetrain one side is usually negated.
#define LEFT_MOTOR_DIR        1.0f
#define RIGHT_MOTOR_DIR      -1.0f

// Body longitudinal-axis sign. With the motor DIR constants above this
// drivetrain drives physically BACKWARD for +cmd_vel.x and reports real
// forward motion as -odom.x -- i.e. its forward axis is reversed vs the ROS
// convention (REP-103: +x = forward). TURNING is already correct. Flipping this
// sign corrects BOTH the command and the odometry linear.x together, so +x =
// forward everywhere (teleop, Nav2, SLAM). Set to 1.0f if your drivetrain is
// already ROS-correct. After changing this, remove teleop's LINEAR_SIGN flip.
#define BASE_LINEAR_DIR      -1.0f

// MIT-mode control gains (from the bench-test sketch).
// torque = KP*(p_des-p) + KD*(v_des-v) + t_ff.  KP=0 => pure velocity control.
#define SPIN_KP               0.0f   // position gain (0 = velocity control)
#define SPIN_KD               3.0f   // velocity damping gain

// Friction/stiction feedforward. With KP=0 the torque law is
// KD*(v_des - v) + t_ff, so any t_ff ABOVE the true friction torque acts as a
// steady-state speed offset of (excess/KD) that the damping then fights -- at
// the 4.0 Nm it used to be, 0.05 m/s commands lurched and oscillated. The FF
// now ramps linearly with |v_des| up to SPIN_FF_FULL_RADPS (see ak10_mit.h),
// removing the old +/-4 Nm bang-bang step across zero.
// 2026-07-09 hardware validation: the sim-derived 1.0 Nm ceiling was never
// tested on the robot and 4.0 Nm is what it has always driven with. The ramp
// is kept (no bang-bang step across zero) but reaches full FF by 0.5 rad/s,
// so 0.05 m/s commands (0.83 rad/s) get the full 4.0 Nm breakaway torque.
// TUNING: if crawl-speed lurching appears, lower SPIN_TORQUE_FF in 0.5 Nm
// steps and re-verify the wheels still break away from rest.
// AKH70-16: unvalidated -- 4.0 Nm was tuned on the AK10-9s; the 16:1 gearbox
// likely has more friction. Re-tune with the wheels up (does it break away
// from rest at 0.05 m/s? does it lurch?) before driving on the floor.
#define SPIN_TORQUE_FF        4.0f   // Nm feedforward ceiling
#define SPIN_FF_FULL_RADPS    0.5f   // |v_des| (rad/s) at which full FF applies

// ---------------------------------------------------------------------------
// Motor model. Both are CubeMars "V3 drive software" actuators with the SAME
// MIT command frame (ak10_mit.h: [kp12|kd12|p16|v12|t12], extended ID
// 0x800|id) and the same servo-mode status frame -- only the MIT packing
// RANGES and the gearing differ, and the ranges MUST match the motor firmware
// (an AKH70-16 reading AK10-9-range speed commands runs at 13/28 = 0.46x speed).
// Source: CubeMars "V3 Drive Software User Manual V1.0.1", force-control
// (MIT) "Parameter Range" table (same rows in the V4 manual), and the
// AKH70-16 product page (16:1, 21 pole pairs, KV41, 26/78 Nm rated/peak,
// 6.5/19.5 A rated/peak, 105 rpm no-load at 48 V).
// Select with -DMOTOR_MODEL=MOTOR_AK10_9 to build for the old motors.
// ---------------------------------------------------------------------------
#define MOTOR_AK10_9          1
#define MOTOR_AKH70_16        2
#ifndef MOTOR_MODEL
#define MOTOR_MODEL           MOTOR_AKH70_16
#endif

#define P_MIN  (-12.56f)            // rad (same on both models)
#define P_MAX  ( 12.56f)
#define KP_MIN ( 0.0f)
#define KP_MAX ( 500.0f)
#define KD_MIN ( 0.0f)
#define KD_MAX ( 5.0f)

#if MOTOR_MODEL == MOTOR_AKH70_16
#define MOTOR_NAME            "AKH70-16"
#define V_MIN  (-13.0f)             // output-shaft angular velocity, rad/s
#define V_MAX  ( 13.0f)
#define T_MIN  (-110.0f)            // output torque, Nm
#define T_MAX  ( 110.0f)
#define MOTOR_POLE_PAIRS      21
#define MOTOR_GEAR_RATIO      16.0f
// The AKH70-16s are driven in SERVO speed mode, not MIT: that is the frame
// the bench firmware that spins these motors uses (Taidamnle/AMR-Testing,
// speed_test.c; V3 manual 2.1.4) -- extended ID 0x300|id, 4-byte big-endian
// int32 ERPM, no enable handshake. MIT mode is unproven on them. The motors
// are at CAN IDs 1 (left) / 2 (right), as on that bench.
#define MOTOR_SERVO_SPEED
// Firmware slew limit on the speed command, both directions. 2.1 rad/s^2 =
// 20 output rpm/s, the bench firmware's default ramp = 0.126 m/s^2 at the
// wheel rim. It sits above the upstream ramps (teleop 0.05, Nav2 0.05 accel /
// 0.1 decel m/s^2) so it only bites on a raw step or the cmd_vel timeout.
// It also limits braking: stopping from v takes v / 0.126 s -- raise it
// before raising the 0.05 m/s speed cap. The overcurrent latch bypasses it.
#define SERVO_RAMP_RADPS2    2.1f
#define LEFT_MOTOR_ID        1       // low byte of the 0x29xx status frame ID
#define RIGHT_MOTOR_ID       2
#define LEFT_MOTOR_CMD_ID    (0x300 | LEFT_MOTOR_ID)   // servo speed frame
#define RIGHT_MOTOR_CMD_ID   (0x300 | RIGHT_MOTOR_ID)
#elif MOTOR_MODEL == MOTOR_AK10_9
#define MOTOR_NAME            "AK10-9"
#define V_MIN  (-28.0f)
#define V_MAX  ( 28.0f)
#define T_MIN  (-54.0f)
#define T_MAX  ( 54.0f)
#define MOTOR_POLE_PAIRS      21
#define MOTOR_GEAR_RATIO      9.0f
#define LEFT_MOTOR_ID        0x68    // low byte of the 0x29xx status frame ID
#define RIGHT_MOTOR_ID       0x69
#define LEFT_MOTOR_CMD_ID    0x868   // MIT command frame ID (extended)
#define RIGHT_MOTOR_CMD_ID   0x869
#else
#error "Unknown MOTOR_MODEL"
#endif

// In MIT mode the commanded/reported velocity is at the OUTPUT shaft in rad/s,
// so NO gear ratio / pole-pair conversion is needed (unlike servo/ERPM mode).
// Wheel angular velocity (rad/s) maps 1:1 to MIT v_des/feedback, assuming the
// wheel is mounted directly on the output shaft.
#define MAX_WHEEL_OMEGA      V_MAX   // rad/s safety clamp

#define CAN_BITRATE          1000000 // CubeMars default 1 Mbps

// ---------------------------------------------------------------------------
// Feedback decode. The motors run in SERVO mode and stream a status frame whose
// CAN-id low byte is the motor id (0x68/0x69). Layout (8 bytes, big-endian):
//   buf[0:1]=marker(const 0x7D00)  buf[2:3]=speed ERPM (int16)
//   buf[4:5]=current x0.01A         buf[6]=temp C   buf[7]=error
// Convert reported ERPM to wheel angular velocity (rad/s). The starting value is
// empirical (steady 0.05 m/s drive -> ~99 ERPM); REFINE by driving a measured
// distance and matching integrated odometry, together with WHEEL_DIAMETER.
// ---------------------------------------------------------------------------
// Calibrated by the tape test (TESTING.md section 4): drive a measured
// distance, read integrated odometry, divide this constant by
// (reported / actual), re-flash, repeat until within +/-0.05 m.
// History (all driven-distance measurements -- recalibrate, don't look up):
//   0.00677 -> 0.00842 (2026-07-09)
//   -> 0.01138 (2026-07-20: read 1.11 m over ~1.50 m actual, k=0.74)
//   -> 0.01237 (2026-07-20 second pass: read 1.38 m over 1.50 m, k=0.92)
// Re-run the tape test after any wheel/drivetrain change.
//
// AKH70-16: NOT yet measured. The manual defines the status-frame speed as
// int16 in units of 10 ERPM and output rpm = ERPM / pole pairs / reduction,
// giving 10 * 2*pi/60 / (21*16) = 0.003117 wheel rad/s per count. For the
// AK10-9 the same formula gives 0.00554, but its tape-tested value is 0.01237
// (2.23x) -- so the formula alone is NOT trusted: run the tape test (or compare
// /odom/unfiltered with /odom_rf2o on the first drive) before relying on wheel
// odometry, and replace this with the measured value.
#if MOTOR_MODEL == MOTOR_AKH70_16
#define ERPM_TO_WHEEL_RADPS  (10.0f * 6.2831853f / 60.0f / (MOTOR_POLE_PAIRS * MOTOR_GEAR_RATIO))  // = 0.003117, UNCALIBRATED
#else
#define ERPM_TO_WHEEL_RADPS  0.01237f   // AK10-9: wheel rad/s per count (measured)
#endif

// Servo-mode status frame reports motor phase current at buf[4:5] as a signed
// int16 in units of 0.01 A (per the CubeMars manual). CONFIRM against a clamp
// meter / datasheet the same way ERPM_TO_WHEEL_RADPS still needs calibration.
#define CURRENT_LSB_TO_AMP   0.01f      // amps per current LSB (CONFIRM)

// ---------------------------------------------------------------------------
// Behavior
// ---------------------------------------------------------------------------
#define CONTROL_PERIOD_MS    20      // 50 Hz control/odometry loop
#define CMD_VEL_TIMEOUT_MS   400     // stop if no cmd_vel for this long.
                                     // 400 rides through Nav2 BT/controller
                                     // transitions (>200ms publish gaps) that
                                     // used to slam the brake mid-drive; still
                                     // stops within ~2 cm at the 0.05 m/s cap.
#define FEEDBACK_STALE_MS    250     // treat motor feedback older than this as 0

// Per-wheel closed-loop speed trim. From the robot's side the AK10s run open
// loop (internal KD damping + a torque FF shared by both wheels), so any
// left/right friction mismatch makes the wheels settle at different speeds
// and the robot veers (measured 2026-07-20: /odom/unfiltered angular.z biased
// +0.005..+0.027 rad/s while driving "straight", i.e. up to ~20% wheel-speed
// mismatch at the 0.05 m/s crawl). moveBase() integrates each wheel's
// commanded-vs-measured speed error and offsets the command until measured
// speed converges. The trim resets at (near-)zero command so a stale trim can
// never lurch the robot from rest.
#define WHEEL_TRIM_KI        2.0f    // (rad/s of trim) per second per rad/s of error
#define WHEEL_TRIM_MAX       2.0f    // rad/s clamp (~worst-case FF overspeed (4 Nm)/KD)
#define WHEEL_TRIM_MIN_CMD   0.1f    // rad/s; below this the trim resets to zero

// Overcurrent/stall protection. If EITHER motor's |phase current| stays above
// OVERCURRENT_AMPS for OVERCURRENT_MS continuously (a jammed wheel, a pinned
// robot), the firmware latches a stop: motors brake and ignore cmd_vel until
// the commanded twist returns to zero (teleop hard-stop, Nav2 cancel, or the
// CMD_VEL_TIMEOUT failsafe). Driving at the 0.05 m/s cap on flat ground draws
// well under 8 A, and a stalled AK10-9 will blow past it within the window.
// TUNE: log /motor_current during normal driving and set the threshold ~2x the
// worst normal draw. Depends on CURRENT_LSB_TO_AMP being confirmed.
// AKH70-16: rated 6.5 A, peak 19.5 A (product page). 8 A is above rated, so a
// stall still trips it; re-check against /motor_current during normal driving.
#define OVERCURRENT_AMPS     8.0f    // per-motor stall threshold, amps (TUNE)
#define OVERCURRENT_MS       1000    // sustained this long -> latch a stop

// Boot-time brake hold. The MIT "enter motor mode" handshake makes the motor
// start executing whatever command it has latched, so each enable is braked
// in the SAME millisecond and then the brake is re-sent every
// BOOT_BRAKE_PERIOD_MS for BOOT_BRAKE_HOLD_MS while the enable transient
// damps out. The old sequence (enable both, wait 50 ms, brake once) left the
// motors running an unopposed stale command -- the robot visibly moved at
// every boot.
#define BOOT_BRAKE_HOLD_MS   300     // hold the brake this long after enable
#define BOOT_BRAKE_PERIOD_MS 10      // re-send the brake frame this often

// Re-sync the micro-ROS epoch this often while connected. The Teensy clock
// drifts relative to the agent; a once-per-connection sync (the old behavior)
// let odom/IMU stamps walk away from ROS time over long sessions.
#define TIME_SYNC_PERIOD_MS  60000

#endif
