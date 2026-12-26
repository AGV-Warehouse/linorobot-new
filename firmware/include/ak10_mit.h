#ifndef AK10_MIT_H
#define AK10_MIT_H

// CubeMars AK-series driver (AK10-9 / AKH70-16, see MOTOR_MODEL in config.h),
// MIT mode over CAN. Both use the "V3 drive software" protocol: same frames,
// only the MIT ranges in config.h differ. (Teensy 4.1 CAN2 = pin 0 CRX2 /
// pin 1 CTX2, or Nucleo-H753ZI FDCAN1 = PD0 RX / PD1 TX, see fdcan_h7.h).
// The command packing is identical to the known-good bench-test
// sketch (teensy41_can1_can3_test.ino); this file adds feedback decoding so the
// measured wheel velocity can be turned into odometry for SLAM.
//
// MIT command frame (8 bytes), sent to the motor's command ID:
//   [kp(12) | kd(12) | p_des(16) | v_des(12) | t_ff(12)]
// MIT feedback frame (8 bytes), reported by the motor (byte 0 = controller id):
//   [id | pos(16) | vel(12) | cur(12)]
// Position/velocity are at the OUTPUT shaft (rad / rad/s), so wheel angular
// velocity maps 1:1 to v_des and to the decoded feedback velocity.

#include <Arduino.h>
#include "config.h"

#ifdef ARDUINO_ARCH_STM32
#include "fdcan_h7.h"
static FdcanH7 ak10_can;
#else
#include <FlexCAN_T4.h>
// CAN2 on Teensy 4.1 (pins 0/1), matching the bench-test sketch.
static FlexCAN_T4<CAN2, RX_SIZE_256, TX_SIZE_16> ak10_can;
#endif

inline uint32_t ak10_float_to_uint(float x, float x_min, float x_max, uint8_t bits)
{
    if (x < x_min) x = x_min;
    if (x > x_max) x = x_max;
    float span = x_max - x_min;
    uint32_t max_int = (1UL << bits) - 1;
    return (uint32_t)((x - x_min) * ((float)max_int / span));
}

inline float ak10_uint_to_float(uint32_t x_int, float x_min, float x_max, uint8_t bits)
{
    float span = x_max - x_min;
    uint32_t max_int = (1UL << bits) - 1;
    return ((float)x_int) * (span / (float)max_int) + x_min;
}

class AK10
{
public:
    AK10(uint8_t id, uint32_t cmd_id, float dir)
        : id_(id), cmd_id_(cmd_id), dir_(dir),
          feedback_vel_(0.0f), feedback_pos_(0.0f), feedback_cur_(0.0f),
          last_feedback_ms_(0) {}

    // Command a wheel angular velocity (rad/s, robot-forward convention).
    // KP=0 => velocity control; torque feedforward overcomes stiction.
    void setWheelAngularVelocity(float wheel_omega)
    {
        float v_des = dir_ * wheel_omega;
        v_des = constrain(v_des, -MAX_WHEEL_OMEGA, MAX_WHEEL_OMEGA);
#ifdef MOTOR_SERVO_SPEED
        // The drive's speed loop answers a step with a current spike, so
        // slew the command here. dt is capped so a gap between calls cannot
        // turn into one big step.
        uint32_t now = millis();
        uint32_t dt_ms = now - last_cmd_ms_;
        if (dt_ms > 100) dt_ms = 100;
        last_cmd_ms_ = now;
        float step = SERVO_RAMP_RADPS2 * dt_ms / 1000.0f;
        ramped_ += constrain(v_des - ramped_, -step, step);
        sendServoSpeed(ramped_);
        return;
#endif

        // Friction FF ramps with the command instead of stepping to the full
        // +/-SPIN_TORQUE_FF for any nonzero v_des -- the old bang-bang put an
        // 8 Nm discontinuity across zero and lurched at crawl speeds.
        float t_ff = SPIN_TORQUE_FF *
                     constrain(v_des / SPIN_FF_FULL_RADPS, -1.0f, 1.0f);

        sendMIT(0.0f, v_des, SPIN_KP, SPIN_KD, t_ff);
    }

    // Active brake: hold velocity at zero with damping only.
    void stop()
    {
#ifdef MOTOR_SERVO_SPEED
        ramped_ = 0.0f;       // immediate, not ramped: stall latch and boot
        sendServoSpeed(0.0f); // the drive's speed loop holds zero
        return;
#endif
        sendMIT(0.0f, 0.0f, 0.0f, SPIN_KD, 0.0f);
    }

    // Measured wheel angular velocity (rad/s, robot-forward convention).
    // Returns 0 if no fresh feedback, so stale data cannot poison odometry.
    float getWheelAngularVelocity()
    {
        if (!feedbackFresh())
            return 0.0f;
        return dir_ * feedback_vel_;
    }

    // Measured motor current draw (amps). Signed in the motor frame (sign
    // follows torque direction); take abs() if you only care about magnitude.
    // Returns 0 if no fresh feedback, so stale data isn't reported as draw.
    float getCurrentAmps()
    {
        if (!feedbackFresh())
            return 0.0f;
        return feedback_cur_;
    }

    // last_feedback_ms_ == 0 means "never heard from this motor"; without that
    // guard the check reads fresh for the first FEEDBACK_STALE_MS after boot.
    bool feedbackFresh()
    {
        return last_feedback_ms_ != 0 &&
               millis() - last_feedback_ms_ <= FEEDBACK_STALE_MS;
    }
    uint8_t id() const { return id_; }

    // DIAGNOSTIC: last decoded velocity ignoring staleness, for debugging the
    // feedback path. Returns the raw decoded value even if no fresh frame.
    float rawDecodedVel() const { return dir_ * feedback_vel_; }

    // Decode a SERVO-mode status frame for this motor: velocity is a big-endian
    // int16 ERPM at buf[2:3], current a big-endian int16 (x0.01A) at buf[4:5].
    // (buf[0:1] is a constant marker, not position.)
    void handleFrame(const CAN_message_t &msg)
    {
        int16_t erpm = (int16_t)(((uint16_t)msg.buf[2] << 8) | msg.buf[3]);
        feedback_vel_ = (float)erpm * ERPM_TO_WHEEL_RADPS;   // wheel rad/s, motor frame
        if (msg.len >= 6)
        {
            int16_t cur_raw = (int16_t)(((uint16_t)msg.buf[4] << 8) | msg.buf[5]);
            feedback_cur_ = (float)cur_raw * CURRENT_LSB_TO_AMP;   // amps, motor frame
        }
        last_feedback_ms_ = millis();
    }

private:
    // Servo-mode speed loop command (see MOTOR_SERVO_SPEED in config.h):
    // 4-byte big-endian int32 ERPM. Uses the feedback scale (one status count
    // = 10 ERPM), so commanded and measured speed are in the same units.
    void sendServoSpeed(float v_des)
    {
        int32_t erpm = (int32_t)(v_des * 10.0f / ERPM_TO_WHEEL_RADPS);
        CAN_message_t msg;
        msg.id = cmd_id_;
        msg.len = 4;
        msg.flags.extended = 1;
        msg.buf[0] = (uint8_t)(erpm >> 24);
        msg.buf[1] = (uint8_t)(erpm >> 16);
        msg.buf[2] = (uint8_t)(erpm >> 8);
        msg.buf[3] = (uint8_t)erpm;
        ak10_can.write(msg);
    }

    void sendMIT(float p_des, float v_des, float kp, float kd, float t_ff)
    {
        p_des = constrain(p_des, P_MIN, P_MAX);
        v_des = constrain(v_des, V_MIN, V_MAX);
        kp    = constrain(kp,    KP_MIN, KP_MAX);
        kd    = constrain(kd,    KD_MIN, KD_MAX);
        t_ff  = constrain(t_ff,  T_MIN, T_MAX);

        uint32_t kp_int = ak10_float_to_uint(kp,    KP_MIN, KP_MAX, 12);
        uint32_t kd_int = ak10_float_to_uint(kd,    KD_MIN, KD_MAX, 12);
        uint32_t p_int  = ak10_float_to_uint(p_des, P_MIN,  P_MAX,  16);
        uint32_t v_int  = ak10_float_to_uint(v_des, V_MIN,  V_MAX,  12);
        uint32_t t_int  = ak10_float_to_uint(t_ff,  T_MIN,  T_MAX,  12);

        CAN_message_t msg;
        msg.id = cmd_id_;
        msg.len = 8;
        msg.flags.extended = 1;
        msg.buf[0] = kp_int >> 4;
        msg.buf[1] = ((kp_int & 0xF) << 4) | (kd_int >> 8);
        msg.buf[2] = kd_int & 0xFF;
        msg.buf[3] = p_int >> 8;
        msg.buf[4] = p_int & 0xFF;
        msg.buf[5] = v_int >> 4;
        msg.buf[6] = ((v_int & 0xF) << 4) | (t_int >> 8);
        msg.buf[7] = t_int & 0xFF;
        ak10_can.write(msg);
    }

    uint8_t id_;
    uint32_t cmd_id_;
    float dir_;
    volatile float feedback_vel_;       // rad/s, motor frame
    volatile float feedback_pos_;       // rad, motor frame
    volatile float feedback_cur_;       // amps, motor frame
    volatile uint32_t last_feedback_ms_;
    float ramped_ = 0.0f;               // slew-limited command, rad/s, motor frame
    uint32_t last_cmd_ms_ = 0;
};

inline void ak10Begin()
{
#ifdef ARDUINO_ARCH_STM32
    ak10_can.begin(); // 1 Mbps is fixed by the bit timing in fdcan_h7.h
#else
    ak10_can.begin();
    ak10_can.setBaudRate(CAN_BITRATE);
    ak10_can.setMaxMB(16);
    ak10_can.enableFIFO();
#endif
}

// TX / RX error counters for the /motor_current link-health diagnostics.
// TEC pegged at/above 128 (error-passive) means our transmissions are never
// ACKed -- i.e. the TX line to the bus is physically dead.
inline void ak10CanErrors(uint8_t &tec, uint8_t &rec)
{
#ifdef ARDUINO_ARCH_STM32
    uint32_t ecr = FDCAN1->ECR; // TEC [7:0], REC [14:8]
    tec = ecr & FDCAN_ECR_TEC_Msk;
    rec = (ecr & FDCAN_ECR_REC_Msk) >> FDCAN_ECR_REC_Pos;
#else
    uint32_t ecr = *(volatile uint32_t *)0x401D401C; // FLEXCAN2 ECR
    tec = ecr & 0xFF;
    rec = (ecr >> 8) & 0xFF;
#endif
}

// Send the MIT "enter motor mode" command (FF..FC). Required after motor
// power-on before the motor accepts MIT commands. NOTE (2026-07-09, verified
// on hardware): the motors stream their status frame whether or not MIT mode
// is enabled, so feedback presence CANNOT be used to skip this handshake --
// gating it on feedbackFresh() left the robot undriveable after a battery
// power-cycle. Send it unconditionally at boot, braked immediately after,
// and accept the small enable transient.
inline void ak10EnterMotorMode(uint32_t cmd_id)
{
#ifdef MOTOR_SERVO_SPEED
    // Servo mode takes speed frames with no handshake. FF..FC must NOT go to
    // the speed-frame ID: its first 4 bytes would read as ERPM -1.
    (void)cmd_id;
    return;
#endif
    CAN_message_t msg;
    msg.id = cmd_id;
    msg.len = 8;
    msg.flags.extended = 1;
    for (int i = 0; i < 7; i++) msg.buf[i] = 0xFF;
    msg.buf[7] = 0xFC;
    ak10_can.write(msg);
}

// DIAGNOSTIC counters: every CAN frame seen (any id) and the last raw id.
static uint32_t ak10_rx_total = 0;
static uint32_t ak10_rx_last_id = 0;

// Drain the RX FIFO and route each servo-status frame to its motor. The motor
// id is the LOW BYTE of the CAN arbitration id (e.g. 0x2968 -> 0x68), NOT buf[0].
inline void ak10Poll(AK10 &left, AK10 &right)
{
    CAN_message_t msg;
    while (ak10_can.read(msg))
    {
        ak10_rx_total++;
        ak10_rx_last_id = msg.id;
        if (msg.len < 4)
            continue;
        uint8_t id_low = (uint8_t)(msg.id & 0xFF);
        if (id_low == left.id())
            left.handleFrame(msg);
        else if (id_low == right.id())
            right.handleFrame(msg);
    }
}

#endif
