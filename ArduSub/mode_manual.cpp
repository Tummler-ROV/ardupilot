#include "Sub.h"

#include "AP_Notify/AP_BoardLED.h"
bool ModeManual::init(bool ignore_checks) {
    // set target altitude to zero for reporting
    position_control->set_pos_target_z_cm(0);

    // attitude hold inputs become thrust inputs in manual mode
    // set to neutral to prevent chaotic behavior (esp. roll/pitch)
    sub.set_neutral_controls();

    return true;
}

// manual_run - runs the manual (passthrough) controller
// should be called at 100hz or more
void ModeManual::run()
{
    hal.gpio->write(HAL_GPIO_A_LED_PIN, HAL_GPIO_LED_OFF);
    // if not armed set throttle to zero and exit immediately
    if (!sub.motors.armed()) {
        sub.motors.set_desired_spool_state(AP_Motors::DesiredSpoolState::GROUND_IDLE);
        attitude_control->set_throttle_out(0,true,g.throttle_filt);
        attitude_control->relax_attitude_controllers();
        return;
    }

    sub.motors.set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);

    const float throttle_in = channel_throttle->norm_input();
    float pitch_in = channel_pitch->norm_input();
    float forward_in = channel_forward->norm_input();

    if (sub.motors.is_forward_only_frame()) {
        forward_in = MAX(forward_in, 0.0f);

        // Convert throttle control_in (0..1000, mid = 500) to bidirectional [-1, +1]
        // using ArduSub's native THR_DZ deadband, with no gyroscope involvement.
        const float mid_stick = channel_throttle->get_control_mid();
        const float deadband = constrain_int16(g.throttle_deadzone, 0, 400) * sub.gain;
        const float deadband_top = mid_stick + deadband;
        const float deadband_bottom = mid_stick - deadband;
        const float thr_ctrl = constrain_float(channel_throttle->get_control_in(), 0.0f, 1000.0f);

        float z_in = 0.0f;
        if (thr_ctrl < deadband_bottom && deadband_bottom > 0.0f) {
            z_in = (thr_ctrl - deadband_bottom) / deadband_bottom;
        } else if (thr_ctrl > deadband_top && deadband_top < 1000.0f) {
            z_in = (thr_ctrl - deadband_top) / (1000.0f - deadband_top);
        }

        const float z_gain = constrain_float(g2.fo_man_z_gain.get(), 0.0f, 1.0f);
        const float z_cmd = z_in * z_gain;
        if (!is_zero(z_cmd)) {
            pitch_in = constrain_float(pitch_in + z_cmd, -1.0f, 1.0f);
            forward_in = MAX(forward_in, fabsf(z_cmd));
        }
    }

    sub.motors.set_roll(channel_roll->norm_input());
    sub.motors.set_pitch(pitch_in);
    sub.motors.set_yaw(channel_yaw->norm_input() * g.acro_yaw_p / ACRO_YAW_P);
    sub.motors.set_throttle(throttle_in);
    sub.motors.set_forward(forward_in);
    sub.motors.set_lateral(channel_lateral->norm_input());
}
