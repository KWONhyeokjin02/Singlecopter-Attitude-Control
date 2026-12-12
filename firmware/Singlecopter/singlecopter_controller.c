#include "singlecopter_controller.h"

/* 제어기 게인 — singlecopter_control_Final(4).slx */
static const double roll_kp = 0.02475;
static const double roll_ki = 0.0025;
static const double roll_kd = 0.0115;
static const double pitch_kp = 0.0165;
static const double pitch_ki = 0.015 / 9.0;
static const double pitch_kd = 4.6 / 600.0;
static const double yaw_rate_kp = 0.01;
static const double tracking_gain = 0.5;
static const double pitch_scale = -1.5;
static const double roll_integral_limit = 0.10;
static const double pitch_integral_limit = 0.10 / 1.5;

/* 대칭 포화 */
static double saturate(double value, double limit)
{
    if (value > limit) {
        return limit;
    }
    if (value < -limit) {
        return -limit;
    }
    return value;
}

/* 적분 상태 초기화 */
void singlecopter_reset(SinglecopterState *state)
{
    state->roll_integral = 0.0;
    state->pitch_integral = 0.0;
}

/* The part of the commanded pose change the vehicle has yet to make. */
static double pending_stick_error(double reference, double error)
{
    if (reference * error <= 0.0) {
        return 0.0;
    }
    return saturate(error, reference < 0.0 ? -reference : reference);
}

/* Preserve the previous small-error gain and use the extra travel progressively. */
static double pilot_command(double error, double full_stick, double near_center_gain,
                            double limit)
{
    const double fraction = saturate(error / full_stick, 1.0);
    const double linear = near_center_gain * full_stick;
    return fraction * (linear + (limit - linear) * fraction * fraction);
}

static SinglecopterOutput mix_vanes(double roll, double pitch, double yaw, double limit)
{
    const SinglecopterOutput output = {
        .front = saturate(roll + yaw, limit),
        .right = saturate(pitch + yaw, limit),
        .rear = saturate(-roll + yaw, limit),
        .left = saturate(-pitch + yaw, limit)
    };
    return output;
}

SinglecopterOutput singlecopter_step(SinglecopterState *state,
                                   const SinglecopterInput *input,
                                   const SinglecopterLimits *limits)
{
    const double roll_error = input->roll_reference_deg - input->roll_deg;
    const double pitch_error = input->pitch_reference_deg - input->pitch_deg;
    const double yaw_error = input->yaw_rate_reference_dps - input->yaw_rate_dps;
    const double roll_stick_error = pending_stick_error(input->roll_reference_deg, roll_error);
    const double pitch_stick_error = pending_stick_error(input->pitch_reference_deg, pitch_error);
    const double yaw_stick_error = pending_stick_error(input->yaw_rate_reference_dps, yaw_error);
    /* A command of 1.0 in this calculation is the automatic correction limit. */
    const double total = limits->total_to_automatic;
    const SinglecopterOutput pilot = mix_vanes(
        pilot_command(roll_stick_error, limits->roll_full_stick_deg, roll_kp, total),
        -pilot_command(pitch_stick_error, limits->pitch_full_stick_deg, -pitch_scale * pitch_kp, total),
        pilot_command(yaw_stick_error, limits->yaw_full_stick_dps, yaw_rate_kp, total),
        total);

    const double roll_correction = roll_kp * (roll_error - roll_stick_error)
                                   + state->roll_integral - roll_kd * input->roll_rate_dps;
    const double pitch_correction = pitch_kp * (pitch_error - pitch_stick_error)
                                    + state->pitch_integral - pitch_kd * input->pitch_rate_dps;
    const double yaw_correction = yaw_rate_kp * (yaw_error - yaw_stick_error);
    const SinglecopterOutput automatic = mix_vanes(roll_correction,
                                                   pitch_scale * pitch_correction,
                                                   yaw_correction, 1.0);
    const SinglecopterOutput applied = {
        .front = saturate(pilot.front + automatic.front, total),
        .right = saturate(pilot.right + automatic.right, total),
        .rear = saturate(pilot.rear + automatic.rear, total),
        .left = saturate(pilot.left + automatic.left, total)
    };

    /* Track the part of the automatic correction actually applied after mixing. */
    const double roll_applied = ((applied.front - pilot.front) -
                                 (applied.rear - pilot.rear)) * 0.5;
    const double pitch_applied = ((applied.left - pilot.left) -
                                  (applied.right - pilot.right)) / (-2.0 * pitch_scale);
    const double roll_integrand =
        roll_ki * roll_error + tracking_gain * (roll_applied - roll_correction);
    const double pitch_integrand =
        pitch_ki * pitch_error + tracking_gain * (pitch_applied - pitch_correction);

    state->roll_integral = saturate(
        state->roll_integral + SINGLECOPTER_STEP_SECONDS * roll_integrand,
        roll_integral_limit);
    state->pitch_integral = saturate(
        state->pitch_integral + SINGLECOPTER_STEP_SECONDS * pitch_integrand,
        pitch_integral_limit);

    const SinglecopterOutput output = {
        .front = applied.front / total,
        .right = applied.right / total,
        .rear = applied.rear / total,
        .left = applied.left / total
    };
    return output;
}
