#include "mode.h"
#include "Plane.h"

// Stabilize mode is now only for stationary debugging
// So that we know if the stabilization is working correctly at a fixed scale factor (equivalent to fixed velocity)

void ModeStabilize::update()
{
    plane.nav_roll_cd = 0;
    plane.nav_pitch_cd = 0;
}

void ModeStabilize::run()
{
    const float speed_scaler = 2.0f;
    const float roll_out = plane.rollController.get_servo_out(plane.nav_roll_cd - plane.ahrs.roll_sensor, speed_scaler, false);
    SRV_Channels::set_output_scaled(SRV_Channel::k_aileron, roll_out);

    const float pitch_out = plane.pitchController.get_servo_out(plane.nav_pitch_cd - plane.ahrs.pitch_sensor, speed_scaler, false);
    SRV_Channels::set_output_scaled(SRV_Channel::k_elevator, pitch_out);

    stabilize_stick_mixing_direct();

    const float rudder_out = plane.yawController.get_rate_out(plane.nav_yaw_rate, speed_scaler, false);
    SRV_Channels::set_output_scaled(SRV_Channel::k_rudder, rudder_out);
}

/*
  this gives the user control of the aircraft in stabilization mode
 */
void ModeStabilize::stabilize_stick_mixing_direct()
{
    if (!plane.stick_mixing_enabled()) {
        return;
    }
#if HAL_QUADPLANE_ENABLED
    if (!plane.quadplane.allow_stick_mixing()) {
        return;
    }
#endif
    float aileron = SRV_Channels::get_output_scaled(SRV_Channel::k_aileron);
    aileron = plane.channel_roll->stick_mixing(aileron);
    SRV_Channels::set_output_scaled(SRV_Channel::k_aileron, aileron);

    float elevator = SRV_Channels::get_output_scaled(SRV_Channel::k_elevator);
    elevator = plane.channel_pitch->stick_mixing(elevator);
    SRV_Channels::set_output_scaled(SRV_Channel::k_elevator, elevator);
}
