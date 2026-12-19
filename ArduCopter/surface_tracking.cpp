#include "Copter.h"

#if AP_RANGEFINDER_ENABLED

/*
 * Asymmetric Delay Filter (Marut Drones, 2026)
 * --------------------------------------------
 * Agricultural spraying drones fly a fixed height above the crop canopy using a
 * downward NRA24 radar. Short gaps in the canopy (irrigation wells, channels,
 * missing rows) make the radar suddenly read a larger distance, and the stock
 * surface tracker dives into the gap - often after the drone has already
 * crossed it, putting it into the crop on the far side.
 *
 * The filter treats the two directions differently while in AUTO:
 *   - surface gets CLOSER (canopy rises)  -> accepted immediately
 *   - surface gets FARTHER by > 0.5 m     -> ignored for up to 2.5 s; if the
 *     drop is still there after 2.5 s it is accepted as real terrain
 */
static constexpr float    GAP_DETECT_THRESHOLD_M = 0.5f;   // jump that counts as a possible gap
static constexpr uint32_t GAP_HOLD_TIME_MS       = 2500;   // how long a drop is ignored (3 m gap at 3 m/s ~ 1 s)
static constexpr float    FILTER_INIT_MIN_M      = 0.05f;  // memory below this is treated as uninitialised

// update_surface_offset - manages the vertical offset of the position controller to follow the measured ground or ceiling
//   level measured using the range finder.
void Copter::SurfaceTracking::update_surface_offset()
{
    // check for timeout
    const uint32_t now_ms = millis();
    const bool timeout = (now_ms - last_update_ms) > SURFACE_TRACKING_TIMEOUT_MS;

    // check tracking state and that range finders are healthy
    if (((surface == Surface::GROUND) && copter.rangefinder_alt_ok() && (copter.rangefinder_state.glitch_count == 0)) ||
        ((surface == Surface::CEILING) && copter.rangefinder_up_ok() && (copter.rangefinder_up_state.glitch_count == 0))) {

        // Get the appropriate surface distance state, the terrain offset is calculated in the surface distance lib.
        AP_SurfaceDistance &rf_state = (surface == Surface::GROUND) ? copter.rangefinder_state : copter.rangefinder_up_state;

        // distance actually used for the terrain target (filtered in AUTO, raw otherwise)
        float filtered_alt_m = rf_state.alt_m;

        if (surface == Surface::GROUND) {
            const float raw_dist = rf_state.alt_m;
            const bool is_auto_mode = (copter.flightmode->mode_number() == Mode::Number::AUTO);

            if (!is_auto_mode) {
                // Keep memory perfectly synced while flying manually
                last_valid_surface_dist = raw_dist;
                gap_start_time_ms = 0;
            } else {
                // initialise memory on first use or after a reset
                if (last_valid_surface_dist <= FILTER_INIT_MIN_M) {
                    last_valid_surface_dist = raw_dist;
                }

                // gap detection: surface suddenly farther away than the last accepted reading
                if (raw_dist > (last_valid_surface_dist + GAP_DETECT_THRESHOLD_M)) {
                    if (gap_start_time_ms == 0) {
                        gap_start_time_ms = now_ms;
                    }

                    if (now_ms - gap_start_time_ms < GAP_HOLD_TIME_MS) {
                        // delay active: ignore the gap, hold the previous canopy distance
                        filtered_alt_m = last_valid_surface_dist;
                    } else {
                        // drop has persisted past the hold time: accept it as real terrain
                        last_valid_surface_dist = raw_dist;
                    }
                } else {
                    // normal tracking (flat canopy or rising canopy): accept immediately
                    gap_start_time_ms = 0;
                    last_valid_surface_dist = raw_dist;
                }
            }
        }

        // apply the filtered distance to the position controller's terrain target
        const float terrain_u_m = filtered_alt_m * copter.ahrs.get_rotation_body_to_ned().c.z;

        copter.pos_control->set_pos_terrain_target_D_m(-terrain_u_m);
        last_update_ms = now_ms;
        valid_for_logging = true;

        // reset target altitude if this controller has just been engaged
        // target has been changed between upwards vs downwards
        // or glitch has cleared
        if (timeout || reset_target || (last_glitch_cleared_ms != rf_state.glitch_cleared_ms)) {
            copter.pos_control->init_pos_terrain_D_m(-terrain_u_m);
            reset_target = false;
            last_glitch_cleared_ms = rf_state.glitch_cleared_ms;
        }

    } else {
        // reset position controller offsets if surface tracking is inactive
        // flag target should be reset when/if it next becomes active
        if (timeout && !reset_target) {
            copter.pos_control->init_pos_terrain_D_m(0);
            valid_for_logging = false;
            reset_target = true;

            // wipe filter memory if the sensor fails or tracking stops
            last_valid_surface_dist = 0.0f;
            gap_start_time_ms = 0;
        }
    }
}

// target has already been set by terrain following so do not initialise again
// this should be called by flight modes when switching from terrain following to surface tracking (e.g. ZigZag)
void Copter::SurfaceTracking::external_init()
{
    if ((surface == Surface::GROUND) && copter.rangefinder_alt_ok() && (copter.rangefinder_state.glitch_count == 0)) {
        last_update_ms = millis();
        reset_target = false;
    }
}

bool Copter::SurfaceTracking::get_target_dist_for_logging(float &target_dist_m) const
{
    if (!valid_for_logging || (surface == Surface::NONE)) {
        return false;
    }

    const float dir = (surface == Surface::GROUND) ? 1.0f : -1.0f;
    target_dist_m = dir * copter.pos_control->get_pos_desired_U_m();
    return true;
}

float Copter::SurfaceTracking::get_dist_for_logging() const
{
    return ((surface == Surface::CEILING) ? copter.rangefinder_up_state.alt_m : copter.rangefinder_state.alt_m);
}

// set direction
void Copter::SurfaceTracking::set_surface(Surface new_surface)
{
    if (surface == new_surface) {
        return;
    }
    // check we have a range finder in the correct direction
    if ((new_surface == Surface::GROUND) && !copter.rangefinder.has_orientation(ROTATION_PITCH_270)) {
        copter.gcs().send_text(MAV_SEVERITY_WARNING, "SurfaceTracking: no downward rangefinder");
        AP_Notify::events.user_mode_change_failed = 1;
        return;
    }
    if ((new_surface == Surface::CEILING) && !copter.rangefinder.has_orientation(ROTATION_PITCH_90)) {
        copter.gcs().send_text(MAV_SEVERITY_WARNING, "SurfaceTracking: no upward rangefinder");
        AP_Notify::events.user_mode_change_failed = 1;
        return;
    }
    surface = new_surface;
    reset_target = true;

    // wipe filter memory when switching between ground and ceiling tracking
    last_valid_surface_dist = 0.0f;
    gap_start_time_ms = 0;
}

#endif  // AP_RANGEFINDER_ENABLED
