#include "Gearbox.h"

#include <algorithm>
#include <cmath>

namespace godot {

static inline real_t smooth_step(real_t t) {
    t = std::clamp<real_t>(t, real_t{0.0}, real_t{1.0});
    return t * t * (real_t{3.0} - real_t{2.0} * t);
}

void Gearbox::configure(const Ref<GearboxData> &data) {
    gear_ratios.clear();
    const PackedFloat64Array ratios = data->get_gear_ratios();
    gear_ratios.reserve(ratios.size());
    for (int i = 0; i < ratios.size(); ++i)
        gear_ratios.push_back(ratios[i]);

    final_drive = data->get_final_drive();
    reverse_ratio = data->get_reverse_ratio();
    clutch_capacity = data->get_clutch_max_torque();
    upshift_ratio = data->get_upshift_rpm();
    downshift_ratio = data->get_downshift_rpm();
    shift_time = data->get_shift_time();
    clutch_engage_speed = data->get_clutch_engage_speed();
    clutch_disengage_speed = data->get_clutch_disengage_speed();
    automatic = data->get_auto_mode();

    current_gear = 0;
    target_gear = 0;
    shift_input = 0;
    state = ShiftState::Idle;
    clutch_engagement = 0.0;
    shift_timer = 0.0;
    shift_cooldown = 0.0;
    compute_phase_times();
}

void Gearbox::compute_phase_times() {
    // Shift rates own clutch phase progress.  Keep shift_time as the gear
    // change dwell that occurs while the clutch is fully open.
    change_duration = shift_time * real_t{0.2};
}

real_t Gearbox::get_ratio(int gear) const {
    if (gear == 0 || gear > get_gear_count())
        return real_t{0.0};
    return (gear < 0 ? reverse_ratio : gear_ratios[gear - 1]) * final_drive;
}

void Gearbox::update_shifting_logic(real_t dt) {
    if (!std::isfinite(dt) || dt <= real_t{0.0} || state != ShiftState::Idle)
        return;

    if (shift_cooldown > real_t{0.0})
        shift_cooldown -= dt;

    if (automatic)
        shift_automatic(dt);
    else
        shift_manual();
}

void Gearbox::shift_automatic(real_t dt) {
    (void)dt;
    const real_t engine_rpm_norm = engine->get_rpm_normalized();
    const real_t driveshaft_rpm_norm = get_reflected_rpm_normalized(current_gear);

    if (current_gear == 0) {
        if (engine->throttle > real_t{0.1} && engine_rpm_norm < real_t{0.3})
            select_drive();
        return;
    }

    if (driveshaft_rpm_norm >= upshift_ratio &&
            shift_cooldown <= real_t{0.0} && current_gear > 0 &&
            current_gear < get_gear_count() && engine->throttle > real_t{0.05}) {
        start_shift(current_gear + 1);
        return;
    }

    if (engine_rpm_norm <= downshift_ratio && current_gear > 1)
        start_shift(current_gear - 1);
}

void Gearbox::shift_manual() {
    if (shift_input == 0)
        return;

    const int requested_direction = shift_input;
    const bool nearly_stopped = std::abs(shaft_speed) < real_t{1.5};
    int target = current_gear + requested_direction;

    if (requested_direction > 0) {
        if (current_gear == -1)
            target = 0;
        else
            target = std::min(target, get_gear_count());
    } else {
        if (target < -1)
            target = -1;
        else if (target == -1 && !nearly_stopped)
            target = 0;
    }

    // Refuse a downshift that would drive the engine past its redline.
    const bool over_rev = requested_direction < 0 && target > 0 &&
            get_reflected_rpm(target) > engine->get_redline_rpm();
    if (!over_rev)
        start_shift(target);
    shift_input = 0;
}

void Gearbox::update_clutch_logic(real_t dt, real_t brake_input, real_t throttle_input) {
    if (!std::isfinite(dt) || dt <= real_t{0.0})
        return;

    switch (state) {
    case ShiftState::Idle: {
        shift_timer = real_t{0.0};
        constexpr real_t both_threshold = real_t{0.1};
        if (brake_input > both_threshold && throttle_input > both_threshold) {
            clutch_engagement = real_t{0.0};
        } else if (brake_input > real_t{0.05}) {
            const real_t driveshaft_speed = std::abs(get_reflected_rpm_normalized(current_gear));
            const real_t speed_factor = std::clamp(
                driveshaft_speed / real_t{0.15}, real_t{0.0}, real_t{1.0});
            const real_t brake_clutch = speed_factor +
                (real_t{1.0} - speed_factor) * (real_t{1.0} - brake_input);
            clutch_engagement = std::clamp(brake_clutch, real_t{0.05}, real_t{1.0});
        } else {
            clutch_engagement = real_t{1.0};
        }
        break;
    }
    case ShiftState::Disengaging: {
        shift_timer += dt;
        const real_t t = std::clamp<real_t>(
            shift_timer * clutch_disengage_speed, real_t{0.0}, real_t{1.0});
        clutch_engagement = real_t{1.0} - smooth_step(t);
        if (t >= real_t{1.0}) {
            clutch_engagement = real_t{0.0};
            state = ShiftState::GearChange;
            shift_timer = real_t{0.0};
            current_gear = target_gear;
        }
        break;
    }
    case ShiftState::GearChange:
        shift_timer += dt;
        clutch_engagement = real_t{0.0};
        if (shift_timer >= change_duration) {
            state = ShiftState::ReEngaging;
            shift_timer = real_t{0.0};
        }
        break;
    case ShiftState::ReEngaging: {
        shift_timer += dt;
        const real_t t = std::clamp<real_t>(
            shift_timer * clutch_engage_speed, real_t{0.0}, real_t{1.0});
        clutch_engagement = smooth_step(t);
        if (t >= real_t{1.0}) {
            clutch_engagement = real_t{1.0};
            state = ShiftState::Idle;
            shift_timer = real_t{0.0};
            shift_cooldown = real_t{0.2};
        }
        break;
    }
    }

    const real_t rpm_norm = engine->get_rpm_normalized();
    if (rpm_norm <= real_t{0.01})
        clutch_engagement = real_t{0.0};
    else if (rpm_norm < real_t{0.3}) {
        const real_t ramp = (rpm_norm - real_t{0.01}) / real_t{0.29};
        const real_t safe_limit = std::clamp(ramp, real_t{0.1}, real_t{1.0});
        clutch_engagement = std::min(clutch_engagement, safe_limit);
    }
}

// A repeated command must not restart its own shift, and a new command during a
// shift continues from the current clutch position.
void Gearbox::start_shift(int gear) {
    if (gear == target_gear)
        return;
    target_gear = gear;

    switch (state) {
    case ShiftState::Idle:
        state = ShiftState::Disengaging;
        shift_timer = real_t{0.0};
        break;
    case ShiftState::Disengaging:
        break; // the clutch is already opening
    case ShiftState::GearChange:
        current_gear = gear;
        shift_timer = real_t{0.0};
        break;
    case ShiftState::ReEngaging: {
        // smooth_step(t) == 1 - smooth_step(1 - t), so mirroring the phase keeps
        // engagement continuous.
        const real_t engaged_phase = std::clamp<real_t>(
            shift_timer * clutch_engage_speed, real_t{0.0}, real_t{1.0});
        shift_timer = (real_t{1.0} - engaged_phase) / clutch_disengage_speed;
        state = ShiftState::Disengaging;
        break;
    }
    }
}

void Gearbox::shift_up() {
    if (!automatic)
        shift_input = 1;
}

void Gearbox::shift_down() {
    if (!automatic)
        shift_input = -1;
}

real_t Gearbox::get_reflected_rpm(int gear) const {
    constexpr real_t ang_to_rpm = 60.0 / (2.0 * Math_PI);
    return shaft_speed * get_ratio(gear) * ang_to_rpm;
}

real_t Gearbox::get_reflected_rpm_normalized(int gear) const {
    const real_t range = engine->get_redline_rpm() - engine->get_idle_rpm();
    if (get_ratio(gear) == real_t{0.0} || range <= real_t{0.0})
        return real_t{0.0};
    return (get_reflected_rpm(gear) - engine->get_idle_rpm()) / range;
}

void Gearbox::select_reverse() {
    if (shaft_speed < real_t{1.5})
        start_shift(-1);
}

void Gearbox::select_drive() {
    if (target_gear > 0)
        return;
    int gear = 1;
    while (gear < get_gear_count() &&
            get_reflected_rpm_normalized(gear) >= upshift_ratio)
        ++gear;
    start_shift(gear);
}

void Gearbox::select_neutral() {
    start_shift(0);
}

} // namespace godot
