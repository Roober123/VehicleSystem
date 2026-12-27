#pragma once

#include <vector>

#include "Resources/gearbox_data.h"
#include "VehicleEngine.h"

namespace godot {

/// Gear selection and clutch phase state. Supplies the ratio and clutch capacity
/// used by the rotational network.
class Gearbox {
    VehicleEngine *engine = nullptr;
    real_t shaft_speed = 0.0; // rad/s

    std::vector<real_t> gear_ratios;
    real_t final_drive = 0.0;
    real_t reverse_ratio = 0.0;
    real_t clutch_capacity = 0.0;

    real_t upshift_ratio = 0.0;
    real_t downshift_ratio = 0.0;
    real_t shift_time = 0.0;
    real_t clutch_engage_speed = 10.0;
    real_t clutch_disengage_speed = 10.0;
    bool automatic = true;

    int current_gear = 0;
    int shift_input = 0;
    int target_gear = 0; // the commanded gear; equals current_gear when idle

    enum class ShiftState {
        Idle,
        Disengaging,
        GearChange,
        ReEngaging
    } state = ShiftState::Idle;

    real_t clutch_engagement = 0.0;
    real_t shift_timer = 0.0;
    real_t shift_cooldown = 0.0;
    real_t change_duration = 0.0;

    void compute_phase_times();
    void start_shift(int gear);
    void shift_automatic(real_t dt);
    void shift_manual();
    real_t get_ratio(int gear) const;
    /// Engine RPM that the current shaft speed would produce in a gear.
    real_t get_reflected_rpm(int gear) const;
    real_t get_reflected_rpm_normalized(int gear) const;
    int get_gear_count() const { return static_cast<int>(gear_ratios.size()); }

public:
    void set_engine(VehicleEngine &engine_body) { engine = &engine_body; }
    void set_shaft_speed(real_t value) { shaft_speed = value; }
    void configure(const Ref<GearboxData> &data);

    void update_shifting_logic(real_t dt);
    void update_clutch_logic(real_t dt, real_t brake_input, real_t throttle_input);

    void shift_up();
    void shift_down();
    /// Switches command mode without changing the current gear or an active
    /// clutch/gear-change phase.  Any queued manual direction belongs to the
    /// previous mode and is therefore discarded.
    void set_automatic(bool value) {
        automatic = value;
        shift_input = 0;
    }
    bool is_automatic() const { return automatic; }
    bool is_shifting() const { return state != ShiftState::Idle; }

    int get_current_gear() const { return current_gear; }
    real_t get_effective_ratio() const { return get_ratio(current_gear); }
    real_t get_clutch_engagement() const { return clutch_engagement; }
    /// Torque the clutch can carry at its current engagement.
    real_t get_clutch_capacity() const { return clutch_capacity * clutch_engagement; }

    void select_reverse();
    /// Engages a forward gear suited to the current speed. Does nothing when a
    /// forward gear is already selected.
    void select_drive();
    void select_neutral();
};

} // namespace godot
