#pragma once

#include <vector>

#include "godot_cpp/classes/physics_direct_body_state3d.hpp"
#include "godot_cpp/classes/rigid_body3d.hpp"
#include "godot_cpp/classes/marker3d.hpp"
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/core/property_info.hpp>

#include "Resources/vehicle_config.h"
#include "VehicleDrivetrain.h"
#include "VehicleRunningGear.h"
#include "VehicleStabilityControl.h"
#include "VehicleEngineReaction.h"

namespace godot {

struct HandlingTelemetry {
    real_t sideslip = 0.0;
    real_t sideslip_trend = 0.0;
    real_t yaw_rate = 0.0;
    real_t yaw_acceleration = 0.0;
    real_t lateral_acceleration = 0.0;
    bool sideslip_valid = false;
};

/// Immutable-by-value scalar view used by telemetry consumers. It deliberately
/// contains no references into the live drivetrain or running gear.
struct VehicleTelemetrySnapshot {
    EngineReactionSample engine_reaction;
    Vector3 engine_chassis_torque;
    real_t engine_generated_torque = 0.0;
    StabilityTelemetry stability;
    HandlingTelemetry handling;
    real_t driver_steering = 0.0;
    real_t engine_rpm = 0.0;
    real_t engine_torque = 0.0;
    real_t engine_throttle = 0.0;
    real_t driveshaft_rpm = 0.0;
    real_t clutch_engagement = 0.0;
    real_t clutch_requested_torque = 0.0;
    real_t clutch_transmitted_torque = 0.0;
    real_t clutch_output_torque = 0.0;
    real_t clutch_slip = 0.0;
    bool clutch_slipping = false;
    int current_gear = 0;
    real_t gear_ratio = 0.0;
    real_t vehicle_speed_kph = 0.0;
    real_t turbo_boost = 0.0;
};

class Vehicle : public RigidBody3D {
    GDCLASS(Vehicle, RigidBody3D);

    VehicleRunningGear running_gear;
    VehicleDrivetrain drivetrain;
    VehicleStabilityControl stability_control;
    VehicleEngineReaction engine_reaction;
    EngineReactionSample engine_reaction_sample;
    Vector3 engine_chassis_torque;
    Vector3 engine_axis = Vector3(0.0, 0.0, 1.0);
    HandlingTelemetry handling_sample;
    Vector3 previous_velocity;
    bool handling_history_valid = false;
    Ref<VehicleConfig> config = nullptr;
    ObjectID center_of_mass_marker_id;

    real_t throttle_input = 0.0;
    real_t steer_input = 0.0;
    real_t brake_input = 0.0;
    bool abs_enabled = true;
    bool tcs_enabled = true;
    int substeps = 1;
    bool initialized = false;

    bool initialize_runtime();

protected:
    static void _bind_methods();
    void _notification(int p_what);

public:
    Vehicle();
    ~Vehicle() override = default;

    virtual void _ready() override;
    virtual void _integrate_forces(PhysicsDirectBodyState3D *state) override;

    void set_config(const Ref<VehicleConfig> &value);
    Ref<VehicleConfig> get_config() const { return config; }

    void set_center_of_mass_marker(Marker3D *value);
    /// Returns null when no marker is assigned or the marker has been freed.
    Marker3D *get_center_of_mass_marker() const;

    void set_engine_axis(const Vector3 &value);
    Vector3 get_engine_axis() const { return engine_axis; }

    void set_throttle_input(real_t value);
    real_t get_throttle_input() const { return throttle_input; }
    void set_steer_input(real_t value);
    real_t get_steer_input() const { return steer_input; }
    void set_brake_input(real_t value);
    real_t get_brake_input() const { return brake_input; }
    void set_abs_enabled(bool value) { abs_enabled = value; }
    bool get_abs_enabled() const { return abs_enabled; }
    void set_tcs_enabled(bool value);
    bool get_tcs_enabled() const { return tcs_enabled; }

    void set_gearbox_automatic(bool value);
    bool get_gearbox_automatic() const;
    bool restart();
    /// Stop simulating and drop every axle and wheel reference. Called when an
    /// axle or wheel node leaves; restart() resumes with the current children.
    void release_running_gear();

    void shift_up();
    void shift_down();
    void select_drive();
    void select_neutral();
    void select_reverse();

    void set_substeps(int value);
    int get_substeps() const { return substeps; }

    VehicleTelemetrySnapshot get_telemetry_snapshot() const;
    const std::vector<Axle *> &get_wheel_views() const {
        return running_gear.get_axles();
    }
    real_t get_speed_kph() const;
};

} // namespace godot
