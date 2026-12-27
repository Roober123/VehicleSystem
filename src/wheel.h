#pragma once

#include "godot_cpp/classes/node3d.hpp"
#include "godot_cpp/classes/ray_cast3d.hpp"
#include "godot_cpp/core/class_db.hpp"
#include "godot_cpp/classes/ref.hpp"
#include "Drivetrain/RotationalBody.h"
#include "TireSkid.h"

#include "godot_cpp/classes/curve.hpp"
#include "Resources/tire_data.h"

namespace godot {

class Axle;

class Wheel : public Node3D {
    GDCLASS(Wheel, Node3D);

    real_t stiffness = 1.0;
    real_t damping = 1.0;
    real_t suspension_length = 1.0;
    real_t ray_lift = 0.0;
    real_t tire_width = 0.3;
    real_t suspension_rebound_force = 0.0;
    real_t radius = 0.3;
    real_t friction_forward = 1.0;
    real_t friction_lateral = 1.0;
    real_t brake_power = 1500.0;
    real_t reference_load = 1.0;
    real_t load_sensitivity = 0.10;
    real_t combined_grip_exponent = 2.0;
    real_t grip_multiplier = 1.0;

    // Normalized tire response scales (also used by the tanh fallback).
    real_t peak_slip_ratio = 0.15;
    real_t peak_slip_angle = 10.0;     // degrees
    real_t pneumatic_trail = 0.02;     // metres
    real_t mechanical_trail = 0.02;    // metres
    real_t relaxation_low = 0.042;     // seconds at 0 m/s
    real_t relaxation_high = 0.01;     // seconds at 30+ m/s

    // Friction curve resources (sampled with normalized slip)
    Ref<Curve> forward_friction_curve;
    Ref<Curve> lateral_friction_curve;

    RotationalBody body;

    friend class Axle;

    void add_physics();
    void _compute_sat(real_t lateral_force);

    // Tangent vectors relative to contact surface
    bool _compute_tangents(Vector3& fwd_tangent, Vector3& right_tangent) const;

    // Slip computation (sets slip_ratio, slip_angle, is_sliding)
    void _compute_slip(real_t fwd_speed, real_t lat_speed, real_t& slip_vel, real_t& slip_angle_rad);

    // Normal force from sustained mass
    real_t _compute_normal_force() const;

    // Raw friction forces using editable curves or the tanh fallback.
    void _compute_raw_forces(real_t normal, real_t slip_vel, real_t slip_angle_rad, real_t forward_speed,
                             real_t& raw_fwd_force, real_t& raw_lat_force,
                             real_t& fwd_mu, real_t& lat_mu) const;

    // Lp superellipse limiting (p=2 is the established friction ellipse)
    real_t _combine_forces(real_t raw_fwd, real_t raw_lat, real_t normal,
                           real_t fwd_mu, real_t lat_mu,
                           real_t& out_fwd, real_t& out_lat) const;

    // Exponential slip response based on road speed through the contact patch.
    void _update_relaxed_slip(real_t target_slip_velocity, real_t target_slip_angle,
                              real_t forward_speed, real_t dt);

    // Apply combined tire forces to body
    void _apply_tire_forces(const Vector3& fwd_tangent, const Vector3& right_tangent,
                            real_t longitudinal_force, real_t lateral_force);

    // Submit the post-relaxation tire/contact state to the skid visualizer.
    void _update_skidmarks(const Vector3& vel_point,
                           const Vector3& fwd_tangent,
                           real_t longitudinal_slip_velocity,
                           real_t lateral_slip_velocity,
                           real_t longitudinal_force,
                           real_t lateral_force,
                           real_t normal_load,
                           real_t dt);

    // Apply rotational brakes and return the requested longitudinal hold force.
    real_t _apply_brakes(real_t brake_input, bool abs_enabled, real_t fwd_speed,
                         real_t dt, real_t normal);

    protected:
    static void _bind_methods();
    void _notification(int p_what);

    public:
    Wheel() = default;
    ~Wheel() override = default;

    

    RayCast3D *ray = nullptr;
    TireSkid *skid = nullptr;
    void set_suspension(real_t suspension_length, real_t stiffness, real_t damping, real_t reference_load);
    void set_tire(const Ref<TireData>& t);
    void set_grip_multiplier(real_t value);
    real_t get_grip_multiplier() const { return grip_multiplier; }
    void add_drive_torque(real_t torque) { body.add_torque(torque); }
    void integrate_rotation(real_t dt) { body.integrate(dt); }
    /// Returns the final non-tensile contact force, including anti-roll load transfer.
    real_t get_suspension_rebound_force() const { return suspension_rebound_force; }
    /// Sets the final normal contact force used by both suspension and tire forces.
    void set_normal_force(real_t force);
    /// Returns the wheel's angular velocity in rad/s.
    real_t get_angular_velocity() const { return body.get_angular_velocity(); }
    /// Setup-only access for compiling the fixed rotational network.
    RotationalBody *get_rotational_body_for_setup() { return &body; }
    /// Returns the average tire force (world-space) applied last frame.
    Vector3 get_tire_force() const { return cached_tire_force; }
    /// Returns the world-space position where the wheel contacts the ground.
    Vector3 get_collision_point() const { return collision_point; }
    /// Returns the collision normal at the contact point.
    Vector3 get_collision_normal() const { return collision_normal; }
    /// Returns true if the wheel raycast is currently touching a surface.
    bool is_on_ground() const { return on_ground; }
    /// Returns (tire_speed - road_speed) / hypot(road_speed, 3 m/s).
    /// At road speeds well above 3 m/s: 0 = rolling, -1 = locked moving forward.
    real_t get_slip_ratio() const { return slip_ratio; }
    real_t get_slip_angle() const { return slip_angle; }
    bool get_is_sliding() const { return is_sliding; }
    bool get_abs_active() const { return abs_active; }

    real_t compression = 0.0;
    Vector3 collision_point;
    Vector3 collision_normal;
    Vector3 forward_vector;
    Vector3 right_vector;
    bool on_ground = false;
    bool is_sliding = false;

    void update_suspension(const Vector3 &com_global,
                           const Vector3 &linear_velocity, const Vector3 &angular_velocity);

    void solve_tire(const Vector3 &com_global,
                    const Vector3 &linear_velocity, const Vector3 &angular_velocity, real_t dt,
                    real_t brake_input, bool abs_enabled = true);
    
    Vector3 tire_force;
    Vector3 cached_tire_force;
    float reaction_torque = 0.0f;
    real_t self_aligning_torque = 0.0;
    real_t slip_ratio = 0.0;
    real_t slip_angle = 0.0; // degrees

    real_t prev_longitudinal_force = 0.0;
    real_t prev_lateral_force = 0.0;
    real_t relaxed_slip_velocity = 0.0;
    real_t relaxed_slip_angle = 0.0; // radians

    real_t instability_cooldown = 0.0;
    int oscillation_count = 0;
    void _detect_tire_instability(real_t total_lateral_force, real_t dt);

    bool abs_active = false;
    real_t abs_accumulator = 0.0;
    real_t _apply_abs(real_t brake_input, real_t fwd_speed, real_t dt);
    real_t _get_load_sensitivity_scale(real_t normal_load) const;
};

}
