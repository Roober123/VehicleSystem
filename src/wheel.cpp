#include "wheel.h"
#include "axle.h"
#include "godot_cpp/classes/collision_object3d.hpp"
#include "godot_cpp/variant/utility_functions.hpp"
#include <algorithm>
#include <cmath>

namespace godot {
namespace {
real_t longitudinal_reference_speed(real_t forward_speed) {
    // Smoothly regularize slip near rest without a division-by-zero or launch jump.
    return std::hypot(forward_speed, real_t{3.0});
}

// The ground ray starts this far above the wheel mount, so contact survives when
// a hard landing pushes the mount below the surface.
constexpr real_t kMaxRayLift = real_t{0.5};
// Extra spring rate, as a multiple of the normal rate, once travel is used up.
constexpr real_t kBumpStopRate = real_t{4.0};
} // namespace

void Wheel::_bind_methods() {
    ClassDB::bind_method(D_METHOD("get_angular_velocity"), &Wheel::get_angular_velocity);
    ClassDB::bind_method(D_METHOD("get_tire_force"), &Wheel::get_tire_force);
    ClassDB::bind_method(D_METHOD("get_collision_point"), &Wheel::get_collision_point);
    ClassDB::bind_method(D_METHOD("get_collision_normal"), &Wheel::get_collision_normal);
    ClassDB::bind_method(D_METHOD("is_on_ground"), &Wheel::is_on_ground);
    ClassDB::bind_method(D_METHOD("get_slip_ratio"), &Wheel::get_slip_ratio);
    ClassDB::bind_method(D_METHOD("get_slip_angle"), &Wheel::get_slip_angle);
    ClassDB::bind_method(D_METHOD("get_is_sliding"), &Wheel::get_is_sliding);
    ClassDB::bind_method(D_METHOD("get_abs_active"), &Wheel::get_abs_active);
    ClassDB::bind_method(D_METHOD("set_grip_multiplier", "value"),
                         &Wheel::set_grip_multiplier);
    ClassDB::bind_method(D_METHOD("get_grip_multiplier"),
                         &Wheel::get_grip_multiplier);
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "grip_multiplier",
                              PROPERTY_HINT_RANGE, "0.0,2.0,0.01,or_greater"),
                 "set_grip_multiplier", "get_grip_multiplier");
}

void Wheel::_notification(int p_what) {
    // Sent while the parent is still reachable, also when this node is freed.
    if (p_what != NOTIFICATION_UNPARENTED)
        return;
    Axle *axle = Object::cast_to<Axle>(get_parent());
    if (axle != nullptr)
        axle->release_wheels();
}

void Wheel::set_grip_multiplier(real_t value) {
    if (!std::isfinite(value))
        return;
    grip_multiplier = std::max(value, real_t{0.0});
}

void Wheel::set_suspension(real_t suspension_length, real_t stiffness, real_t damping, real_t reference_load) {
    this->suspension_length = suspension_length;
    this->stiffness = stiffness;
    this->damping = damping;
    this->reference_load = std::max(reference_load, real_t{1.0});
    add_physics();
    if (skid != nullptr)
        skid->set_ribbon_width(tire_width);

} 
void Wheel::set_tire(const Ref<TireData>& t) {
    if (t == nullptr)
        return;
    this->friction_forward = t->get_friction_forward();
    this->friction_lateral = t->get_friction_lateral();
    this->peak_slip_ratio = t->get_peak_slip_ratio();
    this->forward_friction_curve = t->get_forward_friction_curve();
    this->lateral_friction_curve = t->get_lateral_friction_curve();
    this->radius = t->get_radius();
    this->tire_width = t->get_tire_width();
    this->brake_power = t->get_brake_power();
    this->peak_slip_angle = t->get_lateral_response_angle();
    this->pneumatic_trail = t->get_pneumatic_trail();
    this->mechanical_trail = t->get_mechanical_trail();
    this->relaxation_low = t->get_relaxation_low();
    this->relaxation_high = t->get_relaxation_high();
    this->load_sensitivity = t->get_load_sensitivity();
    this->combined_grip_exponent = t->get_combined_grip_exponent();

    // Pass tire width to the skid system
    if (skid)
        skid->set_ribbon_width(t->get_tire_width());

    constexpr real_t patch_length = real_t{0.4};
    body.set_inertia(patch_length * radius * radius * real_t{25.0});
    body.set_drag(t->get_drag());
}

void Wheel::add_physics() {
    if (ray == nullptr) {
        ray = memnew(RayCast3D);
        add_child(ray);
        ray->set_enabled(false);
    }
    // The lifted ray starts inside the chassis; it must only see the world.
    ray->clear_exceptions();
    Node *ancestor = get_parent();
    while (ancestor != nullptr && Object::cast_to<CollisionObject3D>(ancestor) == nullptr)
        ancestor = ancestor->get_parent();
    if (ancestor != nullptr)
        ray->add_exception(Object::cast_to<CollisionObject3D>(ancestor));
    ray_lift = std::min(suspension_length, kMaxRayLift);
    ray->set_position(Vector3(0, ray_lift, 0));
    ray->set_target_position(Vector3(0, -(ray_lift + suspension_length), 0));

    // Create TireSkid as a child node
    if (skid == nullptr) {
        skid = memnew(TireSkid);
        skid->set_name("TireSkid");
        add_child(skid);
    }
}

void Wheel::update_suspension(const Vector3 &com_global,
                              const Vector3 &linear_velocity,
                              const Vector3 &angular_velocity) {
    ray->force_raycast_update();
    if (!ray->is_colliding()) {
        on_ground = false;
        set_normal_force(0.0);
        compression = 0.0;
        collision_point = get_global_position();
        collision_normal = Vector3();
        reaction_torque = 0.0f;
        self_aligning_torque = 0.0;
        slip_ratio = 0.0;
        slip_angle = 0.0;
        is_sliding = false;
        abs_active = false;
        prev_longitudinal_force = 0.0;
        prev_lateral_force = 0.0;
        relaxed_slip_velocity = 0.0;
        relaxed_slip_angle = 0.0;
        if (skid != nullptr)
            skid->stop_skid();
        return;
    }
    on_ground = true;
    collision_point = ray->get_collision_point();
    collision_normal = ray->get_collision_normal();
    // Exceeds suspension_length when the mount is below the contact point.
    compression = std::max(suspension_length + ray_lift -
        ray->get_global_position().distance_to(collision_point), real_t{0.0});
    
    Vector3 velocity_at_point = linear_velocity + angular_velocity.cross(
                                (collision_point - com_global));
    real_t velocity_along_normal = velocity_at_point.dot(collision_normal);

    const real_t overtravel = std::max(compression - suspension_length, real_t{0.0});
    const real_t spring_force = (compression + overtravel * kBumpStopRate) * stiffness;
    const real_t damper_force = -damping * velocity_along_normal;
    set_normal_force(spring_force + damper_force);

    forward_vector = get_global_transform().basis.get_column(2); // Z forward
    right_vector = get_global_transform().basis.get_column(0); // X right
}

void Wheel::set_normal_force(real_t force) {
    suspension_rebound_force = std::max(force, real_t{0.0});
}


void Wheel::solve_tire(const Vector3 &com_global, const Vector3 &linear_velocity,
                       const Vector3 &angular_velocity, real_t dt, real_t brake_input,
                       bool abs_enabled) {
    is_sliding = false;
    reaction_torque = 0.0f;
    self_aligning_torque = 0.0;
    if (!on_ground) {
        relaxed_slip_velocity = 0.0;
        relaxed_slip_angle = 0.0;
        return;
    }

    // Steering has changed since the suspension snapshot. Refresh only axes,
    // keeping the same raycast/contact observations for all tire substeps.
    const Basis wheel_basis = is_inside_tree() ? get_global_transform().basis : get_transform().basis;
    forward_vector = wheel_basis.get_column(2);
    right_vector = wheel_basis.get_column(0);
    Vector3 fwd_tangent, right_tangent;
    if (!_compute_tangents(fwd_tangent, right_tangent)) {
        relaxed_slip_velocity = 0.0;
        relaxed_slip_angle = 0.0;
        return;
    }

    Vector3 vel_point = linear_velocity + angular_velocity.cross(collision_point - com_global);
    real_t fwd_speed = vel_point.dot(fwd_tangent);
    real_t lat_speed = vel_point.dot(right_tangent);

    real_t slip_vel, slip_angle_rad;
    _compute_slip(fwd_speed, lat_speed, slip_vel, slip_angle_rad);

    real_t normal = _compute_normal_force();
    if (normal <= real_t{1e-6}) {
        prev_longitudinal_force = 0.0;
        prev_lateral_force = 0.0;
        relaxed_slip_velocity = 0.0;
        relaxed_slip_angle = 0.0;
        _update_skidmarks(vel_point, fwd_tangent, slip_vel, lat_speed,
                          real_t{0.0}, real_t{0.0}, normal, dt);
        _apply_brakes(brake_input, abs_enabled, fwd_speed, dt, normal);
        return;
    }

    real_t raw_fwd_force, raw_lat_force, fwd_mu, lat_mu;
    _update_relaxed_slip(slip_vel, slip_angle_rad, fwd_speed, dt);
    _compute_raw_forces(normal, relaxed_slip_velocity, relaxed_slip_angle, fwd_speed,
                        raw_fwd_force, raw_lat_force, fwd_mu, lat_mu);
    real_t longitudinal_force, lateral_force;
    _combine_forces(raw_fwd_force, raw_lat_force, normal, fwd_mu, lat_mu,
                    longitudinal_force, lateral_force);

    // Brakes act after tire reaction torque, so a locked wheel stays locked.
    reaction_torque = -longitudinal_force * radius;
    body.add_torque(reaction_torque);
    const real_t hold_force = _apply_brakes(brake_input, abs_enabled, fwd_speed, dt, normal);
    if (hold_force != real_t{0.0}) {
        // Brake hold shares the current contact's grip budget with tire forces.
        _combine_forces(longitudinal_force + hold_force, lateral_force, normal, fwd_mu, lat_mu,
                        longitudinal_force, lateral_force);
    }

    _apply_tire_forces(fwd_tangent, right_tangent, longitudinal_force, lateral_force);

    _compute_sat(lateral_force);

    _detect_tire_instability(lateral_force, dt);
    prev_longitudinal_force = longitudinal_force;

    _update_skidmarks(vel_point, fwd_tangent, slip_vel, lat_speed,
                      longitudinal_force, lateral_force, normal, dt);
}

void Wheel::_detect_tire_instability(real_t total_lateral_force, real_t dt) {
    instability_cooldown -= dt;

    constexpr real_t force_threshold = 500.0;
    constexpr real_t cooldown_time = 0.5;

    if (std::abs(total_lateral_force) > force_threshold &&
        std::abs(prev_lateral_force) > force_threshold) {
        if ((total_lateral_force > 0.0) != (prev_lateral_force > 0.0)) {
            oscillation_count++;
            if (instability_cooldown <= 0.0) {
                String wheel_name = get_name();
                if (wheel_name.is_empty()) wheel_name = "(unnamed)";
                UtilityFunctions::print(
                    "[TireInstability] Wheel '", wheel_name, "'"
                    " | lateral oscillation #", oscillation_count,
                    " | prev=", prev_lateral_force,
                    " | curr=", total_lateral_force,
                    " | sustained_mass=", suspension_rebound_force / real_t{9.81},
                    " | compression=", compression);
                instability_cooldown = cooldown_time;
            }
        }
    }
    prev_lateral_force = total_lateral_force;
}

real_t Wheel::_apply_abs(real_t brake_input, real_t fwd_speed, real_t dt) {
    abs_active = false;
    if (brake_input <= 0.0f || std::abs(fwd_speed) <= real_t{0.5}) {
        abs_accumulator = real_t{1.0};
        return brake_input;
    }

    constexpr real_t abs_release_fraction = real_t{0.25};
    constexpr real_t abs_cycle_rate = real_t{8.0}; // Hz, pressure rebuild rate

    real_t slip_error = std::abs(slip_ratio) - peak_slip_ratio;

    if (slip_error > 0.0f) {
        // Wheel is locking — release pressure proportionally
        real_t release = std::min(slip_error * real_t{4.0}, real_t{1.0});
        real_t effective_brake = brake_input * (real_t{1.0} - release * (real_t{1.0} - abs_release_fraction));
        abs_accumulator = std::max(abs_accumulator - dt * abs_cycle_rate, real_t{0.0});
        abs_active = true;
        return effective_brake;
    }

    abs_accumulator = std::min(abs_accumulator + dt * abs_cycle_rate, real_t{1.0});
    return brake_input * abs_release_fraction +
           brake_input * (real_t{1.0} - abs_release_fraction) * abs_accumulator;
}

void Wheel::_compute_sat(real_t lateral_force) {
    const real_t normalized_slip = std::clamp(
        std::abs(slip_angle) / peak_slip_angle, real_t{0.0}, real_t{1.0});
    const real_t pneumatic_weight = (real_t{1.0} - normalized_slip) *
                                    (real_t{1.0} - normalized_slip);
    const real_t trail = mechanical_trail + pneumatic_trail * pneumatic_weight;
    // Lateral tire force is applied as -right_tangent*lateral_force.  SAT
    // must oppose that world force to center the steered wheel.
    self_aligning_torque = lateral_force * trail;
}

bool Wheel::_compute_tangents(Vector3& fwd_tangent, Vector3& right_tangent) const {
    constexpr real_t min_length_squared = real_t{1e-10};
    if (!collision_normal.is_finite() || !forward_vector.is_finite() ||
        !right_vector.is_finite() || collision_normal.length_squared() < min_length_squared)
        return false;

    const Vector3 normal = collision_normal.normalized();
    fwd_tangent = forward_vector - normal * forward_vector.dot(normal);
    if (fwd_tangent.length_squared() < min_length_squared) {
        right_tangent = right_vector - normal * right_vector.dot(normal);
        if (right_tangent.length_squared() < min_length_squared)
            return false;
        right_tangent.normalize();
    } else {
        fwd_tangent.normalize();
        right_tangent = normal.cross(fwd_tangent).normalized();
        if (right_tangent.dot(right_vector) < real_t{0.0})
            right_tangent = -right_tangent;
    }
    fwd_tangent = right_tangent.cross(normal).normalized();
    return true;
}

void Wheel::_compute_slip(real_t fwd_speed, real_t lat_speed, real_t& slip_vel, real_t& slip_angle_rad) {
    real_t ang_vel = get_angular_velocity();
    slip_vel = ang_vel * radius - fwd_speed;

    slip_angle_rad = atan2(lat_speed, std::abs(fwd_speed) + real_t{2.5});

    slip_ratio = slip_vel / longitudinal_reference_speed(fwd_speed);
    slip_angle = slip_angle_rad * real_t{180.0} / Math_PI;

    constexpr real_t sliding_slip_ratio = real_t{0.2};
    constexpr real_t sliding_slip_angle = real_t{6.0};
    is_sliding = std::abs(slip_ratio) > sliding_slip_ratio ||
                 std::abs(slip_angle) > sliding_slip_angle;
}

real_t Wheel::_compute_normal_force() const {
    return suspension_rebound_force;
}

void Wheel::_compute_raw_forces(real_t normal, real_t slip_vel, real_t slip_angle_rad, real_t forward_speed,
                                 real_t& raw_fwd_force, real_t& raw_lat_force,
                                 real_t& fwd_mu, real_t& lat_mu) const {
    const real_t normalized_forward_slip = slip_vel / longitudinal_reference_speed(forward_speed) / peak_slip_ratio;
    real_t peak_slip_rad = peak_slip_angle * Math_PI / real_t{180.0};

    fwd_mu = friction_forward * grip_multiplier;
    lat_mu = friction_lateral * grip_multiplier;

    const real_t load_scale = _get_load_sensitivity_scale(normal);
    fwd_mu *= load_scale;
    lat_mu *= load_scale;

    if (forward_friction_curve.is_valid()) {
        real_t t = std::clamp(std::abs(normalized_forward_slip), real_t{0.0}, real_t{2.0});
        real_t mult = forward_friction_curve->sample(t);
        raw_fwd_force = normal * fwd_mu * mult * (slip_vel >= real_t{0.0} ? real_t{1.0} : real_t{-1.0});
    } else {
        raw_fwd_force = normal * fwd_mu * tanh(normalized_forward_slip);
    }

    if (lateral_friction_curve.is_valid()) {
        real_t t = std::clamp(std::abs(slip_angle_rad) / peak_slip_rad, real_t{0.0}, real_t{2.0});
        real_t mult = lateral_friction_curve->sample(t);
        raw_lat_force = normal * lat_mu * mult * (slip_angle_rad >= real_t{0.0} ? real_t{1.0} : real_t{-1.0});
    } else {
        raw_lat_force = normal * lat_mu * tanh(slip_angle_rad / peak_slip_rad);
    }
}

real_t Wheel::_combine_forces(real_t raw_fwd, real_t raw_lat, real_t normal,
                               real_t fwd_mu, real_t lat_mu,
                               real_t& out_fwd, real_t& out_lat) const {
    const real_t nx = lat_mu > real_t{0.0} ? raw_lat / (lat_mu * normal) : real_t{0.0};
    const real_t ny = fwd_mu > real_t{0.0} ? raw_fwd / (fwd_mu * normal) : real_t{0.0};

    real_t sum;
    if (combined_grip_exponent == real_t{2.0}) {
        // Keep the established p=2 path numerically identical to the
        // original friction ellipse.
        sum = std::sqrt(nx * nx + ny * ny);
    } else {
        real_t lateral_pow = std::pow(std::abs(nx), combined_grip_exponent);
        real_t longitudinal_pow = std::pow(std::abs(ny), combined_grip_exponent);
        sum = std::pow(lateral_pow + longitudinal_pow, real_t{1.0} / combined_grip_exponent);
    }

    out_fwd = fwd_mu > real_t{0.0} ? raw_fwd : real_t{0.0};
    out_lat = lat_mu > real_t{0.0} ? raw_lat : real_t{0.0};

    if (sum > real_t{1.0}) {
        real_t r = real_t{1.0} / sum;
        out_fwd *= r;
        out_lat *= r;
    }
    return sum;
}

real_t Wheel::_get_load_sensitivity_scale(real_t normal_load) const {
    const real_t load_ratio = std::max(normal_load / reference_load, real_t{1e-3});
    const real_t scale = std::pow(load_ratio, -load_sensitivity);
    return std::clamp(scale, real_t{0.75}, real_t{1.25});
}

void Wheel::_update_relaxed_slip(real_t target_slip_velocity, real_t target_slip_angle,
                                real_t forward_speed, real_t dt) {
    real_t clamped_speed = std::clamp(std::abs(forward_speed), real_t{0.0}, real_t{30.0});
    real_t relaxation_time = relaxation_low + (relaxation_high - relaxation_low) * clamped_speed / real_t{30.0};
    const real_t alpha = relaxation_time > real_t{0.0}
        ? -std::expm1(-dt / relaxation_time) : real_t{1.0};

    relaxed_slip_velocity += (target_slip_velocity - relaxed_slip_velocity) * alpha;
    relaxed_slip_angle += (target_slip_angle - relaxed_slip_angle) * alpha;
}

void Wheel::_apply_tire_forces(const Vector3& fwd_tangent, const Vector3& right_tangent,
                                real_t longitudinal_force, real_t lateral_force) {
    Vector3 point_force = fwd_tangent * longitudinal_force - right_tangent * lateral_force;
    tire_force += point_force;
}

void Wheel::_update_skidmarks(const Vector3& vel_point,
                              const Vector3& fwd_tangent,
                              real_t longitudinal_slip_velocity,
                              real_t lateral_slip_velocity,
                              real_t longitudinal_force,
                              real_t lateral_force,
                              real_t normal_load,
                              real_t dt) {
    if (skid == nullptr)
        return;

    const Vector3 ground_velocity =
            vel_point - collision_normal * vel_point.dot(collision_normal);
    SkidContactSample sample;
    sample.contact_position = collision_point;
    sample.contact_normal = collision_normal;
    sample.tire_direction = fwd_tangent;
    sample.ground_velocity = ground_velocity;
    sample.longitudinal_slip_velocity = longitudinal_slip_velocity;
    sample.lateral_slip_velocity = lateral_slip_velocity;
    sample.longitudinal_force = longitudinal_force;
    sample.lateral_force = lateral_force;
    sample.normal_load = normal_load;
    skid->submit_sample(sample, dt);
}

real_t Wheel::_apply_brakes(real_t brake_input, bool abs_enabled, real_t fwd_speed,
                            real_t dt, real_t normal) {
    real_t effective_brake = brake_input;
    if (abs_enabled) effective_brake = _apply_abs(brake_input, fwd_speed, dt);

    if (effective_brake > 0.0f) {
        const real_t omega = get_angular_velocity();
        const real_t brake_torque = effective_brake * brake_power;
        const real_t max_stopping = std::abs(omega) * body.get_inertia() / std::max(dt, real_t{1e-6});

        if (brake_torque >= max_stopping) {
            body.set_angular_velocity(0.0);
            body.clear_torque();
            // hold on hill
            if (std::abs(fwd_speed) > real_t{0.005}) {
                real_t max_hold = normal * friction_forward * effective_brake;
                real_t hold_force = -tanh(fwd_speed * real_t{20.0}) * max_hold;
                return hold_force;
            }
        } else {
            body.add_torque((omega > 0.0f) ? -brake_torque : brake_torque);
        }
    }
    return real_t{0.0};
}

}
