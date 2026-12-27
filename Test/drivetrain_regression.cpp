#include "drivetrain_regression.h"

#include <array>
#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

#include "godot_cpp/classes/curve.hpp"
#include "godot_cpp/classes/engine.hpp"
#include "godot_cpp/classes/mesh_instance3d.hpp"
#include "godot_cpp/classes/scene_tree.hpp"
#include "godot_cpp/classes/window.hpp"
#include "godot_cpp/core/class_db.hpp"
#include "godot_cpp/core/memory.hpp"
#include "godot_cpp/variant/packed_color_array.hpp"
#include "godot_cpp/variant/packed_int32_array.hpp"
#include "godot_cpp/variant/packed_vector3_array.hpp"
#include "godot_cpp/variant/utility_functions.hpp"

#include "Drivetrain/RotationalNetwork.h"
#include "Drivetrain/Gearbox.h"
#include "Drivetrain/Turbo.h"
#include "Drivetrain/VehicleEngine.h"
#include "Resources/gearbox_data.h"
#include "Resources/differential_data.h"
#include "Resources/suspension_data.h"
#include "Resources/tire_data.h"
#include "Resources/turbo_data.h"
#include "Resources/vehicle_aerodynamics_data.h"
#include "Resources/vehicle_config.h"
#include "Resources/vehicle_engine_data.h"
#include "axle.h"
#include "SteeringRack.h"
#include "VehicleDrivetrain.h"
#include "TireSkid.h"
#include "VehicleTelemetry.h"
#include "vehicle.h"
#include "vehicle_setup_validation.h"
#include "wheel.h"
#include "godot_cpp/classes/marker3d.hpp"

namespace godot {
namespace {

constexpr real_t kEpsilon = real_t{1e-4};
constexpr real_t kPi = real_t{3.14159265358979323846};

bool near(real_t actual, real_t expected, real_t tolerance = kEpsilon) {
    return std::isfinite(actual) && std::abs(actual - expected) <= tolerance;
}

real_t rpm_to_omega(real_t rpm) {
    return rpm * real_t{2.0} * kPi / real_t{60.0};
}

struct TestState {
    int failures = 0;

    void expect(bool condition, const char *label) {
        if (condition)
            return;
        ++failures;
        UtilityFunctions::printerr("[drivetrain-regression] FAIL: ", label);
    }
};

Ref<Curve> make_flat_curve() {
    Ref<Curve> curve = memnew(Curve);
    curve->add_point(Vector2(0.0, 1.0));
    curve->add_point(Vector2(1.0, 1.0));
    return curve;
}

Ref<VehicleEngineData> make_engine_data() {
    Ref<VehicleEngineData> data = memnew(VehicleEngineData);
    data->set_torque_curve(make_flat_curve());
    data->set_idle_rpm(real_t{1000.0});
    data->set_redline_rpm(real_t{4000.0});
    data->set_inertia(real_t{2.0});
    data->set_max_torque(real_t{100.0});
    data->set_engine_drag(real_t{0.5});
    data->set_engine_braking(real_t{0.2});
    return data;
}

Ref<TurboData> make_turbo_data(real_t max_boost_bar = real_t{1.0},
                               real_t full_boost_rpm = real_t{3000.0},
                               real_t lag_seconds = real_t{0.6}) {
    Ref<TurboData> data = memnew(TurboData);
    data->set_max_boost_bar(max_boost_bar);
    data->set_full_boost_rpm(full_boost_rpm);
    data->set_lag_seconds(lag_seconds);
    return data;
}

Ref<TireData> make_tire_data(real_t radius = real_t{0.3}) {
    Ref<TireData> data = memnew(TireData);
    data->set_radius(radius);
    data->set_drag(real_t{0.0});
    data->set_forward_friction_curve(make_flat_curve());
    data->set_lateral_friction_curve(make_flat_curve());
    return data;
}

Ref<TireData> make_grip_tire(real_t exponent) {
    Ref<TireData> data = make_tire_data();
    data->set_friction_forward(real_t{1.0});
    data->set_friction_lateral(real_t{1.0});
    data->set_load_grip_loss_percent(real_t{0.0});
    data->set_force_response_low_speed_ms(real_t{1.0});
    data->set_force_response_108_kph_ms(real_t{1.0});
    data->set_combined_grip_exponent(exponent);
    return data;
}

Wheel *make_combined_grip_wheel(const Ref<TireData> &tire) {
    Wheel *wheel = memnew(Wheel);
    wheel->set_tire(tire);
    wheel->on_ground = true;
    wheel->collision_point = Vector3();
    wheel->collision_normal = Vector3(0.0, 1.0, 0.0);
    wheel->forward_vector = Vector3(0.0, 0.0, 1.0);
    wheel->right_vector = Vector3(1.0, 0.0, 0.0);
    wheel->set_normal_force(real_t{10.0});
    wheel->tire_force = Vector3();
    return wheel;
}

SkidContactSample make_skid_sample(real_t longitudinal_force,
                                   real_t longitudinal_slip,
                                   real_t lateral_force = real_t{0.0},
                                   real_t lateral_slip = real_t{0.0}) {
    SkidContactSample sample;
    sample.contact_normal = Vector3(0.0, 1.0, 0.0);
    sample.tire_direction = Vector3(0.0, 0.0, 1.0);
    sample.longitudinal_force = longitudinal_force;
    sample.longitudinal_slip_velocity = longitudinal_slip;
    sample.lateral_force = lateral_force;
    sample.lateral_slip_velocity = lateral_slip;
    sample.normal_load = real_t{1000.0};
    return sample;
}

Ref<DifferentialData> make_differential_data(
        DifferentialData::Mode mode,
        real_t preload = real_t{0.0},
        real_t power_lock = real_t{0.0},
        real_t coast_lock = real_t{0.0},
        real_t slip_gain = real_t{0.0},
        real_t max_lock = real_t{100.0}) {
    Ref<DifferentialData> data = memnew(DifferentialData);
    data->set_mode(mode);
    data->set_preload_torque(preload);
    data->set_acceleration_lock_percent(power_lock * real_t{200.0});
    data->set_engine_braking_lock_percent(coast_lock * real_t{200.0});
    data->set_speed_lock_torque_per_100_rpm(slip_gain * rpm_to_omega(real_t{100.0}));
    data->set_max_lock_torque(max_lock);
    return data;
}

Axle *make_axle(real_t drive_share, real_t radius = real_t{0.3},
                const Ref<DifferentialData> &differential_data =
                        Ref<DifferentialData>()) {
    Axle *axle = memnew(Axle);
    axle->set_drive_share(drive_share);
    if (drive_share > real_t{0.0}) {
        axle->set_differential_data(differential_data.is_valid()
                ? differential_data
                : make_differential_data(DifferentialData::OPEN));
    }
    axle->set_tire_data(make_tire_data(radius));
    axle->add_child(memnew(Wheel));
    axle->add_child(memnew(Wheel));
    axle->_ready();
    return axle;
}

Axle *make_unready_axle(real_t drive_share) {
    Axle *axle = memnew(Axle);
    axle->set_drive_share(drive_share);
    if (drive_share > real_t{0.0})
        axle->set_differential_data(make_differential_data(DifferentialData::OPEN));
    axle->set_tire_data(make_tire_data());
    axle->add_child(memnew(Wheel));
    axle->add_child(memnew(Wheel));
    return axle;
}

void set_wheel_angular_velocity(Wheel *wheel, real_t angular_velocity,
                                real_t dt = real_t{0.1}) {
    // make_tire_data(0.3) gives Wheel's rotational body an inertia of 0.9.
    // Use only public Wheel operations so the fixture remains independent of
    // the private body representation.
    constexpr real_t wheel_inertia = real_t{0.9};
    wheel->add_drive_torque(angular_velocity * wheel_inertia / dt);
    wheel->integrate_rotation(dt);
}

Ref<GearboxData> make_gearbox_data(bool automatic = false) {
    Ref<GearboxData> data = memnew(GearboxData);
    PackedFloat64Array ratios;
    ratios.push_back(2.0);
    ratios.push_back(1.0);
    data->set_gear_ratios(ratios);
    data->set_final_drive(real_t{3.0});
    data->set_reverse_ratio(real_t{-2.0});
    data->set_clutch_max_torque(real_t{100.0});
    data->set_shift_time(real_t{0.1});
    data->set_upshift_rpm(real_t{0.8});
    data->set_downshift_rpm(real_t{0.25});
    data->set_auto_mode(automatic);
    data->set_driveshaft_drag(real_t{0.0});
    return data;
}

Ref<VehicleConfig> make_valid_config() {
    Ref<VehicleConfig> config = memnew(VehicleConfig);
    config->set_engine_data(make_engine_data());
    config->set_gearbox_data(make_gearbox_data());
    config->set_suspension_data(memnew(SuspensionData));
    config->set_aero_data(memnew(VehicleAerodynamicsData));
    return config;
}

void test_rotational_body(TestState &state) {
    RotationalBody body;
    body.set_inertia(real_t{2.0});
    body.set_drag(real_t{0.5});
    body.set_angular_velocity(real_t{3.0});
    body.add_torque(real_t{4.0});

    const real_t predicted = body.predict_angular_velocity(real_t{0.25});
    state.expect(near(predicted, real_t{3.3125}),
                 "RotationalBody drag-aware prediction");
    body.integrate(real_t{0.25});
    state.expect(near(body.get_angular_velocity(), predicted),
                 "RotationalBody integration matches prediction and clears torque");
    state.expect(near(body.get_pending_torque(), real_t{0.0}),
                 "RotationalBody integration clears pending torque");
}

void test_rotational_network(TestState &state) {
    constexpr real_t dt = real_t{0.1};
    constexpr real_t infinity = std::numeric_limits<real_t>::infinity();
    constexpr real_t nan = std::numeric_limits<real_t>::quiet_NaN();
    using AxleArray = std::array<DrivenAxle, RotationalNetwork::MAX_AXLES>;

    RotationalBody engine;
    std::array<RotationalBody, 2 * RotationalNetwork::MAX_AXLES> wheels{};
    AxleArray axles{};
    const auto reset_bodies = [&](real_t engine_speed, real_t wheel_speed) {
        engine.clear_torque();
        engine.set_angular_velocity(engine_speed);
        for (RotationalBody &wheel : wheels) {
            wheel.clear_torque();
            wheel.set_angular_velocity(wheel_speed);
        }
    };
    const auto integrate_bodies = [&]() {
        engine.integrate(dt);
        for (RotationalBody &wheel : wheels)
            wheel.integrate(dt);
    };
    const auto axle_torque = [&](std::size_t axle) {
        return wheels[2 * axle].get_pending_torque() +
                wheels[2 * axle + 1].get_pending_torque();
    };
    for (std::size_t i = 0; i < axles.size(); ++i) {
        axles[i].left = &wheels[2 * i];
        axles[i].right = &wheels[2 * i + 1];
        axles[i].share = static_cast<real_t>(i + 1);
    }

    // Setup boundaries.
    RotationalNetwork network;
    for (std::size_t count = 1; count <= RotationalNetwork::MAX_AXLES; ++count)
        state.expect(network.configure(engine, axles, count) &&
                             network.get_axle_count() == count,
                     "RotationalNetwork configures one through eight axles");
    const auto expect_rejected = [&](const char *label, std::size_t count,
                                     const DrivenAxle &first) {
        AxleArray candidate = axles;
        candidate[0] = first;
        state.expect(!network.configure(engine, candidate, count) &&
                             network.get_axle_count() == RotationalNetwork::MAX_AXLES,
                     label);
    };
    expect_rejected("RotationalNetwork rejects zero axles", 0, axles[0]);
    expect_rejected("RotationalNetwork rejects nine axles",
                    RotationalNetwork::MAX_AXLES + 1, axles[0]);
    DrivenAxle bad = axles[0];
    bad.left = nullptr;
    expect_rejected("RotationalNetwork rejects null wheel", 8, bad);
    bad = axles[0];
    bad.right = bad.left;
    expect_rejected("RotationalNetwork rejects duplicate wheel", 8, bad);
    for (const real_t share : {real_t{0.0}, real_t{-1.0}, nan, infinity}) {
        bad = axles[0];
        bad.share = share;
        expect_rejected("RotationalNetwork rejects unusable drive share", 8, bad);
    }

    // Shares are normalized weights. This also proves the rejected calls above
    // left the eight-axle program intact.
    reset_bodies(real_t{50.0}, real_t{0.0});
    network.solve(dt, real_t{3.0}, real_t{12.0});
    bool shares_match = true;
    for (std::size_t i = 0; i < axles.size(); ++i)
        shares_match = shares_match &&
                near(axle_torque(i), real_t{36.0} * static_cast<real_t>(i + 1) / real_t{36.0},
                     real_t{1e-3});
    state.expect(shares_match && near(engine.get_pending_torque(), real_t{-12.0}),
                 "RotationalNetwork distributes multiplied torque by share across eight axles");

    axles[0].share = real_t{4.0};
    axles[1].share = real_t{6.0};
    state.expect(network.configure(engine, axles, 2), "RotationalNetwork configures 40/60 split");
    reset_bodies(real_t{50.0}, real_t{0.0});
    network.solve(dt, real_t{1.0}, real_t{10.0});
    state.expect(near(axle_torque(0), real_t{4.0}) && near(axle_torque(1), real_t{6.0}),
                 "RotationalNetwork normalizes 40/60 torque shares");
    wheels[0].set_angular_velocity(real_t{1.0});
    wheels[1].set_angular_velocity(real_t{3.0});
    wheels[2].set_angular_velocity(real_t{5.0});
    wheels[3].set_angular_velocity(real_t{7.0});
    state.expect(near(network.get_shaft_speed(), real_t{0.4 * 2.0 + 0.6 * 6.0}),
                 "RotationalNetwork shaft speed is the share-weighted wheel mean");

    // Clutch: lock when capacity allows, saturate when it does not.
    const auto expect_locked = [&](const char *label, real_t ratio, real_t engine_speed) {
        reset_bodies(engine_speed, real_t{0.0});
        network.solve(dt, ratio, real_t{10000.0});
        const ClutchTelemetry clutch = network.get_clutch_telemetry();
        integrate_bodies();
        state.expect(clutch.present && !clutch.slipping && near(clutch.slip, real_t{0.0}) &&
                             clutch.transmitted_torque * engine_speed > real_t{0.0} &&
                             near(clutch.requested_engine_torque, clutch.transmitted_torque) &&
                             near(clutch.output_torque, ratio * clutch.transmitted_torque,
                                  real_t{1e-3}) &&
                             near(engine.get_angular_velocity(),
                                  ratio * network.get_shaft_speed(), real_t{1e-3}),
                     label);
        network.solve(dt, ratio, real_t{10000.0});
        state.expect(!network.get_clutch_telemetry().slipping &&
                             near(network.get_clutch_telemetry().transmitted_torque,
                                  real_t{0.0}, real_t{1e-2}),
                     "RotationalNetwork synchronized clutch holds without torque");
    };
    expect_locked("RotationalNetwork launch reaches forward ratio", real_t{2.0}, real_t{10.0});
    expect_locked("RotationalNetwork launch reaches reverse ratio", real_t{-2.0}, real_t{10.0});

    reset_bodies(real_t{10.0}, real_t{0.0});
    network.solve(dt, real_t{2.0}, real_t{1.0});
    const ClutchTelemetry capped = network.get_clutch_telemetry();
    integrate_bodies();
    state.expect(near(capped.transmitted_torque, real_t{1.0}) && capped.slipping &&
                         capped.requested_engine_torque > real_t{1.0} &&
                         near(capped.slip, engine.get_angular_velocity() -
                                                 real_t{2.0} * network.get_shaft_speed()),
                 "RotationalNetwork limits the clutch to capacity and reports remaining slip");

    reset_bodies(real_t{6.0}, real_t{0.0});
    engine.add_torque(real_t{7.0});
    network.solve(dt, real_t{0.0}, real_t{100.0});
    const ClutchTelemetry neutral = network.get_clutch_telemetry();
    state.expect(!neutral.present && !neutral.slipping &&
                         near(neutral.requested_engine_torque, real_t{0.0}) &&
                         near(neutral.transmitted_torque, real_t{0.0}) &&
                         near(neutral.output_torque, real_t{0.0}) &&
                         near(neutral.slip, real_t{0.0}) &&
                         near(engine.get_pending_torque(), real_t{7.0}) &&
                         near(axle_torque(0), real_t{0.0}),
                 "RotationalNetwork neutral leaves every body alone");

    reset_bodies(real_t{0.0}, real_t{10.0});
    network.solve(dt, real_t{0.0}, real_t{0.0}, real_t{0.5});
    state.expect(near(axle_torque(0), real_t{-2.0}) && near(axle_torque(1), real_t{-3.0}),
                 "RotationalNetwork shaft drag reaches the wheels by share");

    // Pending wheel loads are part of the prediction the clutch acts on.
    reset_bodies(real_t{0.0}, real_t{0.0});
    for (std::size_t i = 0; i < 4; ++i)
        wheels[i].add_torque(real_t{5.0});
    network.solve(dt, real_t{2.0}, real_t{10000.0});
    integrate_bodies();
    state.expect(near(engine.get_angular_velocity(), real_t{2.0} * network.get_shaft_speed(),
                      real_t{1e-3}) && engine.get_angular_velocity() > real_t{0.0},
                 "RotationalNetwork clutch accounts for pending wheel torque");

    // Differentials.
    const auto solve_differential = [&](const DifferentialSettings &settings,
                                        real_t left, real_t right) {
        axles[0].differential = settings;
        state.expect(network.configure(engine, axles, 1),
                     "RotationalNetwork configures differential fixture");
        reset_bodies(real_t{0.0}, real_t{0.0});
        wheels[0].set_angular_velocity(left);
        wheels[1].set_angular_velocity(right);
        network.solve(dt, real_t{0.0}, real_t{0.0});
        integrate_bodies();
        state.expect(near(wheels[0].get_angular_velocity() + wheels[1].get_angular_velocity(),
                          left + right),
                     "RotationalNetwork differential conserves axle momentum");
        return wheels[0].get_angular_velocity() - wheels[1].get_angular_velocity();
    };
    DifferentialSettings open;
    DifferentialSettings locked;
    locked.mode = DifferentialData::LOCKED;
    DifferentialSettings limited;
    limited.mode = DifferentialData::LIMITED_SLIP;
    limited.slip_sensitive_gain = real_t{0.25};
    limited.max_lock_torque = real_t{1.0};
    state.expect(near(solve_differential(open, real_t{3.0}, real_t{-1.0}), real_t{4.0}),
                 "RotationalNetwork open axle keeps relative wheel speed");
    state.expect(near(solve_differential(locked, real_t{6.0}, real_t{-2.0}), real_t{0.0}),
                 "RotationalNetwork locked axle equalizes wheel speed");
    // 1 Nm for 0.1 s on two unit inertias closes 0.2 rad/s of slip.
    state.expect(near(solve_differential(limited, real_t{4.0}, real_t{0.0}), real_t{3.8}),
                 "RotationalNetwork limited slip moves exactly its capacity");
    state.expect(near(solve_differential(limited, real_t{0.0}, real_t{4.0}), real_t{-3.8}),
                 "RotationalNetwork limited slip is symmetric");
    limited.preload_torque = real_t{1.0};
    state.expect(near(solve_differential(limited, real_t{0.05}, real_t{0.0}), real_t{0.0}),
                 "RotationalNetwork limited slip never crosses zero slip");

    limited.preload_torque = real_t{2.0};
    limited.power_lock_ratio = real_t{0.5};
    limited.coast_lock_ratio = real_t{0.1};
    limited.slip_sensitive_gain = real_t{0.0};
    limited.max_lock_torque = real_t{100.0};
    state.expect(near(limited.capacity(real_t{20.0}, real_t{5.0}, real_t{1.0}), real_t{12.0}) &&
                         near(limited.capacity(real_t{-20.0}, real_t{-5.0}, real_t{1.0}), real_t{12.0}) &&
                         near(limited.capacity(real_t{-20.0}, real_t{5.0}, real_t{1.0}), real_t{4.0}) &&
                         near(limited.capacity(real_t{20.0}, real_t{-5.0}, real_t{1.0}), real_t{4.0}) &&
                         near(limited.capacity(real_t{900.0}, real_t{5.0}, real_t{1.0}), real_t{100.0}),
                 "DifferentialSettings selects power and coast lock in both directions");
    state.expect(near(open.capacity(real_t{1.0}, real_t{1.0}, real_t{1.0}), real_t{0.0}) &&
                         !std::isfinite(locked.capacity(real_t{1.0}, real_t{1.0}, real_t{1.0})),
                 "DifferentialSettings open and locked capacities");

    // The clutch's torque reaches the differential's power lock.
    axles[0].differential = limited;
    network.configure(engine, axles, 1);
    reset_bodies(real_t{100.0}, real_t{0.0});
    wheels[0].set_angular_velocity(real_t{30.0});
    network.solve(dt, real_t{2.0}, real_t{10.0});
    state.expect(near(axle_torque(0), real_t{20.0}, real_t{1e-3}) &&
                         near(wheels[1].get_pending_torque() - wheels[0].get_pending_torque(),
                              real_t{24.0}, real_t{1e-3}),
                 "RotationalNetwork power lock follows delivered torque");

    // Invalid time steps and released wheels are inert.
    for (const real_t bad_dt : {real_t{0.0}, real_t{-1.0}, nan, infinity}) {
        reset_bodies(real_t{10.0}, real_t{0.0});
        network.solve(bad_dt, real_t{2.0}, real_t{100.0});
        state.expect(!network.get_clutch_telemetry().present &&
                             near(engine.get_pending_torque(), real_t{0.0}) &&
                             near(axle_torque(0), real_t{0.0}),
                     "RotationalNetwork ignores an invalid time step");
    }
    network.clear();
    network.solve(dt, real_t{2.0}, real_t{100.0});
    state.expect(network.get_axle_count() == 0 && near(network.get_shaft_speed(), real_t{0.0}) &&
                         near(engine.get_pending_torque(), real_t{0.0}),
                 "RotationalNetwork is inert after releasing its wheels");
}

void advance_shift(Gearbox &gearbox, real_t dt, int steps) {
    for (int i = 0; i < steps; ++i)
        gearbox.update_clutch_logic(dt, real_t{0.0}, real_t{1.0});
}

void test_gearbox(TestState &state) {
    Ref<GearboxData> speed_defaults = memnew(GearboxData);
    state.expect(near(speed_defaults->get_clutch_engage_speed(), real_t{10.0}) &&
                         near(speed_defaults->get_clutch_disengage_speed(), real_t{10.0}),
                 "GearboxData clutch phase speed defaults are ten units per second");
    speed_defaults->set_clutch_engage_speed(real_t{4.5});
    speed_defaults->set_clutch_disengage_speed(real_t{17.25});
    state.expect(near(speed_defaults->get_clutch_engage_speed(), real_t{4.5}) &&
                         near(speed_defaults->get_clutch_disengage_speed(), real_t{17.25}),
                 "GearboxData clutch phase speed setters round-trip authored values");

    VehicleEngine engine(make_engine_data());
    engine.set_angular_velocity(rpm_to_omega(real_t{2000.0}));
    Gearbox gearbox;
    gearbox.set_engine(engine);
    Ref<GearboxData> gearbox_data = make_gearbox_data(false);
    gearbox.configure(gearbox_data);

    state.expect(gearbox.get_current_gear() == 0 && near(gearbox.get_effective_ratio(), real_t{0.0}),
                 "Gearbox configuration starts neutral");
    gearbox.shift_up();
    gearbox.update_shifting_logic(real_t{0.01});
    gearbox.update_clutch_logic(real_t{0.01}, real_t{0.0}, real_t{1.0});
    state.expect(gearbox.is_shifting() && gearbox.get_clutch_engagement() < real_t{1.0},
                 "Gearbox manual shift enters disengaging phase");
    advance_shift(gearbox, real_t{0.01}, 24);
    state.expect(gearbox.get_current_gear() == 1 && !gearbox.is_shifting() &&
                     near(gearbox.get_effective_ratio(), real_t{6.0}) &&
                     near(gearbox.get_clutch_engagement(), real_t{1.0}),
                 "Gearbox manual shift completes all phases");

    gearbox.shift_up();
    gearbox.update_shifting_logic(real_t{0.01});
    advance_shift(gearbox, real_t{0.01}, 24);
    state.expect(gearbox.get_current_gear() == 2 && near(gearbox.get_effective_ratio(), real_t{3.0}),
                 "Gearbox second manual selection");

    gearbox.select_neutral();
    gearbox.update_shifting_logic(real_t{0.01});
    advance_shift(gearbox, real_t{0.01}, 24);
    state.expect(gearbox.get_current_gear() == 0 && near(gearbox.get_effective_ratio(), real_t{0.0}),
                 "Gearbox neutral selection");

    gearbox.select_reverse();
    gearbox.update_shifting_logic(real_t{0.01});
    advance_shift(gearbox, real_t{0.01}, 24);
    state.expect(gearbox.get_current_gear() == -1 && near(gearbox.get_effective_ratio(), real_t{-6.0}),
                 "Gearbox reverse selection and signed ratio");

    VehicleEngine automatic_engine(make_engine_data());
    automatic_engine.throttle = real_t{1.0};
    Gearbox automatic;
    automatic.set_engine(automatic_engine);
    automatic.configure(make_gearbox_data(true));
    automatic.update_shifting_logic(real_t{0.01});
    state.expect(automatic.is_shifting(), "Gearbox automatic neutral-to-drive selection");
    advance_shift(automatic, real_t{0.01}, 14);
    automatic.set_shaft_speed(real_t{100.0});
    for (int i = 0; i < 25; ++i)
        automatic.update_shifting_logic(real_t{0.01});
    state.expect(automatic.is_shifting(), "Gearbox automatic upshift threshold");

    // Mode changes are command-policy changes, not drivetrain resets.  An
    // active shift must finish under the new policy while the current gear is
    // retained, and a queued manual command from the old policy must be
    // discarded.
    VehicleEngine mode_engine(make_engine_data());
    mode_engine.set_angular_velocity(rpm_to_omega(real_t{2000.0}));
    Gearbox mode_probe;
    mode_probe.set_engine(mode_engine);
    mode_probe.configure(make_gearbox_data(false));
    mode_probe.shift_up();
    mode_probe.update_shifting_logic(real_t{0.01});
    state.expect(mode_probe.is_shifting() && mode_probe.get_current_gear() == 0,
                 "Gearbox manual command starts an active shift before mode switch");
    mode_probe.set_automatic(true);
    state.expect(mode_probe.is_automatic() && mode_probe.is_shifting() &&
                         mode_probe.get_current_gear() == 0,
                 "Gearbox manual-to-automatic switch preserves active shift and gear");
    for (int i = 0; mode_probe.is_shifting() && i < 100; ++i)
        mode_probe.update_clutch_logic(real_t{0.01}, real_t{0.0}, real_t{1.0});
    state.expect(mode_probe.get_current_gear() == 1 && !mode_probe.is_shifting(),
                 "Gearbox active shift completes after manual-to-automatic switch");
    mode_probe.set_automatic(false);
    mode_probe.shift_down();
    mode_probe.set_automatic(true);
    mode_probe.update_shifting_logic(real_t{0.01});
    state.expect(mode_probe.is_automatic() && !mode_probe.is_shifting() &&
                         mode_probe.get_current_gear() == 1,
                 "Gearbox mode switch clears stale queued manual input");

    VehicleEngine reverse_mode_engine(make_engine_data());
    reverse_mode_engine.throttle = real_t{1.0};
    Gearbox reverse_mode_probe;
    reverse_mode_probe.set_engine(reverse_mode_engine);
    reverse_mode_probe.configure(make_gearbox_data(true));
    reverse_mode_probe.update_shifting_logic(real_t{0.01});
    reverse_mode_probe.set_automatic(false);
    state.expect(!reverse_mode_probe.is_automatic() && reverse_mode_probe.is_shifting() &&
                         reverse_mode_probe.get_current_gear() == 0,
                 "Gearbox automatic-to-manual switch preserves active shift and gear");
    for (int i = 0; reverse_mode_probe.is_shifting() && i < 100; ++i)
        reverse_mode_probe.update_clutch_logic(real_t{0.01}, real_t{0.0}, real_t{1.0});
    state.expect(reverse_mode_probe.get_current_gear() == 1 && !reverse_mode_probe.is_shifting(),
                 "Gearbox active shift completes after automatic-to-manual switch");

    // Engage and disengage rates are independent phase controls.  Use an
    // engine RPM above the low-speed clutch safety clamp, then count the
    // fixed-step calls required by each phase and verify both shifts finish.
    auto measure_shift = [](real_t engage_speed, real_t disengage_speed) {
        VehicleEngine phase_engine(make_engine_data());
        phase_engine.set_angular_velocity(rpm_to_omega(real_t{2000.0}));
        Gearbox phase_gearbox;
        phase_gearbox.set_engine(phase_engine);
        Ref<GearboxData> phase_data = make_gearbox_data(false);
        phase_data->set_shift_time(real_t{0.1});
        phase_data->set_clutch_engage_speed(engage_speed);
        phase_data->set_clutch_disengage_speed(disengage_speed);
        phase_gearbox.configure(phase_data);
        phase_gearbox.shift_up();
        phase_gearbox.update_shifting_logic(real_t{0.01});

        int disengage_steps = 0;
        while (phase_gearbox.get_current_gear() == 0 && disengage_steps < 1000) {
            phase_gearbox.update_clutch_logic(real_t{0.01}, real_t{0.0}, real_t{1.0});
            ++disengage_steps;
        }

        int engage_steps = 0;
        bool reengaging = false;
        int total_steps = disengage_steps;
        while (phase_gearbox.is_shifting() && total_steps < 1000) {
            phase_gearbox.update_clutch_logic(real_t{0.01}, real_t{0.0}, real_t{1.0});
            ++total_steps;
            if (!reengaging && phase_gearbox.get_clutch_engagement() > real_t{0.0}) {
                reengaging = true;
                engage_steps = 1;
            } else if (reengaging) {
                ++engage_steps;
            }
        }
        return std::array<int, 3>{disengage_steps, engage_steps, total_steps};
    };

    const std::array<int, 3> slow_disengage_fast_engage =
            measure_shift(real_t{20.0}, real_t{5.0});
    const std::array<int, 3> fast_disengage_slow_engage =
            measure_shift(real_t{5.0}, real_t{20.0});
    state.expect(slow_disengage_fast_engage[0] > fast_disengage_slow_engage[0] &&
                         slow_disengage_fast_engage[1] < fast_disengage_slow_engage[1] &&
                         slow_disengage_fast_engage[2] > 0 &&
                         fast_disengage_slow_engage[2] > 0,
                 "Gearbox authored clutch rates produce distinct phase timing");
    state.expect(slow_disengage_fast_engage[0] > 0 &&
                         fast_disengage_slow_engage[0] > 0 &&
                         slow_disengage_fast_engage[2] < 1000 &&
                         fast_disengage_slow_engage[2] < 1000,
                 "Gearbox authored-rate shifts complete within bounded time");
}

void test_gearbox_commands(TestState &state) {
    VehicleEngine engine(make_engine_data());
    engine.set_angular_velocity(rpm_to_omega(real_t{2000.0}));
    const auto settle = [](Gearbox &gearbox) {
        for (int i = 0; gearbox.is_shifting() && i < 200; ++i)
            gearbox.update_clutch_logic(real_t{0.01}, real_t{0.0}, real_t{1.0});
    };
    const auto manual_gearbox = [&]() {
        Gearbox gearbox;
        gearbox.set_engine(engine);
        gearbox.configure(make_gearbox_data(false));
        return gearbox;
    };
    // The fixture's ratios are 6 and 3 with a 4000 rpm redline.
    const real_t fast_shaft = rpm_to_omega(real_t{1200.0}); // 7200 rpm in 1st, 3600 in 2nd
    const real_t slow_shaft = rpm_to_omega(real_t{300.0});  // 1800 rpm in 1st

    Gearbox repeated = manual_gearbox();
    repeated.select_drive();
    settle(repeated);
    for (int i = 0; i < 60; ++i) {
        repeated.select_neutral();
        repeated.update_clutch_logic(real_t{0.01}, real_t{0.0}, real_t{1.0});
    }
    state.expect(repeated.get_current_gear() == 0 && !repeated.is_shifting(),
                 "Gearbox repeated neutral command still completes its shift");

    Gearbox drive = manual_gearbox();
    drive.set_shaft_speed(fast_shaft);
    drive.select_drive();
    settle(drive);
    state.expect(drive.get_current_gear() == 2,
                 "Gearbox drive selection matches the gear to road speed");
    drive.select_drive();
    state.expect(!drive.is_shifting() && drive.get_current_gear() == 2,
                 "Gearbox drive selection keeps an engaged forward gear");

    drive.shift_down();
    drive.update_shifting_logic(real_t{0.01});
    state.expect(!drive.is_shifting(), "Gearbox refuses a downshift past the redline");
    drive.set_shaft_speed(slow_shaft);
    drive.update_shifting_logic(real_t{0.01});
    state.expect(!drive.is_shifting(), "Gearbox discards the refused downshift");
    drive.shift_down();
    drive.update_shifting_logic(real_t{0.01});
    settle(drive);
    state.expect(drive.get_current_gear() == 1, "Gearbox allows a safe downshift");

    // Changing the target while re-engaging must not snap the clutch closed.
    Gearbox redirected = manual_gearbox();
    redirected.select_drive();
    while (redirected.get_current_gear() == 0 || redirected.get_clutch_engagement() < real_t{0.05})
        redirected.update_clutch_logic(real_t{0.01}, real_t{0.0}, real_t{1.0});
    real_t engagement = redirected.get_clutch_engagement();
    redirected.select_neutral();
    bool only_opens = true;
    for (int i = 0; redirected.get_current_gear() != 0 && i < 200; ++i) {
        redirected.update_clutch_logic(real_t{0.01}, real_t{0.0}, real_t{1.0});
        only_opens = only_opens &&
                redirected.get_clutch_engagement() <= engagement + kEpsilon;
        engagement = redirected.get_clutch_engagement();
    }
    state.expect(only_opens && redirected.get_current_gear() == 0,
                 "Gearbox redirected shift opens the clutch from where it is");

    Ref<VehicleConfig> config = make_valid_config();
    config->get_gearbox_data()->set_auto_mode(true);
    Axle *axle = make_axle(real_t{1.0});
    VehicleDrivetrain drivetrain;
    String error;
    state.expect(drivetrain.setup(config, {axle}, error),
                 "VehicleDrivetrain automatic fixture sets up");
    drivetrain.handle_auto_gearbox(real_t{0.0}, real_t{1.0}, real_t{0.0});
    for (int i = 0; i < 200; ++i)
        drivetrain.update_clutch_logic(real_t{0.01}, real_t{0.0}, real_t{1.0});
    state.expect(drivetrain.get_current_gear() == -1,
                 "VehicleDrivetrain automatic engages reverse from its initial neutral");
    memdelete(axle);
}

void test_turbo(TestState &state) {
    // TurboData intentionally exposes exactly three authoring values.
    Ref<TurboData> defaults = memnew(TurboData);
    state.expect(near(defaults->get_max_boost_bar(), real_t{1.0}) &&
                         near(defaults->get_full_boost_rpm(), real_t{3000.0}) &&
                         near(defaults->get_lag_seconds(), real_t{0.6}),
                 "TurboData has three stable property defaults");

    defaults->set_max_boost_bar(real_t{2.0});
    defaults->set_full_boost_rpm(real_t{3500.0});
    defaults->set_lag_seconds(real_t{0.75});
    state.expect(near(defaults->get_max_boost_bar(), real_t{2.0}) &&
                         near(defaults->get_full_boost_rpm(), real_t{3500.0}) &&
                         near(defaults->get_lag_seconds(), real_t{0.75}),
                 "TurboData setters round-trip authored values");

    Ref<TurboData> configuration = make_turbo_data(real_t{2.0}, real_t{3000.0},
                                                    real_t{0.6});
    Turbo zero_rpm;
    Turbo full_rpm;
    zero_rpm.configure(configuration);
    full_rpm.configure(configuration);
    zero_rpm.update(real_t{0.1}, real_t{0.0}, real_t{1.0}, real_t{1.0});
    full_rpm.update(real_t{0.1}, real_t{3000.0}, real_t{1.0}, real_t{1.0});
    state.expect(full_rpm.get_shaft_energy() > zero_rpm.get_shaft_energy() +
                         real_t{0.05} &&
                         full_rpm.get_boost() > zero_rpm.get_boost(),
                 "Turbo spool responds to engine RPM load");

    Turbo low_load;
    Turbo high_load;
    low_load.configure(configuration);
    high_load.configure(configuration);
    for (int i = 0; i < 5; ++i) {
        low_load.update(real_t{0.1}, real_t{1500.0}, real_t{1.0}, real_t{0.2});
        high_load.update(real_t{0.1}, real_t{1500.0}, real_t{1.0}, real_t{1.0});
    }
    state.expect(high_load.get_shaft_energy() > low_load.get_shaft_energy() +
                         real_t{0.05},
                 "Turbo spool below full-boost RPM responds to normalized engine load");

    Turbo authored_full_boost;
    authored_full_boost.configure(configuration);
    for (int i = 0; i < 400; ++i)
        authored_full_boost.update(real_t{0.02}, real_t{3000.0},
                                   real_t{1.0}, real_t{0.2});
    state.expect(near(authored_full_boost.get_shaft_energy(), real_t{1.0},
                      real_t{1e-4}) &&
                         near(authored_full_boost.get_boost(),
                              configuration->get_max_boost_bar(), real_t{1e-4}),
                 "Turbo reaches configured maximum at full-boost RPM");

    Turbo bounded;
    bounded.configure(configuration);
    for (int i = 0; i < 400; ++i)
        bounded.update(real_t{0.1}, real_t{3000.0}, real_t{1.0}, real_t{1.0});
    state.expect(bounded.get_shaft_energy() >= real_t{0.0} &&
                         bounded.get_shaft_energy() <= real_t{1.0} &&
                         bounded.get_boost() >= real_t{0.0} &&
                         bounded.get_boost() <= configuration->get_max_boost_bar(),
                 "Turbo shaft and boost remain bounded under full load");
    state.expect(near(bounded.get_air_charge_ratio(),
                      real_t{1.0} + real_t{0.85} * bounded.get_boost(),
                      real_t{1e-5}),
                 "Turbo air-charge ratio follows bounded boost");

    Turbo venting;
    venting.configure(configuration);
    for (int i = 0; i < 200; ++i)
        venting.update(real_t{0.02}, real_t{3000.0}, real_t{1.0}, real_t{1.0});
    const real_t shaft_before_lift = venting.get_shaft_energy();
    const real_t boost_before_lift = venting.get_boost();
    venting.update(real_t{0.1}, real_t{3000.0}, real_t{0.0}, real_t{1.0});
    const real_t shaft_after_lift = venting.get_shaft_energy();
    const real_t boost_after_lift = venting.get_boost();
    const real_t shaft_drop = (shaft_before_lift - shaft_after_lift) /
                              shaft_before_lift;
    const real_t boost_drop = (boost_before_lift - boost_after_lift) /
                              boost_before_lift;
    state.expect(boost_before_lift > real_t{0.5} && shaft_before_lift > real_t{0.5} &&
                         boost_after_lift < boost_before_lift * real_t{0.3} &&
                         shaft_after_lift > shaft_before_lift * real_t{0.7} &&
                         boost_drop > shaft_drop + real_t{0.5},
                 "Turbo boost vents much faster than retained shaft energy on lift");

    Turbo fresh;
    fresh.configure(configuration);
    const real_t fresh_boost = fresh.update(real_t{0.01}, real_t{3000.0},
                                            real_t{1.0}, real_t{1.0});
    const real_t retained_boost = venting.update(real_t{0.01}, real_t{3000.0},
                                                 real_t{1.0}, real_t{1.0});
    state.expect(venting.get_shaft_energy() > fresh.get_shaft_energy() &&
                         retained_boost > fresh_boost + real_t{0.05},
                 "Turbo retained shaft improves immediate reapplication");

    const auto simulate = [&](real_t dt, int steps) {
        Turbo candidate;
        candidate.configure(configuration);
        for (int i = 0; i < steps; ++i)
            candidate.update(dt, real_t{3000.0}, real_t{1.0}, real_t{1.0});
        return std::pair<real_t, real_t>(candidate.get_shaft_energy(),
                                         candidate.get_boost());
    };
    const auto fine_step = simulate(real_t{0.01}, 100);
    const auto common_step = simulate(real_t{0.02}, 50);
    state.expect(std::abs(fine_step.first - common_step.first) < real_t{0.01} &&
                         std::abs(fine_step.second - common_step.second) < real_t{0.03},
                 "Turbo response is timestep-consistent at 10 ms and 20 ms");

    Turbo engine_turbo;
    engine_turbo.configure(make_turbo_data(real_t{1.0}, real_t{3000.0}, real_t{0.6}));
    VehicleEngine boosted_engine(make_engine_data());
    boosted_engine.set_turbo(&engine_turbo);
    boosted_engine.set_angular_velocity(rpm_to_omega(real_t{3000.0}));
    boosted_engine.throttle = real_t{1.0};
    for (int i = 0; i < 100; ++i) {
        boosted_engine.clear_torque();
        boosted_engine.accumulate_torque(real_t{0.02});
    }
    const real_t expected_boosted_torque = real_t{100.0} *
                                            engine_turbo.get_air_charge_ratio();
    state.expect(engine_turbo.get_boost() > real_t{0.0} &&
                         near(boosted_engine.get_torque(), expected_boosted_torque,
                              real_t{1e-4}) &&
                         boosted_engine.get_torque() > real_t{100.0},
                 "VehicleEngine integrates turbo air charge into boosted torque");

    VehicleEngine naturally_aspirated(make_engine_data());
    naturally_aspirated.set_angular_velocity(rpm_to_omega(real_t{3000.0}));
    naturally_aspirated.throttle = real_t{1.0};
    naturally_aspirated.accumulate_torque(real_t{0.02});
    state.expect(near(naturally_aspirated.get_turbo_boost(), real_t{0.0}) &&
                         near(naturally_aspirated.get_torque(), real_t{100.0}) &&
                         near(naturally_aspirated.get_pending_torque(), real_t{100.0}),
                 "VehicleEngine naturally aspirated path remains baseline");
}

void test_engine_reaction(TestState &state) {
    constexpr real_t dt = real_t{1.0} / real_t{120.0};
    Ref<VehicleEngineData> engine_data = make_engine_data();
    VehicleEngine engine(engine_data);
    engine.accumulate_torque(dt);
    const real_t idle_generated = engine_data->get_engine_drag() * rpm_to_omega(engine_data->get_idle_rpm());
    state.expect(near(engine.get_generated_torque(), idle_generated) && idle_generated > real_t{0.0},
            "Idle vibration uses generated torque that balances rotational drag");
    state.expect(near(engine.get_self_torque(), real_t{0.0}) && near(engine.get_torque(), real_t{0.0}),
            "Idle generated torque is separate from net and throttle drive torque");
    engine.integrate(dt);
    engine.set_angular_velocity(rpm_to_omega(real_t{500.0}));
    engine.accumulate_torque(dt);
    state.expect(engine.get_generated_torque() > idle_generated && engine.get_self_torque() > real_t{0.0},
            "Idle recovery controller increases generated and reaction torque");
    engine.integrate(dt);
    engine.set_angular_velocity(rpm_to_omega(real_t{2000.0}));
    engine.throttle = real_t{1.0};
    engine.accumulate_torque(dt);
    const real_t full_load_self = engine.get_self_torque();
    state.expect(near(engine.get_generated_torque(), real_t{100.0}),
            "Generated vibration source follows actual engine drive torque");
    engine.add_torque(-full_load_self);
    state.expect(near(engine.get_effective_torque(), real_t{0.0}) &&
            near(engine.get_self_torque(), full_load_self),
            "Clutch balancing steady load does not erase cached engine-block reaction");
    engine.integrate(dt);
    engine.throttle = real_t{0.0};
    engine.accumulate_torque(dt);
    state.expect(near(engine.get_generated_torque(), real_t{0.0}) && engine.get_self_torque() < real_t{0.0},
            "Closed-throttle engine braking reverses reaction without combustion vibration");
    engine.integrate(dt);
    engine.set_angular_velocity(rpm_to_omega(engine_data->get_redline_rpm()));
    engine.throttle = real_t{1.0};
    engine.accumulate_torque(dt);
    state.expect(near(engine.get_generated_torque(), real_t{0.0}),
            "Limiter cuts generated torque used for vibration");

    Ref<EngineReactionData> data = memnew(EngineReactionData);
    data->set_reaction_strength(real_t{0.5});
    data->set_vibration_strength(real_t{0.25});
    // Isolate the original torque/fade tests from the extra idle boost below.
    data->set_idle_vibration_multiplier(real_t{1.0});
    data->set_idle_vibration_frequency(real_t{5.0});
    data->set_redline_vibration_frequency(real_t{20.0});
    data->set_maximum_torque(real_t{1000.0});
    VehicleEngineReaction reaction;
    reaction.configure(data);
    const auto idle = reaction.update(idle_generated, real_t{0.0}, real_t{1000.0},
            real_t{1000.0}, real_t{4000.0}, dt, dt);
    state.expect(near(idle.vibration_amplitude, idle_generated * real_t{0.25}) && idle.vibration_torque > real_t{0.0},
            "Stable idle still creates torque-proportional vibration");
    reaction.reset();
    const auto restarted_idle = reaction.update(idle_generated, real_t{0.0}, real_t{1000.0},
            real_t{1000.0}, real_t{4000.0}, dt, dt);
    state.expect(near(restarted_idle.vibration_torque, idle.vibration_torque),
            "Restart resets vibration phase deterministically");

    Ref<EngineReactionData> idle_boost_data = memnew(EngineReactionData);
    idle_boost_data->set_vibration_strength(real_t{0.25});
    VehicleEngineReaction idle_boost;
    auto boosted_at = [&](real_t rpm, real_t speed = real_t{0.0}) {
        idle_boost.configure(idle_boost_data);
        return idle_boost.update(real_t{100.0}, real_t{40.0}, rpm,
                real_t{850.0}, real_t{4000.0}, dt, dt, speed);
    };
    for (real_t rpm : {real_t{800.0}, real_t{850.0}, real_t{950.0}, real_t{1000.0}}) {
        const auto boosted = boosted_at(rpm);
        state.expect(near(boosted.vibration_amplitude, real_t{37.5}) && near(boosted.reaction_torque, real_t{-10.0}),
                "Idle and recovery up through 1000 RPM receive 1.5x vibration without changing reaction");
    }
    state.expect(near(boosted_at(real_t{1001.0}).vibration_amplitude, real_t{25.0}),
            "Vibration returns to normal strength above the idle RPM threshold");
    state.expect(near(boosted_at(real_t{950.0}, real_t{30.0}).total_torque(), real_t{0.0}),
            "Idle vibration boost still obeys travel speed fading");
    idle_boost_data->set_idle_vibration_max_rpm(real_t{1200.0});
    idle_boost_data->set_idle_vibration_multiplier(real_t{2.0});
    state.expect(near(boosted_at(real_t{1100.0}).vibration_amplitude, real_t{50.0}),
            "Exported idle threshold and multiplier tune the boost range and strength");
    idle_boost_data->set_maximum_torque(real_t{20.0});
    state.expect(near(boosted_at(real_t{1100.0}).vibration_amplitude, real_t{10.0}),
            "Idle vibration multiplier cannot exceed symmetric torque cap headroom");

    auto at_speed = [&](real_t speed) {
        reaction.configure(data);
        return reaction.update(real_t{100.0}, real_t{40.0}, real_t{2000.0},
                real_t{1000.0}, real_t{4000.0}, dt, dt, speed);
    };
    const auto parked = at_speed(real_t{0.0});
    const auto crawling = at_speed(real_t{5.0});
    const auto midway = at_speed(real_t{17.5});
    const auto reverse_midway = at_speed(real_t{-17.5});
    const auto travelling = at_speed(real_t{30.0});
    const auto fast_reverse = at_speed(real_t{-100.0});
    state.expect(near(parked.speed_factor, real_t{1.0}) && near(crawling.total_torque(), parked.total_torque()),
            "Parked and crawling vehicles retain full engine effect");
    state.expect(near(midway.speed_factor, real_t{0.5}) &&
            near(midway.reaction_torque, parked.reaction_torque * real_t{0.5}) &&
            near(midway.vibration_amplitude, parked.vibration_amplitude * real_t{0.5}) &&
            near(midway.vibration_torque, parked.vibration_torque * real_t{0.5}),
            "Speed fade reduces both steady reaction and vibration smoothly");
    state.expect(near(midway.total_torque(), reverse_midway.total_torque()) &&
            near(fast_reverse.total_torque(), real_t{0.0}),
            "Speed fade protects forward and reverse travel equally");
    state.expect(near(travelling.speed_factor, real_t{0.0}) && near(travelling.total_torque(), real_t{0.0}) &&
            near(travelling.vibration_amplitude, real_t{0.0}),
            "No engine chassis torque remains at or above the fade end speed");
    state.expect(near(midway.vibration_frequency, parked.vibration_frequency),
            "Travel fade changes strength without lowering RPM-driven oscillator frequency");
    real_t previous_factor = real_t{1.0};
    for (int speed = 0; speed <= 40; ++speed) {
        const auto sample = at_speed(static_cast<real_t>(speed));
        state.expect(sample.speed_factor <= previous_factor && sample.speed_factor >= real_t{0.0},
                "Engine speed fade is bounded and monotonically decreasing");
        previous_factor = sample.speed_factor;
    }
    VehicleEngineReaction continuous;
    reaction.configure(data);
    continuous.configure(data);
    reaction.update(real_t{100.0}, real_t{40.0}, real_t{2000.0},
            real_t{1000.0}, real_t{4000.0}, dt, dt, real_t{100.0});
    continuous.update(real_t{100.0}, real_t{40.0}, real_t{2000.0},
            real_t{1000.0}, real_t{4000.0}, dt, dt);
    const auto resumed = reaction.update(real_t{100.0}, real_t{40.0}, real_t{2000.0},
            real_t{1000.0}, real_t{4000.0}, dt, dt);
    const auto uninterrupted = continuous.update(real_t{100.0}, real_t{40.0}, real_t{2000.0},
            real_t{1000.0}, real_t{4000.0}, dt, dt);
    state.expect(near(resumed.vibration_torque, uninterrupted.vibration_torque),
            "Oscillator phase remains continuous while the effect fades out at speed");
    data->set_speed_fade_start_kph(real_t{0.0});
    data->set_speed_fade_end_kph(real_t{10.0});
    const auto copied_settings = reaction.update(real_t{100.0}, real_t{40.0}, real_t{2000.0},
            real_t{1000.0}, real_t{4000.0}, dt, dt, real_t{17.5});
    state.expect(near(copied_settings.speed_factor, real_t{0.5}) && near(at_speed(real_t{17.5}).speed_factor, real_t{0.0}),
            "Speed fade settings are copied during configure and refreshed on restart");
    data->set_speed_fade_start_kph(real_t{10.0});
    data->set_speed_fade_end_kph(real_t{5.0});
    state.expect(near(at_speed(real_t{10.5}).speed_factor, real_t{0.5}) &&
            near(at_speed(real_t{11.0}).total_torque(), real_t{0.0}),
            "Invalid fade ordering still produces a finite one-kph transition");
    data->set_speed_fade_start_kph(real_t{5.0});
    data->set_speed_fade_end_kph(real_t{30.0});

    for (int count : {1, 8, 64}) {
        VehicleEngineReaction single, subdivided;
        single.configure(data);
        subdivided.configure(data);
        for (int tick = 0; tick < 120; ++tick) {
            const auto whole = single.update(real_t{100.0}, real_t{40.0}, real_t{2000.0},
                    real_t{1000.0}, real_t{4000.0}, dt, dt);
            real_t average = 0.0;
            for (int step = 0; step < count; ++step) {
                const auto part = subdivided.update(real_t{100.0}, real_t{40.0}, real_t{2000.0},
                        real_t{1000.0}, real_t{4000.0}, dt / count, dt);
                average += part.total_torque() / count;
            }
            state.expect(near(average, whole.total_torque(), real_t{2e-3}),
                    "Constant-source torque is independent of drivetrain substep count");
            state.expect(near(whole.reaction_torque, real_t{-20.0}),
                    "Engine-block reaction opposes positive engine self torque");
        }
    }

    data->set_reaction_strength(real_t{0.0});
    reaction.configure(data);
    real_t vibration_sum = 0.0;
    for (int tick = 0; tick < 120; ++tick)
        vibration_sum += reaction.update(real_t{100.0}, real_t{40.0}, real_t{1000.0},
                real_t{1000.0}, real_t{4000.0}, dt, dt).vibration_torque * dt;
    state.expect(near(vibration_sum, real_t{0.0}, real_t{1e-4}),
            "Vibration has zero angular impulse over complete cycles");

    // Descending RPM can pause an already-moving oscillator at nonzero phase.
    data->set_idle_vibration_frequency(real_t{0.0});
    reaction.configure(data);
    reaction.update(real_t{100.0}, real_t{0.0}, real_t{4000.0},
            real_t{1000.0}, real_t{4000.0}, dt, dt);
    const auto paused = reaction.update(real_t{100.0}, real_t{0.0}, real_t{1000.0},
            real_t{1000.0}, real_t{4000.0}, dt, dt);
    state.expect(near(paused.vibration_torque, real_t{0.0}) && near(paused.vibration_amplitude, real_t{0.0}),
            "Zero frequency suppresses vibration rather than freezing a nonzero torque");

    data->set_reaction_strength(real_t{0.5});
    data->set_maximum_torque(real_t{25.0});
    data->set_idle_vibration_frequency(real_t{10000.0});
    reaction.configure(data);
    const auto capped = reaction.update(real_t{1000.0}, real_t{40.0}, real_t{1000.0},
            real_t{1000.0}, real_t{4000.0}, dt, dt);
    state.expect(near(capped.vibration_amplitude, real_t{5.0}) && std::abs(capped.total_torque()) <= real_t{25.0},
            "Vibration stays within symmetric headroom under the total torque cap");
    reaction.configure(data);
    const auto capped_midway = reaction.update(real_t{1000.0}, real_t{40.0}, real_t{1000.0},
            real_t{1000.0}, real_t{4000.0}, dt, dt, real_t{17.5});
    state.expect(near(capped_midway.vibration_amplitude, real_t{2.5}) &&
            near(capped_midway.total_torque(), capped.total_torque() * real_t{0.5}),
            "Speed fade also reduces saturated vibration without releasing extra cap headroom");
    state.expect(capped.vibration_frequency <= real_t{0.2} / dt,
            "Vibration is band-limited using chassis tick duration rather than drivetrain substeps");
    state.expect(near(reaction.update(real_t{100.0}, real_t{40.0}, real_t{1000.0},
            real_t{1000.0}, real_t{4000.0}, real_t{0.0}, dt).total_torque(), real_t{0.0}),
            "Invalid reaction timestep produces no torque");
    data->set_enabled(false);
    reaction.configure(data);
    state.expect(near(reaction.update(real_t{100.0}, real_t{40.0}, real_t{1000.0},
            real_t{1000.0}, real_t{4000.0}, dt, dt).total_torque(), real_t{0.0}),
            "Disabled reaction resource produces no torque");
    reaction.configure(Ref<EngineReactionData>());
    state.expect(near(reaction.update(real_t{100.0}, real_t{40.0}, real_t{1000.0},
            real_t{1000.0}, real_t{4000.0}, dt, dt).total_torque(), real_t{0.0}),
            "Missing reaction resource preserves old vehicle behavior");

    Vehicle *vehicle = memnew(Vehicle);
    vehicle->set_engine_axis(Vector3(10.0, 0.0, 0.0));
    state.expect(vehicle->get_engine_axis().is_equal_approx(Vector3(1.0, 0.0, 0.0)),
            "Engine axis is chassis-local and normalized without scaling strength");
    vehicle->set_engine_axis(Vector3(-10.0, 0.0, 0.0));
    state.expect(vehicle->get_engine_axis().is_equal_approx(Vector3(-1.0, 0.0, 0.0)),
            "Reversing axis selects opposite engine rotation");
    vehicle->set_engine_axis(Vector3(std::numeric_limits<real_t>::quiet_NaN(), 0.0, 0.0));
    state.expect(vehicle->get_engine_axis().is_finite(), "Nonfinite axis is ignored");
    vehicle->set_engine_axis(Vector3());
    state.expect(vehicle->get_engine_axis().is_zero_approx(), "Zero axis disables chassis torque");
    memdelete(vehicle);
}

void test_engine(TestState &state) {
    VehicleEngine idle_engine(make_engine_data());
    const real_t idle_omega = rpm_to_omega(idle_engine.get_idle_rpm());
    const real_t idle_dt = real_t{0.05};
    idle_engine.set_angular_velocity(idle_omega);
    idle_engine.throttle = real_t{0.0};
    idle_engine.accumulate_torque(idle_dt);
    const real_t expected_idle_feedforward = real_t{0.5} * idle_omega;
    state.expect(near(idle_engine.get_pending_torque(), expected_idle_feedforward) &&
                         near(idle_engine.get_effective_torque(), real_t{0.0}) &&
                         near(idle_engine.predict_angular_velocity(idle_dt), idle_omega),
                 "VehicleEngine idle feed-forward cancels inherited drag at target");
    idle_engine.integrate(idle_dt);
    state.expect(near(idle_engine.get_angular_velocity(), idle_omega) &&
                         near(idle_engine.get_rpm(), idle_engine.get_idle_rpm()),
                 "VehicleEngine integration holds configured idle speed");

    idle_engine.set_angular_velocity(rpm_to_omega(real_t{800.0}));
    const real_t initial_recovery_rpm = idle_engine.get_rpm();
    for (int i = 0; i < 3000; ++i) {
        idle_engine.clear_torque();
        idle_engine.throttle = real_t{0.0};
        idle_engine.accumulate_torque(real_t{0.01});
        idle_engine.integrate(real_t{0.01});
    }
    const real_t recovery_rpm = idle_engine.get_rpm();
    state.expect(recovery_rpm > real_t{990.0} &&
                         recovery_rpm > initial_recovery_rpm,
                 "VehicleEngine below-idle recovery converges without steady-state droop");

    VehicleEngine engine(make_engine_data());
    engine.set_angular_velocity(rpm_to_omega(real_t{700.0}));
    engine.throttle = real_t{0.0};
    engine.accumulate_torque(real_t{0.01});
    state.expect(engine.get_pending_torque() > real_t{0.0}, "VehicleEngine idle controller torque");

    engine.clear_torque();
    engine.set_angular_velocity(rpm_to_omega(real_t{2000.0}));
    engine.throttle = real_t{1.0};
    engine.accumulate_torque(real_t{0.01});
    state.expect(engine.get_pending_torque() > real_t{0.0} &&
                     near(engine.get_turbo_boost(), real_t{0.0}) &&
                     near(engine.get_torque(), real_t{100.0}),
                 "VehicleEngine caches effective drive torque");

    engine.clear_torque();
    engine.throttle = real_t{0.0};
    const real_t before_braking = engine.get_angular_velocity();
    engine.accumulate_torque(real_t{0.01});
    state.expect(engine.get_pending_torque() < real_t{0.0} &&
                     near(engine.get_torque(), real_t{0.0}),
                 "VehicleEngine throttle cut updates cached drive torque");
    engine.integrate(real_t{0.01});
    state.expect(engine.get_angular_velocity() < before_braking, "VehicleEngine drag/braking slows engine");

    engine.clear_torque();
    engine.set_angular_velocity(rpm_to_omega(real_t{4000.0}));
    engine.throttle = real_t{1.0};
    engine.accumulate_torque(real_t{0.01});
    state.expect(engine.get_pending_torque() <= real_t{0.0},
                 "VehicleEngine rev limiter cuts torque at redline");

    engine.clear_torque();
    engine.set_angular_velocity(rpm_to_omega(real_t{3900.0}));
    engine.accumulate_torque(real_t{0.01});
    state.expect(engine.get_pending_torque() <= real_t{0.0},
                 "VehicleEngine rev limiter remains cut inside RPM hysteresis");

    engine.clear_torque();
    engine.set_angular_velocity(rpm_to_omega(real_t{3850.0}));
    engine.accumulate_torque(real_t{0.01});
    state.expect(engine.get_pending_torque() > real_t{0.0} &&
                         near(engine.get_torque(), real_t{100.0}),
                 "VehicleEngine rev limiter resumes below RPM hysteresis");

    engine.clear_torque();
    engine.set_angular_velocity(rpm_to_omega(real_t{5000.0}));
    engine.integrate(real_t{0.001});
    state.expect(engine.get_rpm() <= real_t{4400.0} + real_t{1.0},
                 "VehicleEngine emergency RPM ceiling remains bounded");

    Turbo limiter_turbo;
    limiter_turbo.configure(make_turbo_data());
    VehicleEngine turbo_limited(make_engine_data());
    turbo_limited.set_turbo(&limiter_turbo);
    turbo_limited.set_angular_velocity(rpm_to_omega(real_t{4000.0}));
    turbo_limited.throttle = real_t{1.0};
    for (int i = 0; i < 100; ++i) {
        turbo_limited.clear_torque();
        turbo_limited.accumulate_torque(real_t{0.02});
    }
    state.expect(near(turbo_limited.get_torque(), real_t{0.0}) &&
                         turbo_limited.get_turbo_boost() > real_t{0.5},
                 "VehicleEngine limiter cut preserves open-throttle turbo boost");
}

void test_tire_combined_grip(TestState &state) {
    Ref<TireData> defaults = memnew(TireData);
    state.expect(near(defaults->get_combined_grip_exponent(), real_t{2.0}),
                 "TireData combined-grip exponent defaults to p=2");

    defaults->set_combined_grip_exponent(real_t{0.25});
    state.expect(near(defaults->get_combined_grip_exponent(), real_t{1.0}),
                 "TireData combined-grip exponent clamps finite lower bound");
    defaults->set_combined_grip_exponent(real_t{32.0});
    state.expect(near(defaults->get_combined_grip_exponent(), real_t{16.0}),
                 "TireData combined-grip exponent clamps finite upper bound");
    defaults->set_combined_grip_exponent(std::numeric_limits<real_t>::quiet_NaN());
    state.expect(near(defaults->get_combined_grip_exponent(), real_t{2.0}),
                 "TireData combined-grip exponent resets NaN to default");
    defaults->set_combined_grip_exponent(std::numeric_limits<real_t>::infinity());
    state.expect(near(defaults->get_combined_grip_exponent(), real_t{2.0}),
                 "TireData combined-grip exponent resets infinity to default");

    // Flat friction curves make both normalized force components exactly one,
    // so the established p=2 path has a retained vector magnitude of 10 N.
    // p=4 must retain more simultaneous force, and the wheel copies the
    // resource exponent at set_tire time rather than observing later edits.
    Ref<TireData> p2_tire = make_grip_tire(real_t{2.0});
    Wheel *p2_wheel = make_combined_grip_wheel(p2_tire);
    p2_wheel->solve_tire(Vector3(), Vector3(3.0, 0.0, 3.0), Vector3(),
                         real_t{0.1}, real_t{0.0}, false);
    const Vector3 p2_force = p2_wheel->tire_force;
    const real_t p2_magnitude = p2_force.length();
    state.expect(near(p2_force.x, real_t{-7.0710678}, real_t{2e-4}) &&
                     near(p2_force.z, real_t{-7.0710678}, real_t{2e-4}) &&
                     near(p2_magnitude, real_t{10.0}, real_t{2e-4}),
                 "Wheel combined-grip p=2 preserves established ellipse result");
    memdelete(p2_wheel);

    Ref<TireData> p4_tire = make_grip_tire(real_t{4.0});
    Wheel *p4_wheel = make_combined_grip_wheel(p4_tire);
    p4_tire->set_combined_grip_exponent(real_t{2.0});
    p4_wheel->solve_tire(Vector3(), Vector3(3.0, 0.0, 3.0), Vector3(),
                         real_t{0.1}, real_t{0.0}, false);
    const Vector3 p4_force = p4_wheel->tire_force;
    const real_t p4_magnitude = p4_force.length();
    const real_t expected_p4_magnitude = real_t{10.0} * std::pow(real_t{2.0}, real_t{0.25});
    state.expect(p4_magnitude > p2_magnitude + real_t{1.0} &&
                     near(p4_magnitude, expected_p4_magnitude, real_t{2e-4}) &&
                     std::abs(p4_force.x) > std::abs(p2_force.x) &&
                     std::abs(p4_force.z) > std::abs(p2_force.z),
                 "Wheel combined-grip p>2 retains more simultaneous force and copies exponent");
    memdelete(p4_wheel);

    Ref<TireData> grip_tire = make_grip_tire(real_t{2.0});
    Wheel *full_grip = make_combined_grip_wheel(grip_tire);
    Wheel *half_grip = make_combined_grip_wheel(grip_tire);
    Wheel *zero_grip = make_combined_grip_wheel(grip_tire);
    half_grip->set_grip_multiplier(real_t{0.5});
    zero_grip->set_grip_multiplier(real_t{-1.0});
    full_grip->solve_tire(Vector3(), Vector3(0.0, 0.0, 3.0), Vector3(),
                          real_t{0.1}, real_t{0.0}, false);
    half_grip->solve_tire(Vector3(), Vector3(0.0, 0.0, 3.0), Vector3(),
                          real_t{0.1}, real_t{0.0}, false);
    zero_grip->solve_tire(Vector3(), Vector3(0.0, 0.0, 3.0), Vector3(),
                          real_t{0.1}, real_t{0.0}, false);
    state.expect(near(half_grip->tire_force.length(),
                      full_grip->tire_force.length() * real_t{0.5}) &&
                         near(zero_grip->get_grip_multiplier(), real_t{0.0}) &&
                         near(zero_grip->tire_force.length(), real_t{0.0}),
                 "Wheel grip multiplier proportionally scales force and supports zero grip");
    memdelete(full_grip);
    memdelete(half_grip);
    memdelete(zero_grip);
}

void test_longitudinal_slip_curve(TestState &state) {
    Ref<TireData> tire = make_grip_tire(real_t{2.0});
    Ref<Curve> curve = memnew(Curve);
    curve->set_max_domain(real_t{2.0});
    curve->add_point(Vector2(0.0, 0.0), real_t{0.0}, real_t{2.0});
    curve->add_point(Vector2(1.0, 1.0));
    curve->add_point(Vector2(2.0, 0.8));
    tire->set_forward_friction_curve(curve);
    tire->set_lateral_friction_curve(Ref<Curve>());
    tire->set_force_response_low_speed_ms(real_t{0.0});
    tire->set_force_response_108_kph_ms(real_t{0.0});
    state.expect(near(tire->get_peak_slip_ratio(), real_t{0.15}), "Longitudinal peak defaults to 15 percent slip");

    // Equal normalized slip must produce equal force in launches, forward travel,
    // and reverse. Negative slip exercises braking as well as wheelspin.
    for (real_t speed : {real_t{0.0}, real_t{0.01}, real_t{-0.01}, real_t{10.0}, real_t{30.0}, real_t{-30.0}}) {
        Wheel *wheel = make_combined_grip_wheel(tire);
        for (real_t normalized_slip : {real_t{0.0}, real_t{0.5}, real_t{1.0}, real_t{2.0}, real_t{10.0}, real_t{-2.0}}) {
            const real_t slip_velocity = normalized_slip * real_t{0.15} * std::hypot(speed, real_t{3.0});
            wheel->get_rotational_body_for_setup()->set_angular_velocity((speed + slip_velocity) / tire->get_radius());
            wheel->tire_force = Vector3();
            wheel->solve_tire(Vector3(), Vector3(0.0, 0.0, speed), Vector3(), real_t{0.01}, real_t{0.0}, false);
            const real_t expected_force = normalized_slip == real_t{0.0} ? real_t{0.0}
                : normalized_slip == real_t{0.5} ? real_t{7.5}
                : normalized_slip == real_t{1.0} ? real_t{10.0}
                : normalized_slip < real_t{0.0} ? real_t{-8.0} : real_t{8.0};
            state.expect(near(wheel->tire_force.z, expected_force, real_t{3e-4}) &&
                             near(wheel->get_slip_ratio(), normalized_slip * real_t{0.15}),
                         "Editable slip-ratio curve preserves its peak, falloff, sign, and zero force across road speeds");
        }
        memdelete(wheel);
    }

    // Moving the authored slip scale moves the force peak and ABS target together.
    tire->set_peak_slip_ratio(real_t{0.3});
    Wheel *wheel = make_combined_grip_wheel(tire);
    wheel->get_rotational_body_for_setup()->set_angular_velocity(
        (real_t{10.0} + real_t{0.15} * std::hypot(real_t{10.0}, real_t{3.0})) / tire->get_radius());
    wheel->solve_tire(Vector3(), Vector3(0.0, 0.0, 10.0), Vector3(), real_t{0.01}, real_t{0.0}, false);
    state.expect(near(wheel->tire_force.z, real_t{7.5}), "Authored peak slip ratio rescales the editable curve");
    wheel->slip_ratio = real_t{0.2};
    wheel->_apply_abs(real_t{1.0}, real_t{10.0}, real_t{0.01});
    state.expect(!wheel->get_abs_active(), "ABS does not release below the authored peak slip ratio");
    wheel->slip_ratio = real_t{0.4};
    wheel->_apply_abs(real_t{1.0}, real_t{10.0}, real_t{0.01});
    state.expect(wheel->get_abs_active(), "ABS releases above the authored peak slip ratio");
    memdelete(wheel);
    tire->set_peak_slip_ratio(real_t{0.0});
    state.expect(near(tire->get_peak_slip_ratio(), real_t{0.01}), "Peak slip ratio cannot introduce division by zero");
    tire->set_peak_slip_ratio(std::numeric_limits<real_t>::quiet_NaN());
    state.expect(near(tire->get_peak_slip_ratio(), real_t{0.15}), "Nonfinite peak slip ratio resets to its default");
}

void test_contact_basis(TestState &state) {
    Ref<TireData> tire = make_grip_tire(real_t{2.0});
    tire->set_forward_friction_curve(Ref<Curve>());
    tire->set_lateral_friction_curve(Ref<Curve>());
    tire->set_force_response_low_speed_ms(real_t{0.0});
    tire->set_force_response_108_kph_ms(real_t{0.0});
    const Vector3 original_right(1.0, 0.0, 0.0);
    for (const Vector3 &normal : {Vector3(0.0, 1.0, 0.0),
                                  Vector3(0.3, 1.0, 0.0),
                                  Vector3(0.0, 1.0, 0.4),
                                  Vector3(0.3, 1.0, 0.4),
                                  Vector3(0.0, 0.0, 1.0),
                                  Vector3(0.0, 1e-6, 1.0)}) {
        Wheel *wheel = make_combined_grip_wheel(tire);
        wheel->collision_normal = normal;
        wheel->get_rotational_body_for_setup()->set_angular_velocity(real_t{10.0});
        wheel->solve_tire(Vector3(), Vector3(), Vector3(), real_t{0.01}, real_t{0.0}, false);
        // Observe the contact axes through pure longitudinal/lateral forces;
        // this also checks that the solver actually consumes the corrected frame.
        const Vector3 forward = wheel->tire_force.normalized();
        const Vector3 expected_right = normal.normalized().cross(forward).normalized();
        wheel->get_rotational_body_for_setup()->set_angular_velocity(real_t{0.0});
        wheel->tire_force = Vector3();
        wheel->solve_tire(Vector3(), expected_right * real_t{4.0}, Vector3(),
                         real_t{0.01}, real_t{0.0}, false);
        const Vector3 right = -wheel->tire_force.normalized();
        state.expect(near(forward.length(), real_t{1.0}) && near(right.length(), real_t{1.0}) &&
                         near(forward.dot(normal.normalized()), real_t{0.0}) &&
                         near(right.dot(normal.normalized()), real_t{0.0}) &&
                         near(forward.dot(right), real_t{0.0}) && right.dot(original_right) > real_t{0.0} &&
                         near(wheel->get_slip_ratio(), real_t{0.0}),
                     "Contact frame is orthonormal and preserves right handedness on slopes and fallback contacts");
        memdelete(wheel);
    }

    Wheel *wheel = make_combined_grip_wheel(tire);
    wheel->set_basis(Basis(-original_right, Vector3(0.0, 1.0, 0.0), Vector3(0.0, 0.0, 1.0)));
    wheel->get_rotational_body_for_setup()->set_angular_velocity(real_t{10.0});
    wheel->solve_tire(Vector3(), Vector3(), Vector3(), real_t{0.01}, real_t{0.0}, false);
    state.expect(wheel->tire_force.z < real_t{0.0}, "Contact frame preserves mirrored wheel handedness");
    for (const Vector3 &normal : {Vector3(), Vector3(std::numeric_limits<real_t>::quiet_NaN(), 1.0, 0.0)}) {
        wheel->collision_normal = normal;
        wheel->tire_force = Vector3();
        wheel->solve_tire(Vector3(), Vector3(1.0, 0.0, 3.0), Vector3(), real_t{0.01}, real_t{0.0}, false);
        state.expect(wheel->tire_force.is_finite() && wheel->tire_force == Vector3(),
                     "Invalid contact normals abort without applying tire force");
    }
    wheel->collision_normal = Vector3(0.0, 1.0, 0.0);
    wheel->set_basis(Basis(wheel->collision_normal, wheel->collision_normal, wheel->collision_normal));
    wheel->solve_tire(Vector3(), Vector3(), Vector3(), real_t{0.01}, real_t{0.0}, false);
    state.expect(wheel->tire_force == Vector3(), "Fully degenerate contact directions safely abort");
    memdelete(wheel);
}

void test_tire_transients(TestState &state) {
    for (real_t exponent : {real_t{2.0}, real_t{4.0}}) {
        Ref<TireData> tire = make_grip_tire(exponent);
        tire->set_forward_friction_curve(Ref<Curve>());
        tire->set_lateral_friction_curve(Ref<Curve>());
        tire->set_friction_forward(real_t{1.1});
        tire->set_friction_lateral(real_t{0.8});
        tire->set_load_grip_loss_percent(real_t{10.0});
        tire->set_force_response_low_speed_ms(real_t{60.0});
        tire->set_force_response_108_kph_ms(real_t{15.0});
        for (int rate : {60, 120, 240}) {
            for (int substeps : {1, 2, 8}) {
                Wheel *wheel = make_combined_grip_wheel(tire);
                const real_t dt = real_t{1.0} / static_cast<real_t>(rate * substeps);
                const real_t tau = real_t{0.045}; // 10 m/s contact forward speed.
                real_t expected_velocity = 0.0;
                real_t expected_angle = 0.0;
                struct Phase { real_t slip_velocity; real_t angle; real_t load; bool grounded; };
                const Phase phases[] = {
                    {0.0, 0.0, 10.0, true}, // straight rolling
                    {6.0, 0.0, 10.0, true}, // throttle application
                    {0.0, 0.0, 10.0, true}, // throttle release
                    {0.0, 0.2, 10.0, true}, // sudden steering
                    {0.0, -0.2, 10.0, true}, // steering reversal
                    {6.0, 0.2, 10.0, true}, // combined acceleration/cornering
                    {6.0, 0.2, 1.0, true}, // abrupt unloading
                    {6.0, 0.2, 0.0, false}, // airborne
                    {6.0, 0.2, 10.0, true}, // touchdown
                };
                for (const Phase &phase : phases) {
                    wheel->on_ground = phase.grounded;
                    wheel->set_normal_force(phase.load);
                    wheel->get_rotational_body_for_setup()->set_angular_velocity(
                        (real_t{10.0} + phase.slip_velocity) / tire->get_radius());
                    const real_t initial_velocity = expected_velocity;
                    const real_t initial_angle = expected_angle;
                    for (int step = 0; step < rate / 10 * substeps; ++step) {
                        wheel->tire_force = Vector3();
                        wheel->solve_tire(Vector3(), Vector3(std::tan(phase.angle) * real_t{12.5}, 0.0, 10.0),
                                         Vector3(), dt, real_t{0.0}, false);
                        if (!phase.grounded) {
                            state.expect(wheel->tire_force == Vector3(), "Airborne tire produces no force");
                            continue;
                        }
                        const real_t capacity = phase.load * wheel->_get_load_sensitivity_scale(phase.load);
                        const real_t utilization = std::pow(std::abs(wheel->tire_force.z) / (capacity * real_t{1.1}), exponent) +
                                                   std::pow(std::abs(wheel->tire_force.x) / (capacity * real_t{0.8}), exponent);
                        state.expect(wheel->tire_force.is_finite() && utilization <= real_t{1.00001},
                                     "Transient force always respects current load-sensitive combined grip capacity");
                    }
                    const real_t decay = std::exp(-real_t{0.1} / tau);
                    expected_velocity = phase.grounded ? phase.slip_velocity + (initial_velocity - phase.slip_velocity) * decay : real_t{0.0};
                    expected_angle = phase.grounded ? phase.angle + (initial_angle - phase.angle) * decay : real_t{0.0};
                    state.expect(near(wheel->relaxed_slip_velocity, expected_velocity) &&
                                     near(wheel->relaxed_slip_angle, expected_angle),
                                 "Slip transients and touchdown match analytical response across physics rates and substeps");
                    if (phase.grounded)
                        state.expect(near(wheel->get_slip_ratio(), phase.slip_velocity / std::hypot(real_t{10.0}, real_t{3.0})) &&
                                         near(wheel->get_slip_angle(), phase.angle * real_t{180.0} / kPi),
                                     "Slip telemetry remains instantaneous during tire relaxation");
                }
                memdelete(wheel);
            }
        }
    }

    Ref<TireData> tire = make_grip_tire(real_t{2.0});
    tire->set_forward_friction_curve(Ref<Curve>());
    tire->set_lateral_friction_curve(Ref<Curve>());
    tire->set_force_response_low_speed_ms(real_t{60.0});
    tire->set_force_response_108_kph_ms(real_t{15.0});
    Wheel *wheel = make_combined_grip_wheel(tire);
    wheel->collision_point = Vector3(1.0, 0.0, 0.0);
    // Contact forward speed is 3 m/s despite large lateral/vertical COM speed.
    wheel->solve_tire(Vector3(), Vector3(40.0, 20.0, 5.0), Vector3(0.0, 2.0, 0.0),
                     real_t{0.01}, real_t{0.0}, false);
    state.expect(near(wheel->relaxed_slip_velocity, -real_t{3.0} * -std::expm1(-real_t{0.01} / real_t{0.0555})),
                 "Relaxation speed uses contact-point longitudinal velocity including chassis rotation");
    wheel->set_grip_multiplier(real_t{0.1});
    wheel->tire_force = Vector3();
    wheel->solve_tire(Vector3(), Vector3(3.0, 0.0, 3.0), Vector3(), real_t{0.01}, real_t{1.0}, false);
    state.expect(wheel->tire_force.length() <= real_t{1.00001},
                 "Reduced surface grip limits transient tire force and brake hold together");
    wheel->integrate_rotation(real_t{0.01});
    state.expect(near(wheel->get_angular_velocity(), real_t{0.0}),
                 "Brakes keep a locked wheel stationary after tire reaction torque");
    wheel->set_grip_multiplier(real_t{0.0});
    wheel->tire_force = Vector3();
    wheel->solve_tire(Vector3(), Vector3(3.0, 0.0, 3.0), Vector3(), real_t{0.01}, real_t{1.0}, false);
    state.expect(wheel->tire_force == Vector3(), "Zero surface grip also disables braking hold force");
    wheel->set_normal_force(real_t{0.0});
    wheel->solve_tire(Vector3(), Vector3(3.0, 0.0, 3.0), Vector3(), real_t{0.01}, real_t{0.0}, false);
    state.expect(near(wheel->relaxed_slip_velocity, real_t{0.0}) &&
                     near(wheel->relaxed_slip_angle, real_t{0.0}) && wheel->tire_force == Vector3(),
                 "An unloaded grounded contact clears transient state and generates no force");
    memdelete(wheel);
}

void test_stability_control(TestState &state) {
    VehicleStabilityControl esc;
    StabilityState sample;
    sample.vehicle_mass = real_t{1200.0};
    sample.wheelbase = real_t{2.5};
    sample.trackwidth = real_t{1.6};
    sample.grounded_wheels = 4;
    sample.linear_velocity = Vector3(0.0, 0.0, 20.0);
    sample.angular_velocity = Vector3(0.0, 0.3, 0.0);
    state.expect(esc.compute_torque(sample) == Vector3(), "ESC defaults to fully disabled without a resource");
    Ref<ESCData> data = memnew(ESCData);
    esc.load_parameters(data);
    data->set_torque_smoothing_enabled(false);
    // Reference is the previous aerodynamic yaw controller, frozen here to
    // distinguish an extraction from a future controller tuning change.
    const auto old_yaw_controller = [&](const StabilityState &s) {
        const real_t speed = s.body_basis.xform_inv(s.linear_velocity).z;
        if (s.wheelbase <= real_t{0.01} || s.grounded_wheels < 2 || std::abs(speed) < real_t{3.0})
            return Vector3();
        const real_t limit = real_t{9.81} / std::max(std::abs(speed), real_t{1.0});
        const real_t desired = std::clamp(speed / s.wheelbase * std::tan(s.steer_angle), -limit, limit);
        const real_t error = s.body_basis.xform_inv(s.angular_velocity).y - desired;
        const real_t inertia = s.vehicle_mass * (s.wheelbase * s.wheelbase + s.trackwidth * s.trackwidth) / real_t{12.0};
        return s.body_basis.get_column(1) * std::clamp(-inertia * real_t{2.0} * error, real_t{-6000.0}, real_t{6000.0});
    };
    for (real_t speed : {real_t{0.0}, real_t{2.0}, real_t{3.0}, real_t{20.0}, real_t{60.0}, real_t{-20.0}}) {
        for (real_t steer : {real_t{0.0}, real_t{0.2}, real_t{-0.2}, real_t{0.6}}) {
            for (real_t yaw : {real_t{0.0}, real_t{0.3}, real_t{-0.8}, real_t{10.0}}) {
                for (int grounded : {0, 1, 2, 4}) {
                    sample.body_basis = Basis(Vector3(1.0, 0.0, 0.0), real_t{0.2});
                    sample.linear_velocity = sample.body_basis.xform(Vector3(5.0, 0.0, speed));
                    sample.angular_velocity = sample.body_basis.xform(Vector3(0.0, yaw, 0.0));
                    sample.steer_angle = steer;
                    sample.grounded_wheels = grounded;
                    const Vector3 torque = esc.compute_torque(sample);
                    state.expect(torque.distance_to(old_yaw_controller(sample)) < real_t{0.001} &&
                                     torque.length() <= real_t{6000.001},
                                 "ESC matches old controller across straight/corner/slide/reversal/high-speed/grounding states");
                    state.expect(esc.update(sample, real_t{1.0} / real_t{120.0}).is_equal_approx(old_yaw_controller(sample)),
                                 "ESC output matches original equation with smoothing disabled");
                }
            }
        }
    }
    sample.body_basis = Basis();
    sample.linear_velocity = Vector3(0.0, 0.0, 20.0);
    sample.grounded_wheels = 4;
    // Use a gentle corner below the target lateral-acceleration ceiling.
    sample.steer_angle = real_t{0.02};
    sample.angular_velocity.y = real_t{20.0} / real_t{2.5} * std::tan(sample.steer_angle);
    state.expect(esc.compute_torque(sample).length() < real_t{0.001}, "ESC leaves a matching steady corner uncorrected");
    sample.angular_velocity.y = real_t{10.0};
    data->set_maximum_corrective_torque(real_t{123.0});
    esc.load_parameters(data);
    state.expect(near(esc.compute_torque(sample).y, real_t{-123.0}), "ESC honors custom corrective torque ceiling");
    data->set_yaw_damping(real_t{0.0});
    esc.load_parameters(data);
    state.expect(esc.compute_torque(sample) == Vector3(), "Zero ESC feedback gain produces no correction");
    data->set_yaw_damping(real_t{2.0});
    data->set_minimum_speed(real_t{30.0});
    esc.load_parameters(data);
    state.expect(esc.compute_torque(sample) == Vector3(), "ESC honors custom minimum speed");
    data->set_minimum_speed(real_t{3.0});
    data->set_enabled(false);
    esc.load_parameters(data);
    state.expect(esc.compute_torque(sample) == Vector3(), "ESC enabled=false applies exactly zero correction");
    data->set_enabled(true);
    esc.load_parameters(data);
    esc.load_parameters(Ref<ESCData>());
    state.expect(esc.compute_torque(sample) == Vector3(), "Removing ESC data disables a previously enabled controller");

    Axle *front = make_axle(real_t{1.0});
    Axle *rear = make_axle(real_t{0.0});
    front->set_wheelbase(real_t{2.5});
    rear->set_wheelbase(real_t{2.5});
    front->set_trackwidth(real_t{1.5});
    rear->set_trackwidth(real_t{1.7});
    front->set_steerable(true);
    Ref<SteeringRackData> rack = memnew(SteeringRackData);
    front->set_steering_rack_data(rack);
    front->reapply_resources();
    front->solve_steering(real_t{0.4}, real_t{0.1}, real_t{0.0});
    front->get_wheels()[0]->on_ground = true;
    rear->get_wheels()[0]->on_ground = true;
    const StabilityState gathered = esc.get_state(Basis().scaled(Vector3(2.0, 2.0, 2.0)),
        sample.linear_velocity, sample.angular_velocity, sample.vehicle_mass, {front, rear});
    state.expect(gathered.grounded_wheels == 2 && near(gathered.wheelbase, real_t{2.5}) &&
                     near(gathered.trackwidth, real_t{1.6}) &&
                     near(gathered.steer_angle, front->get_steer_angle()) &&
                     near(gathered.body_basis.get_column(1).length(), real_t{1.0}) &&
                     gathered.linear_velocity == sample.linear_velocity &&
                     gathered.angular_velocity == sample.angular_velocity && near(gathered.vehicle_mass, sample.vehicle_mass),
                 "ESC state gathers axle geometry, steering and contact counts using an orthonormal chassis basis");
    memdelete(front);
    memdelete(rear);

    VehicleAerodynamics aero;
    const AerodynamicForces forces = aero.compute(Vector3(0.0, 0.0, 20.0));
    state.expect(near(forces.drag.z, real_t{-188.65}, real_t{0.001}) && near(forces.downforce, real_t{80.85}, real_t{0.001}),
                 "Aerodynamic drag and downforce retain their existing behavior after ESC extraction");
}

void test_skid_marks(TestState &state) {
    TireSkid *ordinary = memnew(TireSkid);
    ordinary->submit_sample(make_skid_sample(real_t{1000.0}, real_t{0.0}),
                            real_t{0.02});
    state.expect(ordinary->get_buffer().size() == 0,
                 "Skid force without dissipative slip produces no mark");
    memdelete(ordinary);

    TireSkid *normal_transients = memnew(TireSkid);
    normal_transients->submit_sample(
            make_skid_sample(real_t{1000.0}, real_t{1.0}), real_t{0.02});
    normal_transients->submit_sample(
            make_skid_sample(real_t{0.0}, real_t{0.0}, real_t{1000.0}, real_t{1.0}),
            real_t{0.02});
    normal_transients->submit_sample(
            make_skid_sample(real_t{700.0}, real_t{1.0}, real_t{700.0}, real_t{1.0}),
            real_t{0.02});
    state.expect(normal_transients->get_buffer().size() == 0,
                 "Skid onset rejects shift transients and ordinary turning scrub");
    memdelete(normal_transients);

    TireSkid *independent_modes = memnew(TireSkid);
    independent_modes->submit_sample(
            make_skid_sample(real_t{-1000.0}, real_t{-3.0}), real_t{0.02});
    state.expect(independent_modes->get_buffer().size() == 2,
                 "Skid braking slip independently starts a mark");
    independent_modes->stop_skid();
    SkidContactSample lateral =
            make_skid_sample(real_t{0.0}, real_t{0.0}, real_t{1000.0}, real_t{3.0});
    lateral.contact_position.z = real_t{0.2};
    independent_modes->submit_sample(lateral, real_t{0.02});
    state.expect(independent_modes->get_buffer().size() == 4 &&
                         !independent_modes->get_buffer().section_at(2).connected_to_previous,
                 "Skid lateral slip independently starts a disconnected mark");
    memdelete(independent_modes);

    TireSkid *stationary = memnew(TireSkid);
    SkidContactSample burnout = make_skid_sample(real_t{1000.0}, real_t{3.0});
    stationary->submit_sample(burnout, real_t{0.02});
    const real_t initial_patch_intensity = stationary->get_buffer().section_at(1).intensity;
    for (int i = 0; i < 20; ++i)
        stationary->submit_sample(burnout, real_t{0.02});
    state.expect(stationary->get_buffer().size() == 2 &&
                         stationary->get_buffer().section_at(1).intensity >
                                 initial_patch_intensity,
                 "Stationary burnout reuses and darkens one short patch");
    memdelete(stationary);

    TireSkid *moving = memnew(TireSkid);
    SkidContactSample moving_sample = make_skid_sample(real_t{1000.0}, real_t{3.0});
    moving->submit_sample(moving_sample, real_t{0.02});
    moving_sample.ground_velocity = Vector3(0.0, 0.0, 1.0);
    moving_sample.contact_position.z = real_t{0.05};
    moving->submit_sample(moving_sample, real_t{0.02});
    moving_sample.contact_position.z = real_t{0.10};
    moving->submit_sample(moving_sample, real_t{0.02});
    state.expect(moving->get_buffer().size() == 3 &&
                         near(moving->get_buffer().section_at(2).center.z,
                              real_t{0.10}),
                 "Moving skid appends cross-sections at 0.10 metre spacing");
    memdelete(moving);

    TireSkid *breaks = memnew(TireSkid);
    SkidContactSample active = make_skid_sample(real_t{1000.0}, real_t{3.0});
    breaks->submit_sample(active, real_t{0.02});
    breaks->stop_skid();
    active.contact_position.z = real_t{0.2};
    breaks->submit_sample(active, real_t{0.02});
    SkidContactSample released = active;
    released.longitudinal_force = real_t{0.0};
    released.longitudinal_slip_velocity = real_t{0.0};
    breaks->submit_sample(released, real_t{0.13});
    active.contact_position.z = real_t{0.4};
    breaks->submit_sample(active, real_t{0.02});
    active.contact_position.z = real_t{3.0};
    breaks->submit_sample(active, real_t{0.02});
    state.expect(breaks->get_buffer().size() == 8 &&
                         !breaks->get_buffer().section_at(2).connected_to_previous &&
                         !breaks->get_buffer().section_at(4).connected_to_previous &&
                         !breaks->get_buffer().section_at(6).connected_to_previous,
                 "Skid contact loss, release timeout, and teleport create segment breaks");
    memdelete(breaks);

    SkidMarkBuffer ring;
    for (std::size_t i = 0; i < SkidMarkBuffer::CAPACITY + 2; ++i) {
        SkidMarkSection section;
        section.center.x = static_cast<real_t>(i);
        section.connected_to_previous = true;
        ring.push(section);
    }
    state.expect(ring.size() == SkidMarkBuffer::CAPACITY &&
                         near(ring.section_at(0).center.x, real_t{2.0}) &&
                         !ring.section_at(0).connected_to_previous &&
                         near(ring.section_at(ring.size() - 1).center.x,
                              real_t{2049.0}),
                 "Skid ring deterministically replaces the oldest cross-section");

    TireSkid *rendered = memnew(TireSkid);
    rendered->_ready();
    SkidContactSample half_intensity =
            make_skid_sample(real_t{1000.0}, real_t{4.0});
    rendered->submit_sample(half_intensity, real_t{0.02});
    rendered->_process(0.0);
    rendered->_process(0.0);
    rendered->_process(0.0);
    MeshInstance3D *mesh_instance = Object::cast_to<MeshInstance3D>(
            rendered->get_node_or_null(NodePath("SkidMesh")));
    bool mesh_matches = false;
    if (mesh_instance != nullptr && mesh_instance->get_mesh().is_valid() &&
        mesh_instance->get_mesh()->get_surface_count() == 1) {
        const Array arrays = mesh_instance->get_mesh()->surface_get_arrays(0);
        const PackedVector3Array vertices = arrays[Mesh::ARRAY_VERTEX];
        const PackedColorArray colors = arrays[Mesh::ARRAY_COLOR];
        const PackedInt32Array indices = arrays[Mesh::ARRAY_INDEX];
        mesh_matches = vertices.size() == 4 && colors.size() == 4 &&
                       indices.size() == 6 &&
                       near(vertices[0].distance_to(vertices[1]), real_t{0.15}) &&
                       near(colors[0].a, real_t{0.5}, real_t{1.0 / 255.0});
        if (!mesh_matches) {
            UtilityFunctions::printerr(
                    "[drivetrain-regression] skid mesh detail: vertices=", vertices.size(),
                    " colors=", colors.size(), " indices=", indices.size(),
                    " width=", vertices.size() >= 2
                            ? vertices[0].distance_to(vertices[1])
                            : real_t{-1.0},
                    " alpha=", colors.size() >= 1 ? colors[0].a : real_t{-1.0});
        }
    }
    state.expect(mesh_matches,
                 "Skid mesh emits one tire-width quad with vertex-alpha intensity");
    memdelete(rendered);

    Ref<TireData> falling_tire = make_grip_tire(real_t{2.0});
    Ref<Curve> falling_curve = memnew(Curve);
    falling_curve->add_point(Vector2(0.0, 0.0));
    falling_curve->add_point(Vector2(1.0, 1.0));
    falling_curve->add_point(Vector2(2.0, 0.4));
    falling_tire->set_forward_friction_curve(falling_curve);
    Wheel *extreme_wheel = memnew(Wheel);
    extreme_wheel->set_suspension(real_t{1.0}, real_t{1.0}, real_t{1.0},
                                  real_t{1000.0});
    extreme_wheel->set_tire(falling_tire);
    extreme_wheel->on_ground = true;
    extreme_wheel->collision_normal = Vector3(0.0, 1.0, 0.0);
    extreme_wheel->forward_vector = Vector3(0.0, 0.0, 1.0);
    extreme_wheel->right_vector = Vector3(1.0, 0.0, 0.0);
    extreme_wheel->set_normal_force(real_t{1000.0});
    set_wheel_angular_velocity(extreme_wheel, real_t{30.0});
    extreme_wheel->solve_tire(Vector3(), Vector3(), Vector3(), real_t{0.1},
                              real_t{0.0}, false);
    state.expect(extreme_wheel->skid != nullptr &&
                         extreme_wheel->skid->get_buffer().size() == 2,
                 "Wheel extreme slip marks below the tire curve peak");
    memdelete(extreme_wheel);

    Turbo high_power_turbo;
    high_power_turbo.configure(make_turbo_data(real_t{2.0}, real_t{3000.0},
                                                real_t{0.05}));
    for (int i = 0; i < 20; ++i)
        high_power_turbo.update(real_t{0.02}, real_t{3000.0}, real_t{1.0});

    Wheel *powered_wheel = memnew(Wheel);
    powered_wheel->set_suspension(real_t{1.0}, real_t{1.0}, real_t{1.0},
                                  real_t{1000.0});
    powered_wheel->set_tire(falling_tire);
    powered_wheel->on_ground = true;
    powered_wheel->collision_normal = Vector3(0.0, 1.0, 0.0);
    powered_wheel->forward_vector = Vector3(0.0, 0.0, 1.0);
    powered_wheel->right_vector = Vector3(1.0, 0.0, 0.0);
    powered_wheel->set_normal_force(real_t{1000.0});
    for (int i = 0; i < 12; ++i) {
        powered_wheel->collision_point.z = static_cast<real_t>(i) * real_t{0.1};
        powered_wheel->add_drive_torque(real_t{1000.0} *
                                        high_power_turbo.get_air_charge_ratio());
        powered_wheel->integrate_rotation(real_t{0.02});
        powered_wheel->tire_force = Vector3();
        powered_wheel->solve_tire(Vector3(), Vector3(0.0, 0.0, 1.0), Vector3(),
                                  real_t{0.02}, real_t{0.0}, false);
    }
    state.expect(high_power_turbo.get_boost() > real_t{1.0} &&
                         powered_wheel->skid->get_buffer().size() >= 8,
                 "Boosted wheel torque sustains high-slip skid sections");
    memdelete(powered_wheel);
}

void test_tuning_resources(TestState &state) {
    Ref<TireData> tire = memnew(TireData);
    state.expect(near(tire->get_load_sensitivity(), real_t{0.1}) &&
                     near(tire->get_relaxation_low(), real_t{0.042}) &&
                     near(tire->get_relaxation_high(), real_t{0.01}) &&
                     near(tire->get_mechanical_trail(), real_t{0.02}) &&
                     near(tire->get_pneumatic_trail(), real_t{0.02}),
                 "Readable tire defaults compile to the established SI settings");
    tire->set_load_grip_loss_percent(real_t{10.0});
    state.expect(near(std::pow(real_t{2.0}, -tire->get_load_sensitivity()), real_t{0.9}),
                 "10 percent load loss gives 90 percent coefficient at twice reference load");
    tire->set_load_grip_loss_percent(real_t{100.0});
    state.expect(near(tire->get_load_sensitivity(), real_t{0.3}),
                 "Load-loss percentage remains within the supported exponent range");
    tire->set_aligning_trail_mm(real_t{80.0});
    tire->set_aligning_trail_retained_percent(real_t{25.0});
    state.expect(near(tire->get_mechanical_trail(), real_t{0.02}) &&
                     near(tire->get_pneumatic_trail(), real_t{0.06}),
                 "Aligning lever and retained fraction compile to mechanical and pneumatic trail");
    tire->set_aligning_trail_retained_percent(real_t{100.0});
    state.expect(near(tire->get_mechanical_trail(), real_t{0.08}) &&
                     near(tire->get_pneumatic_trail(), real_t{0.0}),
                 "Full aligning retention removes pneumatic rolloff");
    tire->set_aligning_trail_retained_percent(real_t{0.0});
    state.expect(near(tire->get_mechanical_trail(), real_t{0.0}) &&
                     near(tire->get_pneumatic_trail(), real_t{0.08}),
                 "Zero aligning retention removes residual mechanical trail");
    tire->set_aligning_trail_mm(real_t{0.0});
    state.expect(near(tire->get_mechanical_trail() + tire->get_pneumatic_trail(), real_t{0.0}),
                 "Zero aligning lever produces no aligning torque");
    tire->set_force_response_low_speed_ms(-real_t{1.0});
    tire->set_force_response_108_kph_ms(std::numeric_limits<real_t>::quiet_NaN());
    tire->set_lateral_response_angle(real_t{0.0});
    state.expect(near(tire->get_relaxation_low(), real_t{0.0}) &&
                     near(tire->get_relaxation_high(), real_t{0.01}) &&
                     tire->get_lateral_response_angle() > real_t{0.0},
                 "Tire controls reject invalid domains and reset nonfinite response values");

    for (int steps : {1, 2, 8}) {
        Ref<TireData> response_tire = make_grip_tire(real_t{2.0});
        response_tire->set_forward_friction_curve(Ref<Curve>());
        response_tire->set_lateral_friction_curve(Ref<Curve>());
        response_tire->set_force_response_low_speed_ms(real_t{42.0});
        response_tire->set_force_response_108_kph_ms(real_t{42.0});
        Wheel *wheel = make_combined_grip_wheel(response_tire);
        for (int i = 0; i < steps; ++i) {
            wheel->solve_tire(Vector3(), Vector3(0.0, 0.0, 3.0), Vector3(),
                             real_t{0.042} / static_cast<real_t>(steps), real_t{0.0}, false);
        }
        const real_t response = real_t{1.0} - std::exp(-real_t{1.0});
        state.expect(near(wheel->relaxed_slip_velocity, -real_t{3.0} * response) &&
                         near(wheel->prev_longitudinal_force,
                              -real_t{10.0} * std::tanh(real_t{3.0} * response / std::hypot(real_t{3.0}, real_t{3.0}) / real_t{0.15}), real_t{2e-4}),
                     "Tire slip reaches 63 percent in one time constant before generating force across substeps");
        memdelete(wheel);
    }
    Ref<TireData> immediate_tire = make_grip_tire(real_t{2.0});
    immediate_tire->set_lateral_friction_curve(Ref<Curve>());
    immediate_tire->set_force_response_low_speed_ms(real_t{0.0});
    immediate_tire->set_force_response_108_kph_ms(real_t{0.0});
    Wheel *immediate_wheel = make_combined_grip_wheel(immediate_tire);
    immediate_wheel->solve_tire(Vector3(), Vector3(0.0, 0.0, 3.0), Vector3(),
                               real_t{0.001}, real_t{0.0}, false);
    state.expect(near(immediate_wheel->prev_longitudinal_force, -real_t{10.0}),
                 "Zero tire response time explicitly applies force immediately");
    memdelete(immediate_wheel);

    Ref<SteeringRackData> steering = memnew(SteeringRackData);
    steering->set_friction_torque(real_t{0.0});
    steering->set_road_feedback_strength(real_t{0.0});
    for (int steps : {1, 2, 8, 40}) {
        for (real_t input : {-real_t{0.4}, real_t{0.4}}) {
            SteeringRack rack;
            rack.load(steering);
            for (int i = 0; i < steps; ++i)
                rack.solve(input, real_t{0.0}, real_t{0.16} / static_cast<real_t>(steps));
            state.expect(near(rack.get_angle(), input * Math::deg_to_rad(real_t{35.0}) * real_t{0.9}),
                         "Steering reaches 90 percent at its response time across substeps and signs");
            for (int i = 0; i < 20; ++i) {
                rack.solve(input, real_t{0.0}, real_t{0.1});
                state.expect(std::abs(rack.get_angle()) <= std::abs(input) * Math::deg_to_rad(real_t{35.0}) + kEpsilon,
                             "Smooth steering does not overshoot its command");
            }
        }
    }
    SteeringRack speed_rack;
    speed_rack.load(steering);
    speed_rack.solve(real_t{1.0}, real_t{0.0}, real_t{2.0}, real_t{50.0});
    state.expect(near(speed_rack.get_angle(), Math::deg_to_rad(real_t{17.5})),
                 "Configured half-speed halves steering command");
    steering->set_steering_half_speed_kph(real_t{0.0});
    SteeringRack constant_rack;
    constant_rack.load(steering);
    constant_rack.solve(real_t{1.0}, real_t{0.0}, real_t{2.0}, real_t{200.0});
    state.expect(near(constant_rack.get_angle(), Math::deg_to_rad(real_t{35.0})),
                 "Zero half-speed disables speed-sensitive steering");
    steering->set_road_feedback_strength(real_t{0.5});
    for (real_t response_ms : {real_t{100.0}, real_t{500.0}}) {
        steering->set_response_time_ms(response_ms);
        SteeringRack feedback_rack;
        feedback_rack.load(steering);
        for (int i = 0; i < 600; ++i)
            feedback_rack.solve(real_t{1.0}, -real_t{10.0}, real_t{1.0} / real_t{120.0});
        state.expect(near(feedback_rack.get_angle(), Math::deg_to_rad(real_t{35.0})),
                     "Bounded SAT settles at driver target across response times");
    }
    steering->set_response_time_ms(std::numeric_limits<real_t>::infinity());
    state.expect(near(steering->get_response_time_ms(), real_t{160.0}),
                 "Nonfinite steering response time resets to a safe default");

    Ref<DifferentialData> differential = memnew(DifferentialData);
    differential->set_mode(DifferentialData::LIMITED_SLIP);
    state.expect(near(differential->get_power_lock_ratio(), real_t{0.35}) &&
                     near(differential->get_coast_lock_ratio(), real_t{0.15}) &&
                     near(differential->get_slip_sensitive_gain(), real_t{2.0}),
                 "Readable differential defaults compile to the established constraint settings");
    differential->set_acceleration_lock_percent(real_t{40.0});
    differential->set_engine_braking_lock_percent(real_t{20.0});
    differential->set_preload_torque(real_t{0.0});
    differential->set_speed_lock_torque_per_100_rpm(real_t{0.0});
    const DifferentialSettings settings = DifferentialSettings::from_resource(differential);
    state.expect(near(settings.capacity(real_t{100.0}, real_t{1.0}, real_t{0.0}), real_t{20.0}) &&
                     near(settings.capacity(-real_t{100.0}, real_t{1.0}, real_t{0.0}), real_t{10.0}) &&
                     near(settings.capacity(-real_t{100.0}, -real_t{1.0}, real_t{0.0}), real_t{20.0}),
                 "Lock percentages include the factor of two and preserve reverse power/coast selection");
    differential->set_acceleration_lock_percent(real_t{1000.0});
    differential->set_speed_lock_torque_per_100_rpm(-real_t{1.0});
    state.expect(near(differential->get_power_lock_ratio(), real_t{0.5}) &&
                     near(differential->get_slip_sensitive_gain(), real_t{0.0}),
                 "Differential percentages and speed coupling enforce valid domains");
}

void test_esc_slew(TestState &state) {
    VehicleStabilityControl esc;
    Ref<ESCData> data = memnew(ESCData);
    data->set_maximum_corrective_torque(real_t{1000.0});
    data->set_torque_engagement_rate(real_t{100.0});
    data->set_torque_release_rate(real_t{200.0});
    StabilityState sample;
    sample.vehicle_mass = real_t{1200.0};
    sample.wheelbase = real_t{2.5};
    sample.trackwidth = real_t{1.6};
    sample.grounded_wheels = 4;
    sample.linear_velocity = Vector3(0.0, 0.0, 20.0);
    sample.angular_velocity = Vector3(0.0, -10.0, 0.0);
    esc.load_parameters(data);
    state.expect(esc.update(sample, real_t{0.1}) == esc.compute_torque(sample), "Disabled smoothing reproduces raw ESC exactly");
    data->set_torque_smoothing_enabled(true);
    esc.reset();
    state.expect(near(esc.update(sample, real_t{0.5}).y, real_t{50.0}), "ESC engagement grows at configured Nm/s");
    sample.angular_velocity = Vector3();
    state.expect(near(esc.update(sample, real_t{0.1}).y, real_t{30.0}), "ESC release uses its separate rate");
    sample.angular_velocity.y = real_t{10.0};
    state.expect(near(esc.update(sample, real_t{0.25}).y, real_t{-10.0}), "ESC reversal spends partial step releasing then engaging opposite sign");
    state.expect(near(esc.update(sample, real_t{20.0}).y, real_t{-1000.0}), "Slew stage retains full steady torque ceiling");
    data->set_maximum_corrective_torque(real_t{50.0});
    state.expect(near(esc.update(sample, real_t{0.001}).y, real_t{-50.0}), "Reduced ESC cap clamps existing torque immediately");
    const real_t held = esc.get_telemetry().applied_torque;
    state.expect(esc.update(sample, real_t{0.0}) == Vector3() &&
        esc.update(sample, std::numeric_limits<real_t>::quiet_NaN()) == Vector3() &&
        near(esc.get_telemetry().applied_torque, held), "Invalid dt returns zero without advancing history");
    sample.grounded_wheels = 0;
    state.expect(esc.update(sample, real_t{0.1}) == Vector3(), "Airborne ESC resets immediately");
    sample.grounded_wheels = 4;
    state.expect(near(esc.update(sample, real_t{0.1}).y, real_t{-10.0}), "Touchdown engages from zero");
    data->set_enabled(false);
    state.expect(esc.update(sample, real_t{0.1}) == Vector3(), "Live disabled resource clears ESC torque");
    data->set_enabled(true);
    esc.update(sample, real_t{0.1});
    Ref<ESCData> replacement = memnew(ESCData);
    replacement->set_torque_smoothing_enabled(true);
    replacement->set_torque_engagement_rate(real_t{100.0});
    esc.load_parameters(replacement);
    state.expect(near(esc.update(sample, real_t{0.1}).y, real_t{-10.0}), "ESC resource replacement resets output history");
    sample.linear_velocity.x = std::numeric_limits<real_t>::infinity();
    state.expect(esc.update(sample, real_t{0.1}) == Vector3(), "Invalid chassis observation resets ESC");
    sample.linear_velocity = Vector3(0.0, 0.0, 20.0);
    esc.load_parameters(Ref<ESCData>());
    state.expect(esc.update(sample, real_t{0.1}) == Vector3(), "Null ESC applies exactly zero torque");
    data->set_maximum_corrective_torque(real_t{1000.0});
    for (int hz : {30, 60, 120, 240}) {
        esc.load_parameters(data);
        esc.reset();
        for (int tick = 0; tick < hz; ++tick) esc.update(sample, real_t{1.0} / hz);
        state.expect(near(esc.get_telemetry().applied_torque, real_t{-100.0}, real_t{0.002}), "ESC growth is comparable across physics rates");
        sample.linear_velocity.z = 0.0;
        esc.update(sample, real_t{0.1});
        state.expect(near(esc.get_telemetry().applied_torque, real_t{-80.0}, real_t{0.002}) && esc.get_telemetry().speed_gate,
            "Normal speed gate releases smoothly");
        sample.linear_velocity.z = -20.0;
        state.expect(esc.compute_torque(sample).y < real_t{0.0}, "ESC reverse policy retains existing yaw correction sign");
        sample.linear_velocity.z = 20.0;
    }
    data->set_torque_engagement_rate(0.0);
    data->set_torque_release_rate(std::numeric_limits<real_t>::infinity());
    state.expect(near(data->get_torque_engagement_rate(), real_t{100.0}) && near(data->get_torque_release_rate(), real_t{200.0}), "ESC rates reject nonfinite and nonpositive values");
}

void test_current_tire_directions(TestState &state) {
    Ref<TireData> tire = make_grip_tire(real_t{2.0});
    tire->set_forward_friction_curve(Ref<Curve>());
    tire->set_lateral_friction_curve(Ref<Curve>());
    for (const Vector3 &normal : {Vector3(0.0, 1.0, 0.0), Vector3(0.3, 1.0, 0.2).normalized()}) {
        Wheel *wheel = make_combined_grip_wheel(tire);
        wheel->collision_normal = normal;
        for (real_t steer : {real_t{0.4}, real_t{-0.4}}) {
            wheel->set_basis(Basis(Vector3(0.0, 1.0, 0.0), steer));
            const Vector3 expected = wheel->get_basis().get_column(2);
            const Vector3 tangent = (expected - normal * expected.dot(normal)).normalized();
            wheel->tire_force = Vector3();
            wheel->get_rotational_body_for_setup()->set_angular_velocity(real_t{10.0});
            wheel->solve_tire(Vector3(), Vector3(), Vector3(), real_t{0.01}, real_t{0.0}, false);
            state.expect(wheel->forward_vector.is_equal_approx(expected) && wheel->tire_force.normalized().is_equal_approx(tangent),
                "First tire solve after reversal uses current steering on flat and banked contacts");
        }
        memdelete(wheel);
    }
}

void test_steering_sat(TestState &state) {
    Ref<TireData> tire = make_tire_data();
    tire->set_forward_friction_curve(Ref<Curve>());
    tire->set_lateral_friction_curve(Ref<Curve>());
    tire->set_friction_forward(real_t{1.0});
    tire->set_friction_lateral(real_t{1.0});
    tire->set_load_grip_loss_percent(real_t{0.0});
    tire->set_lateral_response_angle(real_t{10.0});
    // Keep relaxation slower than the test step so SAT must consume the
    // final relaxed lateral force rather than the raw tire force.
    tire->set_force_response_low_speed_ms(real_t{1000.0});
    tire->set_force_response_108_kph_ms(real_t{1000.0});
    tire->set_aligning_trail_mm(real_t{70.0});
    tire->set_aligning_trail_retained_percent(real_t{100.0} / real_t{7.0});

    Wheel *wheel = make_combined_grip_wheel(tire);
    Wheel *negative_wheel = make_combined_grip_wheel(tire);
    const auto solve_at_slip = [&](Wheel *target_wheel, real_t slip_angle_degrees) {
        const real_t slip_angle_radians = slip_angle_degrees * kPi / real_t{180.0};
        target_wheel->tire_force = Vector3();
        target_wheel->solve_tire(Vector3(),
                                 Vector3(std::tan(slip_angle_radians) * real_t{2.5}, 0.0, 0.0),
                                 Vector3(), real_t{0.1}, real_t{0.0}, false);
        // Wheel's point-force convention applies -right_tangent*lateral_force;
        // this world-space force is the value used by the Mz sign equation.
        const real_t final_lateral_force = target_wheel->tire_force.x;
        const real_t normalized_slip = std::clamp(
            std::abs(target_wheel->slip_angle) / tire->get_lateral_response_angle(),
            real_t{0.0}, real_t{1.0});
        const real_t expected_trail = tire->get_mechanical_trail() +
                                      tire->get_pneumatic_trail() *
                                          (real_t{1.0} - normalized_slip) *
                                          (real_t{1.0} - normalized_slip);
        return std::pair<real_t, real_t>(
            target_wheel->self_aligning_torque, -final_lateral_force * expected_trail);
    };

    const auto low_slip = solve_at_slip(wheel, real_t{2.0});
    const auto mid_slip = solve_at_slip(wheel, real_t{5.0});
    const auto high_slip = solve_at_slip(wheel, real_t{20.0});
    const auto negative_high_slip = solve_at_slip(negative_wheel, real_t{-20.0});
    state.expect(near(low_slip.first, low_slip.second, real_t{2e-4}) &&
                     near(mid_slip.first, mid_slip.second, real_t{2e-4}) &&
                     near(high_slip.first, high_slip.second, real_t{2e-4}),
                 "Wheel SAT follows final lateral force and quadratic pneumatic-trail rolloff");
    state.expect(near(negative_high_slip.first, negative_high_slip.second, real_t{2e-4}),
                 "Wheel SAT sign equation also holds for negative slip");
    state.expect(std::abs(high_slip.first) > real_t{0.0},
                 "Wheel SAT retains residual mechanical trail at and beyond peak slip");
    state.expect(high_slip.first * wheel->tire_force.x < real_t{0.0},
                 "Wheel SAT opposes positive world lateral force toward center");
    state.expect(negative_high_slip.first * negative_wheel->tire_force.x < real_t{0.0},
                 "Wheel SAT opposes negative world lateral force toward center");

    memdelete(wheel);
    memdelete(negative_wheel);

    Ref<SteeringRackData> rack_data = memnew(SteeringRackData);
    rack_data->set_friction_torque(real_t{0.0});
    rack_data->set_max_angle(real_t{30.0});
    rack_data->set_response_time_ms(real_t{200.0});
    rack_data->set_road_feedback_strength(real_t{1.0});

    SteeringRack positive_rack;
    positive_rack.load(rack_data);
    positive_rack.solve(real_t{1.0}, real_t{-100000.0}, real_t{0.01}, real_t{0.0});
    state.expect(positive_rack.get_angle() > real_t{0.0},
                 "Opposing SAT preserves positive driver restoring authority");

    SteeringRack negative_rack;
    negative_rack.load(rack_data);
    negative_rack.solve(real_t{-1.0}, real_t{100000.0}, real_t{0.01}, real_t{0.0});
    state.expect(near(negative_rack.get_angle(), -positive_rack.get_angle()),
                 "SAT authority is symmetric for negative steering");

    SteeringRack neutral_rack;
    neutral_rack.load(rack_data);
    neutral_rack.solve(real_t{1.0}, real_t{0.0}, real_t{0.01}, real_t{0.0});

    SteeringRack assisting_rack;
    assisting_rack.load(rack_data);
    assisting_rack.solve(real_t{1.0}, real_t{100000.0}, real_t{0.01}, real_t{0.0});
    state.expect(assisting_rack.get_angle() > neutral_rack.get_angle() &&
                     assisting_rack.get_angle() <= neutral_rack.get_angle() * real_t{1.35},
                 "Assisting SAT is bounded by driver authority as well as deflection");
    state.expect(positive_rack.get_angle() >= neutral_rack.get_angle() * real_t{0.65} &&
                     std::abs(positive_rack.get_applied_feedback()) <= Math::deg_to_rad(real_t{5.0}) *
                         real_t{0.3} * std::pow(real_t{3.88972017} / real_t{0.2}, real_t{2.0}),
                 "SAT retains minimum driver torque and obeys absolute feedback bound");

    rack_data->set_minimum_driver_authority(real_t{1.0});
    SteeringRack full_authority_rack;
    full_authority_rack.load(rack_data);
    full_authority_rack.solve(real_t{1.0}, real_t{-100000.0}, real_t{0.01});
    state.expect(near(full_authority_rack.get_angle(), neutral_rack.get_angle()) &&
                     full_authority_rack.get_applied_feedback() == real_t{0.0},
                 "Full driver authority disables SAT smoothly with exact zero feedback");
    rack_data->set_minimum_driver_authority(real_t{0.65});
    rack_data->set_max_feedback_deflection_deg(real_t{0.0});
    SteeringRack zero_deflection_rack;
    zero_deflection_rack.load(rack_data);
    zero_deflection_rack.solve(real_t{1.0}, real_t{100000.0}, real_t{0.01});
    state.expect(near(zero_deflection_rack.get_angle(), neutral_rack.get_angle()),
                 "Zero deflection limit disables assisting feedback");
    for (int i = 0; i < 600; ++i)
        assisting_rack.solve(real_t{5.0}, real_t{100000.0}, real_t{0.01});
    state.expect(assisting_rack.get_angle() <= Math::deg_to_rad(real_t{30.0}) &&
                     assisting_rack.get_angle() >= real_t{0.0}, "Bounded SAT respects rack travel under sustained assisting torque");

    SteeringRack zero_command_rack;
    zero_command_rack.load(rack_data);
    zero_command_rack.solve(real_t{0.0}, real_t{100000.0}, real_t{0.01}, real_t{0.0});
    state.expect(near(zero_command_rack.get_angle(), real_t{0.0}),
                 "SAT cannot initiate rack motion without driver restoring torque");
}

void test_vehicle_center_of_mass_marker(TestState &state) {
    const Transform3D vehicle_transform(
            Basis(Vector3(0.0, 1.0, 0.0), real_t{0.6}),
            Vector3(10.0, 2.0, -3.0));
    const Vector3 marker_local(1.25, -0.5, 0.75);

    SceneTree *scene_tree = Object::cast_to<SceneTree>(
            Engine::get_singleton()->get_main_loop());
    Window *scene_root = scene_tree != nullptr ? scene_tree->get_root() : nullptr;
    state.expect(scene_root != nullptr,
                 "Vehicle COM fixture has a live SceneTree root");
    if (scene_root == nullptr)
        return;

    Vehicle *marked_vehicle = memnew(Vehicle);
    marked_vehicle->set_config(make_valid_config());
    marked_vehicle->set_mass(real_t{1200.0});
    marked_vehicle->set_global_transform(vehicle_transform);
    Marker3D *marker = memnew(Marker3D);
    marker->set_position(marker_local);
    marked_vehicle->add_child(marker);
    marked_vehicle->add_child(make_unready_axle(real_t{1.0}));
    marked_vehicle->set_center_of_mass_marker(marker);
    scene_root->add_child(marked_vehicle);
    const Vector3 marked_com = marked_vehicle->get_center_of_mass();
    state.expect(marked_vehicle->get_center_of_mass_mode() == RigidBody3D::CENTER_OF_MASS_MODE_CUSTOM &&
                     near(marked_com.x, marker_local.x) && near(marked_com.y, marker_local.y) &&
                     near(marked_com.z, marker_local.z),
                 "Vehicle marker assigns transformed global position as local custom COM");
    scene_root->remove_child(marked_vehicle);
    memdelete(marked_vehicle);

    Vehicle *manual_vehicle = memnew(Vehicle);
    manual_vehicle->set_config(make_valid_config());
    manual_vehicle->set_mass(real_t{1200.0});
    const Vector3 manual_com(0.2, -0.3, 0.4);
    manual_vehicle->set_center_of_mass_mode(RigidBody3D::CENTER_OF_MASS_MODE_CUSTOM);
    manual_vehicle->set_center_of_mass(manual_com);
    manual_vehicle->add_child(make_unready_axle(real_t{1.0}));
    scene_root->add_child(manual_vehicle);
    const Vector3 retained_com = manual_vehicle->get_center_of_mass();
    state.expect(manual_vehicle->get_center_of_mass_marker() == nullptr &&
                     manual_vehicle->get_center_of_mass_mode() == RigidBody3D::CENTER_OF_MASS_MODE_CUSTOM &&
                     near(retained_com.x, manual_com.x) && near(retained_com.y, manual_com.y) &&
                     near(retained_com.z, manual_com.z),
                 "Vehicle null marker preserves manual custom COM");
    scene_root->remove_child(manual_vehicle);
    memdelete(manual_vehicle);
}

void test_vehicle_runtime_restart(TestState &state) {
    SceneTree *scene_tree = Object::cast_to<SceneTree>(
            Engine::get_singleton()->get_main_loop());
    Window *scene_root = scene_tree != nullptr ? scene_tree->get_root() : nullptr;
    state.expect(scene_root != nullptr,
                 "Vehicle restart fixture has a live SceneTree root");
    if (scene_root == nullptr)
        return;

    Ref<VehicleConfig> initial_config = make_valid_config();
    Ref<VehicleConfig> replacement_config = make_valid_config();
    replacement_config->get_engine_data()->set_idle_rpm(real_t{1800.0});
    replacement_config->get_engine_data()->set_redline_rpm(real_t{5000.0});
    replacement_config->get_gearbox_data()->set_auto_mode(true);

    Ref<SteeringRackData> rack_data = memnew(SteeringRackData);
    rack_data->set_friction_torque(real_t{0.0});
    rack_data->set_max_angle(real_t{35.0});
    rack_data->set_response_time_ms(real_t{120.0});
    rack_data->set_road_feedback_strength(real_t{0.0});

    Vehicle *vehicle = memnew(Vehicle);
    vehicle->set_config(initial_config);
    vehicle->set_mass(real_t{1200.0});
    Axle *axle = make_unready_axle(real_t{1.0});
    axle->set_steerable(true);
    axle->set_steering_rack_data(rack_data);
    vehicle->add_child(axle);
    scene_root->add_child(vehicle);

    state.expect(!vehicle->get_gearbox_automatic(),
                 "Vehicle public gearbox mode starts from copied manual config");
    vehicle->set_gearbox_automatic(true);
    state.expect(vehicle->get_gearbox_automatic(),
                 "Vehicle public gearbox mode setter enables automatic mode");
    vehicle->set_gearbox_automatic(false);
    state.expect(!vehicle->get_gearbox_automatic(),
                 "Vehicle public gearbox mode setter disables automatic mode");

    const VehicleTelemetrySnapshot initial_snapshot = vehicle->get_telemetry_snapshot();
    state.expect(near(initial_snapshot.engine_rpm, real_t{1000.0}),
                 "Vehicle runtime copies initial engine values at setup");

    const Transform3D preserved_transform(
            Basis(Vector3(0.0, 1.0, 0.0), real_t{0.35}),
            Vector3(4.0, 2.0, -6.0));
    const Vector3 preserved_linear(real_t{3.0}, real_t{-1.0}, real_t{2.0});
    const Vector3 preserved_angular(real_t{0.2}, real_t{-0.4}, real_t{0.6});
    vehicle->set_global_transform(preserved_transform);
    vehicle->set_linear_velocity(preserved_linear);
    vehicle->set_angular_velocity(preserved_angular);

    Callable first_ready = Callable(vehicle, "set_meta").bind(
            StringName("restart_ready_first"), true);
    state.expect(vehicle->connect("vehicle_ready", first_ready) == OK,
                 "Vehicle restart fixture connects vehicle_ready observer");

    vehicle->set_config(replacement_config);
    const VehicleTelemetrySnapshot before_restart = vehicle->get_telemetry_snapshot();
    state.expect(near(before_restart.engine_rpm, real_t{1000.0}) &&
                         !vehicle->get_gearbox_automatic(),
                 "Replacing Vehicle config leaves copied live engine and gearbox unchanged");

    axle->get_tire_data()->set_radius(real_t{0.6});
    rack_data->set_max_angle(real_t{5.0});
    state.expect(vehicle->restart() && vehicle->has_meta("restart_ready_first"),
                 "Vehicle restart applies replacement config and emits vehicle_ready");

    const VehicleTelemetrySnapshot after_restart = vehicle->get_telemetry_snapshot();
    const Transform3D restored_transform = vehicle->get_global_transform();
    const Vector3 restored_linear = vehicle->get_linear_velocity();
    const Vector3 restored_angular = vehicle->get_angular_velocity();
    state.expect(near(after_restart.engine_rpm, real_t{1800.0}) &&
                         vehicle->get_gearbox_automatic(),
                 "Successful Vehicle restart applies new engine and gearbox values");
    state.expect(near(restored_transform.origin.x, preserved_transform.origin.x) &&
                         near(restored_transform.origin.y, preserved_transform.origin.y) &&
                         near(restored_transform.origin.z, preserved_transform.origin.z) &&
                         near(restored_linear.x, preserved_linear.x) &&
                         near(restored_linear.y, preserved_linear.y) &&
                         near(restored_linear.z, preserved_linear.z) &&
                         near(restored_angular.x, preserved_angular.x) &&
                         near(restored_angular.y, preserved_angular.y) &&
                         near(restored_angular.z, preserved_angular.z),
                 "Vehicle restart preserves transform and linear/angular velocity");

    const std::vector<Axle *> &runtime_axles = vehicle->get_wheel_views();
    state.expect(runtime_axles.size() == 1 && runtime_axles[0] == axle &&
                         axle->get_wheels().size() == 2,
                 "Vehicle restart preserves authored axle topology");
    if (runtime_axles.size() == 1 && axle->get_wheels().size() == 2) {
        Wheel *wheel = axle->get_wheels()[0];
        wheel->add_drive_torque(real_t{9.0});
        wheel->integrate_rotation(real_t{0.1});
        state.expect(near(wheel->get_angular_velocity(), real_t{0.25}),
                     "Vehicle restart reapplies in-place authored tire radius");

        axle->solve_steering(real_t{1.0}, real_t{0.1}, real_t{0.0});
        state.expect(axle->get_steer_angle() <= kPi / real_t{36.0} + real_t{1e-4},
                     "Vehicle restart reapplies in-place authored steering rack limits");
    }

    vehicle->disconnect("vehicle_ready", first_ready);
    Callable second_ready = Callable(vehicle, "set_meta").bind(
            StringName("restart_ready_second"), true);
    state.expect(vehicle->connect("vehicle_ready", second_ready) == OK,
                 "Vehicle restart fixture reconnects vehicle_ready observer");

    Ref<GearboxData> valid_replacement_gearbox =
            replacement_config->get_gearbox_data();
    Ref<VehicleConfig> invalid_config = replacement_config;
    invalid_config->set_gearbox_data(Ref<GearboxData>());
    vehicle->set_config(invalid_config);
    const bool invalid_restart = vehicle->restart();
    const Vector3 inert_linear = vehicle->get_linear_velocity();
    const Vector3 inert_angular = vehicle->get_angular_velocity();
    state.expect(!invalid_restart && !vehicle->has_meta("restart_ready_second") &&
                         near(inert_linear.x, preserved_linear.x) &&
                         near(inert_linear.y, preserved_linear.y) &&
                         near(inert_linear.z, preserved_linear.z) &&
                         near(inert_angular.x, preserved_angular.x) &&
                         near(inert_angular.y, preserved_angular.y) &&
                         near(inert_angular.z, preserved_angular.z),
                 "Invalid Vehicle restart fails inertly without emitting ready");

    invalid_config->set_gearbox_data(valid_replacement_gearbox);
    vehicle->set_config(invalid_config);
    state.expect(vehicle->restart() && vehicle->has_meta("restart_ready_second"),
                 "Corrected Vehicle config restarts successfully and emits vehicle_ready again");

    scene_root->remove_child(vehicle);
    memdelete(vehicle);
}

void test_vehicle_tire_telemetry(TestState &state) {
    SceneTree *scene_tree = Object::cast_to<SceneTree>(
            Engine::get_singleton()->get_main_loop());
    Window *scene_root = scene_tree != nullptr ? scene_tree->get_root() : nullptr;
    state.expect(scene_root != nullptr,
                 "Vehicle tire telemetry fixture has a live SceneTree root");
    if (scene_root == nullptr)
        return;

    Vehicle *vehicle = memnew(Vehicle);
    vehicle->set_config(make_valid_config());
    vehicle->set_mass(real_t{1200.0});
    vehicle->add_child(make_unready_axle(real_t{1.0}));
    VehicleTelemetry *telemetry = memnew(VehicleTelemetry);
    vehicle->add_child(telemetry);
    scene_root->add_child(vehicle);
    telemetry->_process(0.0);

    Wheel *right_tire = vehicle->get_wheel_views()[0]->get_wheels()[1];
    state.expect(telemetry->get_wheel_rpms().size() == 2 &&
                         telemetry->get_tire_forces().size() == 2 &&
                         near(telemetry->get_wheel_rpm(right_tire), real_t{0.0}) &&
                         telemetry->get_tire_force(right_tire) == right_tire->get_tire_force(),
                 "Vehicle telemetry exposes bulk arrays and wheel-reference accessors");
    state.expect(near(telemetry->get_wheel_rpm(nullptr), real_t{0.0}) &&
                         telemetry->get_tire_force(nullptr) == Vector3() &&
                         telemetry->get_tire_telemetry(nullptr).is_empty(),
                 "Vehicle telemetry handles a null wheel reference at the public boundary");

    right_tire->set_grip_multiplier(real_t{0.6});
    const Dictionary tire_data = telemetry->get_tire_telemetry(right_tire);
    state.expect(tire_data.has("wheel") && tire_data.has("wheel_rpm") &&
                         tire_data.has("tire_force") && tire_data.has("normal_load") &&
                         tire_data.has("slip_ratio") &&
                         tire_data.has("slip_angle_degrees") &&
                         tire_data.has("grounded") && tire_data.has("sliding") &&
                         tire_data.has("abs_active") &&
                         tire_data.has("contact_position") &&
                         tire_data.has("contact_normal") &&
                         tire_data.has("grip_multiplier") &&
                         near(static_cast<real_t>(tire_data["grip_multiplier"]),
                              real_t{0.6}),
                 "Vehicle telemetry returns one tire's complete public runtime view");

    scene_root->remove_child(vehicle);
    memdelete(vehicle);
}

void test_setup_validation(TestState &state) {
    String error;
    state.expect(!VehicleSetupValidation::validate(Ref<VehicleConfig>(), {}, error) &&
                     error.find("config is required") >= 0,
                 "Vehicle setup validation rejects missing config");

    auto expect_missing_resource = [&](Ref<VehicleConfig> candidate,
                                       const std::vector<Axle *> &topology,
                                       const char *needle,
                                       const char *label) {
        state.expect(!VehicleSetupValidation::validate(candidate, topology, error) &&
                         error.find(needle) >= 0,
                     label);
    };

    Ref<VehicleConfig> missing_engine = make_valid_config();
    missing_engine->set_engine_data(Ref<VehicleEngineData>());
    Axle *engine_axle = make_axle(real_t{1.0});
    expect_missing_resource(missing_engine, {engine_axle}, "engine_data is required",
                            "Vehicle setup validation rejects missing engine data");
    memdelete(engine_axle);

    Ref<VehicleConfig> missing_gearbox = make_valid_config();
    missing_gearbox->set_gearbox_data(Ref<GearboxData>());
    Axle *gearbox_axle = make_axle(real_t{1.0});
    expect_missing_resource(missing_gearbox, {gearbox_axle}, "gearbox_data is required",
                            "Vehicle setup validation rejects missing gearbox data");
    memdelete(gearbox_axle);

    Ref<VehicleConfig> missing_suspension = make_valid_config();
    missing_suspension->set_suspension_data(Ref<SuspensionData>());
    Axle *suspension_axle = make_axle(real_t{1.0});
    expect_missing_resource(missing_suspension, {suspension_axle}, "suspension_data is required",
                            "Vehicle setup validation rejects missing suspension data");
    memdelete(suspension_axle);

    Ref<VehicleConfig> empty_topology = make_valid_config();
    expect_missing_resource(empty_topology, {}, "at least one axle is required",
                            "Vehicle setup validation rejects empty axle topology");

    Ref<VehicleConfig> null_topology = make_valid_config();
    expect_missing_resource(null_topology, {nullptr}, "null axle",
                            "Vehicle setup validation rejects null axle topology");

    Ref<VehicleConfig> config = make_valid_config();
    Axle *axle = make_axle(real_t{1.0});
    state.expect(VehicleSetupValidation::validate(config, {axle}, error),
                 "Vehicle setup validation accepts centralized valid config");
    config->get_gearbox_data()->set_final_drive(real_t{0.0});
    state.expect(config->get_gearbox_data()->get_final_drive() > real_t{0.0} &&
                         VehicleSetupValidation::validate(config, {axle}, error),
                 "Vehicle setup validation leaves scalar ranges to the bounded resources");
    memdelete(axle);

    Ref<VehicleConfig> missing_curve = make_valid_config();
    missing_curve->get_engine_data()->set_torque_curve(Ref<Curve>());
    Axle *curve_axle = make_axle(real_t{1.0});
    state.expect(!VehicleSetupValidation::validate(missing_curve, {curve_axle}, error) &&
                     error.find("torque_curve") >= 0,
                 "Vehicle setup validation requires the engine torque curve");
    memdelete(curve_axle);

    Ref<VehicleConfig> valid_config = make_valid_config();
    Axle *one_wheel = memnew(Axle);
    one_wheel->set_drive_share(real_t{1.0});
    one_wheel->set_tire_data(make_tire_data());
    one_wheel->add_child(memnew(Wheel));
    one_wheel->_ready();
    state.expect(!VehicleSetupValidation::validate(valid_config, {one_wheel}, error) &&
                     error.find("exactly two wheels") >= 0,
                 "Vehicle setup validation requires exactly two wheels per axle");
    memdelete(one_wheel);

    Axle *missing_tire = memnew(Axle);
    missing_tire->set_drive_share(real_t{1.0});
    missing_tire->add_child(memnew(Wheel));
    missing_tire->add_child(memnew(Wheel));
    missing_tire->_ready();
    state.expect(!VehicleSetupValidation::validate(valid_config, {missing_tire}, error) &&
                     error.find("requires tire_data") >= 0,
                 "Vehicle setup validation requires tire data per axle");
    memdelete(missing_tire);

    Axle *missing_steering = make_axle(real_t{1.0});
    missing_steering->set_steerable(true);
    state.expect(!VehicleSetupValidation::validate(valid_config, {missing_steering}, error) &&
                     error.find("requires steering_rack_data") >= 0,
                 "Vehicle setup validation requires steering data for steerable axles");
    memdelete(missing_steering);

    Axle *free_axle = make_axle(real_t{0.0});
    state.expect(!VehicleSetupValidation::validate(valid_config, {free_axle}, error) &&
                     error.find("at least one driven axle") >= 0,
                 "Vehicle setup validation requires a driven axle");
    memdelete(free_axle);

    Axle *missing_differential = memnew(Axle);
    missing_differential->set_drive_share(real_t{1.0});
    missing_differential->set_tire_data(make_tire_data());
    missing_differential->add_child(memnew(Wheel));
    missing_differential->add_child(memnew(Wheel));
    missing_differential->_ready();
    state.expect(!VehicleSetupValidation::validate(
                         valid_config, {missing_differential}, error) &&
                     error.find("requires differential_data") >= 0,
                 "Vehicle setup validation requires driven-axle differential data");
    memdelete(missing_differential);

    Axle *first_driven = make_axle(real_t{0.4});
    Axle *second_driven = make_axle(real_t{0.6});
    state.expect(VehicleSetupValidation::validate(
                         valid_config, {first_driven, second_driven}, error),
                 "Vehicle setup validation accepts two-axle AWD without center configuration");

    Axle *third_driven = make_axle(real_t{0.2});
    state.expect(VehicleSetupValidation::validate(
                         valid_config,
                         {first_driven, second_driven, third_driven}, error),
                 "Vehicle setup validation accepts up to eight driven axles");

    std::vector<Axle *> eight_driven;
    eight_driven.reserve(RotationalNetwork::MAX_AXLES + 1);
    for (std::size_t i = 0; i < RotationalNetwork::MAX_AXLES; ++i)
        eight_driven.push_back(make_axle(real_t{1.0}));
    state.expect(VehicleSetupValidation::validate(valid_config, eight_driven,
                                                  error),
                 "Vehicle setup validation accepts exactly eight driven axles");
    eight_driven.push_back(make_axle(real_t{1.0}));
    state.expect(!VehicleSetupValidation::validate(valid_config, eight_driven,
                                                   error) &&
                         error.find("at most eight driven axles") >= 0,
                 "Vehicle setup validation rejects nine driven axles");
    for (Axle *driven_axle : eight_driven)
        memdelete(driven_axle);
    memdelete(first_driven);
    memdelete(second_driven);
    memdelete(third_driven);
}

void test_vehicle_node_lifetime(TestState &state) {
    SceneTree *scene_tree = Object::cast_to<SceneTree>(
            Engine::get_singleton()->get_main_loop());
    Window *scene_root = scene_tree != nullptr ? scene_tree->get_root() : nullptr;
    state.expect(scene_root != nullptr, "Vehicle lifetime fixture has a SceneTree root");
    if (scene_root == nullptr)
        return;

    Vehicle *vehicle = memnew(Vehicle);
    vehicle->set_config(make_valid_config());
    vehicle->set_mass(real_t{1200.0});
    Marker3D *marker = memnew(Marker3D);
    vehicle->add_child(marker);
    vehicle->set_center_of_mass_marker(marker);
    Axle *front = make_unready_axle(real_t{1.0});
    Axle *rear = make_unready_axle(real_t{1.0});
    vehicle->add_child(front);
    vehicle->add_child(rear);
    VehicleTelemetry *telemetry = memnew(VehicleTelemetry);
    scene_root->add_child(vehicle);
    scene_root->add_child(telemetry);
    telemetry->set_target(vehicle);
    telemetry->_process(0.0);
    state.expect(vehicle->get_wheel_views().size() == 2 &&
                         telemetry->get_wheel_rpms().size() == 4,
                 "Vehicle lifetime fixture starts with two axles");

    // Skid marks belong to their wheel but are laid out in world space.
    TireSkid *skid = front->get_wheels()[0]->skid;
    state.expect(skid != nullptr && skid->get_parent() == front->get_wheels()[0] &&
                         skid->is_set_as_top_level() &&
                         skid->get_global_transform() == Transform3D(),
                 "TireSkid stays owned by its wheel in world space");

    memdelete(marker);
    state.expect(vehicle->get_center_of_mass_marker() == nullptr && vehicle->restart(),
                 "Vehicle restarts after its center-of-mass marker is freed");

    memdelete(front);
    telemetry->_process(0.0);
    state.expect(vehicle->get_wheel_views().empty() &&
                         near(vehicle->get_telemetry_snapshot().driveshaft_rpm, real_t{0.0}) &&
                         telemetry->get_wheel_rpms().is_empty(),
                 "Vehicle drops every axle reference when an axle is freed");
    state.expect(vehicle->restart() && vehicle->get_wheel_views().size() == 1,
                 "Vehicle restarts with the remaining axle");

    memdelete(rear->get_wheels()[0]);
    state.expect(vehicle->get_wheel_views().empty() && rear->get_wheels().empty() &&
                         !vehicle->restart(),
                 "Vehicle stops when a wheel is freed and refuses a one-wheel axle");
    rear->add_child(memnew(Wheel));
    state.expect(vehicle->restart() && rear->get_wheels().size() == 2,
                 "Vehicle restarts once the axle has two wheels again");

    // Leaving and re-entering the tree is not a topology change.
    scene_root->remove_child(vehicle);
    scene_root->add_child(vehicle);
    state.expect(vehicle->get_wheel_views().size() == 1,
                 "Vehicle keeps its axles when it is moved in the tree");

    memdelete(vehicle);
    telemetry->_process(0.0);
    state.expect(telemetry->get_target() == nullptr &&
                         telemetry->get_handling_telemetry().is_empty(),
                 "Vehicle telemetry survives its target being freed");
    memdelete(telemetry);
}

void test_resource_bounds(TestState &state) {
    constexpr real_t nan = std::numeric_limits<real_t>::quiet_NaN();
    Ref<SuspensionData> suspension = memnew(SuspensionData);
    suspension->set_rest_compression(real_t{0.0});
    suspension->set_suspension_length(real_t{-1.0});
    state.expect(suspension->get_rest_compression() > real_t{0.0} &&
                         suspension->get_suspension_length() > real_t{0.0},
                 "SuspensionData keeps travel and rest compression above zero");
    suspension->set_damping_ratio(nan);
    state.expect(near(suspension->get_damping_ratio(), real_t{0.5}),
                 "SuspensionData replaces non-finite input with the default");

    Ref<VehicleEngineData> engine = memnew(VehicleEngineData);
    engine->set_inertia(real_t{0.0});
    engine->set_max_torque(nan);
    state.expect(engine->get_inertia() > real_t{0.0} &&
                         near(engine->get_max_torque(), real_t{300.0}),
                 "VehicleEngineData bounds inertia and torque");

    Ref<GearboxData> gearbox = memnew(GearboxData);
    gearbox->set_reverse_ratio(real_t{3.0});
    gearbox->set_clutch_engage_speed(real_t{0.0});
    gearbox->set_final_drive(real_t{-1.0});
    state.expect(gearbox->get_reverse_ratio() < real_t{0.0} &&
                         gearbox->get_clutch_engage_speed() > real_t{0.0} &&
                         gearbox->get_final_drive() > real_t{0.0},
                 "GearboxData keeps ratios signed and clutch rates positive");

    Ref<TurboData> turbo = memnew(TurboData);
    turbo->set_lag_seconds(real_t{0.0});
    turbo->set_full_boost_rpm(nan);
    state.expect(turbo->get_lag_seconds() > real_t{0.0} &&
                         near(turbo->get_full_boost_rpm(), real_t{3000.0}),
                 "TurboData bounds lag and full-boost rpm");

    Axle *axle = make_axle(real_t{1.0});
    String error;
    Ref<VehicleConfig> narrow = make_valid_config();
    narrow->get_engine_data()->set_redline_rpm(real_t{500.0});
    state.expect(!VehicleSetupValidation::validate(narrow, {axle}, error) &&
                         error.find("redline_rpm") >= 0,
                 "Vehicle setup validation requires redline above idle");
    for (const PackedFloat64Array &ratios :
         {PackedFloat64Array(), PackedFloat64Array{2.0, 0.0}, PackedFloat64Array{-1.0}}) {
        Ref<VehicleConfig> gears = make_valid_config();
        gears->get_gearbox_data()->set_gear_ratios(ratios);
        state.expect(!VehicleSetupValidation::validate(gears, {axle}, error) &&
                             error.find("gear_ratios") >= 0,
                     "Vehicle setup validation requires positive gear ratios");
    }
    memdelete(axle);
}

} // namespace

void DrivetrainRegression::_bind_methods() {
    ClassDB::bind_method(D_METHOD("run"), &DrivetrainRegression::run);
}

bool DrivetrainRegression::run() {
    TestState state;
    test_rotational_body(state);
    test_rotational_network(state);
    test_gearbox(state);
    test_gearbox_commands(state);
    test_turbo(state);
    test_engine(state);
    test_engine_reaction(state);
    test_tire_combined_grip(state);
    test_longitudinal_slip_curve(state);
    test_contact_basis(state);
    test_tire_transients(state);
    test_stability_control(state);
    test_esc_slew(state);
    test_current_tire_directions(state);
    test_skid_marks(state);
    test_tuning_resources(state);
    test_steering_sat(state);
    test_vehicle_center_of_mass_marker(state);
    test_vehicle_runtime_restart(state);
    test_vehicle_tire_telemetry(state);
    test_setup_validation(state);
    test_vehicle_node_lifetime(state);
    test_resource_bounds(state);
    if (state.failures != 0)
        UtilityFunctions::printerr("[drivetrain-regression] ", state.failures,
                                   " assertion(s) failed");
    else
        UtilityFunctions::print("[drivetrain-regression] all assertions passed");
    return state.failures == 0;
}

} // namespace godot
