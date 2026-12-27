#pragma once

#include <array>
#include <cstddef>

#include "Drivetrain/RotationalBody.h"
#include "Resources/differential_data.h"

namespace godot {

/// Differential policy copied from DifferentialData during setup.
struct DifferentialSettings {
	DifferentialData::Mode mode = DifferentialData::OPEN;
	real_t preload_torque = real_t{0.0};
	real_t power_lock_ratio = real_t{0.0};
	real_t coast_lock_ratio = real_t{0.0};
	real_t slip_sensitive_gain = real_t{0.0};
	real_t max_lock_torque = real_t{0.0};

	static DifferentialSettings from_resource(const Ref<DifferentialData> &data);
	/// Largest torque the differential may move between its two wheels.
	real_t capacity(real_t transmitted_torque, real_t carrier_velocity,
			real_t relative_slip) const;
};

/// One driven two-wheel axle. `share` is a setup weight; configure() stores a
/// normalized copy.
struct DrivenAxle {
	RotationalBody *left = nullptr;
	RotationalBody *right = nullptr;
	real_t share = real_t{0.0};
	DifferentialSettings differential;
};

struct ClutchTelemetry {
	bool present = false;
	real_t requested_engine_torque = real_t{0.0};
	real_t transmitted_torque = real_t{0.0};
	real_t output_torque = real_t{0.0};
	real_t slip = real_t{0.0};
	bool slipping = false;
};

/// Couples the engine to the driven wheels through one clutch and one
/// differential per axle.
///
/// The driveshaft turns rigidly with the wheels, so it is not a simulated body:
/// its speed is the share-weighted mean of the driven wheel speeds.
class RotationalNetwork {
public:
	static constexpr std::size_t MAX_AXLES = 8;

	/// Stores the axles with shares normalized to sum to one. On failure the
	/// previous configuration is kept.
	bool configure(RotationalBody &engine_body,
			const std::array<DrivenAxle, MAX_AXLES> &input_axles,
			std::size_t input_axle_count);
	/// Drops every body reference. solve() then does nothing.
	void clear();

	std::size_t get_axle_count() const { return axle_count; }
	real_t get_shaft_speed() const;

	/// Adds this substep's clutch, shaft drag and differential torques to the
	/// bodies' pending torque. A zero ratio is neutral.
	void solve(real_t dt, real_t signed_ratio, real_t clutch_capacity,
			real_t shaft_drag = real_t{0.0});
	const ClutchTelemetry &get_clutch_telemetry() const { return clutch; }

private:
	RotationalBody *engine = nullptr;
	std::array<DrivenAxle, MAX_AXLES> axles{};
	std::size_t axle_count = 0;
	ClutchTelemetry clutch;

	void add_shaft_torque(real_t torque);
	real_t solve_clutch(real_t dt, real_t signed_ratio, real_t capacity);
	void solve_differential(const DrivenAxle &axle, real_t axle_torque, real_t dt);
};

} // namespace godot
