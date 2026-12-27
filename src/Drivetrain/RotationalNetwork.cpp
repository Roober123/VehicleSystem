#include "RotationalNetwork.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace godot {

DifferentialSettings DifferentialSettings::from_resource(
		const Ref<DifferentialData> &data) {
	DifferentialSettings result;
	if (data.is_null())
		return result;
	result.mode = data->get_mode();
	result.preload_torque = data->get_preload_torque();
	result.power_lock_ratio = data->get_power_lock_ratio();
	result.coast_lock_ratio = data->get_coast_lock_ratio();
	result.slip_sensitive_gain = data->get_slip_sensitive_gain();
	result.max_lock_torque = data->get_max_lock_torque();
	return result;
}

real_t DifferentialSettings::capacity(real_t transmitted_torque,
		real_t carrier_velocity, real_t relative_slip) const {
	if (mode == DifferentialData::OPEN)
		return real_t{0.0};
	if (mode == DifferentialData::LOCKED)
		return std::numeric_limits<real_t>::infinity();
	// Torque along the direction of travel is power, against it is coast.
	const bool coasting =
			(transmitted_torque > real_t{0.0} && carrier_velocity < real_t{0.0}) ||
			(transmitted_torque < real_t{0.0} && carrier_velocity > real_t{0.0});
	const real_t lock_ratio = coasting ? coast_lock_ratio : power_lock_ratio;
	return std::min(max_lock_torque,
			preload_torque + lock_ratio * std::abs(transmitted_torque) +
					slip_sensitive_gain * std::abs(relative_slip));
}

bool RotationalNetwork::configure(RotationalBody &engine_body,
		const std::array<DrivenAxle, MAX_AXLES> &input_axles,
		std::size_t input_axle_count) {
	if (input_axle_count == 0 || input_axle_count > MAX_AXLES)
		return false;

	real_t share_sum = real_t{0.0};
	for (std::size_t i = 0; i < input_axle_count; ++i) {
		const DrivenAxle &axle = input_axles[i];
		if (axle.left == nullptr || axle.right == nullptr ||
				axle.left == axle.right || !(axle.share > real_t{0.0}))
			return false;
		share_sum += axle.share;
	}
	if (!std::isfinite(share_sum))
		return false;

	engine = &engine_body;
	axles = input_axles;
	axle_count = input_axle_count;
	for (std::size_t i = 0; i < axle_count; ++i)
		axles[i].share /= share_sum;
	clutch = ClutchTelemetry{};
	return true;
}

void RotationalNetwork::clear() {
	engine = nullptr;
	axles = {};
	axle_count = 0;
	clutch = ClutchTelemetry{};
}

real_t RotationalNetwork::get_shaft_speed() const {
	real_t speed = real_t{0.0};
	for (std::size_t i = 0; i < axle_count; ++i)
		speed += real_t{0.5} * axles[i].share *
				(axles[i].left->get_angular_velocity() +
						axles[i].right->get_angular_velocity());
	return speed;
}

void RotationalNetwork::add_shaft_torque(real_t torque) {
	for (std::size_t i = 0; i < axle_count; ++i) {
		const real_t wheel_torque = real_t{0.5} * axles[i].share * torque;
		axles[i].left->add_torque(wheel_torque);
		axles[i].right->add_torque(wheel_torque);
	}
}

void RotationalNetwork::solve(real_t dt, real_t signed_ratio,
		real_t clutch_capacity, real_t shaft_drag) {
	clutch = ClutchTelemetry{};
	if (axle_count == 0 || !std::isfinite(dt) || dt <= real_t{0.0})
		return;

	real_t shaft_torque = -shaft_drag * get_shaft_speed();
	add_shaft_torque(shaft_torque);
	if (signed_ratio != real_t{0.0})
		shaft_torque += solve_clutch(dt, signed_ratio, clutch_capacity);

	// Differentials run last: their capacity depends on the torque arriving at
	// the axle and on the wheel speeds after the clutch has acted.
	for (std::size_t i = 0; i < axle_count; ++i)
		solve_differential(axles[i], shaft_torque * axles[i].share, dt);
}

// Find the clutch torque that would remove all slip this substep, then limit it
// to what the clutch can carry. Returns the torque delivered to the shaft.
real_t RotationalNetwork::solve_clutch(real_t dt, real_t signed_ratio,
		real_t capacity) {
	real_t shaft_velocity = real_t{0.0};
	real_t shaft_inverse_inertia = real_t{0.0};
	for (std::size_t i = 0; i < axle_count; ++i) {
		const real_t weight = real_t{0.5} * axles[i].share;
		for (const RotationalBody *wheel : {axles[i].left, axles[i].right}) {
			shaft_velocity += weight * wheel->predict_angular_velocity(dt);
			shaft_inverse_inertia += weight * weight / wheel->get_inertia();
		}
	}

	const real_t slip = engine->predict_angular_velocity(dt) -
			signed_ratio * shaft_velocity;
	const real_t inverse_inertia = real_t{1.0} / engine->get_inertia() +
			signed_ratio * signed_ratio * shaft_inverse_inertia;
	const real_t requested = slip / (inverse_inertia * dt);
	const real_t transmitted = std::clamp(requested, -capacity, capacity);
	const real_t output = signed_ratio * transmitted;

	engine->add_torque(-transmitted);
	add_shaft_torque(output);

	clutch.present = true;
	clutch.requested_engine_torque = requested;
	clutch.transmitted_torque = transmitted;
	clutch.output_torque = output;
	clutch.slipping = transmitted != requested;
	clutch.slip = (requested - transmitted) * inverse_inertia * dt;
	return output;
}

// Move torque between the two wheels toward equal speed, up to the capacity.
// Both wheels share the axle's TireData and so have equal inertia, which keeps the
// axle's mean speed, and with it the solved clutch slip, unchanged.
void RotationalNetwork::solve_differential(const DrivenAxle &axle,
		real_t axle_torque, real_t dt) {
	const real_t left_velocity = axle.left->predict_angular_velocity(dt);
	const real_t right_velocity = axle.right->predict_angular_velocity(dt);
	const real_t slip = left_velocity - right_velocity;
	const real_t capacity = axle.differential.capacity(axle_torque,
			real_t{0.5} * (left_velocity + right_velocity), slip);
	const real_t inverse_inertia = real_t{1.0} / axle.left->get_inertia() +
			real_t{1.0} / axle.right->get_inertia();
	const real_t torque = std::clamp(slip / (inverse_inertia * dt), -capacity, capacity);
	axle.left->add_torque(-torque);
	axle.right->add_torque(torque);
}

} // namespace godot
