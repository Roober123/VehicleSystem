extends SceneTree

# Driving and robustness regressions that need real physics contacts.
# Usage: godot --headless --fixed-fps 120 --path project --script Test/vehicle_behavior.gd

const HZ := 120
const REDLINE_RPM := 7000.0

var failures := 0

func _initialize() -> void:
	call_deferred("_run")

func _run() -> void:
	Engine.physics_ticks_per_second = HZ
	var scene := Node3D.new()
	root.add_child(scene)
	current_scene = scene
	_add_floor()
	await _reverse_from_spawn()
	await _drive_at_speed()
	await _repeated_neutral()
	await _hard_landing()
	await _zero_rest_compression()
	await _removed_axle()
	await _freed_vehicle_leaves_nothing()
	print("[vehicle-behavior] ALL_DONE failures=", failures)
	quit(0 if failures == 0 else 1)

func _expect(condition: bool, label: String) -> void:
	if not condition:
		failures += 1
		push_error("[vehicle-behavior] FAIL: " + label)

func _ticks(count: int) -> void:
	for i in count:
		await physics_frame

func _add_floor() -> void:
	var shape := BoxShape3D.new()
	shape.size = Vector3(4000, 2, 4000)
	var collision := CollisionShape3D.new()
	collision.shape = shape
	var body := StaticBody3D.new()
	body.position.y = -1.0
	body.add_child(collision)
	current_scene.add_child(body)

func _make_vehicle(automatic: bool, drop_height := 0.0) -> Vehicle:
	var curve := Curve.new()
	curve.add_point(Vector2(0.0, 0.8))
	curve.add_point(Vector2(0.6, 1.0))
	curve.add_point(Vector2(1.0, 0.7))
	var engine := VehicleEngineData.new()
	engine.torque_curve = curve
	engine.idle_rpm = 800.0
	engine.redline_rpm = REDLINE_RPM
	engine.inertia = 0.3
	var gearbox := GearboxData.new()
	gearbox.gear_ratios = PackedFloat64Array([3.5, 2.2, 1.5, 1.1, 0.9])
	gearbox.final_drive = 3.5
	gearbox.clutch_max_torque = 600.0
	gearbox.auto_mode = automatic
	var suspension := SuspensionData.new()
	suspension.suspension_length = 0.5
	var config := VehicleConfig.new()
	config.engine_data = engine
	config.gearbox_data = gearbox
	config.suspension_data = suspension

	var vehicle := Vehicle.new()
	vehicle.mass = 1200.0
	vehicle.config = config
	var shape := BoxShape3D.new()
	shape.size = Vector3(1.6, 0.5, 3.8)
	var collision := CollisionShape3D.new()
	collision.shape = shape
	collision.position.y = 0.45
	vehicle.add_child(collision)
	for z in [1.3, -1.3]:
		var axle := Axle.new()
		axle.name = "Front" if z > 0.0 else "Rear"
		axle.position.z = z
		axle.drive_share = 0.5
		axle.tire_data = TireData.new()
		axle.differential_data = DifferentialData.new()
		for x in [-0.8, 0.8]:
			var wheel := Wheel.new()
			wheel.position.x = x
			axle.add_child(wheel)
		vehicle.add_child(axle)
	var telemetry := VehicleTelemetry.new()
	telemetry.name = "Telemetry"
	vehicle.add_child(telemetry)
	vehicle.position.y = 0.42 + drop_height
	current_scene.add_child(vehicle)
	return vehicle

func _telemetry(vehicle: Vehicle) -> VehicleTelemetry:
	return vehicle.get_node("Telemetry")

func _forward_speed(vehicle: Vehicle) -> float:
	return vehicle.linear_velocity.dot(vehicle.global_basis.z)

func _grounded_wheels(vehicle: Vehicle) -> int:
	var count := 0
	for axle in vehicle.get_children():
		if axle is Axle:
			for wheel in axle.get_children():
				count += int(wheel is Wheel and wheel.is_on_ground())
	return count

func _reverse_from_spawn() -> void:
	var vehicle := _make_vehicle(true)
	await _ticks(HZ)
	vehicle.set_brake_input(1.0)
	await _ticks(HZ * 3)
	_expect(_telemetry(vehicle).get_current_gear() == -1 and _forward_speed(vehicle) < -1.0,
		"automatic reverses straight from spawn")
	vehicle.free()

func _drive_at_speed() -> void:
	var vehicle := _make_vehicle(false)
	await _ticks(HZ)
	vehicle.linear_velocity = vehicle.global_basis.z * 45.0
	await _ticks(HZ / 2)
	vehicle.select_drive()
	var peak_rpm := 0.0
	for i in HZ:
		await physics_frame
		await process_frame
		peak_rpm = maxf(peak_rpm, _telemetry(vehicle).get_engine_rpm())
	_expect(_telemetry(vehicle).get_current_gear() > 1, "drive at speed selects a tall gear")
	_expect(peak_rpm < REDLINE_RPM, "drive at speed stays below the redline")
	_expect(_forward_speed(vehicle) > 38.0, "drive at speed does not brake the car hard")
	vehicle.free()

func _repeated_neutral() -> void:
	var vehicle := _make_vehicle(false)
	await _ticks(HZ)
	vehicle.select_drive()
	await _ticks(HZ)
	for i in HZ:
		vehicle.select_neutral()
		await physics_frame
	await process_frame
	_expect(_telemetry(vehicle).get_current_gear() == 0, "neutral held every tick engages")
	vehicle.free()

func _hard_landing() -> void:
	for height in [1.0, 2.0, 4.0]:
		var vehicle := _make_vehicle(false, height)
		await _ticks(HZ * 5)
		_expect(_grounded_wheels(vehicle) == 4 and vehicle.global_position.y > 0.2,
			"suspension recovers after a %.0f m drop" % height)
		vehicle.free()

func _zero_rest_compression() -> void:
	var vehicle := _make_vehicle(false)
	vehicle.config.suspension_data.rest_compression = 0.0
	_expect(vehicle.restart(), "zero rest compression is bounded")
	await _ticks(HZ)
	_expect(vehicle.global_position.is_finite() and vehicle.linear_velocity.is_finite(),
		"zero rest compression keeps the body finite")
	vehicle.free()

func _removed_axle() -> void:
	var vehicle := _make_vehicle(false)
	await _ticks(HZ / 2)
	vehicle.get_node("Front").queue_free()
	await _ticks(HZ / 2)
	_expect(vehicle.global_position.is_finite(), "vehicle survives losing an axle")
	_expect(vehicle.restart(), "vehicle restarts with its remaining axle")
	await _ticks(HZ / 2)
	vehicle.free()

func _freed_vehicle_leaves_nothing() -> void:
	var before := current_scene.get_child_count()
	for i in 3:
		var vehicle := _make_vehicle(false)
		await _ticks(10)
		vehicle.queue_free()
		await _ticks(3)
	_expect(current_scene.get_child_count() == before, "freed vehicles leave no nodes behind")
