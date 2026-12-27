# Rotational drivetrain flow

`RotationalNetwork` connects one engine to up to eight driven two-wheel axles
through one clutch and one differential per axle. `configure` copies the axles
once during setup; `solve` runs every substep on fixed arrays and does not
allocate or search the scene.

## Bodies

Each `RotationalBody` owns angular velocity, inertia, pending torque and drag.
Only the engine and the wheels are simulated bodies.

The driveshaft is not one. It turns rigidly with the wheels, so its speed is
always the share-weighted mean of the driven wheel speeds:

```text
shaft_speed = sum(share * (left + right) / 2)
```

Shares are normalized to sum to one, and there is no inter-axle differential.
`GearboxData.driveshaft_drag` is applied to the wheels as
`-drag * shaft_speed`, distributed by share. The gearbox and telemetry read the
same `shaft_speed`.

## One substep

`solve(dt, signed_ratio, clutch_capacity, shaft_drag)` does three things in
order. Each one adds torque to the bodies' pending torque, and
`predict_angular_velocity(dt)` includes everything already pending.

1. **Shaft drag** is added to the wheels.
2. **Clutch** (skipped in neutral, ratio zero). Find the torque that would make
   `engine = ratio * shaft` at the end of the substep, then limit it to what the
   clutch can carry:

   ```text
   slip        = engine - ratio * shaft                     (predicted speeds)
   inverse     = 1/I_engine + ratio^2 * sum((share/2)^2 / I_wheel)
   requested   = slip / (inverse * dt)
   transmitted = clamp(requested, -capacity, +capacity)
   ```

   The engine receives `-transmitted`; each wheel receives
   `ratio * transmitted * share / 2`. If the clamp was active, the clutch is
   slipping. Capacity is `clutch_max_torque` times the clutch engagement.
3. **Differentials.** For each axle, find the torque that would equalize its two
   wheels, limit it to the differential's capacity, and move it from the faster
   wheel to the slower one. Open has zero capacity, Locked has no limit, and
   Limited Slip uses preload, power/coast ratio, slip-sensitive gain and the
   maximum lock torque.

The order matters: differential capacity depends on the torque arriving at the
axle and on the wheel speeds after the clutch has acted.

`Vehicle::_integrate_forces` advances clutch logic, engine torque and tire
torques, calls `VehicleDrivetrain::solve_network`, and then integrates the engine
and the wheels.

### Example

An engine with inertia 0.5 turns at 100 rad/s. The car is at rest in a gear with
ratio 10, driving one axle whose wheels have inertia 1 each. With `dt = 0.01`:

```text
inverse   = 1/0.5 + 100 * (0.25/1 + 0.25/1) = 52
requested = 100 / (52 * 0.01)               = 192 Nm
```

A 150 Nm clutch slips: the engine loses 150 Nm and each wheel gains
`10 * 150 / 2 = 750 Nm`.

## Gear commands

- A repeated command never restarts its own shift.
- A new command during a shift continues from the current clutch position.
- `select_drive` picks the lowest forward gear that stays below the upshift
  point at the current speed.
- A manual downshift that would take the engine past its redline is ignored.
- In automatic, braking at a standstill selects reverse, also from neutral.

## Optional turbo

`VehicleDrivetrain` owns one `Turbo` value, and a valid
`VehicleConfig.turbo_data` resource enables it on the engine. With no turbo
resource, the engine keeps its naturally aspirated air-charge ratio of `1.0`.
`TurboData` exposes only `max_boost_bar` (bar above atmospheric, default
`1.0`), `full_boost_rpm` (RPM, default `3000`), and `lag_seconds` (seconds,
default `0.6`); response constants remain internal to the runtime. The
resource keeps values within usable bounds; setup copies them.
`Turbo::update` assumes its caller supplies a positive physics timestep.

For a valid configuration, the runtime maintains normalized shaft energy in
`[0, 1]` and delivered boost in bar. Each substep computes a normalized exhaust
target from effective throttle, normalized base-engine torque, and
`clamp(engine_rpm / full_boost_rpm, 0, 1)`. Base-engine load shapes spool below
the full-boost point, with its influence fading as the RPM ratio approaches
one. Sustained full throttle at `full_boost_rpm` therefore targets shaft energy
`1.0` and `max_boost_bar`, regardless of torque-curve shape.

Shaft energy approaches its target exponentially using `lag_seconds`; on lift,
its decay time doubles so stored energy persists briefly. The compressor target
is `max_boost_bar * shaft_energy^2`, while delivered boost uses separate
internal rise and rapid-vent time constants. Closing the throttle vents boost
much faster than shaft energy decays. The engine converts bounded boost to air
charge with `1.0 + 0.85 * boost_bar` and reuses the sampled base torque for the
same substep.

## Validation ownership

| Boundary | Checks |
| --- | --- |
| Resource setters | Replace non-finite values with the default and clamp the rest to a usable range, so inertias, ratios and capacities are always usable. |
| `VehicleSetupValidation` | Required resources, axle and wheel layout, at least one positive gear ratio, redline above idle. |
| `RotationalNetwork::configure` | 1-8 axles, two distinct wheels each, positive finite shares. A rejected call keeps the previous configuration. |
| `RotationalNetwork::solve` | Finite `dt > 0`. Otherwise the call does nothing. |

If an axle or wheel node leaves the vehicle, `clear` drops every wheel reference
and the vehicle stops simulating until `Vehicle.restart()`.
