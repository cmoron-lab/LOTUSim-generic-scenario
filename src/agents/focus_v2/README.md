# focus_v2 — Focus V2 sailboat helmsman

A closed-loop **helmsman** for the Focus V2 sailboat model (in the core,
`assets/models/focus_v2`). It is the project's first **wind-driven, control-surface,
closed-loop** agent — `lrauv_propeller` is open-loop on a thruster; this one trims a
**sail** and steers a **rudder** to sail up to a race mark and **round it**.

## What it does

`focus_v2.helmsman` reads the vessel pose from Gazebo
(`/world/<world>/dynamic_pose/info`, gz-transport) and publishes set-points on
`/<world>/vessel_cmd_array` as the JSON signals **`mainsail(sheet)`** and
**`rudder(helm)`** (radians), which the core `physics_engine_interface` forwards to
the xdyn co-simulation.

- **Rudder**: P-controller on the course error toward the mark, clamped below the
  rudder's stall angle. Approaches the mark, then steers tangentially around it,
  sweeping an arc, then exits.
- **Sail**: trimmed by the apparent-wind angle off the course to sit near the sail's
  best lift angle, eased when the boat heels (depower in the puffs).

All gains are ROS 2 parameters (`mark_x/mark_y`, `round_radius`, `kp`, `helm_sign`,
`wind_from_deg`, …) — see `helmsman.py`. They are tuned to the **estimated** xdyn
model coefficients, not to the real boat.

## Run the demo (headless co-simulation)

Requires the matching core (the `focus_v2` model + `focus_v2_demo.world`, and the
quaternion / control-surface engine fixes). With an xdyn co-sim server and Gazebo
running the demo world (see `scripts/run_demo.sh`):

```bash
ros2 run focus_v2 helmsman           # or: python3 -m focus_v2.helmsman
```

**Real-behaviour proof:** under headless xdyn + Gazebo the boat sails from the start
up to the mark and rounds it — **closest approach 0.20 m** (the buoy radius is
0.15 m), sweeping ~108° around it, then sails on. No tank-validated hydro.

## Follow-up — full scenario integration

`scenario_launch.sh --config <x>.json` spawns agents through `simulation_run`'s
`Agent.lotus_param()` / `utils.generate_lotus_param()`, which today emits only
`<thrusters>`. Wiring `focus_v2` in as a first-class scenario agent needs
`generate_lotus_param()` to also emit the `<control_surfaces>` block (the core plugin
already parses it). Until then, run the helmsman as the standalone node above.
