# hull-sanding-simjam: spec

Viam Sim Jam (2026-12-11) entry. A Viam Python module (`hackathons:hull-sanding`) exposing the
`simjam-test` generic service: `reset` / `run` / `status` DoCommands that test a force-controlled
sanding pass by a simulated UR5e on a random boat hull. User-facing docs: README.md.

## Map

| Path | Owns |
| --- | --- |
| `src/main.py` | Module entry point (template, unchanged) |
| `src/models/simjam_test.py` | The service: config/deps (`world`, `arm`, `force_torque`, `target_force_n`), DoCommand routing, run timing, `status` |
| `src/sanding/task.py` | `HullSanding`: reset (hull choice, pose jitter, grime map), run (strip raster, force loop), scoring |
| `src/sanding/live.py` | Live state the task writes and its top-view renderer (Pillow) |
| `src/models/sanding_map.py` | `sanding-map` camera: serves `live.render()` |
| `src/sanding/ur5e.py` | UR5e DH forward kinematics and damped-least-squares IK (pure numpy) |
| `src/sanding/hull.py` | Hull shape variants and surface height / normal |
| `scripts/make_hulls.py` | Writes `assets/hulls/*.stl` from `hull.py` |
| `scripts/local_run.py` | Runs `HullSanding` as a client against a machine, without the module |
| `machine-configs/mujoco.json` | The final machine config (boatyard mujoco-sim world + 5 hull props + scenery, UR5e, ePick pad, wrist F/T, scene-cam, sanding-map, service) |

## Contracts

- The sim is reached only through Viam APIs: world `reset`/`set_prop_pose`/`get_prop_pose`, arm
  `set_joint_targets_radians`/`get_joint_positions`/`move_to_joint_positions`, sensor
  `get_readings` (`force.z` in the tool frame; contact = `-force.z`) and `tare`.
- Hull props are named exactly as the keys of `HULLS` and must be non-fixed (fixed props can't be
  moved by `set_prop_pose`).
- Pass: grime removed ≥ 90%, force in 5–20 N ≥ 90% of contact ticks, peak < 30 N.

Decisions: docs/decisions.md.
