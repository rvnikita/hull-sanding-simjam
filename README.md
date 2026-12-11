# Hull Sanding: a force-controlled sanding test for a UR5e

A UR5e with a wrist force-torque sensor sands a section of a boat hull. Every `reset` picks one
of five hull shapes (deep-V, shallow, round, heavy rocker, flat), puts it a little off where the
drawing says it is (±15 mm, ±5° yaw), and smears random patches of grime on it. `run` sands the
hull in overlapping strips and holds the pad at 12 N by feel, not by trusting the drawing.

**A passing run** removes at least 90% of the grime, keeps the pad force between 5 and 20 N for at
least 90% of the contact time, and never presses above 30 N, which would burn through the gelcoat.
Turn force control off (`"force_control": false`) and the same arm follows the drawing blindly: it
digs in, skips patches and FAILs.

| Watch it: `scene-cam` | Watch the score: `sanding-map` |
| --- | --- |
| ![The UR5e in a boatyard with an upturned dinghy on sawhorses](docs/img/scene.jpg) | ![Top view mid-run: blue grime left, white sanded strips, the pad ring green with force in band](docs/img/sanding-map.jpg) |

- Simulator: MuJoCo on a laptop ([viam-labs:mujoco-sim](https://app.viam.com/module/viam-labs/mujoco-sim))
- Module: [`hackathons:hull-sanding`](https://app.viam.com/module/hackathons/hull-sanding)
- Team: Hull Sanding
- Video: TODO

Why it's useful: sanding, polishing, grinding and deburring are all "press this hard while you
follow a surface you only roughly know". This is a reusable pass/fail test for any force
controller you write for a Viam arm, with real-world failure modes (lift-off, gouging,
missed patches) scored for you.

## Run it

You need a Viam account and a computer that can run `viam-server` (macOS on Apple silicon or
Linux x86-64). No GPU.

1. In the [Viam app](https://app.viam.com), create a machine and follow its setup instructions to
   install and start `viam-server` on your computer.
2. Open the machine's **CONFIGURE** tab, switch to **JSON**, paste the whole of
   [`machine-configs/mujoco.json`](machine-configs/mujoco.json), and **Save**.
3. Wait for the modules to download and start. Open **LOGS**: the first start takes 1 to 3
   minutes (the MuJoCo module installs its Python environment and fetches the five hull meshes
   from this repo). It's ready when every resource on the **CONFIGURE** tab shows no error.
4. On the **CONTROL** tab, turn on two cameras: `scene-cam` (the arm in the boatyard) and
   `sanding-map` (a live top view of the hull: **blue** is grime left, **white** is sanded, the
   **ring** is the pad, green while the force is in the 5-20 N band, yellow out of it, red over 30 N,
   with the score underneath).

## Run the task

Send these to the `simjam-test` **service**: on the **CONFIGURE** tab, click `simjam-test` under
**Services** and open the **TEST** section at the bottom of its card. (Not `sim-world`'s box: the
sim's own components have DoCommand boxes too and answer "unknown command".)

| Command | Returns |
| --- | --- |
| `{"command": "reset"}` | `{"reset": true, "hull": "...", "dirty_cells": N, "offset_mm": [x, y], "yaw_deg": a}` |
| `{"command": "reset", "seed": 3}` | The same, repeatable: one seed always gives the same hull, pose and grime |
| `{"command": "run"}` | `{"passed": true or false, "summary": "...", "metrics": {...}}` |
| `{"command": "status"}` | The last `run` result |

A run takes about 80 seconds; watch `sanding-map` turn white. A passing summary looks like:

```
hull_deep_v: 100% of grime removed, force in band 99%, peak 24.0 N
```

Metrics: `hull`, `grime_removed_pct`, `force_in_band_pct`, `peak_force_n`,
`mean_contact_force_n`, `liftoffs`, `strips`, `target_force_n`, `force_control`, `run_time_s`.

### Make it fail

| Send to `run` | What happens |
| --- | --- |
| `{"command": "run", "force_control": false}` | Follows the CAD drawing, ignores the sensor. The hull isn't where the drawing says, so the pad gouges it or floats over it: e.g. `35% of grime removed, force in band 22%, peak 85.6 N - FAIL` |
| `{"command": "run", "target_force_n": 30}` | Presses too hard: `0% of grime removed, force in band 0%, peak 39.8 N - FAIL` |
| `{"command": "run", "target_force_n": 3}` | Too light: `78% of grime removed, force in band 17%, peak 8.2 N - FAIL` |

Send `reset` between runs to get a new hull and fresh grime.

## How it works

The task is in [`src/sanding/task.py`](src/sanding/task.py), wired to the service in
[`src/models/simjam_test.py`](src/models/simjam_test.py).

- **Reset** resets the MuJoCo world, parks the four unused hulls out of reach, places the chosen
  hull with a random offset and yaw (`set_prop_pose`), and draws 4 to 7 random grime blobs on a
  1 cm grid.
- **Run** plans strips 30 mm apart (the pad is 44 mm wide) along the hull, from the *nominal*
  drawing. For each strip it hovers, comes down slowly until the wrist sensor feels 2 N, settles on
  the target force, then moves along the strip every 20 ms. Each tick it moves the pad deeper or
  shallower along the surface normal in proportion to the force error (clamped to 0.4 mm per tick).
  Inverse kinematics is a small damped-least-squares solver for the UR5e
  ([`src/sanding/ur5e.py`](src/sanding/ur5e.py)), driving the arm with the sim arm's
  `set_joint_targets_radians`.
- **sanding-map** ([`src/models/sanding_map.py`](src/models/sanding_map.py),
  [`src/sanding/live.py`](src/sanding/live.py)) is a camera served by this module: it draws the
  task's live state (grime grid, sanded cells, pad position and force, score) as a JPEG, because
  the sim can't recolour a hull while it runs.
- **Scoring** uses ground truth the controller never sees: the hull's real pose from the world,
  and the pad's position from the arm's actual joints. A grime cell counts as sanded only when
  the pad is over it with the force in band.

The hulls are closed, convex meshes generated by [`scripts/make_hulls.py`](scripts/make_hulls.py)
from the shapes in [`src/sanding/hull.py`](src/sanding/hull.py): a V (deadrise), flare and rocker,
like the bottom of a small boat.

## What can go wrong

- **`run` with no `reset` first** resets with a random seed itself.
- **DoCommand box times out**: a run takes about 80 seconds. If your client gives up sooner, send
  `{"command": "status"}` afterwards for the result.
- **Hull meshes fail to download**: the config fetches them from
  `raw.githubusercontent.com/rvnikita/hull-sanding-simjam`. Without internet access, clone this
  repo and point each prop's `mesh` at the local `assets/hulls/*.stl` path instead.
- **Speed**: the arm's `max_joint_deg_s` is 60 in the config. Raising it doesn't make the run
  faster; the 20 ms control tick sets the pace.

## Run it without the module

To try changes to the task without publishing the module, run it as a client against a machine
with the same config minus the `simjam-test` service:

```
./setup.sh
venv/bin/python scripts/local_run.py --address localhost:8080 --seed 2
venv/bin/python scripts/local_run.py --seed 3 --no-force-control
```

## Assets

The five hull meshes in [`assets/hulls`](assets/hulls) are generated by
`scripts/make_hulls.py` (Apache-2.0, this repo). The UR5e and Robotiq ePick models come with the
[mujoco-sim module](https://github.com/viam-labs/viam-mujoco-sim).

## Develop

| Do | Command, from this directory |
| --- | --- |
| Register the module (once) | `viam module create --name hull-sanding --public-namespace hackathons`, then `viam module update` |
| Publish a version | `viam module build start --version 0.0.1 --from-source --wait` |
| Hot reload onto one machine | `viam module reload --part-id <part id>` |
| Build locally | `./setup.sh && ./build.sh` |
| Regenerate hull meshes | `venv/bin/python scripts/make_hulls.py` |

## License

Apache-2.0. See [LICENSE](LICENSE).
