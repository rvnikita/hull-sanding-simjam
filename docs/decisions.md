# Decisions

## 2026-12-11 — MuJoCo, not Isaac Sim
**Decision:** Use viam-labs:mujoco-sim on the local Mac.
**Why:** It has a force_torque sensor (the whole test is about contact force) and runs on a laptop
CPU, so judges and newcomers need no cloud GPU. Isaac Sim had no force sensor.

## 2026-12-11 — Own IK and a 20 ms joint-target loop
**Decision:** Numpy DH FK + damped-least-squares IK, streaming `set_joint_targets_radians`.
**Why:** Force control needs a fast closed loop; `move_to_position` isn't supported by the sim arm
and the motion planner is far too slow for 50 Hz corrections.

## 2026-12-11 — Hulls are heavy non-fixed props, all five in the config
**Decision:** All five hull meshes are props (mass 30 kg); reset parks four out of reach and moves
one into place with a random offset and yaw.
**Why:** Props can't be added at runtime and fixed props can't be moved. Heavy keeps the hull from
being shoved by 10–20 N of pad force.

## 2026-12-11 — Hull friction 0.3 and a 48×48 mesh
**Decision:** `static_friction` 0.3 on the hulls; meshes generated at N = 48.
**Why:** Friction 1.5 caused stick-slip with 180–200 N spikes; a coarse mesh gave facet bumps.

## 2026-12-11 — ePick suction cup as the sanding pad
**Decision:** Mount the Robotiq ePick (TCP 130 mm) and treat its cup as a 44 mm pad.
**Why:** The sim has no sander asset; the ePick is a flat round end effector of the right size.

## 2026-12-11 — Score on ground truth the controller never sees
**Decision:** Grime is cleared using FK of the actual joints and the hull's true pose; the
controller plans only from the nominal drawing.
**Why:** Makes the test honest: an open-loop controller trusting the drawing fails it.
