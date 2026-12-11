"""The hull-sanding task: reset a random hull with random dirt, sand it under force control, score it.

Shared by the simjam-test service (src/models/simjam_test.py) and scripts/local_run.py.
Talks to the sim only through Viam APIs: an arm, a wrist force-torque sensor and the world.
"""
import asyncio
import math
import random
import time

import numpy as np

from .hull import HULLS, normal, surface_z
from .live import LIVE
from .ur5e import fk, ik

TOOL_Z = 0.130                  # sanding pad face, out of the flange (m)
PAD_R = 0.022                   # pad radius (m)
NOMINAL = (0.0, 0.5, 0.0)       # where the drawing says the hull sits (m, arm base frame)
PARK = (3.0, 3.0, 0.0)          # unused hulls wait here
HOME = [-math.pi / 2, -math.pi / 2, math.pi / 2, -math.pi / 2, -math.pi / 2, 0.0]
CELL = 0.01                     # dirt-map resolution (m)
EDGE = 0.03                     # unsanded margin round the patch (m)
STRIP = 0.03                    # strip spacing (m), under the pad's 44 mm so strips overlap
STEP = 0.004                    # path step per control tick (m)
TICK = 0.02                     # control period (s)
F_LO, F_HI, F_MAX = 5.0, 20.0, 30.0   # the force band (N) and the burn-through limit
PASS_CLEANED, PASS_IN_BAND = 0.90, 0.90


def quat_yaw(yaw):
    return [math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]


def yaw_of(q):
    w, x, y, z = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


class HullSanding:
    def __init__(self, arm, ft, world, logger=None):
        self.arm, self.ft, self.world, self.log = arm, ft, world, logger
        self.hull_name = None
        self.dirt = None        # bool grid [nu, nv]: True = dirty
        self.dirt0 = 0

    # ---------- reset ----------
    async def reset(self, seed=None):
        rng = random.Random(seed)
        await self.world.do_command({"command": "reset"})
        self.hull_name = rng.choice(sorted(HULLS))
        for name in HULLS:   # park every hull, then bring the chosen one in, a little off its drawing
            await self.world.do_command({"command": "set_prop_pose", "prop": name,
                                         "position": [PARK[0] + 2 * list(HULLS).index(name), PARK[1], 0.0],
                                         "orientation_wxyz": [1, 0, 0, 0]})
        dx, dy, dyaw = rng.uniform(-0.015, 0.015), rng.uniform(-0.015, 0.015), math.radians(rng.uniform(-5, 5))
        await self.world.do_command({"command": "set_prop_pose", "prop": self.hull_name,
                                     "position": [NOMINAL[0] + dx, NOMINAL[1] + dy, 0.0],
                                     "orientation_wxyz": quat_yaw(dyaw)})
        h = HULLS[self.hull_name]
        nu, nv = int((h["length"] - 2 * EDGE) / CELL), int((h["width"] - 2 * EDGE) / CELL)
        uu, vv = np.meshgrid(np.arange(nu), np.arange(nv), indexing="ij")
        self.dirt = np.zeros((nu, nv), bool)
        for _ in range(rng.randint(4, 7)):   # blobs of grime
            cu, cv, r = rng.uniform(0, nu), rng.uniform(0, nv), rng.uniform(3, 7)
            self.dirt |= (uu - cu) ** 2 + (vv - cv) ** 2 < r * r
        self.dirt0 = int(self.dirt.sum())
        LIVE.update(sanded=np.zeros_like(self.dirt))
        LIVE.update(hull=self.hull_name, dirt0=self.dirt.copy(), dirt=self.dirt.copy(), pad=None, force=0.0,
                    peak=0.0, in_band_pct=None, state="ready: send {\"command\": \"run\"}", summary="",
                    pad_r=PAD_R / CELL, band=(F_LO, F_HI, F_MAX))
        await asyncio.sleep(0.5)
        return {"reset": True, "hull": self.hull_name, "dirty_cells": self.dirt0,
                "offset_mm": [round(dx * 1000, 1), round(dy * 1000, 1)], "yaw_deg": round(math.degrees(dyaw), 1)}

    # ---------- helpers ----------
    async def _force(self):
        """Contact force pressing the pad back into the flange (N, positive = pressing)."""
        r = await self.ft.get_readings()
        return -float(r["force"]["z"])

    async def _send(self, q):
        await self.arm.do_command({"command": "set_joint_targets_radians", "values": [float(v) for v in q]})

    async def _joints(self):
        r = await self.arm.do_command({"command": "get_joint_positions_radians"})
        return np.array(r["values"], float)

    def _drawing_point(self, h, u, v, depth=0.0):
        """A point on the nominal hull surface (arm frame), pushed `depth` m into it, and the tool direction."""
        n = normal(h, u, v)
        p = np.array([NOMINAL[0] + u, NOMINAL[1] + v, NOMINAL[2] + surface_z(h, u, v)]) - depth * n
        return p, -n

    async def _true_frame(self):
        pose = (await self.world.do_command({"command": "get_prop_pose", "prop": self.hull_name}))["pose"]
        return np.array(pose["position"], float), yaw_of(pose["orientation_wxyz"])

    # ---------- run ----------
    async def run(self, target_force=12.0, force_control=True, gain=0.00003):
        if self.hull_name is None:
            await self.reset()
        h = HULLS[self.hull_name]
        hp, hyaw = await self._true_frame()          # ground truth, used only for scoring
        c, s = math.cos(-hyaw), math.sin(-hyaw)
        nu, nv = self.dirt.shape
        dirt = self.dirt.copy()
        LIVE.update(sanded=np.zeros_like(dirt))
        LIVE.update(hull=self.hull_name, dirt0=self.dirt.copy(), dirt=dirt, pad=None, force=0.0, peak=0.0,
                    in_band_pct=None, state="sanding", summary="", pad_r=PAD_R / CELL, band=(F_LO, F_HI, F_MAX))
        self.debug = []
        forces, contact_ticks, in_band, liftoffs, peak = [], 0, 0, 0, 0.0

        q = np.array(HOME)
        u0, u1 = -h["length"] / 2 + EDGE, h["length"] / 2 - EDGE
        vs = np.arange(-h["width"] / 2 + EDGE, h["width"] / 2 - EDGE + 1e-9, STRIP)
        # start above the first strip; tare with the pad hanging free
        p, d = self._drawing_point(h, u0, vs[0], depth=-0.06)
        q, _ = ik(p, d, q, TOOL_Z)
        await self.arm.move_to_joint_positions(_jp(q))
        await asyncio.sleep(0.3)
        await self.ft.do_command({"command": "tare"})

        for k, v in enumerate(vs):
            us = np.arange(u0, u1 + 1e-9, STEP) if k % 2 == 0 else np.arange(u1, u0 - 1e-9, -STEP)
            # hover over the strip's start, then come down until the pad feels the hull
            p, d = self._drawing_point(h, us[0], v, depth=-0.04)
            q, _ = ik(p, d, q, TOOL_Z, iters=60)
            await self._send(q); await asyncio.sleep(0.5)
            depth, f = -0.015, 0.0   # jump to just above the drawing; the hull is within ~10 mm of it
            p, d = self._drawing_point(h, us[0], v, depth)
            q, _ = ik(p, d, q, TOOL_Z, iters=60)
            await self._send(q); await asyncio.sleep(0.25)
            while f < 2.0 and depth < 0.03:
                depth += 0.0004
                p, d = self._drawing_point(h, us[0], v, depth)
                q, _ = ik(p, d, q, TOOL_Z, iters=30)
                await self._send(q); await asyncio.sleep(TICK)
                f = await self._force()
                self.debug.append(("descend", k, round(depth * 1000, 1), round(f, 1)))
            if force_control:   # touched: settle on the target force before moving off
                for _ in range(15):
                    f = await self._force()
                    depth += max(-0.0004, min(0.0004, gain * (target_force - f)))
                    p, d = self._drawing_point(h, us[0], v, depth)
                    q, _ = ik(p, d, q, TOOL_Z, iters=30)
                    await self._send(q); await asyncio.sleep(TICK)
            else:
                depth = 0.004   # trust the drawing: press 4 mm into where the hull should be
            in_contact = True
            strip_f = []
            for u in us:
                f = await self._force()
                if force_control:
                    step = gain * (target_force - f) if f > 0.5 else 0.0004
                    depth += max(-0.0004, min(0.0004, step))
                p, d = self._drawing_point(h, u, v, depth)
                q, _ = ik(p, d, q, TOOL_Z, iters=30)
                await self._send(q)
                await asyncio.sleep(TICK)
                peak = max(peak, f)
                if f > 25 or (in_contact and f <= 2.0):
                    self.debug.append(("strip", k, round(float(u) * 1000), round(depth * 1000, 1), round(f, 1)))
                forces.append(f)
                # live view: where the commanded pad is on the hull, in grid cells
                lp, _, _ = fk(q, TOOL_Z)
                rl = lp - hp
                LIVE["pad"] = ((c * rl[0] - s * rl[1] + h["length"] / 2 - EDGE) / CELL,
                               (s * rl[0] + c * rl[1] + h["width"] / 2 - EDGE) / CELL)
                LIVE["force"], LIVE["peak"] = f, peak
                if contact_ticks:
                    LIVE["in_band_pct"] = 100.0 * in_band / contact_ticks
                strip_f.append(round(f, 1))
                touching = f > 2.0
                if touching:
                    contact_ticks += 1
                    in_band += F_LO <= f <= F_HI
                if in_contact and not touching:
                    liftoffs += 1
                in_contact = touching
                if F_LO <= f <= F_HI:   # sanded: clear the dirt under the pad, in the hull's true frame
                    tp, _, _ = fk(await self._joints(), TOOL_Z)
                    rel = tp - hp
                    lu, lv = c * rel[0] - s * rel[1], s * rel[0] + c * rel[1]
                    iu, iv = (lu + h["length"] / 2 - EDGE) / CELL, (lv + h["width"] / 2 - EDGE) / CELL
                    r = PAD_R / CELL
                    a0, a1 = max(0, int(iu - r)), min(nu, int(iu + r) + 1)
                    b0, b1 = max(0, int(iv - r)), min(nv, int(iv + r) + 1)
                    if a0 < a1 and b0 < b1:
                        gu, gv = np.meshgrid(np.arange(a0, a1), np.arange(b0, b1), indexing="ij")
                        under = (gu - iu) ** 2 + (gv - iv) ** 2 <= r * r
                        dirt[a0:a1, b0:b1] &= ~under
                        LIVE["sanded"][a0:a1, b0:b1] |= under
            self.debug.append(("trace", k, round(float(v) * 1000), strip_f))
            # lift off before the next strip
            p, d = self._drawing_point(h, us[-1], v, depth=-0.04)
            q, _ = ik(p, d, q, TOOL_Z, iters=60)
            await self._send(q); await asyncio.sleep(0.4)

        LIVE["pad"], LIVE["force"] = None, 0.0
        await self.arm.move_to_joint_positions(_jp(np.array(HOME)))
        cleaned = 1 - dirt.sum() / max(1, self.dirt0)
        band = in_band / max(1, contact_ticks)
        passed = bool(cleaned >= PASS_CLEANED and band >= PASS_IN_BAND and peak < F_MAX)
        why = []
        if cleaned < PASS_CLEANED: why.append(f"only {cleaned:.0%} of the grime removed")
        if band < PASS_IN_BAND: why.append(f"force in {F_LO:.0f}-{F_HI:.0f} N only {band:.0%} of contact time")
        if peak >= F_MAX: why.append(f"peak {peak:.0f} N would burn through the gelcoat")
        summary = (f"{self.hull_name}: {cleaned:.0%} of grime removed, force in band {band:.0%}, peak {peak:.1f} N"
                   + ("" if passed else " - FAIL: " + "; ".join(why)))
        LIVE.update(state="PASS" if passed else "FAIL", summary=summary, in_band_pct=100.0 * band, peak=peak)
        return {"passed": passed, "summary": summary, "metrics": {
            "hull": self.hull_name, "grime_removed_pct": round(float(100 * cleaned), 1),
            "force_in_band_pct": round(float(100 * band), 1), "peak_force_n": round(float(peak), 2),
            "mean_contact_force_n": round(float(np.mean([f for f in forces if f > 2.0] or [0])), 2),
            "liftoffs": liftoffs, "strips": len(vs), "target_force_n": target_force,
            "force_control": force_control}}


def _jp(q):
    from viam.proto.component.arm import JointPositions
    return JointPositions(values=[math.degrees(v) for v in q])
