#!/usr/bin/env python3
"""Run the task from your laptop against a machine, without the module: handy while developing.

    venv/bin/python scripts/local_run.py [--address localhost:8080] [--seed 3] [--no-force-control]
"""
import argparse
import asyncio
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))
from viam.components.arm import Arm  # noqa: E402
from viam.components.generic import Generic  # noqa: E402
from viam.components.sensor import Sensor  # noqa: E402
from viam.robot.client import RobotClient  # noqa: E402
from viam.rpc.dial import DialOptions  # noqa: E402

from sanding.task import HullSanding  # noqa: E402


async def main(a):
    robot = await RobotClient.at_address(a.address, RobotClient.Options(
        dial_options=DialOptions(insecure=True, disable_webrtc=True)))
    t = HullSanding(Arm.from_robot(robot, "arm"), Sensor.from_robot(robot, "wrist-ft"),
                    Generic.from_robot(robot, "sim-world"))
    print(await t.reset(a.seed))
    r = await t.run(target_force=a.force, force_control=not a.no_force_control)
    print(r)
    if a.debug:
        for row in t.debug: print(row)
    await robot.close()
    return r["passed"]


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--address", default="localhost:8080")
    ap.add_argument("--seed", type=int)
    ap.add_argument("--force", type=float, default=12.0)
    ap.add_argument("--no-force-control", action="store_true")
    ap.add_argument("--debug", action="store_true")
    sys.exit(0 if asyncio.run(main(ap.parse_args())) else 1)
