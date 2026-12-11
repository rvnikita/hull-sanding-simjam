"""The simjam-test service for hull sanding: reset a random hull with random grime, sand it under
force control, and report PASS or FAIL.

Judges and the Sim Jam check script send this service three DoCommands:

    {"command": "reset"}   -> {"reset": true}
    {"command": "run"}     -> {"passed": true, "summary": "<one line>", "metrics": {...}}
    {"command": "status"}  -> the last run's result

Write your task in `run_task`, and anything your scene needs before a run in
`reset`. Add attributes and dependencies as your scene needs them.
"""

import time
from typing import ClassVar, Mapping, Optional, Sequence, Tuple

from typing_extensions import Self
from viam.components.arm import Arm
from viam.components.generic import Generic as GenericComponent
from viam.components.sensor import Sensor
from viam.logging import getLogger
from viam.proto.app.robot import ComponentConfig
from viam.proto.common import ResourceName
from viam.resource.base import ResourceBase
from viam.resource.easy_resource import EasyResource
from viam.resource.types import Model, ModelFamily
from viam.services.generic import Generic
from viam.utils import ValueTypes, struct_to_dict

from sanding.task import HullSanding

LOGGER = getLogger(__name__)


class SimJamTest(Generic, EasyResource):
    # The middle part is your module's name. scripts/rename.py sets it here, in meta.json and in the machine configs.
    MODEL: ClassVar[Model] = Model(ModelFamily("hackathons", "hull-sanding"), "simjam-test")

    world: GenericComponent
    task: HullSanding
    last_result: Optional[dict] = None
    target_force: float = 12.0

    @classmethod
    def new(cls, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]) -> Self:
        resource = super().new(config, dependencies)
        resource.reconfigure(config, dependencies)
        return resource

    @classmethod
    def validate_config(cls, config: ComponentConfig) -> Tuple[Sequence[str], Sequence[str]]:
        """Check the attributes and return the names of the resources this service depends on.

        viam-server starts the required dependencies first and passes them to
        `new` and `reconfigure`. TODO: add your arm, gripper, camera, ...
        """
        attrs = struct_to_dict(config.attributes)
        world = str(attrs.get("world", "sim-world"))
        arm = str(attrs.get("arm", "arm"))
        ft = str(attrs.get("force_torque", "wrist-ft"))
        return [world, arm, ft], []

    def reconfigure(self, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]) -> None:
        attrs = struct_to_dict(config.attributes)
        world = str(attrs.get("world", "sim-world"))
        self.world = dependencies[GenericComponent.get_resource_name(world)]
        arm = dependencies[Arm.get_resource_name(str(attrs.get("arm", "arm")))]
        ft = dependencies[Sensor.get_resource_name(str(attrs.get("force_torque", "wrist-ft")))]
        self.target_force = float(attrs.get("target_force_n", 12.0))
        self.task = HullSanding(arm, ft, self.world, LOGGER)

    async def reset(self, seed: Optional[int] = None) -> dict:
        """Arm home, a random hull at a slightly random pose, fresh random grime."""
        self.last_result = None
        return await self.task.reset(seed)

    async def run_task(self, target_force: Optional[float] = None, force_control: bool = True) -> dict:
        """Sand the hull strip by strip, holding the pad force, then score grime removed and force."""
        return await self.task.run(target_force=target_force or self.target_force, force_control=force_control)

    async def run(self, target_force: Optional[float] = None, force_control: bool = True) -> dict:
        """Run the task once, time it, and keep the result for `status`."""
        start = time.monotonic()
        try:
            result = await self.run_task(target_force, force_control)
        except Exception as e:
            LOGGER.exception("run_task failed")
            result = {"passed": False, "summary": f"run_task raised {type(e).__name__}: {e}", "metrics": {}}
        result.setdefault("metrics", {})["run_time_s"] = round(time.monotonic() - start, 2)
        self.last_result = result
        return result

    async def status(self) -> dict:
        """The result of the last run."""
        return self.last_result or {"passed": False, "summary": "no run yet", "metrics": {}}

    async def do_command(
        self,
        command: Mapping[str, ValueTypes],
        *,
        timeout: Optional[float] = None,
        **kwargs,
    ) -> Mapping[str, ValueTypes]:
        cmd = command.get("command")
        if cmd == "reset":
            seed = command.get("seed")
            return await self.reset(int(seed) if seed is not None else None)
        if cmd == "run":
            tf = command.get("target_force_n")
            return await self.run(float(tf) if tf is not None else None, bool(command.get("force_control", True)))
        if cmd == "status":
            return await self.status()
        raise ValueError(f"Unknown command {cmd!r}. Use reset, run or status.")
