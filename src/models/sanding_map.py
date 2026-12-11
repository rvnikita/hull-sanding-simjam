"""sanding-map: a camera that shows the hull from above as the simjam-test service sands it.

Dark antifouling paint is grime still on the hull; it turns white where the pad has sanded it with
the force in band. The ring is the pad, green in the 5-20 N band, yellow out of it, red over 30 N.
It reads the state the task keeps in this module process (sanding.live), so it needs no attributes.
"""
import asyncio
from typing import ClassVar, List, Mapping, Optional, Sequence, Tuple

from google.protobuf.timestamp_pb2 import Timestamp
from typing_extensions import Self
from viam.components.camera import Camera
from viam.media.video import CameraMimeType, NamedImage
from viam.proto.app.robot import ComponentConfig
from viam.proto.common import ResourceName, ResponseMetadata
from viam.proto.component.camera import GetPropertiesResponse
from viam.resource.base import ResourceBase
from viam.resource.easy_resource import EasyResource
from viam.resource.types import Model, ModelFamily

from sanding import live


class SandingMap(Camera, EasyResource):
    MODEL: ClassVar[Model] = Model(ModelFamily("hackathons", "hull-sanding"), "sanding-map")

    @classmethod
    def new(cls, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]) -> Self:
        return super().new(config, dependencies)

    @classmethod
    def validate_config(cls, config: ComponentConfig) -> Tuple[Sequence[str], Sequence[str]]:
        return [], []

    async def get_images(
        self, *, filter_source_names: Optional[Sequence[str]] = None, **kwargs
    ) -> Tuple[List[NamedImage], ResponseMetadata]:
        captured = Timestamp()
        captured.GetCurrentTime()
        data = await asyncio.to_thread(live.render)
        return [NamedImage("color", data, CameraMimeType.JPEG)], ResponseMetadata(captured_at=captured)

    async def get_point_cloud(self, **kwargs) -> Tuple[bytes, str]:
        raise NotImplementedError("sanding-map is a 2D picture")

    async def get_properties(self, **kwargs) -> GetPropertiesResponse:
        return GetPropertiesResponse(supports_pcd=False)

    async def get_geometries(self, **kwargs):
        return []
