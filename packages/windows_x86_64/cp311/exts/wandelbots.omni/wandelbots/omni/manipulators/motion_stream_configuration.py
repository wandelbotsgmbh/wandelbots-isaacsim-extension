from functools import cached_property
from typing import Literal
import urllib.parse
import carb
import wandelbots_api_client.v2 as wb_v2
from wandelbots.omni.utils.api import ApiConfiguration
from pydantic import BaseModel, Field, model_validator
from wandelbots.omni.utils.api import get_api_client_from_config
from wandelbots.omni.instances.instances_api import get_instances_api
from wandelbots.omni.nova_sdk.hosts import normalize_host


class MotionStreamConfiguration(BaseModel):
    host: str = Field(
        json_schema_extra={"example": "https://xyz.instance.wandelbots.io"},
        description="NOVA instance origin. May include protocol (http:// or https://).",
    )
    secure_connection: bool = Field(
        default=False, description="Wether connection to NOVA instance is secure"
    )

    @model_validator(mode="after")
    def _sanitize_host(self) -> "MotionStreamConfiguration":
        parsed = urllib.parse.urlparse(self.host)
        if parsed.scheme not in ("http", "https"):
            return self
        if (parsed.scheme == "https") != self.secure_connection:
            carb.log_warn(
                f"Host protocol '{parsed.scheme}://' does not match "
                f"secure_connection={self.secure_connection}. "
                "Please check the 'secure_connection' parameter."
            )
        self.host = normalize_host(self.host)
        return self

    cell: str = Field(json_schema_extra={"example": "cell"})
    motion_group: str = Field(json_schema_extra={"example": "0@ur10e"})
    # Unset reads as the empty string, the same marker is_connectable and the
    # rest of the code already treat as "not configured". It used to default to
    # None, which every reader of this field would have passed straight into a
    # request URL or into Usd.Attribute.Set, where it raises.
    controller: str = Field(
        default="",
        json_schema_extra={"example": "ur10e"},
        description="Id of controller. A of <A>@<B> is used if motion group has this format",
    )
    # 8 ms is the slowest rate the playback follows without delay; a slower
    # stream is played late by the difference. Robots connected earlier keep
    # the rate their prim stores.
    response_rate: int = Field(
        default=8, description="Milliseconds between two motion stream messages"
    )
    use_external_joint_stream: bool = Field(
        default=False,
        description="If true the robot will use the external joint stream endpoint to synchronize its articulation state with Wandelbots NOVA.",
    )

    @cached_property
    def motion_group_id(self):
        return self.motion_group.split("@")[0]

    @property
    def is_connectable(self) -> bool:
        """True only when host, cell, controller and motion_group are all set.

        A prim may carry MotionGroupAPI with empty attributes (e.g. stale schema
        left in the stage). Such a configuration must not be streamed.
        """
        return all(
            bool(value)
            for value in (self.host, self.cell, self.controller, self.motion_group)
        )

    def get_api_configuration(self, version: Literal["v2"] = "v2") -> ApiConfiguration:
        """Waits only when the token has to be refreshed or the instances
        listed for the first time; a stored token that stays valid is used at
        once. Coroutines use ``get_api_configuration_async``."""
        return ApiConfiguration(
            host=self.host,
            secure_connection=self.secure_connection,
            access_token=get_instances_api().get_auth_token_from_host(
                self.host, secure=self.secure_connection
            ),
            version=version,
        )

    async def get_api_configuration_async(
        self, version: Literal["v2"] = "v2"
    ) -> ApiConfiguration:
        """``get_api_configuration`` for coroutines: a token lookup that lists
        the cloud instances or refreshes a token runs on a worker thread, not
        on the event loop."""
        return ApiConfiguration(
            host=self.host,
            secure_connection=self.secure_connection,
            access_token=await get_instances_api().get_auth_token_from_host_async(
                self.host, secure=self.secure_connection
            ),
            version=version,
        )

    def get_api_client(self) -> wb_v2.ApiClient:
        return get_api_client_from_config(self.get_api_configuration())
