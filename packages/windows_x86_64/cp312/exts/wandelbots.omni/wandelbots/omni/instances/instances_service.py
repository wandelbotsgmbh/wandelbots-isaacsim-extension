from typing import Callable, Optional
import carb
import asyncio
import omni.kit.notification_manager as nm
from wandelbots.omni.instances.instances_api import NOVAInstancesAPI
from wandelbots.omni.instances.models import (
    NOVAInstance,
    NOVACustomInstance,
    NOVACloudInstance,
    NOVAControllerData,
    NOVACellData,
)
from wandelbots.omni.instances.stage_discovery import (
    filter_unknown_host_instances,
    list_cells_for_host,
)
from wandelbots.omni.instances.events import push_motion_group_connection_changed
from wandelbots.omni.manipulators import (
    get_motion_group_service,
    get_motion_group_configuration_from_prim,
    get_scene_motion_group_prim_paths,
    MotionGroupConfiguration,
    MotionStreamConfiguration,
)
from wandelbots.omni.nova_sdk.errors import NovaSdkError
from wandelbots.omni.nova_sdk.hosts import is_cloud_host, normalize_host, validate_host
from wandelbots.omni.nova_sdk.session import session
from pxr import Usd
from omni.kit.async_engine import run_coroutine

import isaacsim.core.utils.stage as stage_utils
from .instances_api import get_instances_api


def retarget_motion_group_configuration(
    prim: Usd.Prim,
    prim_path: str,
    instance: NOVAInstance,
    controller: NOVAControllerData,
    motion_group_name: str,
    use_external_joint_stream: Optional[bool] = None,
) -> MotionGroupConfiguration:
    """Configuration that points *prim* at the given instance motion group.

    An already connected prim keeps the settings that are the user's to make -
    enabled, response rate, and the joint stream source unless the caller picked
    one - because reconnecting it, for instance to recreate a deleted virtual
    controller, must not silently change how the robot runs. An unconfigured
    prim starts from the defaults.
    """
    existing = get_motion_group_configuration_from_prim(prim)
    # Robots ship with MotionGroupAPI applied but empty attributes, so the host
    # is what tells a previous connection from an unconfigured prim.
    if existing is None or not existing.motion_stream_configuration.host:
        return MotionGroupConfiguration(
            name=motion_group_name,
            prim_path=prim_path,
            motion_stream_configuration=MotionStreamConfiguration(
                host=instance.host,
                secure_connection=instance.is_secure_connection,
                cell=controller.cell_name,
                controller=controller.name,
                motion_group=motion_group_name,
                use_external_joint_stream=bool(use_external_joint_stream),
            ),
        )

    carb.log_info(
        f"Articulation at {prim_path} is already connected. "
        "Updating configuration to selected motion group"
    )
    existing.name = motion_group_name
    stream_config = existing.motion_stream_configuration
    stream_config.host = instance.host
    stream_config.secure_connection = instance.is_secure_connection
    stream_config.cell = controller.cell_name
    stream_config.controller = controller.name
    stream_config.motion_group = motion_group_name
    if use_external_joint_stream is not None:
        stream_config.use_external_joint_stream = use_external_joint_stream
    return existing


class NOVAInstancesService:
    def __init__(self):
        self._cloud_instances: list[NOVACloudInstance] = []
        self._custom_instances: list[NOVACustomInstance] = []
        self._instances_api = get_instances_api()
        self._connected_motion_groups: dict[str, MotionGroupConfiguration] = {}
        self._selected_articulations: dict[str, str] = {}

    def find_instance_by_host(self, host: str) -> Optional[NOVAInstance]:
        """The instance under *host*. A cloud host resolves to the cloud
        instance first: only that one can authenticate. Everything else looks in
        the custom instances first, so an on-prem lookup sends no portal
        request. A cloud lookup blocks on the portal; coroutines use
        ``find_instance_by_host_async``."""
        api = self._instances_api
        if not is_cloud_host(host):
            found = api.find_instance(host, include_cloud=False)
            if found is not None:
                return found
        api.get_cloud_instances()
        return api.find_instance(host)

    async def find_instance_by_host_async(self, host: str) -> Optional[NOVAInstance]:
        return await asyncio.to_thread(self.find_instance_by_host, host)

    def get_selected_articulation(self, identifier: str) -> Optional[str]:
        return self._selected_articulations.get(identifier, None)

    def set_selected_articulation(self, identifier: str, prim_path: str) -> None:
        self._selected_articulations[identifier] = prim_path
        carb.log_verbose(f"Selected articulation for {identifier} set to {prim_path}")

    def remove_selected_articulation(self, identifier: str) -> None:
        if identifier in self._selected_articulations:
            del self._selected_articulations[identifier]
            carb.log_verbose(f"Removed selected articulation for {identifier}")
        else:
            carb.log_verbose(
                f"No selected articulation found for {identifier} to remove."
            )

    def get_connected_motion_group(
        self, identifier: str
    ) -> Optional[MotionGroupConfiguration]:
        return self._connected_motion_groups.get(identifier, None)

    def clear_connected_motion_groups(self):
        self._connected_motion_groups.clear()
        carb.log_verbose("All connected motion groups cleared.")

    def add_to_connected_motion_groups(
        self, identifier: str, motion_group_config: MotionGroupConfiguration
    ) -> None:
        if identifier in self._connected_motion_groups:
            carb.log_verbose(
                f"Motion group with identifier {identifier} already exists, updating configuration."
            )
        self._connected_motion_groups[identifier] = motion_group_config
        carb.log_verbose(
            f"Connected motion group added: {identifier} at {motion_group_config.prim_path}"
        )

    def remove_from_connected_motion_group(self, identifier: str) -> None:
        if identifier in self._connected_motion_groups:
            del self._connected_motion_groups[identifier]
            carb.log_info(f"Disconnected motion group: {identifier}")
        else:
            carb.log_warn(
                f"Motion group with identifier {identifier} not found for disconnection."
            )

    def add_custom_instance(self, instance: NOVACustomInstance) -> None:
        """Keep *instance* in the custom instances, replacing one under the same
        host. Raises ValueError for an invalid host and NovaSdkError when the
        instances file cannot be written."""
        session().add_custom_instance(
            instance.host, instance.name, instance.is_secure_connection
        )
        carb.log_verbose(f"Custom instance added: {instance.host}")

    def sign_out(
        self, auth_config_id: str, callback: Optional[Callable[[], None]] = None
    ) -> None:
        carb.log_verbose("Signing out user - invalidating auth token")
        session().sign_out(auth_config_id)
        self._cloud_instances.clear()
        if callback:
            callback()

    def is_signed_in(self, auth_config_id: str) -> bool:
        """Reads the stored tokens only; never waits on the network."""
        return session().is_signed_in(auth_config_id)

    def remove_instance(
        self,
        instance: NOVACustomInstance,
        on_complete_fn: Optional[Callable[[], None]] = None,
    ) -> None:
        carb.log_verbose(f"Removing instance: {instance.name}")

        if instance.status == "running":

            def _done(_: asyncio.Future) -> None:
                carb.log_verbose(
                    f"Instance {instance.name} stopped. Proceeding to disconnect motion groups."
                )
                self._forget_custom_instance(instance)
                if on_complete_fn:
                    on_complete_fn()

            run_coroutine(self._disconnect_motion_groups(instance)).add_done_callback(
                _done
            )
        else:
            self._forget_custom_instance(instance)
            if on_complete_fn:
                on_complete_fn()

    def _forget_custom_instance(self, instance: NOVACustomInstance) -> None:
        try:
            session().remove_custom_instance(instance.host)
        except NovaSdkError as error:
            message = f"Failed to remove instance {instance.host}: {error}"
            carb.log_error(message)
            nm.post_notification(message, status=nm.NotificationStatus.WARNING)

    async def _disconnect_motion_groups(self, instance: NOVAInstance) -> None:
        motion_group_service = get_motion_group_service()
        prim_paths = motion_group_service.get_all_motion_group_prim_paths()
        carb.log_verbose(f"Prim paths for motion groups: {prim_paths}")

        for prim_path in prim_paths:
            carb.log_verbose(
                f"Checking motion group at {prim_path} for instance {instance.host}"
            )
            motion_group = motion_group_service.get_motion_group_configuration(
                prim_path
            )
            if not motion_group:
                continue

            if normalize_host(
                motion_group.motion_stream_configuration.host
            ) == normalize_host(instance.host):
                carb.log_verbose(
                    f"Removing motion group {prim_path} for instance {instance.host}"
                )
                try:
                    await motion_group_service.remove_motion_group(prim_path)
                    identifier = motion_group.identifier
                    self.remove_from_connected_motion_group(identifier)
                except Exception as e:
                    carb.log_error(f"Failed to remove motion group {prim_path}: {e}")

    def delete_motion_group(
        self,
        motion_group_config: MotionGroupConfiguration,
        callback: Optional[Callable[[bool], None]] = None,
    ) -> None:
        try:

            async def remove_motion_group_async():
                success = False
                try:
                    motion_group_service = get_motion_group_service()
                    await motion_group_service.remove_motion_group(
                        motion_group_config.prim_path
                    )
                    identifier = motion_group_config.identifier
                    self.remove_from_connected_motion_group(identifier)
                    push_motion_group_connection_changed(
                        host=motion_group_config.motion_stream_configuration.host,
                        cell=motion_group_config.motion_stream_configuration.cell,
                        controller=motion_group_config.motion_stream_configuration.controller,
                        motion_group=motion_group_config.motion_stream_configuration.motion_group,
                        prim_path=motion_group_config.prim_path,
                        action="disconnected",
                    )
                    success = True
                except Exception as e:
                    carb.log_error(
                        f"Failed to delete motion group at {motion_group_config.prim_path}: {e}"
                    )
                finally:
                    if callback:
                        callback(success)

            loop = asyncio.get_event_loop()
            asyncio.ensure_future(remove_motion_group_async(), loop=loop)
        except Exception as e:
            carb.log_error(
                f"Failed to delete motion group at {motion_group_config.prim_path}: {e}"
            )
            if callback:
                callback(False)

    def create_motion_group_from_nova(
        self,
        instance: NOVAInstance,
        controller: NOVAControllerData,
        motion_group_name: str,
        prim_path: str,
        use_external_joint_stream: Optional[bool] = None,
        callback: Optional[Callable[..., None]] = None,
    ) -> None:
        """Point the prim at the given motion group and open its stream.

        Pass ``use_external_joint_stream`` only when the user picked a joint
        stream source; leaving it out keeps the one the prim already carries.
        The callback is called with the outcome, and on failure with the reason
        as a second argument.
        """
        prim: Usd.Prim = stage_utils.get_current_stage().GetPrimAtPath(prim_path)
        try:
            if not prim_path:
                carb.log_warn("No articulation path provided for motion group creation")
                if callback:
                    callback(False)
                return

            motion_group_service = get_motion_group_service()
            if not motion_group_service:
                carb.log_error("Motion group service not available")
                if callback:
                    callback(False)
                return

            carb.log_verbose(
                f"Creating motion group '{motion_group_name}' assigned to '{prim_path}'"
            )

            motion_group_config = retarget_motion_group_configuration(
                prim=prim,
                prim_path=prim_path,
                instance=instance,
                controller=controller,
                motion_group_name=motion_group_name,
                use_external_joint_stream=use_external_joint_stream,
            )

            async def create_motion_group_async():
                identifier = motion_group_config.identifier
                try:
                    await motion_group_service.create_motion_group(
                        configuration=motion_group_config
                    )
                    self.add_to_connected_motion_groups(identifier, motion_group_config)
                    instance.is_reachable = True
                    instance.is_probed = True
                    push_motion_group_connection_changed(
                        host=instance.host,
                        cell=controller.cell_name,
                        controller=controller.name,
                        motion_group=motion_group_name,
                        prim_path=prim_path,
                        action="connected",
                    )
                    carb.log_verbose(
                        f"Successfully connected {identifier} to {prim_path}"
                    )
                    if callback:
                        callback(True)
                except Exception as e:
                    # Non-fatal: callers (e.g. the create-and-connect flow) retry
                    # this because a freshly created controller is briefly not
                    # pingable. Log as a warning and surface the real reason so an
                    # exhausted retry can show a meaningful message.
                    carb.log_warn(f"Failed to connect {identifier} to {prim_path}: {e}")
                    if callback:
                        callback(False, f"Failed to connect: {e}")

            loop = asyncio.get_event_loop()
            asyncio.ensure_future(create_motion_group_async(), loop=loop)

        except Exception as e:
            carb.log_error(f"Error creating motion group: {e}")
            if callback:
                callback(False)

    def custom_instance_from_input(self, text: str) -> NOVACustomInstance:
        """The custom instance a user typed: ``https://`` makes it secure,
        ``http://`` or no scheme plain. Raises ValueError for an empty host, a
        URL with a path or anything that is no host name or IP address."""
        host, secure = validate_host(text)
        return NOVACustomInstance(host=host, name=host, is_secure_connection=secure)

    def toggle_instance_status(
        self,
        auth_config_id: str,
        instance: NOVACloudInstance,
        callback: Callable[[], None] | None = None,
    ) -> None:
        # The status change is a blocking portal PUT (up to 10s); run it off the
        # Kit main thread so clicking start/stop doesn't freeze the UI, then invoke
        # the callback on completion.
        async def _run():
            failure = await asyncio.to_thread(
                self._instances_api.toggle_instance_status,
                auth_config_id,
                instance,
            )
            if failure is not None:
                nm.post_notification(failure, status=nm.NotificationStatus.WARNING)
            if callback:
                callback()

        run_coroutine(_run())

    @property
    def connected_motion_groups(self) -> dict[str, MotionGroupConfiguration]:
        return self._connected_motion_groups

    def find_connected_motion_group_by(
        self,
        prim_path: Optional[str] = None,
        host: Optional[str] = None,
        secured: Optional[bool] = None,
        cell: Optional[str] = None,
        controller: Optional[str] = None,
        motion_group: Optional[str] = None,
    ) -> list[MotionGroupConfiguration]:
        results = []
        for connected_motion_group in self._connected_motion_groups.values():
            if prim_path and connected_motion_group.prim_path != prim_path:
                continue
            stream_config = connected_motion_group.motion_stream_configuration
            # Normalized: callers pass NOVAInstance.host, which may carry a
            # scheme the stored host does not have.
            if host and normalize_host(stream_config.host) != normalize_host(host):
                continue
            if secured is not None and stream_config.secure_connection != secured:
                continue
            if cell and stream_config.cell != cell:
                continue
            if controller and stream_config.controller != controller:
                continue
            if motion_group and stream_config.motion_group != motion_group:
                continue
            results.append(connected_motion_group)

        return results

    def sync_connected_motion_groups_from_stage(self):
        # Rebuild the connection registry from the stage. Robots ship with
        # MotionGroupAPI applied but empty attrs; only treat a prim as connected
        # once it carries a real host, so the registry reflects actual connections
        # (assigned) and everything else stays discoverable as unassigned.
        try:
            self.clear_connected_motion_groups()
            for config in self.get_stage_motion_group_configurations():
                if config.motion_stream_configuration.host:
                    self.add_to_connected_motion_groups(config.identifier, config)
                    self.set_selected_articulation(config.identifier, config.prim_path)
        except Exception as e:
            carb.log_error(f"Failed to sync motion group connections: {e}")

    def get_stage_motion_group_configurations(self) -> list[MotionGroupConfiguration]:
        stage = stage_utils.get_current_stage()
        if stage is None:
            return []

        motion_group_configs: list[MotionGroupConfiguration] = []
        for prim_path in get_scene_motion_group_prim_paths(
            include_prims_without_api=False
        ):
            prim = stage.GetPrimAtPath(prim_path)
            config = get_motion_group_configuration_from_prim(prim)
            if config is not None:
                motion_group_configs.append(config)
        return motion_group_configs

    def list_stage_instances(
        self,
        known_hosts: set[str],
    ) -> list[NOVACustomInstance]:
        """Crawl the stage for prims with MotionGroupAPI whose host is not in
        *known_hosts* and return a `NOVACustomInstance` per unknown host."""
        motion_group_configs = self.get_stage_motion_group_configurations()
        instances = filter_unknown_host_instances(motion_group_configs, known_hosts)
        for inst in instances:
            carb.log_verbose(f"Discovered orphan instance from stage: {inst.host}")
        return instances

    def list_cells_from_stage(
        self,
        host: str,
    ) -> list[NOVACellData]:
        """Build cell / controller / motion-group data purely from the stage
        prims that reference *host*.  Used as a fallback when the NOVA
        instance is unreachable."""
        motion_group_configs = self.get_stage_motion_group_configurations()
        return list_cells_for_host(motion_group_configs, host)

    def find_stage_config_for_motion_group(
        self,
        host: str,
        cell: str,
        controller: str,
        motion_group: str,
    ) -> Optional[MotionGroupConfiguration]:
        """Return the stage configuration whose host, cell, controller and
        motion-group match the given values, or ``None``."""
        wanted_host = normalize_host(host)
        for config in self.get_stage_motion_group_configurations():
            sc = config.motion_stream_configuration
            if (
                normalize_host(sc.host) == wanted_host
                and sc.cell == cell
                and sc.controller == controller
                and sc.motion_group == motion_group
            ):
                return config
        return None

    @property
    def instances_api(self) -> NOVAInstancesAPI:
        return self._instances_api
