"""NOVA instances: which exist, which provider's token each takes, and their
cells.

The custom instances, the cloud listing and the token of each host come from
nova-sim-sdk through the session; the cells from ``cell_discovery``.
"""

import asyncio
import threading
from typing import Optional

import carb
import wandelbots_api_client.v2 as wb_v2

from wandelbots.omni.instances import cell_discovery
from wandelbots.omni.instances.models import (
    NOVACellData,
    NOVACloudInstance,
    NOVACustomInstance,
    NOVAInstance,
)
from wandelbots.omni.nova_sdk.errors import NovaSdkError
from wandelbots.omni.nova_sdk.session import session
from wandelbots.omni.utils.api import ApiConfiguration


class NOVAInstancesAPI:
    def __init__(self):
        # Held by the lazy first listing, so concurrent lookups do not start a
        # second blocking one (see _load_providers_once).
        self._first_listing = threading.Lock()

    # -- which provider's token a host takes ---------------------------------

    def get_auth_config_id_from_host(self, host: str) -> Optional[str]:
        self._load_providers_once()
        return session().provider_of_host(host)

    def get_auth_token_from_host(self, host: str, *, secure: bool) -> Optional[str]:
        """The token of the provider that listed *host*; None for a host that
        takes none or a plain connection. A stored token that stays valid is
        returned at once. Otherwise this blocks on a refresh, and off the main
        thread on a listing, so coroutines use
        ``get_auth_token_from_host_async``."""
        if not secure:
            return None
        stored = session().stored_token_for_host(host)
        if stored is not None:
            return stored
        self._load_providers_once()
        return session().token_for_host(host, secure)

    async def get_auth_token_from_host_async(
        self, host: str, *, secure: bool
    ) -> Optional[str]:
        if not secure:
            return None
        stored = session().stored_token_for_host(host)
        if stored is not None:
            return stored
        # The first listing is a blocking portal request per provider.
        await asyncio.to_thread(self._load_providers_once)
        return await session().token_for_host_async(host, secure)

    def _load_providers_once(self) -> None:
        # List only while no listing ever completed. The listing issues a
        # *blocking* portal request per signed-in provider. Once loaded, a host
        # that is still missing is simply not an instance - e.g. one that only
        # exists in the stage - and listing again cannot resolve it. The SDK's
        # token lookup does not wait for a listing in flight, so a worker
        # thread waits for it here.
        if session().providers_loaded:
            return
        # Kit's main thread never lists, not even after a sign-in or sign-out
        # dropped the listing; it answers from what is known until a worker
        # thread or the instances window lists again.
        if threading.current_thread() is threading.main_thread():
            return
        with self._first_listing:
            if not session().providers_loaded:
                self.get_cloud_instances()

    def create_api_client_for_instance(
        self, instance: NOVAInstance
    ) -> Optional[wb_v2.ApiClient]:
        if isinstance(instance, NOVACloudInstance):
            token = self.get_auth_token_from_host(
                instance.host, secure=instance.is_secure_connection
            )
            return instance.create_api_client(token=token)
        return instance.create_api_client()

    async def create_api_client_for_instance_async(
        self, instance: NOVAInstance
    ) -> Optional[wb_v2.ApiClient]:
        return await asyncio.to_thread(self.create_api_client_for_instance, instance)

    def get_api_configuration_for_instance(
        self, instance: NOVAInstance
    ) -> ApiConfiguration:
        return ApiConfiguration(
            host=instance.host,
            secure_connection=instance.is_secure_connection,
            access_token=self.get_auth_token_from_host(
                instance.host, secure=instance.is_secure_connection
            ),
        )

    # -- which instances exist -------------------------------------------------

    def get_cloud_instances(self) -> dict[str, list[NOVACloudInstance]]:
        """The cloud instances of every provider, empty for one not signed in.
        Blocks until every signed-in portal answered; coroutines use
        ``get_cloud_instances_async``."""
        custom_hosts = [instance.host for instance in self.get_custom_instances()]
        try:
            return session().reload_cloud_instances(custom_hosts)
        except NovaSdkError as error:
            carb.log_error(str(error))
            return {entry.identifier: [] for entry in session().provider_entries()}

    async def get_cloud_instances_async(self) -> dict[str, list[NOVACloudInstance]]:
        return await asyncio.to_thread(self.get_cloud_instances)

    def get_custom_instances(self) -> list[NOVACustomInstance]:
        return session().custom_instances()

    def find_instance(
        self, host: str, include_cloud: bool = True
    ) -> Optional[NOVAInstance]:
        return session().find_instance(host, include_cloud)

    async def fetch_reachable_running_instances(self) -> list[NOVAInstance]:
        """Cloud and custom instances that run and answered the version probe.

        The listing blocks, so it runs in a worker thread; the probes run at
        once.
        """
        cloud, custom = await asyncio.to_thread(
            lambda: (self.get_cloud_instances(), self.get_custom_instances())
        )
        candidates: list[NOVAInstance] = [
            instance
            for instances in cloud.values()
            for instance in instances
            if instance.is_running
        ]
        candidates.extend(custom)
        answered = await asyncio.gather(
            *(self.probe_instance(instance) for instance in candidates)
        )
        return [
            instance for instance, reachable in zip(candidates, answered) if reachable
        ]

    # -- the instances themselves ----------------------------------------------

    async def probe_instance(self, instance: NOVAInstance) -> bool:
        """Probe *instance* and set its version and ``is_reachable``."""
        token = await self.get_auth_token_from_host_async(
            instance.host, secure=instance.is_secure_connection
        )
        return await cell_discovery.probe_instance(instance, token)

    async def fetch_cells_for_instance(
        self, instance: NOVAInstance
    ) -> list[NOVACellData]:
        carb.log_info(f"Fetching cells for instance {instance.host}...")
        token = await self.get_auth_token_from_host_async(
            instance.host, secure=instance.is_secure_connection
        )
        return await cell_discovery.fetch_cells(instance, token)

    async def fetch_primary_cell_id(self, instance: NOVAInstance) -> Optional[str]:
        """Name of the cell an instance's setups are stored in, or None when it
        has none. Instances serve a single cell in practice; a second one is
        logged so a wrong pick is traceable."""
        cells = await self.fetch_cells_for_instance(instance)
        if not cells:
            return None
        if len(cells) > 1:
            carb.log_info(
                f"Instance {instance.display_name} has {len(cells)} cells; "
                f"using '{cells[0].name}'."
            )
        return cells[0].name

    def toggle_instance_status(
        self, auth_config_id: str, instance: NOVACloudInstance
    ) -> Optional[str]:
        """Stop a running cloud instance and start one in any other state.
        Blocks on the portal. Returns why it failed, for the user, or None."""
        try:
            session().set_instance_status(
                auth_config_id, instance.instance_id, not instance.is_running
            )
        except NovaSdkError as error:
            message = f"Could not change the status of {instance.display_name}: {error}"
            carb.log_warn(message)
            return message
        return None


_instances_api = NOVAInstancesAPI()


def get_instances_api() -> NOVAInstancesAPI:
    return _instances_api
