"""Unit tests for the instances nova-sim-sdk keeps or lists: the custom
instances in the extension's own file, the cloud listing, which token a host
takes, starting and stopping, and the version probe.
"""

import asyncio
import glob
import json
import os
import tempfile
import threading
import time
from unittest.mock import AsyncMock, Mock, patch

import nova_sim_sdk
import omni.kit.test
from packaging.version import Version
from wandelbots_api_client.v2.exceptions import ApiException

from wandelbots.omni.instances import cell_discovery
from wandelbots.omni.instances import instances_service as instances_service_module
from wandelbots.omni.instances.cell_discovery import (
    probe_instance,
    probe_instance_version,
)
from wandelbots.omni.ui.colors import NOVAColor
from wandelbots.omni.instances.instances_api import NOVAInstancesAPI
from wandelbots.omni.instances.instances_service import NOVAInstancesService
from wandelbots.omni.instances.models import NOVACloudInstance, NOVACustomInstance
from wandelbots.omni.manipulators.motion_stream_configuration import (
    MotionStreamConfiguration,
)
from wandelbots.omni.nova_sdk import session as session_module
from wandelbots.omni.nova_sdk.errors import NovaSdkError
from wandelbots.omni.nova_sdk.session import (
    Session,
    cloud_instance_from_record,
    custom_instance_from_record,
    instance_from_record,
)

from .sdk_session_doubles import (
    AUTH0_ID,
    PROVIDERS_TOML,
    SlowServer,
    TemporarySession,
    VersionServer,
    closed_port_host,
)

# The extension's former store wrote the instances keyed by host, each with
# host, is_secure_connection and name.
EXISTING_INSTANCES = {
    "10.0.0.1": {"host": "10.0.0.1", "is_secure_connection": False, "name": "lab"},
    "Nova.Local:8080": {
        "host": "Nova.Local:8080",
        "is_secure_connection": True,
        "name": "Nova.Local:8080",
    },
}


def _instances_file(entries: dict) -> dict[str, str]:
    return {"instances.json": json.dumps(entries)}


_STATUSES = {
    "running": nova_sim_sdk.CloudInstanceStatus.RUNNING,
    "stopped": nova_sim_sdk.CloudInstanceStatus.STOPPED,
    "starting": nova_sim_sdk.CloudInstanceStatus.STARTING,
}


def _cloud_record(status: str = "running") -> nova_sim_sdk.CloudInstance:
    return nova_sim_sdk.CloudInstance(
        host="abc.instance.wandelbots.io",
        secure=True,
        is_reachable=False,
        auth_config_id=AUTH0_ID,
        expires_at=1700000000,
        instance_id="instance-1",
        obsolete_at=1800000000,
        sandbox_name="sandbox",
        status=_STATUSES[status](),
        managed=None,
        deletion_at=None,
        registered_instance_id=None,
    )


class TestSdkRecordsToModels(omni.kit.test.AsyncTestCase):
    async def test_cloud_record_keeps_every_field(self):
        instance = cloud_instance_from_record(_cloud_record(status="stopped"))

        self.assertEqual(instance.host, "abc.instance.wandelbots.io")
        self.assertTrue(instance.is_secure_connection)
        self.assertEqual(instance.auth_config_id, AUTH0_ID)
        self.assertEqual(instance.expires_at, 1700000000)
        self.assertEqual(instance.obsolete_at, 1800000000)
        self.assertEqual(instance.instance_id, "instance-1")
        self.assertEqual(instance.display_name, "sandbox")
        self.assertEqual(instance.status, "stopped")

    async def test_a_cloud_record_without_expiry_is_kept(self):
        record = _cloud_record()
        record.expires_at = None
        record.obsolete_at = None
        instance = cloud_instance_from_record(record)

        self.assertIsNone(instance.expires_at)
        self.assertIsNone(instance.obsolete_at)

    async def test_a_status_the_sdk_does_not_know_keeps_the_portal_word(self):
        record = _cloud_record()
        record.status = nova_sim_sdk.CloudInstanceStatus.UNKNOWN("Hibernating")

        self.assertEqual(cloud_instance_from_record(record).status, "Hibernating")

    async def test_instances_are_unreachable_until_probed(self):
        cloud = cloud_instance_from_record(_cloud_record())
        custom = custom_instance_from_record(
            nova_sim_sdk.CustomInstance(
                host="10.0.0.1:8080", secure=True, is_reachable=False, name="lab"
            )
        )

        self.assertFalse(cloud.is_reachable)
        self.assertFalse(custom.is_reachable)
        self.assertTrue(custom.is_secure_connection)
        self.assertEqual(custom.display_name, "lab")

    async def test_a_stopped_or_unprobed_instance_does_not_read_as_an_error(self):
        stopped = cloud_instance_from_record(_cloud_record(status="stopped"))
        running = cloud_instance_from_record(_cloud_record())
        error = NOVAColor.ERROR_MAIN.color

        self.assertTrue(stopped.is_stopped)
        self.assertFalse(running.is_stopped)
        self.assertFalse(running.is_probed)
        self.assertNotEqual(stopped.status_color, error)
        self.assertNotEqual(running.status_color, error)
        running.is_probed = True
        self.assertEqual(running.status_color, error)

    async def test_a_probe_marks_the_instance_probed(self):
        with TemporarySession():
            instance = NOVACustomInstance(host=closed_port_host(), name="gone")
            await probe_instance(instance, None)

        self.assertTrue(instance.is_probed)
        self.assertFalse(instance.is_reachable)
        self.assertFalse(instance.is_stopped)

    async def test_found_record_becomes_its_model(self):
        cloud = nova_sim_sdk.NovaInstance.CLOUD(instance=_cloud_record())
        custom = nova_sim_sdk.NovaInstance.CUSTOM(
            instance=nova_sim_sdk.CustomInstance(
                host="10.0.0.1", secure=False, is_reachable=False, name="lab"
            )
        )

        self.assertIsInstance(instance_from_record(cloud), NOVACloudInstance)
        self.assertIsInstance(instance_from_record(custom), NOVACustomInstance)


class TestCustomInstancesFile(omni.kit.test.AsyncTestCase):
    async def test_existing_entries_are_read(self):
        with TemporarySession(files=_instances_file(EXISTING_INSTANCES)):
            instances = NOVAInstancesAPI().get_custom_instances()

        by_name = {instance.name: instance for instance in instances}
        self.assertEqual(set(by_name), {"lab", "Nova.Local:8080"})
        self.assertEqual(by_name["lab"].host, "10.0.0.1")
        self.assertFalse(by_name["lab"].is_secure_connection)
        self.assertEqual(by_name["Nova.Local:8080"].host, "nova.local:8080")
        self.assertTrue(by_name["Nova.Local:8080"].is_secure_connection)

    async def test_adding_keeps_existing_entries_in_the_same_format(self):
        with TemporarySession(files=_instances_file(EXISTING_INSTANCES)) as temporary:
            NOVAInstancesService().add_custom_instance(
                NOVACustomInstance(host="10.0.0.2", name="new")
            )
            with open(temporary.path("instances.json")) as file:
                written = json.load(file)

        self.assertEqual(
            written["10.0.0.2"],
            {"host": "10.0.0.2", "is_secure_connection": False, "name": "new"},
        )
        self.assertEqual(written["10.0.0.1"]["name"], "lab")
        self.assertEqual(len(written), 3)

    async def test_removing_matches_any_spelling_of_the_host(self):
        with TemporarySession(files=_instances_file(EXISTING_INSTANCES)):
            done = []
            NOVAInstancesService().remove_instance(
                NOVACustomInstance(host="nova.local:8080", name="x"),
                on_complete_fn=lambda: done.append(True),
            )
            remaining = NOVAInstancesAPI().get_custom_instances()

        self.assertEqual(done, [True])
        self.assertEqual([instance.host for instance in remaining], ["10.0.0.1"])

    async def test_one_bad_entry_does_not_cost_the_others(self):
        entries = {
            "10.0.0.1": {
                "host": "10.0.0.1",
                "is_secure_connection": True,
                "name": "lab",
            },
            "no-name": {"host": "10.0.0.2", "is_secure_connection": False},
            "no-flag": {"host": "10.0.0.3", "is_secure_connection": None, "name": "x"},
        }
        with TemporarySession(files=_instances_file(entries)) as temporary:
            kept = NOVAInstancesAPI().get_custom_instances()
            notices = list(temporary.session.notices)

        self.assertEqual([instance.host for instance in kept], ["10.0.0.1"])
        self.assertIn("no-name, no-flag", notices[-1])

    async def test_corrupt_file_is_set_aside_and_adding_works(self):
        with TemporarySession(files={"instances.json": '{"10.0.0.1": {'}) as temporary:
            before = NOVAInstancesAPI().get_custom_instances()
            NOVAInstancesService().add_custom_instance(
                NOVACustomInstance(host="10.0.0.2", name="new")
            )
            after = NOVAInstancesAPI().get_custom_instances()
            aside = glob.glob(temporary.path("instances.json.corrupt-*"))
            notices = list(temporary.session.notices)
            with open(aside[0]) as file:
                kept = file.read()

        self.assertEqual(before, [])
        self.assertEqual([instance.host for instance in after], ["10.0.0.2"])
        self.assertEqual(kept, '{"10.0.0.1": {')
        self.assertEqual(len(notices), 1)
        self.assertIn(aside[0], notices[0])


class TestHostInput(omni.kit.test.AsyncTestCase):
    async def test_host_comes_back_without_scheme(self):
        instance = NOVAInstancesService().custom_instance_from_input(
            "http://Nova.Example.com:8080/"
        )

        self.assertEqual(instance.host, "nova.example.com:8080")
        self.assertFalse(instance.is_secure_connection)

    async def test_https_keeps_the_instance_secure(self):
        with TemporarySession():
            service = NOVAInstancesService()
            service.add_custom_instance(
                service.custom_instance_from_input("https://nova.example.com")
            )
            [stored] = NOVAInstancesAPI().get_custom_instances()

        self.assertEqual(stored.host, "nova.example.com")
        self.assertTrue(stored.is_secure_connection)

    async def test_url_with_a_path_is_refused_as_value_error(self):
        with self.assertRaises(ValueError):
            NOVAInstancesService().custom_instance_from_input("nova.example.com/api")


class TestCloudInstances(omni.kit.test.AsyncTestCase):
    async def test_an_entry_the_model_refuses_is_skipped(self):
        bad = _cloud_record()
        bad.expires_at = 0
        bad.instance_id = "bad"
        good = _cloud_record()
        report = nova_sim_sdk.ReloadReport(listed=[], failures=[], skipped=[])
        with TemporarySession() as temporary:
            temporary.wrap_sdk(
                reload=Mock(return_value=report),
                resolver=Mock(cloud_instances=Mock(return_value=[bad, good])),
            )
            listed = temporary.session.reload_cloud_instances([])

        self.assertEqual(
            [instance.instance_id for instance in listed[AUTH0_ID]], ["instance-1"]
        )

    async def test_a_portal_failure_warns_and_no_token_does_not(self):
        report = nova_sim_sdk.ReloadReport(
            listed=[],
            failures=[
                nova_sim_sdk.ProviderFailure(
                    provider="a",
                    message="not signed in",
                    reason=nova_sim_sdk.ProviderFailureReason.NO_TOKEN(),
                ),
                nova_sim_sdk.ProviderFailure(
                    provider="b",
                    message="HTTP 503",
                    reason=nova_sim_sdk.ProviderFailureReason.HTTP(503),
                ),
            ],
            skipped=[
                nova_sim_sdk.SkippedCloudEntry(provider="b", message="no host"),
            ],
        )
        with TemporarySession() as temporary:
            temporary.wrap_sdk(
                reload=Mock(return_value=report),
                resolver=Mock(cloud_instances=Mock(return_value=[])),
            )
            with patch.object(session_module.carb, "log_warn") as warn:
                temporary.session.reload_cloud_instances([])

        warned = " ".join(str(call.args[0]) for call in warn.call_args_list)
        self.assertIn("HTTP 503", warned)
        self.assertIn("no host", warned)
        self.assertNotIn("not signed in", warned)

    async def test_every_provider_is_listed_even_without_sign_in(self):
        with TemporarySession():
            instances = NOVAInstancesAPI().get_cloud_instances()

        self.assertEqual(instances, {"nova": [], "nova-cloud": []})

    async def test_custom_host_takes_no_token(self):
        entries = {
            "10.0.0.1": {
                "host": "10.0.0.1",
                "is_secure_connection": True,
                "name": "lab",
            }
        }
        with TemporarySession(files=_instances_file(entries)) as temporary:
            temporary.sign_in(AUTH0_ID)
            api = NOVAInstancesAPI()
            token = api.get_auth_token_from_host("http://10.0.0.1/", secure=True)
            auth_config_id = api.get_auth_config_id_from_host("10.0.0.1")

        self.assertIsNone(token)
        self.assertIsNone(auth_config_id)

    async def test_plain_connection_never_gets_a_provider_token(self):
        with TemporarySession() as temporary:
            sdk = temporary.wrap_sdk()
            token = NOVAInstancesAPI().get_auth_token_from_host(
                "abc.instance.wandelbots.io", secure=False
            )

        self.assertIsNone(token)
        sdk.token_for_host.assert_not_called()

    async def test_first_lookup_lists_once(self):
        with TemporarySession() as temporary:
            sdk = temporary.wrap_sdk()
            sdk.resolver.is_loaded = False

            def listed(*args):
                sdk.resolver.is_loaded = True
                return nova_sim_sdk.ReloadReport(listed=[], failures=[], skipped=[])

            sdk.reload.side_effect = listed
            sdk.provider_for_host.side_effect = lambda host: None
            api = NOVAInstancesAPI()
            host = "abc.instance.wandelbots.io"
            await asyncio.to_thread(api.get_auth_config_id_from_host, host)
            await asyncio.to_thread(api.get_auth_config_id_from_host, host)

        # A host still missing after a complete listing is final.
        self.assertEqual(sdk.reload.call_count, 1)

    async def test_the_main_thread_never_lists(self):
        self.assertIs(threading.current_thread(), threading.main_thread())
        with TemporarySession() as temporary:
            temporary.sign_in(AUTH0_ID)
            sdk = temporary.wrap_sdk()
            sdk.resolver.is_loaded = False
            sdk.provider_for_host.side_effect = lambda host: None
            sdk.token_for_host.side_effect = lambda host: None
            api = NOVAInstancesAPI()
            host = "abc.instance.wandelbots.io"
            auth_config_id = api.get_auth_config_id_from_host(host)
            token = api.get_auth_token_from_host(host, secure=True)

        self.assertIsNone(auth_config_id)
        self.assertIsNone(token)
        sdk.reload.assert_not_called()

    async def test_coroutine_lookup_waits_for_the_first_listing_in_flight(self):
        listing_started = threading.Event()
        finish_listing = threading.Event()
        with TemporarySession() as temporary:
            sdk = temporary.wrap_sdk()
            sdk.resolver.is_loaded = False

            def listed(*args):
                listing_started.set()
                finish_listing.wait(5)
                sdk.resolver.is_loaded = True
                return nova_sim_sdk.ReloadReport(listed=[], failures=[], skipped=[])

            async def token_for_host(host):
                # The SDK knows the host only once the listing completed.
                return "token" if sdk.resolver.is_loaded else None

            sdk.reload.side_effect = listed
            sdk.provider_for_host.side_effect = lambda host: None
            sdk.token_for_host_async = token_for_host
            api = NOVAInstancesAPI()
            host = "abc.instance.wandelbots.io"
            first = asyncio.ensure_future(
                api.get_auth_token_from_host_async(host, secure=True)
            )
            await asyncio.to_thread(listing_started.wait, 5)
            second = asyncio.ensure_future(
                api.get_auth_token_from_host_async(host, secure=True)
            )
            await asyncio.sleep(0.2)
            finish_listing.set()
            tokens = await asyncio.wait_for(asyncio.gather(first, second), 5)

        self.assertEqual(tokens, ["token", "token"])
        self.assertEqual(sdk.reload.call_count, 1)

    async def test_coroutine_token_lookup_leaves_the_event_loop_free(self):
        # A provider that hangs for a second: the lookup lists its instances
        # first, which must happen beside the event loop, not on it.
        with SlowServer(delay=1.0) as provider:
            toml = f"""
[[wandelbots.environments]]
id = "slow"
domain = "http://{provider.host}"
client_id = "client"
"""
            with TemporarySession(providers_toml=toml) as temporary:
                temporary.sign_in("slow")
                stalls: list[float] = []

                async def ticker():
                    last = time.monotonic()
                    while True:
                        await asyncio.sleep(0.02)
                        now = time.monotonic()
                        stalls.append(now - last - 0.02)
                        last = now

                ticking = asyncio.ensure_future(ticker())
                started = time.monotonic()
                await NOVAInstancesAPI().get_auth_token_from_host_async(
                    "abc.instance.wandelbots.io", secure=True
                )
                took = time.monotonic() - started
                ticking.cancel()

        self.assertGreater(took, 0.8)
        self.assertLess(max(stalls), 0.25)

    async def test_api_configuration_for_coroutines_looks_up_off_the_loop(self):
        configuration = MotionStreamConfiguration(
            host="abc.instance.wandelbots.io",
            secure_connection=True,
            cell="cell",
            motion_group="0@kuka",
            controller="kuka",
        )
        api = Mock()

        async def token(host, *, secure):
            return f"token for {host}"

        api.get_auth_token_from_host_async = token
        with patch(
            "wandelbots.omni.manipulators.motion_stream_configuration.get_instances_api",
            return_value=api,
        ):
            config = await configuration.get_api_configuration_async()

        api.get_auth_token_from_host.assert_not_called()
        self.assertEqual(config.access_token, "token for abc.instance.wandelbots.io")

    async def test_a_stored_token_that_stays_valid_is_used_without_waiting(self):
        with TemporarySession() as temporary:
            temporary.sign_in("standin", token="stored token", expires_in=3600)
            sdk = temporary.wrap_sdk(
                provider_for_host=Mock(return_value="standin"),
                reload=Mock(),
                token_for_host=Mock(),
            )
            api = NOVAInstancesAPI()
            sync_token = api.get_auth_token_from_host(
                "abc.instance.wandelbots.io", secure=True
            )
            async_token = await api.get_auth_token_from_host_async(
                "abc.instance.wandelbots.io", secure=True
            )

        self.assertEqual((sync_token, async_token), ("stored token", "stored token"))
        sdk.reload.assert_not_called()
        sdk.token_for_host.assert_not_called()

    async def test_a_token_in_the_refresh_window_goes_through_the_sdk(self):
        with TemporarySession() as temporary:
            # 100 s left is inside the 300 s window, so the SDK has to refresh.
            temporary.sign_in("standin", token="old token", expires_in=100)
            sdk = temporary.wrap_sdk(
                provider_for_host=Mock(return_value="standin"),
                token_for_host=Mock(return_value="refreshed token"),
            )
            token = NOVAInstancesAPI().get_auth_token_from_host(
                "abc.instance.wandelbots.io", secure=True
            )

        self.assertEqual(token, "refreshed token")
        sdk.token_for_host.assert_called_once_with("abc.instance.wandelbots.io")

    async def test_a_plain_connection_takes_no_token(self):
        api = NOVAInstancesAPI()
        self.assertIsNone(
            api.get_auth_token_from_host("abc.instance.wandelbots.io", secure=False)
        )
        self.assertIsNone(
            await api.get_auth_token_from_host_async(
                "abc.instance.wandelbots.io", secure=False
            )
        )

    async def test_every_instance_gets_its_api_client_from_the_instances_api(self):
        cloud = cloud_instance_from_record(_cloud_record())
        api = NOVAInstancesAPI()
        with patch.object(
            api, "get_auth_token_from_host", return_value="token"
        ) as lookup:
            with patch.object(NOVACloudInstance, "create_api_client") as create:
                await api.create_api_client_for_instance_async(cloud)

        lookup.assert_called_once_with(cloud.host, secure=cloud.is_secure_connection)
        create.assert_called_once_with(token="token")

    async def test_toggle_starts_a_stopped_instance(self):
        instance = cloud_instance_from_record(_cloud_record(status="stopped"))
        with TemporarySession() as temporary:
            set_status = temporary.wrap_sdk(
                set_instance_status=Mock()
            ).set_instance_status
            temporary.sign_in(AUTH0_ID)
            failure = NOVAInstancesAPI().toggle_instance_status(AUTH0_ID, instance)

        provider, instance_id, status = set_status.call_args.args
        self.assertIsNone(failure)
        self.assertEqual(provider, AUTH0_ID)
        self.assertEqual(instance_id, "instance-1")
        self.assertEqual(status, nova_sim_sdk.InstanceStatus.RUNNING)

    async def test_toggle_starts_an_instance_that_is_neither_running_nor_stopped(
        self,
    ):
        instance = cloud_instance_from_record(_cloud_record(status="starting"))
        with TemporarySession() as temporary:
            set_status = temporary.wrap_sdk(
                set_instance_status=Mock()
            ).set_instance_status
            temporary.sign_in(AUTH0_ID)
            NOVAInstancesAPI().toggle_instance_status(AUTH0_ID, instance)

        _, _, status = set_status.call_args.args
        self.assertEqual(status, nova_sim_sdk.InstanceStatus.RUNNING)

    async def test_toggle_without_sign_in_tells_why(self):
        instance = cloud_instance_from_record(_cloud_record())
        with TemporarySession() as temporary:
            set_status = temporary.wrap_sdk(
                set_instance_status=Mock()
            ).set_instance_status
            failure = NOVAInstancesAPI().toggle_instance_status(AUTH0_ID, instance)

        set_status.assert_not_called()
        self.assertIn("not signed in", failure)

    async def test_toggle_with_a_refused_token_signs_out(self):
        instance = cloud_instance_from_record(_cloud_record())
        refused = nova_sim_sdk.NovaError.Auth(message="refused", status=401)
        with TemporarySession() as temporary:
            temporary.wrap_sdk(set_instance_status=Mock(side_effect=refused))
            temporary.sign_in(AUTH0_ID)
            failure = NOVAInstancesAPI().toggle_instance_status(AUTH0_ID, instance)
            remaining = temporary.session.credentials.token(AUTH0_ID)

        self.assertIsNone(remaining)
        self.assertIn("refused", failure)

    async def test_toggle_failure_reaches_the_user(self):
        instance = cloud_instance_from_record(_cloud_record())
        down = nova_sim_sdk.NovaError.Http(message="portal down", status=503)
        with (
            TemporarySession() as temporary,
            patch.object(instances_service_module.nm, "post_notification") as notify,
        ):
            temporary.wrap_sdk(set_instance_status=Mock(side_effect=down))
            temporary.sign_in(AUTH0_ID)
            done = asyncio.get_running_loop().create_future()
            NOVAInstancesService().toggle_instance_status(
                AUTH0_ID, instance, callback=lambda: done.set_result(True)
            )
            await asyncio.wait_for(done, 5)

        self.assertIn("portal down", notify.call_args.args[0])


class TestVersionProbe(omni.kit.test.AsyncTestCase):
    async def test_reported_version_is_parsed(self):
        with TemporarySession(), VersionServer() as nova:
            instance = NOVACustomInstance(host=nova.host, name="local")
            version = await probe_instance_version(instance, None)

        self.assertEqual(version, Version("26.7.0"))

    async def test_closed_port_reads_as_unreachable(self):
        with TemporarySession():
            instance = NOVACustomInstance(host=closed_port_host(), name="gone")
            version = await probe_instance_version(instance, None)

        self.assertIsNone(version)

    async def test_running_instances_appear_once_they_answered(self):
        with VersionServer() as nova:
            entries = {
                nova.host: {
                    "host": nova.host,
                    "is_secure_connection": False,
                    "name": "up",
                },
                "gone": {
                    "host": closed_port_host(),
                    "is_secure_connection": False,
                    "name": "gone",
                },
            }
            with TemporarySession(files=_instances_file(entries)):
                reachable = await NOVAInstancesAPI().fetch_reachable_running_instances()

        self.assertEqual([instance.name for instance in reachable], ["up"])
        self.assertTrue(reachable[0].is_reachable)
        self.assertEqual(reachable[0].version, Version("26.7.0"))


class TestCellDiscovery(omni.kit.test.AsyncTestCase):
    async def test_a_failed_cell_request_reads_as_no_cells(self):
        down = ApiException(status=503, reason="Service Unavailable")
        cells = await self._fetch_cells_where_listing_raises(down)

        self.assertEqual(cells, [])

    async def test_a_bug_in_the_cell_request_is_not_swallowed(self):
        with self.assertRaises(TypeError):
            await self._fetch_cells_where_listing_raises(TypeError("bug"))

    async def _fetch_cells_where_listing_raises(self, error: BaseException):
        instance = NOVACustomInstance(host=closed_port_host(), name="local")
        cell_api = Mock()
        cell_api.return_value.list_cells = AsyncMock(side_effect=error)
        with (
            patch.object(
                cell_discovery, "probe_instance", AsyncMock(return_value=True)
            ),
            patch.object(cell_discovery, "CellApi", cell_api),
        ):
            return await cell_discovery.fetch_cells(instance, None)


class TestCorruptCredentials(omni.kit.test.AsyncTestCase):
    async def test_old_token_file_is_set_aside_and_sign_in_works(self):
        # Releases before 2.25 kept one bare token per provider here.
        old = json.dumps({"default": "old-token"})
        with TemporarySession(files={"credentials.json": old}) as temporary:
            temporary.sign_in(AUTH0_ID)
            token = temporary.session.auth_token(AUTH0_ID)
            notices = list(temporary.session.notices)
            with open(temporary.path("credentials.json.old")) as file:
                kept = file.read()

        self.assertEqual(token, "token-123")
        self.assertEqual(kept, old)
        self.assertIn(os.path.join("credentials.json.old"), notices[0])

    def _session_with(self, files: dict[str, str], store, error) -> tuple:
        """A session on a folder with *files*, whose *store* fails to open
        with *error* the first time. Returns its notices and the files left after."""
        directory = tempfile.TemporaryDirectory()
        for name, content in files.items():
            with open(os.path.join(directory.name, name), "w") as file:
                file.write(content)
        real_open = store.open
        failed: list[str] = []

        def open_failing_once(path):
            if not failed:
                failed.append(path)
                raise error
            return real_open(path)

        providers = os.path.join(directory.name, "authentication.toml")
        with open(providers, "w") as file:
            file.write(PROVIDERS_TOML)
        try:
            with patch.object(store, "open", side_effect=open_failing_once):
                session = Session(directory.name, providers)
            left = {}
            for name in sorted(os.listdir(directory.name)):
                if name == "authentication.toml":
                    continue
                with open(os.path.join(directory.name, name)) as file:
                    left[name] = file.read()
        finally:
            directory.cleanup()
        return list(session.notices), left

    async def test_a_lock_failure_keeps_a_valid_token_file(self):
        valid = json.dumps({AUTH0_ID: {"access_token": "kept-token"}})
        locked = nova_sim_sdk.NovaError.Storage(
            "locked", nova_sim_sdk.StorageKind.LOCKED, None
        )
        notices, left = self._session_with(
            {"credentials.json": valid}, nova_sim_sdk.CredentialStore, locked
        )

        self.assertEqual(left, {"credentials.json": valid})
        self.assertEqual(len(notices), 1)
        self.assertIn("could not be used", notices[0])

    async def test_a_lock_failure_keeps_a_valid_instances_file(self):
        valid = json.dumps(
            {"10.0.0.1": {"host": "10.0.0.1", "name": "a", "secure": False}}
        )
        locked = nova_sim_sdk.NovaError.Storage(
            "locked", nova_sim_sdk.StorageKind.LOCKED, None
        )
        notices, left = self._session_with(
            {"instances.json": valid}, nova_sim_sdk.InstanceRegistry, locked
        )

        self.assertEqual(left, {"instances.json": valid})
        self.assertIn("could not be used", notices[0])

    async def test_only_a_corrupt_file_is_set_aside(self):
        # The SDK says what is wrong with the file; a file that does not parse
        # but could not be read for another reason stays where it is.
        unparsable = '{"10.0.0.1": {'
        for kind in (nova_sim_sdk.StorageKind.LOCKED, nova_sim_sdk.StorageKind.IO):
            error = nova_sim_sdk.NovaError.Storage("failed", kind, None)
            notices, left = self._session_with(
                {"instances.json": unparsable}, nova_sim_sdk.InstanceRegistry, error
            )
            self.assertEqual(left, {"instances.json": unparsable}, kind)
            self.assertIn("could not be used", notices[0])

        corrupt = nova_sim_sdk.NovaError.Storage(
            "corrupt", nova_sim_sdk.StorageKind.CORRUPT, None
        )
        valid = json.dumps({AUTH0_ID: {"access_token": "token"}})
        notices, left = self._session_with(
            {"credentials.json": valid}, nova_sim_sdk.CredentialStore, corrupt
        )
        self.assertEqual(left, {"credentials.json.old": valid})
        self.assertIn("moved to", notices[0])

    async def test_a_missing_file_with_a_storage_error_does_not_raise(self):
        # The file a failed start left aside is gone on the next start.
        failed = nova_sim_sdk.NovaError.Storage(
            "failed", nova_sim_sdk.StorageKind.IO, None
        )
        notices, _ = self._session_with({}, nova_sim_sdk.CredentialStore, failed)

        self.assertIn("could not be used", notices[0])

    async def test_a_store_that_cannot_be_created_raises_nova_sdk_error(self):
        refused = nova_sim_sdk.NovaError.InvalidInput("no such folder", None)
        with self.assertRaises(NovaSdkError):
            self._session_with({}, nova_sim_sdk.CredentialStore, refused)
