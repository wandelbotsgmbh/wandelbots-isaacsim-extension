import asyncio
import json
import sys
import os
from pathlib import Path
import webbrowser
import carb
import carb.events
import carb.settings
import omni.ext
import omni.timeline
import omni.usd
from fastapi.openapi.utils import get_openapi
from omni.kit.menu.utils import MenuItemDescription, add_menu_items, remove_menu_items
from omni.services.core import main
from wandelbots.omni.base import omniservice_base_app
from wandelbots.omni.environment import host_database
from wandelbots.omni.nova_sdk import io as nova_io
from wandelbots.omni.nova_sdk.errors import NovaSdkError
from wandelbots.omni.nova_sdk.session import start_session
from wandelbots.omni.utils.legacy_credentials import move_legacy_credentials
import omni.kit.notification_manager as nm
from wandelbots.omni.ui.schema.schema_extension_ui import (
    SchemaExtensionUISubscription,
    register_schema_extension_ui,
)
from wandelbots.omni.manipulators import (
    get_motion_group_service,
    release_articulation_cache,
    release_scene_motion_group_prim_cache,
    MotionGroupService,
)
import wandelbots.omni.ui.overlay as overlay
from wandelbots.omni.utils.base import get_extension_version
from wandelbots.omni.utils.teaching import GhostObjectUtils
from wandelbots.omni.ui.menu_layout import HELP_LABEL, MenuLayoutRegistration
from wandelbots.omni.ui.utils import make_menu_item_description
from wandelbots.omni.constants import CONNECTED_INSTANCES_MENU_LABEL
from wandelbots.omni.ui.preferences import (
    register_preferences_page,
    register_setting_defaults,
)
from wandelbots.omni.ui.preferences.registration import PreferencesPageSubscription
from wandelbots.omni.instances.events import subscribe_to_open_instances_panel
import wandelbots.omni.router.v2.base as v2
import omni.kit.app
from wandelbots.omni.ui.instances.main_window import NOVAInstanceListUIBuilder
from wandelbots.omni.ui.tool.diagnose_package import DiagnosePackageUIBuilder
import wandelbots.omni.ui.tool
import weakref
from wandelbots.omni.core.networks import stop_background_event_loop
from wandelbots.omni.core.nucleus.nucleus_service import get_nucleus_service
from wandelbots.omni.ui.quick_access import QuickAccess

kit_app = main.get_app()


def stop_timeline_with_the_streams(
    timeline: omni.timeline.Timeline, motion_group_service: MotionGroupService
) -> None:
    """Stop the timeline so the streams still get their stop.

    on_shutdown drops the timeline subscription before it stops the timeline,
    so that stop reaches no handler at all - on an extension reload with the
    simulation running, the robot stays wherever the last command left it.
    Calling the hook here hands the streams the same frame a stop from the
    toolbar would.
    """
    if not timeline.is_playing():
        return
    carb.log_verbose("Stopping timeline")
    motion_group_service.on_timeline_stop()
    timeline.stop()


class OmniService(omni.ext.IExt):
    def _start_nova_session(self) -> None:
        # Opens the sign-in, token and custom instance stores before anything
        # asks for them, and tells the user about a file that had to be set aside.
        # A store that cannot be opened must not stop the extension from loading.
        try:
            nova_session = start_session()
            move_legacy_credentials(nova_session, carb.settings.get_settings())
        except (OSError, NovaSdkError) as error:
            notice = f"Sign-in and custom instances are not available: {error}"
            carb.log_error(notice)
            nm.post_notification(notice, status=nm.NotificationStatus.WARNING)
            return
        for notice in nova_session.notices:
            nm.post_notification(notice, status=nm.NotificationStatus.WARNING)

    def on_startup(self, ext_id: str) -> None:
        self._start_nova_session()
        self.schema_extension: SchemaExtensionUISubscription | None = (
            register_schema_extension_ui()
        )
        carb.log_info("Mounting /omniservice")

        # Collect services to bind them to the timeline state
        self.motion_group_service = get_motion_group_service()
        self.instance_list_window: NOVAInstanceListUIBuilder | None = None
        self.diagnose_package_window: DiagnosePackageUIBuilder | None = None

        self.timeline = omni.timeline.get_timeline_interface()
        carb.log_verbose(f"{self} listening to timeline events")
        self.timeline_sub = (
            self.timeline.get_timeline_event_stream().create_subscription_to_pop(
                lambda event: self._on_timeline_events(
                    async_loop=asyncio.get_event_loop(), event=event
                )
            )
        )

        main.register_mount("/omniservice", omniservice_base_app)
        self.menu_item_name = "Wandelbots NOVA"

        self._sub_stage_event = (
            omni.usd.get_context()
            .get_stage_event_stream()
            .create_subscription_to_pop(self._on_stage_event)
        )

        self._load_carb_settings()

        self._create_menu(ext_id=ext_id)

        self._open_instances_panel_sub = subscribe_to_open_instances_panel(
            lambda weak_self=weakref.proxy(self): weak_self._open_connect_to_nova()
        )

        self.register_snippets(ext_id)
        self._tools_subscription = wandelbots.omni.ui.tool.register_tools()
        self._quick_access: QuickAccess | None = QuickAccess()
        # Materialize the setting defaults first: the page can only list keys
        # that exist in carb, and a tool writes its own only once it saves.
        register_setting_defaults()
        # A page in Kit's own Preferences window: see preferences_page.
        self._preferences_subscription: PreferencesPageSubscription | None = (
            register_preferences_page()
        )
        self._load_overlays()
        self._generate_schema()

    def register_snippets(self, ext_id: str) -> None:
        carb.log_verbose(f"Registering {ext_id} snippets")
        self._settings = carb.settings.get_settings()
        manager = omni.kit.app.get_app().get_extension_manager()
        ext_path = manager.get_extension_path(ext_id)
        rep_snippets_folder = str(Path(ext_path).joinpath("snippets").as_posix())

        snippets_folders = (
            self._settings.get("/exts/omni.kit.window.script_editor/snippetFolders")
            or []
        )
        if rep_snippets_folder not in snippets_folders:
            snippets_folders.append(rep_snippets_folder)
        self._settings.set_string_array(
            "/exts/omni.kit.window.script_editor/snippetFolders", snippets_folders
        )

    def _on_timeline_events(
        self, async_loop: asyncio.AbstractEventLoop, event: carb.events.IEvent
    ) -> None:
        if event.type == omni.timeline.TimelineEventType.PLAY.value:
            nova_io.resume_all()
            async_loop.create_task(self.motion_group_service.start_streams())

        if event.type == omni.timeline.TimelineEventType.STOP.value:
            # Before the async teardown below, which runs a frame or more
            # later: the streams only get this one frame to react while the
            # stage is still live.
            self.motion_group_service.on_timeline_stop()

        if event.type in {
            omni.timeline.TimelineEventType.STOP.value,
            omni.timeline.TimelineEventType.PAUSE.value,
        }:
            nova_io.pause_all()
            async_loop.create_task(self.motion_group_service.stop_streams())

    def _on_stage_event(self, event):
        if event.type in {
            int(omni.usd.StageEventType.OPENED),
            int(omni.usd.StageEventType.CLOSED),
        }:
            host_database.clear_all()
            GhostObjectUtils.clear_ghost_mesh_cache()
            self.motion_group_service.on_stage_changed()
            if self.instance_list_window:
                self.instance_list_window.setup()
                self.instance_list_window.build_ui()
        elif event.type == int(omni.usd.StageEventType.HIERARCHY_CHANGED):
            # Catches a ghost object duplicated (Kit's built-in Duplicate)
            # while its background mesh build was still running: the copy
            # is stuck at whatever quality it had, so finish or reuse it.
            GhostObjectUtils.repair_pending_ghost_meshes()

    async def _async_shutdown(
        motion_group_service: MotionGroupService,
    ) -> None:
        # We cannot directly call those function due a "cannot enter thread" exception when asyncio.run_until is used.
        # Therefore we collect these tasks in a single async function to  synchronize dependent calls in this function
        await motion_group_service.stop_streams()
        host_database.clear_all()

    def on_shutdown(self) -> None:
        self._deregister_bundled_packages()
        carb.log_verbose("Unmount Omniservice")
        main.deregister_mount("/omniservice")
        omniservice_base_app.openapi_schema = None

        self._menu_layout.destroy()
        remove_menu_items(self._menu_items, self.menu_item_name)

        if self.instance_list_window:
            self.instance_list_window.close()

        if self.diagnose_package_window:
            self.diagnose_package_window.close()

        # Closes this extension's IO subscriptions and services, not the SDK.
        nova_io.close_all()
        asyncio.get_event_loop().create_task(
            OmniService._async_shutdown(self.motion_group_service)
        )

        self.timeline_sub.unsubscribe()
        self.timeline_sub = None

        # Before the caches are released, and after the subscription is gone so
        # the stop below is handled once rather than twice: the stop hook reads
        # each stream's articulation, which repopulates the articulation cache
        # and re-registers its stage listener. Releasing first would leave that
        # listener behind - the very leak the release exists to prevent.
        stop_timeline_with_the_streams(self.timeline, self.motion_group_service)

        # The scene motion-group prim cache keeps a USD notice listener and a
        # stage-event subscription at module scope; both must go with us. The
        # articulation cache keeps one too.
        release_scene_motion_group_prim_cache()
        release_articulation_cache()

        # Last, when nothing above needs the streams any more: their tasks
        # would go on running against this import's modules after a reload.
        stop_background_event_loop()

        self.schema_extension = None
        self._tools_subscription = None
        if self._quick_access:
            self._quick_access.destroy()
            self._quick_access = None
        self._preferences_subscription = None
        self._open_instances_panel_sub = None
        if self._overlay_registry:
            self._overlay_registry.clear_overlays()

    def _create_menu(self, ext_id):
        self._menu_items = [
            make_menu_item_description(
                ext_id=ext_id,
                name=CONNECTED_INSTANCES_MENU_LABEL,
                onclick_fun=lambda ext=weakref.proxy(self): ext._open_connect_to_nova(),
                on_ticked_fn=lambda ext=weakref.proxy(self): (
                    ext.instance_list_window is not None
                    and ext.instance_list_window.is_visible
                ),
            ),
            MenuItemDescription(
                name=HELP_LABEL,
                sub_menu=[
                    make_menu_item_description(
                        ext_id=ext_id,
                        name="Documentation",
                        onclick_fun=lambda ext=weakref.proxy(self): (
                            ext._open_documentation()
                        ),
                    ),
                    make_menu_item_description(
                        ext_id=ext_id,
                        name="Developer Portal",
                        onclick_fun=lambda ext=weakref.proxy(self): (
                            ext._open_developer_portal()
                        ),
                    ),
                    make_menu_item_description(
                        ext_id=ext_id,
                        name="Omniservice API",
                        onclick_fun=lambda ext=weakref.proxy(self): (
                            ext._open_omniservice_api()
                        ),
                    ),
                    make_menu_item_description(
                        ext_id=ext_id,
                        header="",
                        name="Diagnose Package",
                        onclick_fun=lambda ext=weakref.proxy(self): (
                            ext._open_diagnose_package()
                        ),
                        on_ticked_fn=lambda ext=weakref.proxy(self): (
                            ext.diagnose_package_window is not None
                            and ext.diagnose_package_window.is_visible
                        ),
                    ),
                    MenuItemDescription(
                        name=f"Version {get_extension_version(ext_id)}",
                        header="",
                        enabled=False,
                    ),
                ],
            ),
        ]
        add_menu_items(self._menu_items, self.menu_item_name)
        # Added before the tools and Preferences register their items, so the
        # rebuild each of those triggers already applies it.
        self._menu_layout = MenuLayoutRegistration()

    def _open_omniservice_api(self):
        port = self._get_port()
        webbrowser.open(f"http://127.0.0.1:{port}/omniservice/api/v2/ui")

    def _open_documentation(self):
        webbrowser.open("https://docs.wandelbots.com/simulation/introduction")

    def _open_developer_portal(self):
        webbrowser.open("https://portal.wandelbots.io")

    def _open_connect_to_nova(self):
        if self.instance_list_window and self.instance_list_window.is_visible:
            self.instance_list_window.close()
            self.instance_list_window = None
        else:
            self.instance_list_window = NOVAInstanceListUIBuilder()
            self.instance_list_window.setup()
            self.instance_list_window.build_ui()

    def _open_diagnose_package(self):
        if self.diagnose_package_window and self.diagnose_package_window.is_visible:
            self.diagnose_package_window.close()
            self.diagnose_package_window = None
        else:
            self.diagnose_package_window = DiagnosePackageUIBuilder()
            self.diagnose_package_window.setup()
            self.diagnose_package_window.build_ui()

    @staticmethod
    def _generate_schema():
        dir_path = os.path.dirname(os.path.abspath(__file__))
        try:
            with open(os.path.join(dir_path, "openapi.json"), "w") as json_file:
                json.dump(
                    get_openapi(
                        title=v2.omniservice_app.title,
                        version=v2.omniservice_app.version,
                        openapi_version=v2.omniservice_app.openapi_version,
                        description=v2.omniservice_app.description,
                        routes=v2.omniservice_app.routes,
                    ),
                    json_file,
                    indent=4,
                )
        except (IOError, OSError) as e:
            carb.log_error(f"Failed to write OpenAPI schema: {str(e)}")
        except Exception as e:
            carb.log_error(f"Unexpected error generating OpenAPI schema: {str(e)}")

    @staticmethod
    def _load_carb_settings():
        get_nucleus_service().load_tokens_from_settings()
        settings = carb.settings.acquire_settings_interface()
        base_path = "/exts/omni.services.transport.server.http"
        https_enabled = settings.get(f"{base_path}/https/enabled")

        port = settings.get_as_int(f"{base_path}/port")
        settings.set_int(f"{base_path}/port", port)

        if not https_enabled:
            return

        settings.set_bool(f"{base_path}/https/enabled", https_enabled)

        ssl_settings = {
            "keyfile": "ssl/keyfile",
            "certfile": "ssl/certfile",
            "ssl_cert_reqs": "ssl/ssl_cert_reqs",
            "ssl_ciphers": "ssl/ssl_ciphers",
        }

        try:
            for _, path in ssl_settings.items():
                full_path = f"{base_path}/{path}"
                settings.set(full_path, settings.get(full_path))
        except Exception as e:
            raise ValueError(f"Invalid SSL settings for a secure connection: {str(e)}")

    @staticmethod
    def _get_port():
        settings = carb.settings.acquire_settings_interface()
        return settings.get_as_int("/exts/omni.services.transport.server.http/port")

    def _load_overlays(self):
        self._overlay_registry = overlay.get_overlay_registry()
        self._overlay_registry.register_overlay(
            overlay.GHOST_TEACHING_OVERLAY_NAME,
            overlay.GhostTeachingOverlay(
                name="wandelbots.omni.ui.ghost_teaching_overlay"
            ),
        )
        self._overlay_registry.register_overlay(
            overlay.COLLISION_WORLD_OVERLAY_NAME,
            overlay.CollisionWorldOverlay(
                name="wandelbots.omni.ui.collision_world_overlay"
            ),
        )
        self._overlay_registry.register_overlay(
            overlay.ROBOT_OVERLAY_NAME,
            overlay.RobotOverlay(name="wandelbots.omni.ui.robot_overlay"),
        )
        self._envelope_overlay = overlay.ReachabilityEnvelopeOverlay(
            name="wandelbots.omni.ui.reachability_envelope_overlay"
        )
        self._overlay_registry.register_overlay(
            overlay.REACHABILITY_ENVELOPE_OVERLAY_NAME,
            self._envelope_overlay,
        )

    def _deregister_bundled_packages(self) -> None:
        # Not get_extension_root(): during shutdown the extension manager
        # may not reliably know about this extension anymore.
        try:
            pre_bundle_path = (
                Path(__file__).absolute().parents[2].joinpath("pip_prebundle")
            )
            if not pre_bundle_path.exists():
                raise FileNotFoundError(
                    f"Pre-bundle path does not exist: {pre_bundle_path}"
                )
            sys.path = [p for p in sys.path if p != str(pre_bundle_path)]
            carb.log_verbose(
                f"Deregistered bundled packages from {str(pre_bundle_path)}"
            )
        except FileNotFoundError as e:
            carb.log_error(f"{str(e)} Skipping deregistration of bundled packages.")
