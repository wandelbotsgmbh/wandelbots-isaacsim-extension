from typing import Callable, Optional
import omni.ui as ui
import webbrowser
import carb
from wandelbots.omni.ui.utils import defer_call
import omni.kit.clipboard as clipboard
from wandelbots.omni.utils.auth import (
    store_auth_tokens,
    poll_token_endpoint,
    get_device_code_info,
    get_auth_config,
    create_auth_controller,
)
from wandelbots.omni.ui.colors import NOVAColor
from wandelbots.omni.ui.wb_theme import (
    TOOLTIP_RESET,
    BUTTON_HEIGHT,
    BUTTON_PRIMARY_STYLE,
    BUTTON_STYLE,
    CORNER_RADIUS,
    FORM_SIDE_MARGIN,
    build_tooltip,
)
from omni.kit.async_engine import run_coroutine


class Auth0UIBuilder:
    def __init__(self, auth_config_id: str):
        self._container: ui.Widget | None = None
        self._callback: Callable[[bool], None] | None = None
        self._dismissed = False
        self._close_button_lbl = "Close"
        self._auth_button_lbl = "Open instance confirmation"
        self._auth_subline_lbl = "This code must be identical to the code displayed during the instance confirmation:"
        self._success_headline_lbl = "Authentication successful. Happy simulating!"
        self._error_headline_lbl = (
            "Authentication not possible. Please try again later."
        )
        self._auth_config_id = auth_config_id
        auth_config = get_auth_config(auth_config_id)
        if auth_config is None:
            raise ValueError(f"No authentication config named '{auth_config_id}'")
        self._auth_config = auth_config
        self._polling = False
        self._device_code: str | None = None
        self._auth_controller = create_auth_controller(self._auth_config)

    def build_ui(self, device_code_info: dict) -> None:
        if self._container is None:
            carb.log_warn("No container to build the authentication dialog in")
            return

        verification_url = device_code_info.get(
            "verification_uri"
        ) or device_code_info.get("verification_uri_complete")
        if verification_url is None:
            carb.log_error("The device code response carries no verification URL")
            return

        user_code = device_code_info.get("user_code", "")

        # Store device code and interval for polling
        self._device_code = device_code_info.get("device_code")
        self._interval = device_code_info.get("interval", 5)
        self._expires_in = device_code_info.get("expires_in", 900)

        # Build complete verification URL
        if user_code and "?" not in verification_url:
            verification_url = f"{verification_url}?user_code={user_code}"

        with self._container:
            with ui.HStack():
                ui.Spacer(width=FORM_SIDE_MARGIN)
                with ui.VStack(spacing=8, width=ui.Fraction(1)):
                    ui.Label(
                        "Authenticate by following these steps:",
                        style={"font_size": 16},
                        alignment=ui.Alignment.LEFT,
                    )
                    ui.Label(
                        '1. Click "Open in browser" below (or "Copy URL" to paste it in your browser)',
                        word_wrap=True,
                        alignment=ui.Alignment.LEFT,
                    )
                    ui.Label(
                        "2. If asked, enter the following code and complete authentication",
                        word_wrap=True,
                        alignment=ui.Alignment.LEFT,
                    )

                    with ui.ZStack(height=60):
                        ui.Rectangle(
                            style={
                                "background_color": NOVAColor.LAYER_DROPDOWN_BODY.color,
                                "border_radius": CORNER_RADIUS,
                            }
                        )
                        ui.Label(
                            user_code,
                            alignment=ui.Alignment.CENTER,
                            style={"font_size": 24, "color": 0xFFFFFFFF},
                        )

                    ui.Spacer(height=5)

                    with ui.HStack(spacing=5):
                        ui.Button(
                            "Cancel",
                            width=0,
                            height=BUTTON_HEIGHT,
                            style={**BUTTON_STYLE, **TOOLTIP_RESET},
                            tooltip_fn=lambda: build_tooltip(
                                "Cancel the sign-in and close this dialog."
                            ),
                            clicked_fn=lambda: self._on_dismissed(),
                        )
                        ui.Spacer()
                        ui.Button(
                            "Copy URL",
                            width=0,
                            height=BUTTON_HEIGHT,
                            style={**BUTTON_STYLE, **TOOLTIP_RESET},
                            tooltip_fn=lambda url=verification_url: build_tooltip(
                                f"Copies the verification URL to your clipboard: {url}"
                            ),
                            clicked_fn=lambda: self._on_copy_to_clipboard(
                                verification_url
                            ),
                        )
                        ui.Button(
                            "Open in browser",
                            width=0,
                            height=BUTTON_HEIGHT,
                            style={**BUTTON_PRIMARY_STYLE, **TOOLTIP_RESET},
                            tooltip_fn=lambda url=verification_url: build_tooltip(
                                f"Opens the verification URL in your default web browser: {url}"
                            ),
                            clicked_fn=lambda: self._on_open_in_browser(
                                verification_url
                            ),
                        )
                ui.Spacer(width=FORM_SIDE_MARGIN)

    async def _check_auth_status(self):
        """Async function to check authentication status and update UI"""
        try:
            carb.log_info("Starting token polling...")
            if self._device_code is None:
                raise ValueError("No device code to poll the token endpoint with")
            token_response = await poll_token_endpoint(
                self._auth_controller,
                self._device_code,
                self._interval,
                self._expires_in,
            )
            store_auth_tokens(token_response, self._auth_config_id)
            self._polling = False
            self._notify(True)

        except Exception as e:
            carb.log_error(f"Error during authentication: {e}")
            if self._dismissed:
                self._polling = False
                self._notify(False)
                return

            self._polling = False
            self._notify(False)

    def _notify(self, success: bool) -> None:
        if self._callback is None:
            return
        self._callback(success)

    def _on_dismissed(self):
        self._polling = False
        self._notify(False)

    def _on_copy_to_clipboard(self, url):
        """Helper function to handle button click"""
        if not self._polling:
            self._waiting_for_auth()
        clipboard.copy(url)
        carb.log_info("Copying URL to clipboard. Waiting for callback...")

    def _on_open_in_browser(self, url):
        """Helper function to handle button click"""
        if not self._polling:
            self._waiting_for_auth()
        webbrowser.open(url)
        carb.log_info("Open in browser. Waiting for callback...")

    def _waiting_for_auth(self):
        self._polling = True

        carb.log_info("Copying URL to clipboard. Waiting for callback...")
        # Create task in the event loop
        run_coroutine(self._check_auth_status())

    def _show_device_code_ui(self):
        carb.log_verbose("Fetching device code")
        run_coroutine(get_device_code_info(self._auth_controller)).add_done_callback(
            lambda device_code: defer_call(lambda: self.build_ui(device_code.result()))
        )

    def show(
        self, container: ui.Widget, callback: Optional[Callable[[bool], None]] = None
    ) -> None:
        self._container = container
        self._callback = callback
        self._show_device_code_ui()
