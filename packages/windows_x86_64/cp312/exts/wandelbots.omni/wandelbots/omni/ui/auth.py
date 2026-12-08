import asyncio
from typing import Callable, Optional
import omni.ui as ui
import webbrowser
import carb
from wandelbots.omni.ui.utils import defer_call
import omni.kit.clipboard as clipboard
from wandelbots.omni.nova_sdk.errors import NovaSdkError
from wandelbots.omni.nova_sdk.hosts import is_safe_verification_url
from wandelbots.omni.nova_sdk.session import session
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
        self._close_button_lbl = "Close"
        self._auth_button_lbl = "Open instance confirmation"
        self._auth_subline_lbl = "This code must be identical to the code displayed during the instance confirmation:"
        self._success_headline_lbl = "Authentication successful. Happy simulating!"
        self._error_headline_lbl = (
            "Authentication not possible. Please try again later."
        )
        self._auth_config_id = auth_config_id
        if not session().has_provider(auth_config_id):
            raise ValueError(f"No authentication config named '{auth_config_id}'")
        self._sign_in_task: asyncio.Future | None = None

    def build_ui(
        self,
        verification_uri: str,
        user_code: str,
        verification_uri_complete: Optional[str] = None,
    ) -> None:
        verification_url = verification_uri or verification_uri_complete
        if not verification_url or not is_safe_verification_url(verification_url):
            # The page asks for the user's credentials; never send them to one
            # that is neither HTTPS nor on this machine.
            carb.log_error(
                f"Refusing to open the sign-in page {verification_url!r}: "
                "it is neither HTTPS nor plain HTTP on this machine"
            )
            self._on_dismissed()
            return
        if self._container is None:
            carb.log_warn("No container to build the authentication dialog in")
            return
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

    async def _sign_in(self) -> None:
        """Run the sign-in; the dialog shows the code as soon as it is in."""

        def on_code(
            verification_uri: str,
            user_code: str,
            verification_uri_complete: Optional[str],
        ) -> None:
            defer_call(
                lambda: self.build_ui(
                    verification_uri, user_code, verification_uri_complete
                )
            )

        try:
            await session().sign_in(self._auth_config_id, on_code)
        except asyncio.CancelledError:
            carb.log_info(f"Sign-in of {self._auth_config_id} cancelled")
            raise
        except NovaSdkError as error:
            carb.log_error(f"Error during authentication: {error}")
            self._notify(False)
            return
        self._notify(True)

    def _notify(self, success: bool) -> None:
        if self._callback is None:
            return
        self._callback(success)

    def _on_dismissed(self):
        if self._sign_in_task is not None:
            self._sign_in_task.cancel()
        self._notify(False)

    def _on_copy_to_clipboard(self, url):
        clipboard.copy(url)
        carb.log_info("Copying URL to clipboard. Waiting for callback...")

    def _on_open_in_browser(self, url):
        webbrowser.open(url)
        carb.log_info("Open in browser. Waiting for callback...")

    def show(
        self, container: ui.Widget, callback: Optional[Callable[[bool], None]] = None
    ) -> None:
        self._container = container
        self._callback = callback
        carb.log_verbose("Fetching device code")
        self._sign_in_task = run_coroutine(self._sign_in())
