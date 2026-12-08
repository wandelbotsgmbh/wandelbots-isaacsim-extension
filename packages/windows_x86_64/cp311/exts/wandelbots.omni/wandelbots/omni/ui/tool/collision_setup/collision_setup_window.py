import weakref

from wandelbots.omni.ui.tool.tabbed_tool_window import (
    TabbedToolWindow,
    TabPage,
    ToolWindowSubscription,
    register_tool_window,
)
from wandelbots.omni.ui.widgets.collapsible_section import CollapsibleSection
from wandelbots.omni.ui.widgets.icon_button import IconButton

from .widgets.collision_export_form import CollisionExportForm
from .widgets.collision_load_setup_form import CollisionLoadSetupForm

WINDOW_TITLE = "Collision Setup"


class CollisionSetupWindow(TabbedToolWindow):
    def __init__(self):
        super().__init__(
            WINDOW_TITLE,
            [
                TabPage("Export to NOVA", CollisionExportForm),
                TabPage("Import from NOVA", self._build_load_page),
            ],
        )

    @staticmethod
    def _build_load_page() -> CollisionLoadSetupForm:
        # The header is built before the form it refreshes exists.
        form_reference: list[weakref.ReferenceType[CollisionLoadSetupForm]] = []

        def refresh() -> None:
            form = form_reference[0]() if form_reference else None
            if form is not None:
                form.refresh_instances()

        def refresh_button(_section: CollapsibleSection) -> None:
            IconButton(
                icon="refresh.svg",
                tooltip=(
                    "Reload the NOVA instances, the cell and its stored collision "
                    "setups. The selected instance stays selected."
                ),
                clicked_fn=refresh,
            )

        load_section = CollapsibleSection(
            "Load Setup", collapsed=False, build_header_fn=refresh_button
        )
        with load_section.body:
            form = CollisionLoadSetupForm()
        form_reference.append(weakref.ref(form))
        return form


def register_collision_setup_window() -> ToolWindowSubscription:
    return register_tool_window(
        CollisionSetupWindow(), WINDOW_TITLE, "toggle_collision_setup_window"
    )
