"""The Property window section where a pose gets its description."""

from __future__ import annotations

from omni.kit.property.usd.usd_property_widget import UsdPropertyUiEntry
from pxr import Usd

from wandelbots.omni.ui.schema.widgets.placeholders import with_placeholder
from wandelbots.omni.ui.schema.widgets.prim_section import PrimSection
from wandelbots.omni.utils.pose_prim import POSE_DESCRIPTION_ATTRIBUTE, is_pose_prim

TITLE = "Pose"
DESCRIPTION_LABEL = "Description"


class PoseDescriptionWidget(PrimSection):
    """The description a pose is published to NOVA with."""

    def __init__(self) -> None:
        super().__init__(TITLE, collapsed=False)

    def shows(self, prim: Usd.Prim | None) -> bool:
        return is_pose_prim(prim)

    def _filter_props_to_build(self, props: list[Usd.Property]) -> list[Usd.Property]:
        return [prop for prop in props if prop.GetName() == POSE_DESCRIPTION_ATTRIBUTE]

    def _get_shared_properties_from_selected_prims(
        self, anchor_prim: Usd.Prim
    ) -> list[UsdPropertyUiEntry] | None:
        return with_placeholder(
            super()._get_shared_properties_from_selected_prims(anchor_prim),
            POSE_DESCRIPTION_ATTRIBUTE,
        )

    def _customize_props_layout(
        self, props: list[UsdPropertyUiEntry]
    ) -> list[UsdPropertyUiEntry]:
        for prop in props:
            prop.override_display_name(DESCRIPTION_LABEL)
        return props
