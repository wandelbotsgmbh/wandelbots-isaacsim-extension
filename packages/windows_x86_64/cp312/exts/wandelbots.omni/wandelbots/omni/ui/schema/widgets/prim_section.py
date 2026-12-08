"""A Property window section for one kind of prim."""

from __future__ import annotations

from omni.kit.property.usd.prim_selection_payload import PrimSelectionPayload
from omni.kit.property.usd.usd_property_widget import UsdPropertiesWidget
from pxr import Usd


class PrimSection(UsdPropertiesWidget):
    """Shown while every selected prim is one that shows() accepts."""

    def shows(self, prim: Usd.Prim | None) -> bool:
        raise NotImplementedError

    def prim_has_schema(self, prim: Usd.Prim) -> bool:
        return self.shows(prim)

    def on_new_payload(self, payload: PrimSelectionPayload) -> bool:
        if not super().on_new_payload(payload) or not self._payload:
            return False
        return all(self.shows(self._get_prim(path)) for path in self._payload)
