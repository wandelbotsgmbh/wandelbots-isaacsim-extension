"""The description a pose carries on the stage and edits in the Property window."""

from __future__ import annotations

import weakref

import omni.kit.app
import omni.kit.test
import omni.ui as ui
import omni.usd
from omni.kit.property.usd.placeholder_attribute import PlaceholderAttribute
from omni.kit.property.usd.prim_selection_payload import PrimSelectionPayload
from pxr import Sdf, Usd, UsdGeom

from wandelbots.omni.ui.schema.widgets.command_routine_widget import (
    CommandRoutinePropertiesWidget,
)
from wandelbots.omni.ui.schema.widgets.placeholders import text_placeholder
from wandelbots.omni.ui.schema.widgets.pose_description_widget import (
    DESCRIPTION_LABEL,
    PoseDescriptionWidget,
)
from wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_store import (
    CommandRoutinePlannerConfig,
)
from wandelbots.omni.ui.tool.command_routine_planner.routine_prims import (
    write_routine,
)
from wandelbots.omni.usd.command_routine_properties import DESCRIPTION_ATTRIBUTE
from wandelbots.omni.utils.pose_prim import (
    POSE_DESCRIPTION_ATTRIBUTE,
    authored_pose_description,
    get_pose_description,
    mark_as_pose_marker,
    set_pose_description,
)


class _PoseTestCase(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        # The test holds the stage: a prim alone does not keep it alive.
        self.stage = Usd.Stage.CreateInMemory("TestPoseDescription.usda")

    def _pose(self) -> Usd.Prim:
        prim = UsdGeom.Xform.Define(self.stage, "/World/approach").GetPrim()
        mark_as_pose_marker(prim)
        return prim


class TestPoseDescription(_PoseTestCase):
    async def test_a_pose_without_a_description_has_none(self):
        self.assertIsNone(get_pose_description(self._pose()))

    async def test_the_description_is_read_back(self):
        prim = self._pose()

        set_pose_description(prim, "Above the fixture, clear of the clamp")

        self.assertEqual(
            "Above the fixture, clear of the clamp", get_pose_description(prim)
        )

    async def test_an_empty_description_removes_the_attribute(self):
        prim = self._pose()
        set_pose_description(prim, "Approach")

        set_pose_description(prim, "")

        self.assertFalse(prim.HasAttribute(POSE_DESCRIPTION_ATTRIBUTE))
        self.assertIsNone(get_pose_description(prim))


class TestAuthoredPoseDescription(_PoseTestCase):
    """The export tells a pose that never had a description from a cleared one."""

    async def test_a_pose_that_never_had_one_says_none(self):
        self.assertIsNone(authored_pose_description(self._pose()))

    async def test_a_cleared_description_is_empty(self):
        prim = self._pose()
        set_pose_description(prim, "Approach")
        prim.GetAttribute(POSE_DESCRIPTION_ATTRIBUTE).Set("")

        self.assertEqual("", authored_pose_description(prim))


class TestPoseDescriptionField(_PoseTestCase):
    """The field a pose without a description shows in the Property window."""

    async def test_editing_the_field_writes_the_description(self):
        prim = self._pose()
        entry = text_placeholder(POSE_DESCRIPTION_ATTRIBUTE)

        attribute = PlaceholderAttribute(
            entry.prop_name, prim, entry.metadata
        ).CreateAttribute()
        attribute.Set("Weld start")

        self.assertEqual("Weld start", get_pose_description(prim))


def _texts(widget: ui.Widget) -> list[str]:
    found = [widget.text] if isinstance(widget, ui.Label) else []
    for child in ui.Inspector.get_children(widget):
        found.extend(_texts(child))
    return found


class TestPoseSection(omni.kit.test.AsyncTestCase):
    """The section as the Property window builds it."""

    async def setUp(self):
        await omni.usd.get_context().new_stage_async()
        self.stage = omni.usd.get_context().get_stage()
        self.window = ui.Window("test_pose_section", width=400, height=300)
        self.section = PoseDescriptionWidget()

    async def tearDown(self):
        self.section.clean()
        self.window.destroy()
        await omni.usd.get_context().new_stage_async()

    async def _shown_for(self, prim: Usd.Prim) -> list[str]:
        payload = PrimSelectionPayload(weakref.ref(self.stage), [prim.GetPath()])
        self.assertTrue(self.section.on_new_payload(payload))
        with self.window.frame:
            self.section.build_impl()
        for _ in range(5):
            await omni.kit.app.get_app().next_update_async()
        return _texts(self.window.frame)

    async def test_a_pose_without_a_description_shows_the_field(self):
        prim = UsdGeom.Xform.Define(self.stage, "/World/approach").GetPrim()
        mark_as_pose_marker(prim)

        self.assertIn(DESCRIPTION_LABEL, await self._shown_for(prim))
        self.assertFalse(prim.HasAttribute(POSE_DESCRIPTION_ATTRIBUTE))

    async def test_a_pose_with_a_description_shows_it_once(self):
        prim = UsdGeom.Xform.Define(self.stage, "/World/approach").GetPrim()
        mark_as_pose_marker(prim)
        set_pose_description(prim, "Weld start")

        texts = await self._shown_for(prim)

        self.assertEqual(1, texts.count(DESCRIPTION_LABEL))

    async def test_another_prim_gets_no_section(self):
        prim = self.stage.DefinePrim(Sdf.Path("/World/box"), "Xform")
        payload = PrimSelectionPayload(weakref.ref(self.stage), [prim.GetPath()])

        self.assertFalse(self.section.on_new_payload(payload))


class TestRoutineDescriptionField(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        await omni.usd.get_context().new_stage_async()
        self.stage = omni.usd.get_context().get_stage()
        self.stage.SetDefaultPrim(self.stage.DefinePrim("/World", "Xform"))
        self.window = ui.Window("test_routine_section", width=400, height=300)
        self.section = CommandRoutinePropertiesWidget()

    async def tearDown(self):
        self.section.clean()
        self.window.destroy()
        await omni.usd.get_context().new_stage_async()

    async def test_a_routine_without_a_description_shows_the_field(self):
        path = "/World/CommandRoutines/Weld"
        write_routine(None, path, CommandRoutinePlannerConfig(name="Weld"))
        prim = self.stage.GetPrimAtPath(path)
        description_before = prim.GetAttribute(DESCRIPTION_ATTRIBUTE).Get()
        payload = PrimSelectionPayload(weakref.ref(self.stage), [Sdf.Path(path)])
        self.assertTrue(self.section.on_new_payload(payload))

        with self.window.frame:
            self.section.build_impl()
        for _ in range(5):
            await omni.kit.app.get_app().next_update_async()

        self.assertIn(DESCRIPTION_LABEL, _texts(self.window.frame))
        self.assertEqual(
            description_before, prim.GetAttribute(DESCRIPTION_ATTRIBUTE).Get()
        )
