from unittest.mock import patch

import omni.kit.test
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

from wandelbots.omni.utils.pose_prim import (
    GIZMO_PROTOTYPE_PATH,
    GIZMO_PROTOTYPE_SCOPE,
    LEGACY_GIZMO_PROTOTYPE_PATH,
    create_pose_prim,
    embed_gizmo,
)


class TestPoseGizmo(omni.kit.test.AsyncTestCase):
    def make_stage(self) -> Usd.Stage:
        stage = Usd.Stage.CreateInMemory("TestPoseGizmo")
        UsdGeom.Xform.Define(stage, "/World")
        return stage

    def reopen_without_session_layer(self, stage: Usd.Stage) -> Usd.Stage:
        """Compose the stage from its root layer alone, the way a reload does."""
        reopened = Usd.Stage.Open(Sdf.Layer.CreateAnonymous())
        reopened.GetRootLayer().TransferContent(stage.GetRootLayer())
        return reopened

    async def test_poses_share_a_single_gizmo_prototype(self):
        stage = self.make_stage()

        first_path = create_pose_prim(stage, parent_path="/World")
        second_path = create_pose_prim(stage, parent_path="/World")

        self.assertEqual(1, len(stage.GetPrototypes()))
        layer = stage.GetRootLayer()
        self.assertTrue(layer.GetPrimAtPath(GIZMO_PROTOTYPE_PATH).nameChildren)
        for path in (first_path, second_path):
            self.assertTrue(stage.GetPrimAtPath(path).IsInstance())
            # The geometry lives in the template only, never copied into the pose.
            self.assertFalse(layer.GetPrimAtPath(path).nameChildren)

    async def test_template_is_hidden_but_poses_are_not(self):
        stage = self.make_stage()

        pose_path = create_pose_prim(stage, parent_path="/World")

        scope = UsdGeom.Scope.Get(stage, GIZMO_PROTOTYPE_SCOPE)
        self.assertEqual(UsdGeom.Tokens.invisible, scope.GetVisibilityAttr().Get())
        self.assertEqual(
            UsdGeom.Tokens.inherited,
            UsdGeom.Imageable(stage.GetPrimAtPath(pose_path)).ComputeVisibility(),
        )

    async def test_pose_keeps_its_gizmo_when_a_marker_was_created_first(self):
        stage = self.make_stage()

        # Trajectory markers are authored into the session layer, which is dropped
        # on reload.
        previous_target = stage.GetEditTarget()
        stage.SetEditTarget(stage.GetSessionLayer())
        embed_gizmo(stage, "/World/marker_0")
        stage.SetEditTarget(previous_target)

        pose_path = create_pose_prim(stage, parent_path="/World")

        self.assertIsNotNone(stage.GetRootLayer().GetPrimAtPath(GIZMO_PROTOTYPE_PATH))
        reopened = self.reopen_without_session_layer(stage)
        self.assertEqual(1, len(reopened.GetPrototypes()))
        self.assertTrue(reopened.GetPrimAtPath(pose_path).IsInstance())
        self.assertFalse(reopened.GetPrimAtPath("/World/marker_0"))

    async def test_embed_gizmo_replaces_what_the_prim_was(self):
        stage = self.make_stage()
        mesh = UsdGeom.Mesh.Define(stage, "/World/Thing")
        UsdGeom.Xform.Define(stage, "/World/Thing/Leftover")
        UsdPhysics.RigidBodyAPI.Apply(mesh.GetPrim())
        UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())

        embed_gizmo(stage, "/World/Thing")

        prim = stage.GetPrimAtPath("/World/Thing")
        self.assertEqual("Xform", prim.GetTypeName())
        self.assertFalse(prim.HasAPI(UsdPhysics.RigidBodyAPI))
        self.assertFalse(prim.HasAPI(UsdPhysics.CollisionAPI))
        self.assertFalse(stage.GetPrimAtPath("/World/Thing/Leftover"))

    async def test_template_never_references_itself(self):
        stage = self.make_stage()

        create_pose_prim(stage, parent_path="/World")
        embed_gizmo(stage, GIZMO_PROTOTYPE_PATH)

        self.assertFalse(stage.GetPrimAtPath(GIZMO_PROTOTYPE_PATH).IsInstance())

    async def test_a_prototypes_folder_the_user_already_has_is_left_alone(self):
        stage = self.make_stage()
        folder = UsdGeom.Xform.Define(stage, "/World/Prototypes")
        folder.AddTranslateOp().Set(Gf.Vec3d(1, 0, 0))
        UsdGeom.Cube.Define(stage, "/World/Prototypes/UserCube")

        pose_path = create_pose_prim(stage, parent_path="/World")

        prim = stage.GetPrimAtPath("/World/Prototypes")
        self.assertEqual("Xform", prim.GetTypeName())
        self.assertEqual(
            UsdGeom.Tokens.inherited,
            UsdGeom.Imageable(
                stage.GetPrimAtPath("/World/Prototypes/UserCube")
            ).ComputeVisibility(),
        )
        cube_world = UsdGeom.Xformable(
            stage.GetPrimAtPath("/World/Prototypes/UserCube")
        ).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        self.assertAlmostEqual(1.0, cube_world.ExtractTranslation()[0], places=6)
        # The template is still hidden and the pose still shows it.
        template = UsdGeom.Imageable(stage.GetPrimAtPath(GIZMO_PROTOTYPE_PATH))
        self.assertEqual(UsdGeom.Tokens.invisible, template.ComputeVisibility())
        self.assertEqual(
            UsdGeom.Tokens.inherited,
            UsdGeom.Imageable(stage.GetPrimAtPath(pose_path)).ComputeVisibility(),
        )


class TestGizmoTemplateInTheNovaScope(omni.kit.test.AsyncTestCase):
    """The template sits in the NOVA scope beside the scene; a stage of version 2.90
    or earlier has it under /World/Prototypes and gets it moved."""

    def make_stage_of_an_earlier_version(self) -> Usd.Stage:
        stage = Usd.Stage.CreateInMemory("TestGizmoTemplateInTheNovaScope")
        UsdGeom.Xform.Define(stage, "/World")
        UsdGeom.Xform.Define(stage, "/World/Prototypes")
        scope = UsdGeom.Scope.Define(stage, "/World/Prototypes/Wandelbots")
        scope.CreateVisibilityAttr(UsdGeom.Tokens.invisible)
        UsdGeom.Xform.Define(stage, LEGACY_GIZMO_PROTOTYPE_PATH)
        UsdGeom.Cube.Define(stage, LEGACY_GIZMO_PROTOTYPE_PATH + "/Body")
        pose = UsdGeom.Xform.Define(stage, "/World/Old_Pose").GetPrim()
        pose.GetReferences().AddInternalReference(Sdf.Path(LEGACY_GIZMO_PROTOTYPE_PATH))
        pose.SetInstanceable(True)
        return stage

    def _reference_targets(self, layer: Sdf.Layer, path: str) -> list[Sdf.Path]:
        references = layer.GetPrimAtPath(path).referenceList
        return [
            reference.primPath for reference in references.GetAddedOrExplicitItems()
        ]

    async def test_a_new_template_sits_in_the_nova_scope_beside_the_scene(self):
        stage = Usd.Stage.CreateInMemory("TestGizmoTemplateNew")
        UsdGeom.Xform.Define(stage, "/World")

        create_pose_prim(stage, parent_path="/World")

        self.assertEqual("/WandelbotsNOVA/Prototypes/PoseGizmo", GIZMO_PROTOTYPE_PATH)
        self.assertTrue(stage.GetPrimAtPath(GIZMO_PROTOTYPE_PATH))
        self.assertFalse(stage.GetPrimAtPath("/World/Prototypes"))

    async def test_a_template_of_an_earlier_version_moves_with_its_poses(self):
        stage = self.make_stage_of_an_earlier_version()

        new_pose = create_pose_prim(stage, parent_path="/World")

        layer = stage.GetRootLayer()
        self.assertIsNone(layer.GetPrimAtPath(LEGACY_GIZMO_PROTOTYPE_PATH))
        self.assertFalse(stage.GetPrimAtPath("/World/Prototypes"))
        self.assertEqual(
            [Sdf.Path(GIZMO_PROTOTYPE_PATH)],
            self._reference_targets(layer, "/World/Old_Pose"),
        )
        self.assertEqual(1, len(stage.GetPrototypes()))
        for path in ("/World/Old_Pose", new_pose):
            self.assertTrue(stage.GetPrimAtPath(path).IsInstance())

    async def test_a_template_a_read_only_layer_points_at_is_kept(self):
        stage = self.make_stage_of_an_earlier_version()
        locked = Sdf.Layer.CreateAnonymous()
        stage.GetRootLayer().subLayerPaths.append(locked.identifier)
        spec = Sdf.CreatePrimInLayer(locked, "/World/Locked_Pose")
        spec.specifier = Sdf.SpecifierDef
        spec.typeName = "Xform"
        spec.referenceList.Prepend(
            Sdf.Reference("", Sdf.Path(LEGACY_GIZMO_PROTOTYPE_PATH))
        )
        spec.instanceable = True
        locked.SetPermissionToEdit(False)

        create_pose_prim(stage, parent_path="/World")

        layer = stage.GetRootLayer()
        self.assertIsNotNone(layer.GetPrimAtPath(LEGACY_GIZMO_PROTOTYPE_PATH))
        self.assertTrue(stage.GetPrimAtPath("/World/Locked_Pose").IsInstance())
        self.assertIsNotNone(layer.GetPrimAtPath(GIZMO_PROTOTYPE_PATH))
        self.assertEqual(
            [Sdf.Path(GIZMO_PROTOTYPE_PATH)],
            self._reference_targets(layer, "/World/Old_Pose"),
        )

    async def test_a_template_that_cannot_be_moved_is_copied_from_the_gizmo_file(self):
        stage = self.make_stage_of_an_earlier_version()
        copy_spec = Sdf.CopySpec
        layer = stage.GetRootLayer()

        def refuse_the_move(source, source_path, target, target_path):
            if source == target:
                return False
            return copy_spec(source, source_path, target, target_path)

        with patch.object(Sdf, "CopySpec", refuse_the_move):
            new_pose = create_pose_prim(stage, parent_path="/World")

        self.assertIsNotNone(layer.GetPrimAtPath(GIZMO_PROTOTYPE_PATH))
        self.assertIsNotNone(layer.GetPrimAtPath(LEGACY_GIZMO_PROTOTYPE_PATH))
        self.assertEqual(
            [Sdf.Path(LEGACY_GIZMO_PROTOTYPE_PATH)],
            self._reference_targets(layer, "/World/Old_Pose"),
        )
        self.assertEqual(
            [Sdf.Path(GIZMO_PROTOTYPE_PATH)], self._reference_targets(layer, new_pose)
        )
