"""Merging the triangles of a collider hull into flat faces.

The robot previews and collider overlays draw NOVA's convex hulls from these
faces. A face that is not flat draws as a broken mesh, and a face outline that
touches itself used to stop the outline walk from ever finishing.
"""

from __future__ import annotations

import math

import numpy as np
import omni.kit.test

from wandelbots.omni.utils.mesh import MeshUtils

CYLINDER_SEGMENTS = 64


def hull_faces(points: list[tuple[float, float, float]]) -> list[list[tuple]]:
    vertices, faces, _ = MeshUtils.triangulate_convex_hull(points)
    corners = [tuple(float(c) for c in vertices[index]) for f in faces for index in f]
    return MeshUtils.get_boundary_edges_from_triangles(corners)


def largest_off_plane_distance(face: list[tuple]) -> float:
    points = np.array(face, dtype=np.float64)
    centered = points - points.mean(axis=0)
    plane_normal = np.linalg.svd(centered)[2][2]
    return float(np.abs(centered @ plane_normal).max())


class TestHullFaceMerge(omni.kit.test.AsyncTestCase):
    async def test_cube_merges_into_six_quads(self):
        corners = [
            (x, y, z) for x in (0.0, 1.0) for y in (0.0, 1.0) for z in (0.0, 1.0)
        ]

        faces = hull_faces(corners)

        self.assertEqual(sorted(len(face) for face in faces), [4] * 6)

    async def test_finely_segmented_cylinder_keeps_its_side_faces_apart(self):
        # Neighbouring side faces differ by less than the merge angle, so a
        # merge that compares neighbours joins the whole side into one face.
        points = [
            (
                math.cos(2 * math.pi * segment / CYLINDER_SEGMENTS),
                math.sin(2 * math.pi * segment / CYLINDER_SEGMENTS),
                height,
            )
            for segment in range(CYLINDER_SEGMENTS)
            for height in (0.0, 0.2)
        ]

        faces = hull_faces(points)

        self.assertEqual(len(faces), CYLINDER_SEGMENTS + 2)
        for face in faces:
            self.assertLess(largest_off_plane_distance(face), 1e-9)

    async def test_outline_that_touches_itself_finishes(self):
        # A flat square with a triangular hole whose tip sits on a corner, so
        # the outline passes that corner twice. Listed in an order that used
        # to send the outline walk round the hole forever.
        corner = (0.0, 0.0, 0.0)
        right = (3.0, 0.0, 0.0)
        far = (3.0, 3.0, 0.0)
        top = (0.0, 3.0, 0.0)
        hole_right = (2.0, 1.0, 0.0)
        hole_top = (1.0, 2.0, 0.0)
        triangles = [
            (hole_right, far, hole_top),
            (corner, right, hole_right),
            (right, far, hole_right),
            (far, top, hole_top),
            (top, corner, hole_top),
        ]

        faces = MeshUtils.get_boundary_edges_from_triangles(
            [vertex for triangle in triangles for vertex in triangle]
        )

        self.assertEqual(len(faces), 1)
        self.assertEqual(len(faces[0]), len(set(faces[0])))
