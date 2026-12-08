"""Slug identifiers for datasets, poses and command routines.

The server validates every identifier against ``^[A-Za-z][A-Za-z0-9-]*$`` and answers a
violation with a 422 naming the field, so these are the rules a publish depends on.
"""

from __future__ import annotations

import omni.kit.test

from wandelbots.omni.core.teaching_datasets.slugs import (
    POSE_PREFIX,
    ROUTINE_PREFIX,
    SLUG_PATTERN,
    SlugAllocator,
    is_slug,
    pose_id_from_prim_name,
    prim_name_from_pose_id,
    slugify,
)


class TestSlugify(omni.kit.test.AsyncTestCase):
    async def test_plain_name_is_lowercased(self):
        self.assertEqual(slugify("Approach", prefix=POSE_PREFIX), "approach")

    async def test_separators_collapse_to_single_hyphen(self):
        self.assertEqual(slugify("Pick__Place 01", prefix=POSE_PREFIX), "pick-place-01")

    async def test_leading_digit_is_prefixed_not_stripped(self):
        """Stripping would collapse ``1_home`` and ``2_home`` onto the same slug."""
        self.assertEqual(slugify("1_home", prefix=POSE_PREFIX), "p-1-home")
        self.assertNotEqual(
            slugify("1_home", prefix=POSE_PREFIX), slugify("2_home", prefix=POSE_PREFIX)
        )

    async def test_accents_keep_their_base_letter(self):
        """Decomposition must drop the combining mark, not turn it into a separator."""
        self.assertEqual(slugify("\u00dcbergabe", prefix=POSE_PREFIX), "ubergabe")

    async def test_empty_name_falls_back_to_the_prefix(self):
        self.assertEqual(slugify("   ", prefix=ROUTINE_PREFIX), ROUTINE_PREFIX)
        self.assertEqual(slugify("---", prefix=ROUTINE_PREFIX), ROUTINE_PREFIX)

    async def test_every_result_is_accepted_by_the_pattern(self):
        names = [
            "Approach",
            "1_home",
            "   ",
            "---",
            "\u00dcbergabe",
            "Pick__Place 01",
            "9",
            "###",
            "a" * 200,
            "Pose.001",
            "Weld/Seam",
        ]
        for name in names:
            for prefix in (POSE_PREFIX, ROUTINE_PREFIX):
                slug = slugify(name, prefix=prefix)
                self.assertRegex(slug, SLUG_PATTERN, f"{name!r} -> {slug!r}")
                self.assertTrue(is_slug(slug))


class TestIsSlug(omni.kit.test.AsyncTestCase):
    async def test_rejects_what_the_server_rejects(self):
        for value in ["9bad", "bad_slug", "-lead", "has space", "", "\u00dc"]:
            self.assertFalse(is_slug(value), value)

    async def test_accepts_what_the_server_accepts(self):
        for value in ["a", "Approach", "weld-seam-2", "A1", "mg-0-ur10e-base"]:
            self.assertTrue(is_slug(value), value)


class TestPoseIdFromPrimName(omni.kit.test.AsyncTestCase):
    async def test_underscores_become_hyphens_and_case_is_kept(self):
        self.assertEqual(pose_id_from_prim_name("folge1_P0"), "folge1-P0")

    async def test_the_import_name_maps_back_to_the_identifier(self):
        for pose_id in ["up1-p3", "Weld", "base-9-approach"]:
            self.assertEqual(
                pose_id_from_prim_name(prim_name_from_pose_id(pose_id)), pose_id
            )

    async def test_a_name_that_gives_no_slug_is_slugified(self):
        self.assertEqual(pose_id_from_prim_name("_tmp"), "tmp")
        self.assertTrue(is_slug(pose_id_from_prim_name("_1")))


class TestSlugAllocator(omni.kit.test.AsyncTestCase):
    async def test_collisions_get_a_numeric_suffix(self):
        allocator = SlugAllocator()
        slugs = [allocator.allocate("Pose", prefix=POSE_PREFIX) for _ in range(3)]
        self.assertEqual(slugs, ["pose", "pose-2", "pose-3"])

    async def test_reserved_identifiers_are_not_handed_out(self):
        """Routines carried over from an earlier revision already own their slugs."""
        allocator = SlugAllocator()
        allocator.reserve("approach")
        self.assertEqual(
            allocator.allocate("Approach", prefix=POSE_PREFIX), "approach-2"
        )

    async def test_suffixed_results_are_still_valid_slugs(self):
        allocator = SlugAllocator()
        for _ in range(12):
            self.assertTrue(is_slug(allocator.allocate("1_home", prefix=POSE_PREFIX)))
