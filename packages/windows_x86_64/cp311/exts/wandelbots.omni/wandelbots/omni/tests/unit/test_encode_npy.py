"""The binary form of a depth or normals capture.

A client reads it with numpy.load alone, so the file has to name its dtype and
shape and must not need pickle.
"""

import io

import numpy as np
import omni.kit.test

from wandelbots.omni.periphery.camera_configuration import encode_npy, encode_npz


def load(payload: bytes) -> np.ndarray:
    return np.load(io.BytesIO(payload), allow_pickle=False)


class TestEncodeNpy(omni.kit.test.AsyncTestCase):
    async def test_the_values_come_back_unchanged(self):
        depth = np.array([[1500.0, 0.0], [250.5, 3.25]])
        np.testing.assert_allclose(load(encode_npy(depth)), depth)

    async def test_the_shape_is_kept(self):
        normals = np.zeros((4, 3, 3))
        self.assertEqual(load(encode_npy(normals)).shape, (4, 3, 3))

    async def test_values_are_little_endian_float32(self):
        loaded = load(encode_npy(np.ones((2, 2), dtype=np.float64)))
        self.assertEqual(loaded.dtype, np.dtype("<f4"))

    async def test_a_sliced_array_is_written_in_its_own_order(self):
        """The three normal components are a view into a four-component array."""
        four_components = np.arange(24, dtype=np.float64).reshape(2, 3, 4)
        three_components = four_components[..., :3]
        np.testing.assert_allclose(load(encode_npy(three_components)), three_components)

    async def test_it_is_far_smaller_than_the_json_of_the_same_values(self):
        normals = np.random.default_rng(0).uniform(-1.0, 1.0, (64, 64, 3))
        json_size = len(str(normals.tolist()))
        self.assertLess(len(encode_npy(normals)), json_size / 3)


class TestEncodeNpz(omni.kit.test.AsyncTestCase):
    async def test_every_output_is_an_entry_of_its_own(self):
        archive = np.load(
            io.BytesIO(
                encode_npz(
                    {
                        "color": np.zeros((2, 3, 3), dtype=np.uint8),
                        "depth": np.ones((2, 3)),
                    }
                )
            ),
            allow_pickle=False,
        )
        self.assertEqual(sorted(archive.files), ["color", "depth"])
        self.assertEqual(archive["color"].shape, (2, 3, 3))
        self.assertEqual(archive["depth"].shape, (2, 3))

    async def test_floats_become_float32_and_colour_stays_bytes(self):
        archive = np.load(
            io.BytesIO(
                encode_npz(
                    {
                        "color": np.zeros((1, 1, 3), dtype=np.uint8),
                        "normals": np.zeros((1, 1, 3), dtype=np.float64),
                    }
                )
            ),
            allow_pickle=False,
        )
        self.assertEqual(archive["color"].dtype, np.uint8)
        self.assertEqual(archive["normals"].dtype, np.dtype("<f4"))
