import omni.kit.test
import torch

from .test_fixtures import assert_close


class TestAssertClose(omni.kit.test.AsyncTestCase):
    async def test_numbers_within_the_tolerance_are_close(self):
        assert_close(self, 1.0, 1.0 + 1e-7)

    async def test_numbers_further_apart_than_the_tolerance_are_not(self):
        with self.assertRaises(AssertionError):
            assert_close(self, 1.0, 1.0 + 1e-5)

    async def test_the_tolerance_can_be_widened(self):
        assert_close(self, 1.0, 1.05, tolerance=0.1)

    async def test_lists_and_tuples_are_compared_item_by_item_at_any_depth(self):
        assert_close(self, ([1.0, 2.0], [3.0]), ([1.0 + 1e-7, 2.0], [3.0 - 1e-7]))

    async def test_one_item_that_is_off_fails_the_comparison(self):
        with self.assertRaises(AssertionError):
            assert_close(self, [[1.0, 2.0]], [[1.0, 2.5]])

    async def test_another_number_of_items_fails_the_comparison(self):
        with self.assertRaises(AssertionError):
            assert_close(self, [1.0, 2.0], [1.0])

    async def test_a_number_is_not_close_to_a_list(self):
        with self.assertRaises(AssertionError):
            assert_close(self, [1.0], 1.0)

    async def test_a_tensor_is_compared_like_the_list_of_its_values(self):
        """A value that went through a float32 tensor is not the float it was."""
        assert_close(self, [0.1, 0.2], torch.tensor([0.1, 0.2], dtype=torch.float32))

    async def test_a_tensor_that_is_off_fails_the_comparison(self):
        with self.assertRaises(AssertionError):
            assert_close(self, [0.1, 0.2], torch.tensor([0.1, 0.3]))
