"""Enter confirms a dialog, a frame after the key, so a field being typed in has
stored its value."""

from __future__ import annotations

import carb.input
import omni.kit.app
import omni.kit.test
import omni.ui as ui

from wandelbots.omni.ui.utils import EnterKey

_ENTER = int(carb.input.KeyboardInput.ENTER)
_NUMPAD_ENTER = int(carb.input.KeyboardInput.NUMPAD_ENTER)
_A = int(carb.input.KeyboardInput.A)
_CTRL = int(carb.input.KEYBOARD_MODIFIER_FLAG_CONTROL)
_NUM_LOCK = int(carb.input.KEYBOARD_MODIFIER_FLAG_NUM_LOCK)


class TestEnterKey(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        self.calls: list[str] = []
        self.window = ui.Window("TestEnterKey", width=100, height=100)
        self.key = EnterKey(self.window, lambda: self.calls.append("enter"))

    async def tearDown(self):
        self.key.close()
        self.window.destroy()

    async def _next_frames(self):
        for _ in range(2):
            await omni.kit.app.get_app().next_update_async()

    async def test_enter_confirms_one_frame_later(self):
        self.key.handle(_ENTER, 0, True)
        self.assertEqual([], self.calls)

        await self._next_frames()

        self.assertEqual(["enter"], self.calls)

    async def test_enter_in_a_field_confirms_too(self):
        self.key.handle(_ENTER, ui.Widget.FLAG_WANT_CAPTURE_KEYBOARD, True)
        await self._next_frames()

        self.assertEqual(["enter"], self.calls)

    async def test_the_number_pad_enter_confirms_too(self):
        self.key.handle(_NUMPAD_ENTER, 0, True)
        await self._next_frames()

        self.assertEqual(["enter"], self.calls)

    async def test_enter_with_a_lock_key_on_confirms_too(self):
        self.key.handle(_NUMPAD_ENTER, _NUM_LOCK, True)
        await self._next_frames()

        self.assertEqual(["enter"], self.calls)

    async def test_other_keys_ctrl_enter_and_the_release_do_nothing(self):
        self.key.handle(_A, 0, True)
        self.key.handle(_ENTER, _CTRL, True)
        self.key.handle(_ENTER, 0, False)
        await self._next_frames()

        self.assertEqual([], self.calls)

    async def test_enter_pressed_just_before_close_does_nothing(self):
        self.key.handle(_ENTER, 0, True)

        self.key.close()
        await self._next_frames()

        self.assertEqual([], self.calls)

    async def test_after_close_enter_does_nothing(self):
        self.key.close()

        self.key.handle(_ENTER, 0, True)
        await self._next_frames()

        self.assertEqual([], self.calls)
