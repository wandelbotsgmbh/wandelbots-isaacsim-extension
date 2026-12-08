"""Unit tests for how an ApiConfiguration shows up in the log."""

import omni.kit.test

from wandelbots.omni.utils.api import ApiConfiguration


class TestApiConfigurationText(omni.kit.test.AsyncTestCase):
    async def test_the_token_never_shows(self):
        configuration = ApiConfiguration(
            host="abc.instance.wandelbots.io",
            secure_connection=True,
            access_token="secret-access-token",
        )

        self.assertNotIn("secret-access-token", str(configuration))
        self.assertNotIn("secret-access-token", repr(configuration))

    async def test_another_token_gives_another_text(self):
        # The IO services are keyed by this text, so a new token gets a new one.
        first = ApiConfiguration(host="host", access_token="first")
        second = ApiConfiguration(host="host", access_token="second")

        self.assertNotEqual(str(first), str(second))
