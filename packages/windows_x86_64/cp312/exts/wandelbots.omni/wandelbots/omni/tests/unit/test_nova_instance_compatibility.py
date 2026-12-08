"""Unit tests for NOVAInstance.is_compatible.

The minimum is the newer of the nova-sim-sdk minimum and the API client version.
Only the release segment counts: an instance reporting 26.9.0.dev77 or 26.9.0rc1 runs release 26.9.0.
"""

from packaging.version import Version

import nova_sim_sdk
import omni.kit.test
from wandelbots_api_client.v2 import __version__ as api_client_version

from wandelbots.omni.instances.models import NOVACustomInstance
from wandelbots.omni.nova_sdk.compat import minimum_nova_version


def _instance_with_version(version: str | None) -> NOVACustomInstance:
    instance = NOVACustomInstance(host="10.0.0.1", name="test-instance")
    instance.version = Version(version) if version is not None else None
    return instance


class TestNovaInstanceCompatibility(omni.kit.test.AsyncTestCase):
    def _minimum(self) -> Version:
        return Version(minimum_nova_version())

    async def test_no_version_is_incompatible(self):
        self.assertFalse(_instance_with_version(None).is_compatible)

    async def test_older_release_is_incompatible(self):
        older = f"{self._minimum().major - 1}.99.0"

        self.assertFalse(_instance_with_version(older).is_compatible)

    async def test_the_minimum_release_is_compatible(self):
        self.assertTrue(_instance_with_version(str(self._minimum())).is_compatible)

    async def test_newer_release_is_compatible(self):
        newer = f"{self._minimum().major + 1}.0.0"

        self.assertTrue(_instance_with_version(newer).is_compatible)

    async def test_a_pre_release_of_the_minimum_is_compatible(self):
        instance = _instance_with_version(f"{self._minimum()}rc1")

        self.assertTrue(instance.is_compatible)

    async def test_a_dev_build_of_the_minimum_is_compatible(self):
        instance = _instance_with_version(f"{self._minimum()}.dev77")

        self.assertTrue(instance.is_compatible)

    async def test_a_local_build_of_the_minimum_is_compatible(self):
        instance = _instance_with_version(f"{self._minimum()}+a25f3c1")

        self.assertTrue(instance.is_compatible)

    async def test_the_minimum_names_a_release(self):
        self.assertEqual(len(self._minimum().release), 3)

    async def test_the_minimum_is_not_below_the_sdk_minimum(self):
        sdk_minimum = Version(nova_sim_sdk.supported_nova().minimum_os_version)

        self.assertGreaterEqual(self._minimum().release, sdk_minimum.release)

    async def test_the_minimum_is_not_below_the_api_client(self):
        self.assertGreaterEqual(
            self._minimum().release, Version(api_client_version).release
        )

    async def test_a_release_below_the_api_client_is_incompatible(self):
        api_client = Version(api_client_version).release
        older = f"{api_client[0]}.{api_client[1] - 1}.0"

        self.assertFalse(_instance_with_version(older).is_compatible)
