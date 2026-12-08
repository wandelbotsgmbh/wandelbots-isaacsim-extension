"""Sign-in, portal, host lookup and version probe against nova-sim-sdk's
stand-in NOVA instance, which also plays the sign-in provider and the portal.

Runs only when ``NOVA_STANDIN`` names the stand-in binary
(``nova-sim-standin`` from nova-sim-sdk's ``nova-sim-testkit``).
"""

import os
import subprocess
import unittest
import urllib.request

import omni.kit.test
from packaging.version import Version

from wandelbots.omni.instances.instances_api import NOVAInstancesAPI
from wandelbots.omni.instances.models import NOVACustomInstance

from .sdk_session_doubles import TemporarySession

STANDIN = os.environ.get("NOVA_STANDIN")
PROVIDER_ID = "standin"


@unittest.skipUnless(STANDIN, "NOVA_STANDIN names no stand-in binary")
class TestSessionAgainstStandIn(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        # Port 0 lets the stand-in pick one; its first line names its host.
        self._process = subprocess.Popen(
            [STANDIN, "0"], stdout=subprocess.PIPE, text=True
        )
        first_line = self._process.stdout.readline()
        self.host = first_line.strip().rsplit(" ", 1)[-1]

    async def tearDown(self):
        self._process.terminate()
        self._process.wait(timeout=10)
        self._process.stdout.close()

    def _providers_toml(self) -> str:
        return f"""
[[wandelbots.environments]]
id = "{PROVIDER_ID}"
name = "Stand-in"
domain = "http://{self.host}"
client_id = "standin"
audience = "nova-api"
"""

    def _authorize_sign_in(self) -> None:
        request = urllib.request.Request(
            f"http://{self.host}/standin/authorize-sign-in?authorized=true",
            method="POST",
        )
        # A fixed http:// URL to the local stand-in, never a caller's input.
        with urllib.request.urlopen(request, timeout=5):  # nosec B310
            pass

    async def test_signed_in_user_lists_and_reaches_the_instance(self):
        shown = []
        with TemporarySession(providers_toml=self._providers_toml()) as temporary:
            self._authorize_sign_in()
            await temporary.session.sign_in(
                PROVIDER_ID, lambda *code: shown.append(code[1])
            )
            token = temporary.session.auth_token(PROVIDER_ID)

            api = NOVAInstancesAPI()
            instances = api.get_cloud_instances()[PROVIDER_ID]
            host_token = api.get_auth_token_from_host(self.host, secure=True)
            plain_token = api.get_auth_token_from_host(self.host, secure=False)
            # The portal marks every instance secure, but the stand-in serves
            # plain HTTP, so it is probed as the on-prem instance it is.
            on_prem = NOVACustomInstance(host=self.host, name="stand-in")
            reachable = await api.probe_instance(on_prem)

        self.assertEqual(shown, ["STAND-IN"])
        self.assertEqual([instance.host for instance in instances], [self.host])
        self.assertEqual(host_token, token)
        self.assertIsNone(plain_token)
        self.assertTrue(reachable)
        self.assertEqual(on_prem.version, Version("26.8.0+standin"))
