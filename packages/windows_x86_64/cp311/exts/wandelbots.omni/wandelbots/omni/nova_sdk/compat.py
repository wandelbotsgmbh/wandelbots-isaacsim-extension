"""Which NOVA versions the extension supports.

Two packages set a minimum: nova-sim-sdk (the NOVA it was built for) and the
wandelbots-api-client (the API the dataset and planner code speaks). The newer of
the two is the minimum, so an instance is never offered below what one of them needs.
"""

import nova_sim_sdk
from packaging.version import Version
from wandelbots_api_client.v2 import __version__ as _api_client_version


def _minimum_release() -> tuple[int, ...]:
    sdk_minimum = Version(nova_sim_sdk.supported_nova().minimum_os_version)
    api_client = Version(_api_client_version)
    return max(sdk_minimum.release, api_client.release)


def minimum_nova_version() -> str:
    """The oldest NOVA release the extension supports, as major.minor.patch."""
    return ".".join(str(part) for part in _minimum_release())


def is_supported_nova_version(version: Version) -> bool:
    """Whether the extension supports *version*.

    Only the release segment counts: a dev, pre-release or build suffix
    (26.9.0.dev77, 26.9.0rc1) is no part of what a version is placed by.
    """
    if version.release < _minimum_release():
        return False
    release = ".".join(str(part) for part in version.release)
    status = nova_sim_sdk.classify_nova_version(release).status
    return status == nova_sim_sdk.NovaSupport.SUPPORTED
