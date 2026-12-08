"""Host names as nova-sim-sdk reads them.

One NOVA instance appears under differently-shaped strings: the portal keeps the
scheme, a manually added on-prem host has none, and a prim stores it without.
Every host comparison therefore normalizes first.
"""

import ipaddress
import urllib.parse

import nova_sim_sdk

from wandelbots.omni.nova_sdk.errors import NovaSdkError


def normalize_host(host: str | None) -> str:
    """*host* as ``hostname[:port]``: no scheme, path or trailing dot, lower
    case. Empty for no host."""
    if not host:
        return ""
    return nova_sim_sdk.normalize_host(host)


def validate_host(text: str) -> tuple[str, bool]:
    """The ``hostname[:port]`` a user typed, and whether to use TLS: a
    ``https://`` says yes, ``http://`` no, and without a scheme only a cloud
    host does.

    Raises ValueError for an empty host, a URL with a path or anything that is
    no host name or IP address.
    """
    try:
        valid = nova_sim_sdk.validate_host(text)
    except nova_sim_sdk.NovaError as error:
        raise ValueError(str(error)) from error
    return valid.host, valid.secure


def address_to_send(host: str) -> str:
    """The hostname[:port] to put in a NovaTarget.

    validate_host, not normalize_host: the latter is for comparing hosts and may
    change what is sent. Raises NovaSdkError for a host the SDK refuses.
    """
    try:
        address, _ = validate_host(host)
    except ValueError as error:
        raise NovaSdkError(str(error)) from error
    return address


def is_cloud_host(host: str) -> bool:
    """Whether *host* is a NOVA cloud instance, by its name alone."""
    return bool(host) and nova_sim_sdk.is_cloud_host(host)


def is_loopback_host(hostname: str) -> bool:
    if hostname == "localhost":
        return True
    try:
        return ipaddress.ip_address(hostname).is_loopback
    except ValueError:
        return False


def is_safe_verification_url(url: str) -> bool:
    """Whether a sign-in page may be opened: HTTPS, or plain HTTP on this
    machine, the rule nova-sim-sdk applies to sign-in providers."""
    parsed = urllib.parse.urlparse(url)
    if parsed.scheme == "https":
        return bool(parsed.hostname)
    return parsed.scheme == "http" and is_loopback_host(parsed.hostname or "")
