"""HTTP checks of a token against a NOVA endpoint.

Sign-in, providers and tokens are nova-sim-sdk's; see wandelbots.omni.nova_sdk.
"""

import aiohttp
import carb
from fastapi import HTTPException

from wandelbots.omni.utils.api import get_base_headers


async def validate_request(token: str | None, base_url: str) -> None:
    """Raise an HTTPException unless a GET of *base_url* with *token* succeeds."""
    timeout = aiohttp.ClientTimeout(total=3)
    try:
        async with aiohttp.ClientSession(timeout=timeout) as session:
            headers = get_base_headers(token)
            headers["Accept"] = "application/json"

            async with session.get(url=base_url, headers=headers) as response:
                if response.status == 200:
                    carb.log_verbose("Authentication successful")
                    return

                if response.status == 401:
                    raise HTTPException(
                        401,
                        "Authentication error: Unauthorized access. Please check your credentials",
                    )

                raise HTTPException(
                    400,
                    "Unable to ping server after successfully establishing connection",
                )
    except aiohttp.ClientError as e:
        raise HTTPException(400, "Invalid authentication details") from e
