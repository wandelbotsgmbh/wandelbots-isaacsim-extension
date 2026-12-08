import carb
import re
from collections.abc import Awaitable, Callable
from fastapi import Body, FastAPI, HTTPException, Request, Response, status
from fastapi.exception_handlers import request_validation_exception_handler
from fastapi.exceptions import RequestValidationError
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import HTMLResponse, JSONResponse, PlainTextResponse
from wandelbots.omni.datatypes import Auth0Credentials, EntraIDCredentials
from wandelbots.omni.periphery.capture_errors import CaptureFailure
from wandelbots.omni.periphery.camera_configuration import (
    CAMERA_DISTORTION_HEADER,
    CAMERA_INTRINSICS_HEADER,
)
from wandelbots.omni.router.v2 import (
    cameras_router,
    ui_router,
    prims_router,
    motion_groups_router,
    stage_router,
    teaching_router,
    command_routine_planner_router,
    legacy_trajectory_planner_router,
    trajectory_router,
    collision_world_router,
    colliders_router,
    nucleus_router,
    robot_overlay_router,
)
from wandelbots.omni.nova_sdk.errors import NovaSdkError, TokenUnavailable
from wandelbots.omni.nova_sdk.session import session
from wandelbots.omni.utils.base import get_versions_of_enabled_extensions
import traceback

API_TITLE = "Wandelbots NOVA - Isaac Sim Extension API"
API_DESCRIPTION = (
    "This extension enables seamless connection between NVIDIA Isaac Sim™ and Wandelbots NOVA. "
    "Wandelbots NOVA simplifies the programming of industrial robots and cobots from multiple brands, "
    "allowing users to easily configure various robot models and teach them through an intuitive interface "
    "or by leveraging their preferred programming languages via APIs. "
    "Start programming your favorite robot brands like ABB, FANUC, KUKA, Staeubli, Techman, Universal Robots and Yaskawa "
    "in an Omniverse simulation scene, benefitting from its realistic behaviour.\n\n"
    "The API provides comprehensive capabilities including:\n"
    "- **Stage Management**: Load, save, and manipulate USD stages\n"
    "- **Prims & Scene Graph**: Create and modify scene primitives and hierarchies\n"
    "- **Cameras**: Configure virtual cameras and viewports for visualization\n"
    "- **Motion Groups**: Define and control robot motion groups and kinematics\n"
    "- **Teaching & Trajectory**: Record, playback, and execute robot trajectories\n"
    "- **Collision Detection**: Manage collision worlds and colliders for safe path planning\n"
    "- **Nucleus Integration**: Access Omniverse Nucleus storage and collaboration features\n"
    "- **UI Control**: Interact with the Isaac Sim user interface programmatically"
)

omniservice_app = FastAPI(
    title=API_TITLE,
    description=API_DESCRIPTION,
    version="2.91.2",
    docs_url=None,
    redoc_url=None,
)

omniservice_app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_credentials=True,
    allow_methods=["*"],
    allow_headers=["*"],
    # allow_headers governs what a browser may send; a response header stays
    # unreadable to a cross-origin caller unless it is named here. The colour
    # capture has no json body, so this is the only way a browser gets its K
    # and distortion.
    expose_headers=[CAMERA_INTRINSICS_HEADER, CAMERA_DISTORTION_HEADER],
)


@omniservice_app.middleware("http")
async def log_requests(
    request: Request, call_next: Callable[[Request], Awaitable[Response]]
) -> Response:
    # Log the HTTP method and path

    carb.log_verbose(f"{request.method} {request.url.path}")
    return await call_next(request)


@omniservice_app.exception_handler(HTTPException)
async def http_exception_handler(
    request: Request, exc: HTTPException
) -> PlainTextResponse:
    log_message = f"{request.method} {request.url.path} {exc.status_code} {exc.detail}"
    if exc.status_code >= 500:
        carb.log_verbose(traceback.format_exc())
        carb.log_error(log_message)
    else:
        carb.log_warn(log_message)
    return PlainTextResponse(exc.detail, status_code=exc.status_code)


#: Every capture endpoint lives under this path.
CAPTURE_ROUTES_PATH = "/periphery/cameras/capture"

#: Seconds a client waits before it retries a capture that got a 503.
CAPTURE_RETRY_AFTER_SECONDS = 1


@omniservice_app.exception_handler(CaptureFailure)
async def capture_failure_handler(
    request: Request, exc: CaptureFailure
) -> JSONResponse:
    log_message = f"{request.method} {request.url.path} {exc.status_code} {exc.code}: {exc.detail}"
    # Only a failure without a code of its own is an error here; the others
    # are a request to fix or a renderer to wait for.
    if exc.code == "capture_failed":
        carb.log_error(log_message)
    else:
        carb.log_warn(log_message)
    headers = (
        {"Retry-After": str(CAPTURE_RETRY_AFTER_SECONDS)}
        if exc.status_code == 503
        else None
    )
    return JSONResponse(
        {"code": exc.code, "detail": exc.detail},
        status_code=exc.status_code,
        headers=headers,
    )


@omniservice_app.exception_handler(RequestValidationError)
async def request_validation_handler(
    request: Request, exc: RequestValidationError
) -> Response:
    # Only the capture endpoints promise a code; every other route keeps
    # FastAPI's own answer.
    if CAPTURE_ROUTES_PATH not in request.url.path:
        return await request_validation_exception_handler(request, exc)
    detail = "; ".join(
        f"{'.'.join(str(part) for part in error['loc'][1:])}: {error['msg']}"
        for error in exc.errors()
    )
    carb.log_warn(f"{request.method} {request.url.path} 422 invalid_request: {detail}")
    return JSONResponse({"code": "invalid_request", "detail": detail}, status_code=422)


@omniservice_app.exception_handler(Exception)
async def unhandled_exception_handler(
    request: Request, exc: Exception
) -> PlainTextResponse:
    message = f"{type(exc).__name__}: {exc}"
    carb.log_error(f"{request.method} {request.url.path} 500 {message}")
    carb.log_verbose(traceback.format_exc())
    return PlainTextResponse(message, status_code=500)


omniservice_app.include_router(router=stage_router)
omniservice_app.include_router(router=prims_router)
omniservice_app.include_router(router=cameras_router)
omniservice_app.include_router(router=ui_router)
omniservice_app.include_router(router=teaching_router)
omniservice_app.include_router(router=command_routine_planner_router)
omniservice_app.include_router(router=legacy_trajectory_planner_router)
omniservice_app.include_router(router=motion_groups_router)
omniservice_app.include_router(router=trajectory_router)
omniservice_app.include_router(router=collision_world_router)
omniservice_app.include_router(router=robot_overlay_router)
omniservice_app.include_router(router=colliders_router)
omniservice_app.include_router(router=nucleus_router)


@omniservice_app.get("/status", status_code=status.HTTP_200_OK)
async def get_status():
    """
    This endpoint returns you the status of the service. Usually `OK` when it is running."""
    return {"status": "OK"}


@omniservice_app.get("/version", status_code=status.HTTP_200_OK)
async def get_versions():
    """
    This endpoint returns you a list of installed extensions with their version accordingly.
    """
    return get_versions_of_enabled_extensions()


@omniservice_app.post(
    "/auth/token",
    status_code=status.HTTP_204_NO_CONTENT,
    operation_id="authenticate",
    responses={
        204: {"description": "Authenticated successfully"},
        400: {"description": "Authentication failed"},
    },
)
async def authenticate(
    credentials: Auth0Credentials | EntraIDCredentials = Body(
        ..., description="Authentication credentials from NOVA"
    ),
) -> None:
    """
    This Endpoint allows you to authenticate with Wandelbots NOVA using your access token.
    """
    try:
        if not session().has_provider(credentials.id):
            available_identifiers = ", ".join(
                entry.identifier for entry in session().provider_entries()
            )
            raise HTTPException(
                status_code=status.HTTP_400_BAD_REQUEST,
                detail=f"Invalid identifier '{credentials.id}'. Available identifiers: {available_identifiers}",
            )

        if not credentials.access_token:
            raise HTTPException(
                status_code=status.HTTP_400_BAD_REQUEST,
                detail="access_token is required",
            )

        # The token is valid when the provider's portal lists its instances.
        try:
            await session().check_portal_token(credentials.id, credentials.access_token)
        except TokenUnavailable as error:
            raise HTTPException(
                401,
                "Authentication error: Unauthorized access. Please check your credentials",
            ) from error
        except NovaSdkError as error:
            raise HTTPException(
                400, f"Invalid authentication details: {error}"
            ) from error

        try:
            session().store_access_token(credentials.id, credentials.access_token)
        except NovaSdkError as error:
            raise HTTPException(500, f"Could not keep the token: {error}") from error
        carb.log_info(
            f"Successfully authenticated and stored token for id '{credentials.id}'"
        )

    except HTTPException:
        raise
    except Exception as e:
        raise HTTPException(
            status_code=status.HTTP_400_BAD_REQUEST,
            detail=f"Failed to authenticate with NOVA: {e}",
        )


def ensure_portal_host(host: str) -> str:
    """Convert *.instance.*.wandelbots.io to auth.portal.*.wandelbots.io"""
    if re.match(r".*\.instance\..*\.wandelbots\.io", host):
        parts = host.split(".")
        parts[0] = "auth"
        parts[1] = "portal"
        converted_host = ".".join(parts)
        return converted_host
    return host


@omniservice_app.get("/ui", include_in_schema=False)
async def api_documentation():
    return HTMLResponse("""
<!doctype html>
<html lang="en">
  <head>
    <meta charset="utf-8">
    <meta name="viewport" content="width=device-width, initial-scale=1, shrink-to-fit=no">
    <title>Wandelbots NOVA - Isaac Sim Extension API</title>
    <!-- Embed elements Elements via Web Component -->
    <script src="https://unpkg.com/@stoplight/elements/web-components.min.js"></script>
    <link rel="stylesheet" href="https://unpkg.com/@stoplight/elements/styles.min.css">
  </head>
  <body>

    <elements-api
      apiDescriptionUrl="openapi.json"
      router="hash"
      layout="responsive"
      hideExport="true"
      hideSchemas="true"
    />

  </body>
</html>""")


@omniservice_app.get("/", include_in_schema=False)
async def root():
    return {"service": "Omniservice"}
