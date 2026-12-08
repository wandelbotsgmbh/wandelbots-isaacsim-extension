"""Joint torques estimated from a robot's dynamic model."""

import json
from types import SimpleNamespace
from unittest.mock import AsyncMock, MagicMock, patch

import numpy as np
import omni.kit.test
from wandelbots_api_client.v2.exceptions import ApiException

from wandelbots.omni.ui.tool.command_routine_planner.joint_torques import (
    RigidBody,
    bodies_from_dynamic_models,
    joint_torques,
)


def _dh(a=0.0, alpha=0.0, d=0.0, theta=0.0, reverse=False):
    return SimpleNamespace(
        a=a, alpha=alpha, d=d, theta=theta, reverse_rotation_direction=reverse
    )


#: One link of 1 m turning about the base z axis, its centre of mass half way.
_PENDULUM = [_dh(a=1000.0)]
_ROD = RigidBody(
    mass=1.0,
    center_of_mass=np.array([-0.5, 0.0, 0.0]),
    inertia=np.diag([0.0, 0.1, 0.1]),
)

#: KUKA KR120 R2700 as NOVA 26.9 describes it (kinematic and dynamic model).
_KR120_DH = [
    _dh(a=330.0, alpha=-np.pi / 2, d=575.0, reverse=True),
    _dh(a=1180.0),
    _dh(a=170.0, alpha=np.pi / 2, theta=-np.pi / 2),
    _dh(alpha=-np.pi / 2, d=-1180.0),
    _dh(alpha=np.pi / 2),
    _dh(alpha=np.pi, d=-230.0, theta=np.pi),
]
_KR120_LINKS = [
    (
        187.294,
        [-234.91, 110.32, -4.27],
        [6.6018, 9.2419, 9.3388, 1.2222, -0.0043, 0.0889],
    ),
    (
        186.692,
        [-660.78, -4.89, -185.08],
        [3.0134, 29.4919, 29.804, -0.247, 1.4519, 0.0028],
    ),
    (
        86.132,
        [-60.55, -37.3, -116.23],
        [2.6178, 2.1373, 2.1413, -0.0809, 0.3749, 0.0646],
    ),
    (49.269, [1.73, -341.44, 9.86], [2.855, 0.3609, 2.7448, 0.0113, -0.0005, -0.135]),
    (11.747, [0.84, -42.65, -58.72], [0.1164, 0.104, 0.0577, 0.0004, -0.0005, 0.019]),
    (1.314, [-0.27, -0.17, -13.58], [0.0019, 0.0019, 0.0037, 0.0, 0.0, 0.0]),
]


def _kr120_bodies():
    return bodies_from_dynamic_models(
        [
            SimpleNamespace(
                mass=mass,
                center_of_mass=center,
                inertia=SimpleNamespace(
                    **dict(zip(("xx", "yy", "zz", "xy", "xz", "yz"), inertia))
                ),
            )
            for mass, center, inertia in _KR120_LINKS
        ]
    )


def _held(dh, bodies, joints, gravity=(0.0, 0.0, -9.81)):
    """The torques that hold the robot still at *joints*."""
    samples = [list(joints)] * 5
    return joint_torques(dh, bodies, samples, [0.0, 0.1, 0.2, 0.3, 0.4], gravity)[2]


class TestJointTorques(omni.kit.test.AsyncTestCase):
    async def test_holding_a_horizontal_rod_takes_its_weight_times_half_its_length(
        self,
    ):
        (torque,) = _held(_PENDULUM, [_ROD], [0.0], gravity=(0.0, -9.81, 0.0))

        self.assertAlmostEqual(0.5 * 9.81, torque, places=6)

    async def test_a_reversed_joint_flips_the_sign_of_its_holding_torque(self):
        reversed_pendulum = [_dh(a=1000.0, reverse=True)]

        (torque,) = _held(reversed_pendulum, [_ROD], [0.0], gravity=(0.0, -9.81, 0.0))

        self.assertAlmostEqual(-0.5 * 9.81, torque, places=6)

    async def test_a_reversed_joint_speeding_up_takes_the_same_torque(self):
        times = list(np.linspace(0.0, 1.0, 11))
        samples = [[time**2] for time in times]

        torques = joint_torques(
            [_dh(a=1000.0, reverse=True)], [_ROD], samples, times, (0.0, 0.0, 0.0)
        )

        # Turning the other way in DH terms, and the torque is counted the other way.
        self.assertAlmostEqual(0.7, torques[5][0], places=6)

    async def test_gravity_along_the_axis_needs_no_torque(self):
        (torque,) = _held(_PENDULUM, [_ROD], [0.3])

        self.assertAlmostEqual(0.0, torque, places=6)

    async def test_speeding_up_takes_the_inertia_about_the_axis(self):
        times = list(np.linspace(0.0, 1.0, 11))
        samples = [[time**2] for time in times]

        torques = joint_torques(_PENDULUM, [_ROD], samples, times, (0.0, 0.0, 0.0))

        # q = t^2: 2 rad/s^2 against 0.1 + 1 kg * (0.5 m)^2 about the axis.
        self.assertAlmostEqual(0.7, torques[5][0], places=6)

    async def test_samples_that_do_not_rise_in_time_give_nothing(self):
        samples = [[0.0], [0.1], [0.2]]

        self.assertEqual([], joint_torques(_PENDULUM, [_ROD], samples, [0.0, 0.0, 0.1]))

    async def test_a_dwell_repeats_the_torques_before_it(self):
        times = [0.0, 0.1, 0.2, 0.2, 0.2, 0.3, 0.4]
        samples = [[0.3]] * len(times)

        torques = joint_torques(_PENDULUM, [_ROD], samples, times, (0.0, -9.81, 0.0))

        self.assertEqual(len(times), len(torques))
        self.assertEqual(torques[2], torques[3])
        self.assertEqual(torques[2], torques[4])
        self.assertTrue(all(np.isfinite(row).all() for row in torques))

    async def test_a_time_that_is_no_number_gives_nothing(self):
        samples = [[0.0], [0.1], [0.2], [0.3]]

        self.assertEqual(
            [], joint_torques(_PENDULUM, [_ROD], samples, [0.0, 0.1, float("nan"), 0.3])
        )

    async def test_samples_with_fewer_joints_than_the_robot_give_nothing(self):
        dh, bodies = _KR120_DH, _kr120_bodies()
        times = [0.0, 0.1, 0.2]

        self.assertEqual([], joint_torques(dh, bodies, [[0.0] * 5] * 3, times))
        self.assertEqual(
            [], joint_torques(dh, bodies, [[0.0] * 6, [0.0] * 5, [0.0] * 6], times)
        )

    async def test_a_kr120_needs_what_nova_asked_for_at_its_shoulder(self):
        # NOVA refused to plan this robot with 300 Nm on J2 or J3 and planned it
        # with 3000 Nm, so its holding torques lie in between.
        home = _held(
            _KR120_DH, _kr120_bodies(), [0.077, -1.581, 1.477, 0.021, 1.936, 3.223]
        )
        stretched = _held(
            _KR120_DH, _kr120_bodies(), [0.0, 0.0, np.pi / 2, 0.0, 0.0, 0.0]
        )

        self.assertAlmostEqual(0.0, home[0], places=3)
        for torque in (home[1], home[2], stretched[1]):
            self.assertTrue(300.0 < abs(torque) < 3000.0, torque)
        self.assertGreater(abs(stretched[1]), max(abs(t) for t in stretched[2:]))

    async def test_a_stretched_kr120_holds_its_shoulder_at_the_pinned_torque(self):
        # Pinned from this implementation to catch a flipped sign or frame; it is
        # not an independent reference.
        stretched = _held(
            _KR120_DH, _kr120_bodies(), [0.0, 0.0, np.pi / 2, 0.0, 0.0, 0.0]
        )

        self.assertAlmostEqual(-2866.86, stretched[1], delta=0.5)
        self.assertAlmostEqual(-197.36, stretched[2], delta=0.5)


def _kr120_model_json() -> bytes:
    return json.dumps(
        [
            {
                "mass": mass,
                "center_of_mass": center,
                "inertia": dict(zip(("xx", "yy", "zz", "xy", "xz", "yz"), inertia)),
            }
            for mass, center, inertia in _KR120_LINKS
        ]
    ).encode()


class TestDynamicModelFetch(omni.kit.test.AsyncTestCase):
    """NOVA 26.9 sends the dynamic model as application/octet-stream.

    Every test asks for a robot model of its own: the service remembers the answer
    per host and model.
    """

    async def _fetch(self, model_name, status, body):
        """Ask the service for *model_name*; the instance answers *status*, *body*.
        Returns the result or the error, and how often the model was requested."""
        from contextlib import asynccontextmanager

        import wandelbots.omni.ui.tool.command_routine_planner.service as service_module
        import wandelbots_api_client.v2 as wb_v2

        raw = SimpleNamespace(status=status, read=AsyncMock(return_value=body))
        models_api = MagicMock()
        request = AsyncMock(return_value=raw)
        models_api.get_motion_group_dynamic_model_without_preload_content = request
        motion_group_api = MagicMock()
        motion_group_api.get_motion_group_description = AsyncMock(
            return_value=SimpleNamespace(
                motion_group_model=model_name, dh_parameters=_KR120_DH
            )
        )

        @asynccontextmanager
        async def client(_config):
            yield object()

        with (
            patch.object(service_module, "get_api_client_from_config", client),
            patch.object(wb_v2, "MotionGroupModelsApi", lambda _c: models_api),
            patch.object(wb_v2, "MotionGroupApi", lambda _c: motion_group_api),
        ):
            try:
                outcome = await service_module.get_command_routine_planner_service().joint_dynamics(
                    SimpleNamespace(host="http://nova-test"), "cell", "kuka", "0@kuka"
                )
            except (ApiException, ValueError) as error:
                outcome = error
        return outcome, request.await_count

    async def test_a_model_sent_as_bytes_is_read(self):
        (dh, bodies), _ = await self._fetch(
            "KUKA_KR120_R2700_BYTES", 200, _kr120_model_json()
        )

        self.assertEqual(6, len(bodies))
        self.assertAlmostEqual(186.692, bodies[1].mass)
        self.assertAlmostEqual(-0.66078, bodies[1].center_of_mass[0])
        self.assertEqual(len(_KR120_DH), len(dh))

    async def test_a_model_read_once_is_not_requested_again(self):
        model = "KUKA_KR120_R2700_CACHED"
        await self._fetch(model, 200, _kr120_model_json())

        outcome, requests = await self._fetch(model, 200, _kr120_model_json())

        self.assertEqual(6, len(outcome[1]))
        self.assertEqual(0, requests)

    async def test_a_robot_the_instance_does_not_know_is_asked_once(self):
        model = "KUKA_KR120_R2700_UNKNOWN"
        first, first_requests = await self._fetch(model, 404, b"no such model")

        second, second_requests = await self._fetch(model, 200, _kr120_model_json())

        self.assertIsInstance(first, ApiException)
        self.assertEqual(1, first_requests)
        self.assertIsInstance(second, ApiException)
        self.assertEqual(404, second.status)
        self.assertEqual(0, second_requests)

    async def test_a_body_that_is_no_model_is_asked_once(self):
        model = "KUKA_KR120_R2700_MALFORMED"
        first, _ = await self._fetch(model, 200, b'{"not": "a list"}')

        second, second_requests = await self._fetch(model, 200, _kr120_model_json())

        self.assertIsInstance(first, ValueError)
        self.assertIsInstance(second, ValueError)
        self.assertEqual(0, second_requests)

    async def test_a_failure_that_may_pass_is_asked_again(self):
        model = "KUKA_KR120_R2700_UNAVAILABLE"
        first, _ = await self._fetch(model, 503, b"starting")

        second, second_requests = await self._fetch(model, 200, _kr120_model_json())

        self.assertIsInstance(first, ApiException)
        self.assertEqual(503, first.status)
        self.assertEqual(1, second_requests)
        self.assertEqual(6, len(second[1]))
