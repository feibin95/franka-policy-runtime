# Copyright 2026
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Tests for force control and its closed-loop response."""

import unittest

from robot_policy_demo.pd_controller import PDController
from robot_policy_demo.robot_interface import SimRobot
from robot_policy_demo.single_axis_dynamics import SingleAxisDynamics
from robot_policy_demo.system0 import control_step, System0


class TestPDController(unittest.TestCase):
    """Check position feedback and velocity damping independently."""

    def test_default_position_and_velocity_signs(self):
        """Position error drives toward the target and velocity opposes motion."""
        controller = PDController()
        cases = (
            (1.0, 0.0, 0.0, 4.0),
            (0.0, 1.0, 0.0, -4.0),
            (1.0, 1.0, 0.5, -2.0),
            (1.0, 1.0, -0.5, 2.0),
            (1.0, 0.25, 0.5, 1.0),
        )
        for target, position, velocity, expected in cases:
            with self.subTest(target=target, position=position, velocity=velocity):
                self.assertAlmostEqual(controller.update(target, position, velocity), expected)

    def test_zero_derivative_gain_ignores_velocity(self):
        """With Kd zero, equal position errors give equal force at any speed."""
        controller = PDController(kp=4.0, kd=0.0)
        for velocity in (-3.0, 0.0, 3.0):
            with self.subTest(velocity=velocity):
                self.assertAlmostEqual(controller.update(1.0, 0.25, velocity), 3.0)


class TestSystem0(unittest.TestCase):
    """Check the order of one control tick and real closed-loop dynamics."""

    def test_same_controller_with_read_write_robot_and_simulation(self):
        """Each backend receives one force from the same feedback logic."""
        events = []

        class Robot:
            def read(self):
                events.append(('read',))
                return 0.0, 0.0

            def write(self, force):
                events.append(('write', force))

        controller = PDController()
        simulated_robot = SimRobot(mass=2.0)
        simulated_system = System0(simulated_robot, controller)
        hardware_system = System0(Robot(), controller)
        for system in (simulated_system, hardware_system):
            system.set_trajectory((0.0, 1.0), (0.0, 1.0))
            self.assertAlmostEqual(system.step(0.5), 6.0)
        self.assertEqual(events, [('read',), ('write', 6.0)])
        position, velocity = simulated_robot.read()
        self.assertAlmostEqual(position, 0.0003)
        self.assertAlmostEqual(velocity, 0.03)

    def test_end_of_trajectory_and_hold_keep_physical_state(self):
        """A reference change takes effect without advancing or resetting the robot."""
        robot = SimRobot()
        system = System0(robot, PDController())
        system.set_trajectory((0.0, 1.0), (0.0, 1.0))
        self.assertEqual(system.sample(0.0), (0.0, 1.0))
        self.assertEqual(system.sample(1.0), (1.0, 0.0))
        self.assertEqual(system.sample(2.0), (1.0, 0.0))

        system.step(0.0)
        position, velocity = robot.read()
        system.hold(position)
        self.assertEqual(robot.read(), (position, velocity))
        self.assertEqual(system.sample(0.0), (position, 0.0))
        self.assertAlmostEqual(system.step(0.0), -4.0 * velocity)

    def test_trajectory_requires_time_zero_anchor(self):
        system = System0(SimRobot(), PDController())
        with self.assertRaisesRegex(ValueError, 'time zero'):
            system.set_trajectory((0.1, 1.0), (0.0, 1.0))

    def test_first_step_order_and_applied_force(self):
        """Read once, calculate from that state, apply force, then advance."""
        events = []

        class Plant:
            def get_state(self):
                events.append(('read',))
                return 0.25, -0.5

            def set_force(self, force):
                events.append(('force', force))

            def step(self):
                events.append(('step',))

        class Controller:
            def update(self, target_position, position, velocity, reference_velocity):
                events.append(('update', target_position, position, velocity, reference_velocity))
                return 7.0

        force = control_step(Plant(), Controller(), 1.0)
        self.assertEqual(force, 7.0)
        self.assertEqual(events, [
            ('read',), ('update', 1.0, 0.25, -0.5, 0.0), ('force', 7.0), ('step',),
        ])

    def test_proportional_control_overshoots_and_oscillates(self):
        """An undamped mass crosses the target in both directions repeatedly."""
        plant = SingleAxisDynamics()
        controller = PDController(kp=4.0, kd=0.0)
        positions = []
        for _ in range(800):
            control_step(plant, controller, 1.0)
            positions.append(plant.get_state()[0])
        self.assertGreater(max(positions), 1.9)
        peak = positions.index(max(positions[:300]))
        self.assertLess(min(positions[peak:]), 0.1)
        crossings = sum(
            (left - 1.0) * (right - 1.0) < 0
            for left, right in zip(positions, positions[1:])
        )
        self.assertGreaterEqual(crossings, 4)

    def test_pd_control_converges_and_stays_settled(self):
        """During the final second of an eight-second run, error and speed are small."""
        plant = SingleAxisDynamics()
        controller = PDController()
        for index in range(800):
            control_step(plant, controller, 1.0)
            position, velocity = plant.get_state()
            if index >= 700:
                with self.subTest(step=index + 1):
                    self.assertLess(abs(1.0 - position), 0.01)
                    self.assertLess(abs(velocity), 0.01)


if __name__ == '__main__':
    unittest.main()
