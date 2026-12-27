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

"""Tests for the one-dimensional semi-implicit dynamics model."""

import unittest

from robot_policy_demo.single_axis_dynamics import SingleAxisDynamics


class TestSingleAxisDynamics(unittest.TestCase):
    """Exercise integration and force input validation."""

    def test_default_state(self):
        """The model starts at rest at the origin."""
        self.assertEqual(SingleAxisDynamics().get_state(), (0.0, 0.0))

    def test_constant_force_for_one_second(self):
        """One newton on one kilogram produces the semi-implicit result."""
        model = SingleAxisDynamics()
        model.set_force(1.0)
        for _ in range(100):
            model.step()
        position, velocity = model.get_state()
        self.assertAlmostEqual(position, 0.505)
        self.assertAlmostEqual(velocity, 1.0)

    def test_zero_force_coasts(self):
        """Removing force preserves velocity while position advances."""
        model = SingleAxisDynamics()
        model.set_force(1.0)
        for _ in range(100):
            model.step()
        model.set_force(0.0)
        for _ in range(100):
            model.step()
        position, velocity = model.get_state()
        self.assertAlmostEqual(position, 1.505)
        self.assertAlmostEqual(velocity, 1.0)

    def test_negative_force_slows_and_reverses(self):
        """A sustained opposing force carries the model through zero speed."""
        model = SingleAxisDynamics()
        model.set_force(1.0)
        for _ in range(100):
            model.step()
        model.set_force(-1.0)
        for _ in range(100):
            model.step()
        position, velocity = model.get_state()
        self.assertAlmostEqual(position, 1.0)
        self.assertAlmostEqual(velocity, 0.0)
        model.step()
        position, velocity = model.get_state()
        self.assertAlmostEqual(position, 0.9999)
        self.assertAlmostEqual(velocity, -0.01)

    def test_non_unit_mass(self):
        """Acceleration equals force divided by mass."""
        model = SingleAxisDynamics(mass=2.0)
        model.set_force(1.0)
        for _ in range(100):
            model.step()
        position, velocity = model.get_state()
        self.assertAlmostEqual(position, 0.2525)
        self.assertAlmostEqual(velocity, 0.5)

    def test_invalid_mass(self):
        """Mass must be positive and finite."""
        for mass in (0.0, -1.0, float('nan'), float('inf'), -float('inf')):
            with self.subTest(mass=mass):
                with self.assertRaises(ValueError):
                    SingleAxisDynamics(mass=mass)

    def test_invalid_force_does_not_replace_previous_force(self):
        """Rejected non-finite inputs leave the last valid force active."""
        for force in (float('nan'), float('inf'), -float('inf')):
            with self.subTest(force=force):
                model = SingleAxisDynamics()
                model.set_force(1.0)
                with self.assertRaises(ValueError):
                    model.set_force(force)
                model.step()
                position, velocity = model.get_state()
                self.assertAlmostEqual(position, 0.0001)
                self.assertAlmostEqual(velocity, 0.01)


if __name__ == '__main__':
    unittest.main()
