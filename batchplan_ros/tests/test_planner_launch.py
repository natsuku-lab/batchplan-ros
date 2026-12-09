"""Typed launch-parameter contracts; no ROS nodes or processes are started."""

import importlib.util
from pathlib import Path
import unittest
from unittest.mock import patch


class PlannerLaunchParametersTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        try:
            from launch import LaunchContext
            from launch.substitutions import LaunchConfiguration
            from launch_ros.parameter_descriptions import ParameterValue
        except ImportError as error:
            raise unittest.SkipTest("Requires a sourced ROS launch environment") from error
        cls.context_type = LaunchContext
        cls.configuration_type = LaunchConfiguration
        cls.parameter_type = ParameterValue
        path = Path(__file__).resolve().parents[1] / "launch/planner.launch.py"
        spec = importlib.util.spec_from_file_location("planner_launch_under_test", path)
        cls.module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(cls.module)

    def test_sphere_max_overhang_is_a_typed_float(self):
        for max_overhang, budget in (("-1.0", ""), ("0.0", ""), ("0.002", "17")):
            with self.subTest(max_overhang=max_overhang):
                context = self.context_type()
                context.launch_configurations.update(
                    {name: default for name, (default, _, _) in self.module.ARGUMENTS.items()}
                )
                context.launch_configurations.update(
                    robot_link_roots="[]",
                    parameters_file="",
                    sphere_budget=budget,
                    sphere_max_overhang=max_overhang,
                )
                parameters = {
                    name: self.parameter_type(self.configuration_type(name), value_type=value_type)
                    for name, (_, value_type, _) in self.module.ARGUMENTS.items()
                }
                with patch.object(self.module, "Node", side_effect=lambda **kwargs: kwargs):
                    node = self.module._planner_node(context, parameters)[0]
                emitted = node["parameters"][0]
                allowed = emitted["sphere_max_overhang"].evaluate(context)
                self.assertIs(type(allowed), float)
                self.assertEqual(allowed, float(max_overhang))
                if budget:
                    emitted_budget = emitted["sphere_budget"].evaluate(context)
                    self.assertIs(type(emitted_budget), int)
                    self.assertEqual(emitted_budget, int(budget))
                else:
                    self.assertNotIn("sphere_budget", emitted)


if __name__ == "__main__":
    unittest.main()
