"""Exercise the shell launch environment without starting Kit or requiring a GPU."""

import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest


RUNNER = Path(__file__).resolve().parents[1] / "simulation/isaac/run.sh"


class RunnerEnvironmentTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.isaac = Path(temporary.name) / "Isaac Sim"
        self.ros_lib = self.isaac / "exts/isaacsim.ros2.bridge/humble/lib"
        self.ros_lib.mkdir(parents=True)
        python_sh = self.isaac / "python.sh"
        python_sh.write_text(
            f"#!{sys.executable}\n"
            "import json, os, sys\n"
            "print(json.dumps({'args': sys.argv[1:], 'env': {name: os.environ.get(name) "
            "for name in ('ROS_DISTRO', 'RMW_IMPLEMENTATION', 'LD_LIBRARY_PATH')}}))\n"
        )
        python_sh.chmod(0o755)
        self.env = os.environ.copy()
        for name in ("ROS_DISTRO", "RMW_IMPLEMENTATION", "LD_LIBRARY_PATH"):
            self.env.pop(name, None)
        self.env.update(ISAAC_SIM_PATH=str(self.isaac), PEGASUS_PATH="/pegasus", PX4_DIR="/px4")

    def run_shell(self, *args):
        return subprocess.run(
            ["bash", str(RUNNER), *args], env=self.env, text=True, capture_output=True,
            timeout=10,
        )

    def test_bridge_environment_is_ready_with_or_without_publication(self):
        for args in ([], ["--ros2"]):
            with self.subTest(args=args):
                result = self.run_shell(*args)
                self.assertEqual(result.returncode, 0, result.stderr)
                captured = json.loads(result.stdout)
                self.assertEqual(captured["env"], {
                    "ROS_DISTRO": "humble",
                    "RMW_IMPLEMENTATION": "rmw_fastrtps_cpp",
                    "LD_LIBRARY_PATH": str(self.ros_lib),
                })
                self.assertEqual(captured["args"], [
                    str(RUNNER.with_name("run.py")), "--pegasus-dir", "/pegasus",
                    "--px4-dir", "/px4", *args,
                ])

    def test_keeps_middleware_choice_and_existing_library_paths(self):
        self.env.update(RMW_IMPLEMENTATION="rmw_cyclonedds_cpp", LD_LIBRARY_PATH="/custom/lib")
        result = self.run_shell("--headless")
        self.assertEqual(result.returncode, 0, result.stderr)
        captured = json.loads(result.stdout)
        self.assertEqual(captured["env"]["RMW_IMPLEMENTATION"], "rmw_cyclonedds_cpp")
        self.assertEqual(captured["env"]["LD_LIBRARY_PATH"], f"{self.ros_lib}:/custom/lib")

    def test_missing_ros_libraries_fail_before_kit(self):
        self.env["ROS_DISTRO"] = "missing"
        result = self.run_shell()
        self.assertEqual(result.returncode, 1)
        self.assertIn("Isaac ROS libraries not found:", result.stderr)
        self.assertEqual(result.stdout, "")


if __name__ == "__main__":
    unittest.main()
