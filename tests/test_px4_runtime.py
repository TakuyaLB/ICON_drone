"""Check the actual launch contract without Isaac Sim or a PX4 build."""

import json
import lzma
import os
from pathlib import Path
import sys
import tempfile
import time
import unittest
from unittest.mock import patch

from simulation.isaac.px4_runtime import PX4Runtime, validate_runtime


class PX4RuntimeTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.px4_dir = Path(temporary.name) / "PX4 with spaces"
        self.build = self.px4_dir / "build/px4_sitl_default"
        self.runtime = self.build / "etc"
        (self.runtime / "init.d-posix/airframes").mkdir(parents=True)
        (self.runtime / "init.d-posix/rcS").write_text("# compiled startup\n")
        (self.runtime / "init.d-posix/airframes/10016_none_iris").write_text("# iris\n")
        (self.runtime / "extras").mkdir()
        filenames = ("all_events.json.xz", "parameters.json.xz", "actuators.json.xz")
        for name in filenames:
            with lzma.open(self.runtime / "extras" / name, "wt") as stream:
                json.dump({"from_build": True, "name": name}, stream)
        self.manifest = {"metadataTypes": [
            {"uri": f"mftp://etc/extras/{name}"} for name in filenames
        ]}
        self.write_manifest()
        (self.build / "bin").mkdir()
        self.binary = self.build / "bin/px4"
        self.binary.write_text(
            f"#!{sys.executable}\n"
            "import json, lzma, os, pathlib, sys, time\n"
            "runtime = pathlib.Path(sys.argv[1])\n"
            "pathlib.Path('etc').symlink_to(runtime, target_is_directory=True)\n"
            "with lzma.open('etc/extras/all_events.json.xz', 'rt') as stream:\n"
            "    events = json.load(stream)\n"
            "pathlib.Path('started.json').write_text(json.dumps({\n"
            "    'args': sys.argv[1:], 'events': events,\n"
            "    'model': os.environ['PX4_SIM_MODEL']}))\n"
            "time.sleep(60)\n"
        )
        self.binary.chmod(0o755)

    def write_manifest(self):
        with lzma.open(self.runtime / "extras/component_general.json.xz", "wt") as stream:
            json.dump(self.manifest, stream)

    def test_launch_serves_compiled_metadata_and_cleanup_reaps_process(self):
        with patch.dict(os.environ, {"PX4_SIM_MODEL": "parent-model"}):
            owner = PX4Runtime(self.px4_dir, vehicle_id=3)
            self.addCleanup(owner.close)
            owner.launch_px4()
            self.assertEqual(os.environ["PX4_SIM_MODEL"], "parent-model")
        root_fs = Path(owner.root_fs.name)
        process = owner.px4_process
        started = root_fs / "started.json"
        deadline = time.monotonic() + 5
        while not started.is_file() and time.monotonic() < deadline:
            self.assertIsNone(process.poll(), "Fake PX4 exited before reading its metadata")
            time.sleep(0.01)
        self.assertTrue(started.is_file())
        captured = json.loads(started.read_text())
        self.assertEqual(captured["args"], [
            str(self.runtime), "-s", str(self.runtime / "init.d-posix/rcS"),
            "-i", "3", "-d",
        ])
        self.assertEqual(captured["model"], "none_iris")
        self.assertTrue(captured["events"]["from_build"])
        self.assertEqual((root_fs / "etc").resolve(), self.runtime)
        owner.kill_px4()
        owner.close()
        self.assertIsNotNone(process.returncode)
        self.assertFalse(root_fs.exists())
        self.assertTrue((self.runtime / "extras/all_events.json.xz").is_file())

    def test_missing_generated_events_fail_before_launch(self):
        (self.runtime / "extras/all_events.json.xz").unlink()
        with patch("simulation.isaac.px4_runtime.subprocess.Popen") as popen:
            with self.assertRaisesRegex(FileNotFoundError, "all_events.json.xz"):
                PX4Runtime(self.px4_dir)
            popen.assert_not_called()

    def test_advertised_missing_metadata_is_rejected(self):
        self.manifest["metadataTypes"].append({"uri": "mftp://etc/extras/new.json.xz"})
        self.write_manifest()
        with self.assertRaisesRegex(ValueError, "new.json.xz"):
            validate_runtime(self.px4_dir)

    def test_launch_failure_cleans_temporary_rootfs(self):
        owner = PX4Runtime(self.px4_dir)
        self.addCleanup(owner.close)
        created = []

        def fail_to_launch(*args, **kwargs):
            created.append(Path(kwargs["cwd"]))
            raise OSError("Cannot start executable")

        with patch("simulation.isaac.px4_runtime.subprocess.Popen", side_effect=fail_to_launch):
            with self.assertRaisesRegex(OSError, "Cannot start executable"):
                owner.launch_px4()
        self.assertEqual(len(created), 1)
        self.assertFalse(created[0].exists())
        self.assertIsNone(owner.root_fs)
        self.assertIsNone(owner.px4_process)


if __name__ == "__main__":
    unittest.main()
