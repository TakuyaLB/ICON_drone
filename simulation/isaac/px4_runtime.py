"""Launch the compiled PX4 runtime, including metadata served to QGroundControl."""

import json
import lzma
import os
from pathlib import Path
import subprocess
import tempfile


def validate_runtime(px4_dir):
    """Return PX4's generated ``etc`` directory or reject an incomplete build.

    The ROMFS source tree contains startup scripts but lacks generated event and
    parameter descriptions. PX4 must serve the descriptions from the same build
    as its executable so QGroundControl can interpret health-check events.
    """
    build = Path(px4_dir).expanduser().resolve() / "build/px4_sitl_default"
    runtime = build / "etc"
    required = [
        build / "bin/px4",
        runtime / "init.d-posix/rcS",
        runtime / "init.d-posix/airframes/10016_none_iris",
        *(runtime / "extras" / name for name in (
            "component_general.json.xz", "all_events.json.xz",
            "parameters.json.xz", "actuators.json.xz",
        )),
    ]
    missing = [str(path) for path in required if not path.is_file()]
    if missing:
        raise FileNotFoundError(
            "Incomplete PX4 SITL runtime; rebuild px4_sitl_default. Missing: "
            + ", ".join(missing)
        )
    if not os.access(build / "bin/px4", os.X_OK):
        raise PermissionError(f"PX4 binary is not executable: {build / 'bin/px4'}")

    # Also catch advertised files introduced by newer PX4 versions. Only local
    # MAVLink FTP resources matter here; no network fallback is needed.
    manifest = runtime / "extras/component_general.json.xz"
    try:
        with lzma.open(manifest, "rt") as stream:
            metadata = json.load(stream)
        for item in metadata["metadataTypes"]:
            uri = item["uri"]
            if uri.startswith("mftp://etc/"):
                path = (runtime / uri.removeprefix("mftp://etc/")).resolve()
                if not path.is_relative_to(runtime.resolve()) or not path.is_file():
                    raise ValueError(f"PX4 metadata file is unavailable: {uri}")
    except (lzma.LZMAError, json.JSONDecodeError, KeyError, TypeError, AttributeError) as error:
        raise ValueError(f"Invalid PX4 runtime metadata: {manifest}") from error
    return runtime


class PX4Runtime:
    """Pegasus-compatible process owner with an isolated, disposable rootfs."""

    def __init__(self, px4_dir, vehicle_id=0, px4_model="none_iris"):
        self.px4_process = None
        self.root_fs = None
        self.px4_dir = Path(px4_dir).expanduser().resolve()
        self.runtime = validate_runtime(self.px4_dir)
        self.rc_script = self.runtime / "init.d-posix/rcS"
        self.vehicle_id = vehicle_id
        self.environment = os.environ.copy()
        self.environment["PX4_SIM_MODEL"] = px4_model

    def launch_px4(self):
        if self.px4_process is not None and self.px4_process.poll() is None:
            raise RuntimeError("This PX4 runtime is already running")
        self.kill_px4()
        # Validate again in case a build was replaced between construction and
        # launch; avoid leaving a temporary directory behind on this failure.
        validate_runtime(self.px4_dir)
        self.root_fs = tempfile.TemporaryDirectory(prefix="icon-px4-")
        try:
            self.px4_process = subprocess.Popen(
                [
                    str(self.px4_dir / "build/px4_sitl_default/bin/px4"),
                    str(self.runtime), "-s", str(self.rc_script),
                    "-i", str(self.vehicle_id), "-d",
                ],
                cwd=self.root_fs.name,
                env=self.environment,
                shell=False,
            )
        except BaseException:
            self.kill_px4()
            raise

    def kill_px4(self):
        """Stop and reap PX4 before deleting its writable filesystem."""
        if self.px4_process is not None:
            if self.px4_process.poll() is None:
                self.px4_process.kill()
            self.px4_process.wait()
            self.px4_process = None
        if self.root_fs is not None:
            self.root_fs.cleanup()
            self.root_fs = None

    def close(self):
        self.kill_px4()

    def __del__(self):
        try:
            self.close()
        except Exception:
            # Interpreter shutdown and partially constructed objects cannot
            # reliably report cleanup errors. Explicit close remains available.
            pass
