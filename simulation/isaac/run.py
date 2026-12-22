"""ICON drones + PX4 in Isaac Sim 5.1 using Pegasus's MAVLink/sensor backend.

Run via run.sh. The selected asset is generated under build/isaac; the
installed PX4/Pegasus sources and their persistent settings are not modified.
"""

import argparse
import json
import os
from pathlib import Path
import time

from dynamics import GRAVITY, RotorDynamics, px4_environment
from arm import attach_planar_arm
from fast250 import load_fast250_spec
from model import build_vehicle_usd, load_x500_spec
from px4_runtime import PX4Runtime, validate_runtime


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", choices=("fast250", "x500", "cad"), default="fast250", help="Drone asset; default is the camera-free Fast-Drone-250 with NUC")
    parser.add_argument("--model-config", type=Path, help="Override the Fast-Drone-250 physical model JSON")
    parser.add_argument("--arm", action="store_true", help="Attach the provisional underside 3R transducer arm to Fast250")
    parser.add_argument("--arm-config", type=Path, help="Override the arm physical configuration (requires --arm)")
    parser.add_argument("--arm-demo", action="store_true", help="Move the three joints slowly when above 1 m; return to the initial pose below 0.8 m (requires --arm)")
    parser.add_argument("--contact-wall", action="store_true", help="Add a vertical wall and transducer normal-contact diagnostics (requires --arm)")
    parser.add_argument("--px4-dir", type=Path, default=Path.home() / "PX4-Autopilot")
    parser.add_argument("--pegasus-dir", type=Path, default=Path.home() / "PegasusSimulator")
    parser.add_argument("--cad-arm-demo", action="store_true", help="Slowly move CAD arm while above 1 m")
    parser.add_argument("--record-video", type=Path, help="Record the Isaac viewport to MP4")
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--ros2", action="store_true", help="Publish clock and odometry; also depth for models with a camera")
    parser.add_argument("--check", action="store_true", help="Check source files and report the physical model without starting Isaac")
    parser.add_argument("--duration", type=float, default=0, help="Stop after this many simulation seconds; 0 runs until closed")
    parser.add_argument("--output-dir", type=Path, default=Path(__file__).resolve().parents[2] / "build" / "isaac")
    args = parser.parse_args(argv)
    if args.cad_arm_demo and args.model != "cad":
        parser.error("--cad-arm-demo requires --model cad")
    if args.duration < 0:
        parser.error("--duration must be nonnegative")
    if args.model_config is not None and args.model != "fast250":
        parser.error("--model-config is supported only for --model fast250")
    if args.arm and args.model != "fast250":
        parser.error("--arm is supported only for --model fast250")
    if (args.arm_config or args.arm_demo or args.contact_wall) and not args.arm:
        parser.error("--arm-config, --arm-demo and --contact-wall require --arm")
    args.px4_dir = args.px4_dir.expanduser().resolve()
    args.pegasus_dir = args.pegasus_dir.expanduser().resolve()
    args.output_dir = args.output_dir.expanduser().resolve()
    if args.model_config is not None:
        args.model_config = args.model_config.expanduser().resolve()
    if args.arm_config is not None:
        args.arm_config = args.arm_config.expanduser().resolve()
    return args


def preflight(args):
    px4_etc = validate_runtime(args.px4_dir)
    required = [
        args.pegasus_dir / "extensions/pegasus.simulator/config/extension.toml",
    ]
    for path in required:
        if not path.is_file():
            raise FileNotFoundError(f"Required installation file missing: {path}")
    rcs = (px4_etc / "init.d-posix/rcS").read_text()
    if '"PX4_PARAM_"*' not in rcs:
        raise RuntimeError("This PX4 rcS lacks PX4_PARAM_* overrides required for the vehicle allocation. Use a compatible PX4 build.")
    if args.model == "cad":
        from cad_vehicle import load_cad_spec
        spec = load_cad_spec()
    else:
        spec = load_fast250_spec(args.model_config) if args.model == "fast250" else load_x500_spec(args.px4_dir)
    if args.arm:
        spec = attach_planar_arm(spec, args.arm_config)
    spec.setdefault("display_name", "X500")
    spec.setdefault("ros_namespace", f"/isaac/{args.model}")
    spec.setdefault("spawn_height", 0.16 if args.model == "fast250" else 0.35)
    print(f"{spec['display_name']}: mass={spec['total_mass']:.9f} kg, maximum thrust={spec['max_thrust']:.5f} N", flush=True)
    if spec.get("fidelity") == "approximate":
        print("Approximate reference model; the generated manifest records geometry, inertia and propulsion assumptions.", flush=True)
    return spec


def main():
    args = parse_args()
    spec = preflight(args)
    overrides = px4_environment(spec)
    if args.check:
        print(json.dumps({"model": spec, "px4_overrides": overrides}, indent=2))
        return

    # Prevent an inherited Gazebo configuration or previous PX4 parameter
    # override from silently changing this simulation. Only our child inherits
    # the result; no shell/profile or PX4 installation is changed.
    for key in list(os.environ):
        if key.startswith(("PX4_GZ_", "PX4_PARAM_")) or key in {
            "PX4_SYS_AUTOSTART", "PX4_SIM_MODEL", "PX4_SIMULATOR",
            "PX4_SIM_HOST_ADDR", "PX4_SIM_HOSTNAME", "PX4_SIM_SPEED_FACTOR", "PX4_UXRCE_DDS_NS", "PX4_UXRCE_DDS_PORT",
        }:
            os.environ.pop(key)
    os.environ.update(overrides)
    os.environ["PX4_UXRCE_DDS_NS"] = ""

    from isaacsim import SimulationApp

    print("Starting Isaac Sim; first-run shader compilation can take several minutes.", flush=True)
    app = SimulationApp({
        "headless": args.headless,
        "disable_viewport_updates": False if args.record_video else args.headless,
        "extra_args": ["--ext-folder", str(args.pegasus_dir / "extensions"), "--enable", "pegasus.simulator"],
    })
    backend = None
    bridge = None
    world = None
    arm_driver = None
    contact_wall = None
    recorder = None
    steps = 0
    try:
        # All simulator imports must follow SimulationApp construction.
        import numpy as np
        from scipy.spatial.transform import Rotation
        from isaacsim.core.api import World
        from isaacsim.core.utils.viewports import set_camera_view
        from pxr import UsdLux
        from pegasus.simulator.logic.backends.px4_mavlink_backend import PX4MavlinkBackend, PX4MavlinkBackendConfig
        from pegasus.simulator.logic.dynamics import LinearDrag
        from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface
        from pegasus.simulator.logic.vehicles.multirotor import Multirotor, MultirotorConfig

        args.output_dir.mkdir(parents=True, exist_ok=True)
        asset_name = spec.get("asset_name", args.model)
        usd_path = args.output_dir / f"{asset_name}.usda"
        root_name = "Fast250" if args.model == "fast250" else "X500"
        if args.model == "cad":
            from cad_vehicle import build_cad_usd
            spec = build_cad_usd(spec, usd_path)
        else:
            spec = build_vehicle_usd(spec, usd_path, root_name=root_name)
        (args.output_dir / f"{asset_name}_manifest.json").write_text(json.dumps(spec, indent=2) + "\n")

        pg = PegasusInterface()
        pg._world = World(physics_dt=1.0 / 250.0, rendering_dt=1.0 / 50.0, stage_units_in_meters=1.0, device="cpu")
        world = pg.world
        world.get_physics_context().set_gravity(-GRAVITY)
        # Build a local plane; the default grid ground asset downloads materials
        # from the asset server during the first render.
        world.scene.add_ground_plane(size=100.0, restitution=0.0)
        light = UsdLux.DomeLight.Define(world.stage, "/World/Light")
        light.CreateIntensityAttr(1000.0)
        if not args.headless:
            set_camera_view(eye=np.array([4.0, 4.0, 3.0]), target=np.array([0.0, 0.0, 0.5]))

        class IconPX4Backend(PX4MavlinkBackend):
            def start(self):
                if self._is_running:
                    return
                # Pegasus's default launcher uses the source ROMFS, which lacks
                # generated event/parameter metadata needed by QGroundControl.
                # Supplying our tool preserves Pegasus's connection and stop
                # lifecycle while launching the built PX4 runtime instead.
                tool = PX4Runtime(self.px4_dir, self._vehicle_id, self.px4_vehicle_model)
                self.px4_tool = tool
                try:
                    super().start()
                    tool.launch_px4()
                except Exception:
                    try:
                        super().stop()
                    finally:
                        tool.kill_px4()
                    raise

        motors = RotorDynamics(spec["rotors"])
        backend = IconPX4Backend(PX4MavlinkBackendConfig({
            "vehicle_id": 0,
            "px4_dir": str(args.px4_dir),
            "px4_vehicle_model": "none_iris",  # Startup template; selected model supplies rotor geometry.
            "px4_autolaunch": True,
            "connection_type": "tcpin",
            "connection_ip": "127.0.0.1",
            "connection_baseport": 4560,
            "enable_lockstep": True,
            "input_offset": [0.0] * 4,
            "input_scaling": [r["max_velocity"] for r in spec["rotors"]],
            "zero_position_armed": [0.0] * 4,
            "update_rate": 250.0,
        }))
        config = MultirotorConfig()
        # world.reset() starts the timeline and may spend minutes compiling
        # shaders. Attach PX4 only once rendering/physics initialization is done.
        config.backends = []
        config.thrust_curve = motors
        # Pegasus's default Iris drag is unrelated to these models. Rotor
        # aerodynamic drag is not implemented in this initial hover baseline.
        config.drag = LinearDrag([0.0, 0.0, 0.0])

        class IconMultirotor(Multirotor):
            @property
            def asset_prim_path(self):
                return self._stage_prefix

            def update(self, dt):
                if not spec.get("arm") and not spec.get("cad_arm"):
                    return super().update(dt)
                # Pegasus looks up the container articulation for propeller
                # animation. Our arm uses an explicit /body articulation root;
                # apply the same rotor dynamics without that cosmetic lookup.
                desired = self._backends[0].input_reference() if self._backends else [0.0]*4
                self._thrusters.set_input_reference(desired)
                forces, _, yaw_moment = self._thrusters.update(self._state, dt)
                for i, force in enumerate(forces):
                    self.apply_force([0.0, 0.0, force], body_part=f"/rotor{i}")
                self.apply_torque([0.0, 0.0, yaw_moment], "/body")
                self.apply_force(self._drag.update(self._state, dt), body_part="/body")
                for item in self._backends:
                    item.update(dt)

            def update_state(self, dt):
                # Read orientation from physics on every tick. Pegasus's
                # default reads the USD transform, which can lag when physics
                # advances faster than rendering.
                dc = self.get_dc_interface()
                body = dc.get_rigid_body(self.asset_prim_path + "/body")
                pose = dc.get_rigid_body_pose(body)
                velocity = np.array(dc.get_rigid_body_linear_velocity(body))
                attitude = np.array(pose.r)
                rotation = Rotation.from_quat(attitude)
                self._state.linear_acceleration = (velocity - self._state.linear_velocity) / dt
                self._state.position = np.array(pose.p)
                self._state.attitude = attitude
                self._state.linear_velocity = velocity
                self._state.linear_body_velocity = rotation.inv().apply(velocity)
                self._state.angular_velocity = rotation.inv().apply(np.array(dc.get_rigid_body_angular_velocity(body)))

            def start(self):
                motors.reset()

            def stop(self):
                motors.reset()

            def handle_propeller_visual(self, rotor_number, force, articulation):
                # Avoid injecting unmodelled joint-drive reaction torques.
                # Rotor forces/yaw torque are supplied by RotorDynamics;
                # cosmetic spinning can be added as a nonphysical child mesh.
                pass

        # With the root API on /body, Robot's position argument transforms only
        # the root link. Translate the common ancestor instead so all sibling
        # bodies and joint anchors start at the same height.
        initial_height = 0.0 if args.model == "cad" else spec["spawn_height"]
        vehicle = IconMultirotor(f"/World/{args.model}", str(usd_path), 0, [0.0, 0.0, initial_height], [0.0, 0.0, 0.0, 1.0], config=config)
        if args.model == "cad":
            from pxr import Gf, UsdGeom
            container = UsdGeom.Xformable(world.stage.GetPrimAtPath(vehicle.asset_prim_path))
            container.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, spec["spawn_height"]))
        if args.contact_wall:
            from contact_wall import ContactWall
            contact_wall = ContactWall(world, vehicle, spec["arm"])
        if args.ros2:
            from isaacsim.core.utils.extensions import enable_extension
            enable_extension("isaacsim.ros2.bridge")
            app.update()
            from ros_bridge import IconRosBridge
            bridge = IconRosBridge(vehicle, spec)

        print("Initializing Isaac physics and rendering...", flush=True)
        world.reset()
        if contact_wall:
            contact_wall.initialize()
        if bridge:
            bridge.initialize_camera()
        world.play()
        world.render()
        if args.arm:
            from arm_control import ArmDriver
            arm_driver = ArmDriver(vehicle, spec["arm"], demo=args.arm_demo)
        elif args.model == "cad":
            from cad_arm_pid import CadArmDriver
            arm_driver = CadArmDriver(vehicle, demo=args.cad_arm_demo)
        if args.record_video:
            from video_capture import ViewportRecorder
            recorder = ViewportRecorder(args.record_video)
        backend.initialize(vehicle)
        config.backends.append(backend)
        print("Isaac initialization complete. Starting PX4...", flush=True)
        backend.start()
        print(f"{spec['display_name']} simulation started. PX4 is disarmed; use QGroundControl or configured ICON commands to fly.", flush=True)
        wall_start = time.monotonic()
        while app.is_running():
            if not world.is_playing():
                if world.is_stopped():
                    break
                app.update()
                # Reset timing after a UI pause without advancing physics.
                wall_start = time.monotonic() - steps / 250.0
                continue
            if arm_driver:
                arm_driver.update(1.0/250.0, float(vehicle.state.position[2]))
            world.step(render=False)
            steps += 1
            if contact_wall:
                contact_wall.sample(1.0/250.0)
            if steps % 5 == 0:
                if recorder:
                    position = np.asarray(vehicle.state.position)
                    set_camera_view(eye=position+np.array([1.0,1.35,.75]), target=position)
                world.render()
                if recorder and steps % 20 == 0:
                    recorder.capture()
                if bridge:
                    bridge.publish(world.current_time)
            if args.duration and steps / 250.0 >= args.duration:
                break
            # PX4/ROS validation runs at real time; batched training belongs in Lab.
            delay = wall_start + steps / 250.0 - time.monotonic()
            if delay > 0:
                time.sleep(delay)
        print(f"Simulation finished after {steps / 250.0:.3f} simulation seconds.", flush=True)
    finally:
        try:
            if arm_driver is not None:
                report = {"simulation_seconds": steps/250.0, "arm": arm_driver.summary(),
                          "vehicle_position_world_m": vehicle.state.position.tolist(),
                          "vehicle_attitude_xyzw": vehicle.state.attitude.tolist()}
                if contact_wall is not None:
                    report["wall"] = contact_wall.summary()
                (args.output_dir / ("icon_cad_r_run.json" if args.model == "cad" else "fast250_arm_run.json")).write_text(json.dumps(report, indent=2)+"\n")
        except Exception as error:
            print(f"Could not write arm diagnostics: {error}", flush=True)
        if recorder is not None:
            try:
                recorder.close()
            except Exception as error:
                print(f"Video recording failed: {error}", flush=True)
        if world is not None:
            world.stop()
        if bridge is not None:
            bridge.close()
        if backend is not None:
            backend.stop()
        app.close()


if __name__ == "__main__":
    main()
