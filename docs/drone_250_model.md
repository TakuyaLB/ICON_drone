# ICON Fast-Drone-250 model

The intended Isaac vehicle is ICON's homemade `drone_250`, identified by the
user as the [ZJU FAST-Lab Fast-Drone-250](https://github.com/ZJU-FAST-Lab/Fast-Drone-250).
The user confirmed a **NUC in its case**, requested the **RealSense removed**, and
accepted an approximate model while measured mass and CAD are unavailable.

The `fast250` model is a component-based approximation of that configuration.
It keeps the computer, battery, frame, motors and propellers in the physical
assembly. It has no camera or lidar geometry, mass or publishing. The previous
X500 remains available separately; its successful flight test does not validate
the new vehicle's dynamics.

## Reference evidence

ICON hardware configuration is on `origin/Serena_2026_09_24`, commit
`ec4f4b52fbd88e85333c9251f511faebfd0c37c9`:

| Source | What it establishes |
| --- | --- |
| `src/icon_launch/config/drone_250.yaml` | Homemade PX4 drone with a RealSense; configured mass 1.6 kg and observed hover throttle approximately 0.27 |
| `TODO.md`, hardware testing section | PX4, Vicon and NUC hardware; reported real vehicle mass of 1.6 kg |
| `third_party/px4_ctrl_ros2/config/px4_command_params_real_drone250.yaml` | Repeats mass 1.6 kg and hover throttle 0.27; calibrated thrust model disabled |

These files do not provide the camera-free mass, inertia or motor geometry.
The `agent_size: 0.20` setting is a planning radius, not motor spacing. Hover
throttle alone cannot determine maximum thrust without its command mapping.

The upstream hardware reference is pinned to
[`8ff64274b161bb829653faf5946656658e7e2c9f`](https://github.com/ZJU-FAST-Lab/Fast-Drone-250/tree/8ff64274b161bb829653faf5946656658e7e2c9f).
Its [English guide](https://github.com/ZJU-FAST-Lab/Fast-Drone-250/blob/8ff64274b161bb829653faf5946656658e7e2c9f/readme_en.pdf)
and [purchase workbook](https://github.com/ZJU-FAST-Lab/Fast-Drone-250/blob/8ff64274b161bb829653faf5946656658e7e2c9f/purchase_list.xlsx)
identify the following reference hardware. The workbook lists multiple builds;
these do not establish the exact components installed on ICON's aircraft.

| Component | Reference |
| --- | --- |
| Frame | QAV250, 250 mm motor diagonal; simple landing legs |
| Computer | Intel NUC Tiger Canyon i5 slim in the NUC build |
| Propulsion | T-Motor 2306 2400 KV or F60 2550 KV options; 51477 propellers |
| Battery | Gens Ace 2300 mAh 4S |
| Camera to omit | Intel RealSense D435 |

The modeled NUC envelope is 117 × 112 × 37 mm, from Intel's
[NUC11TN technical specification](https://www.intel.com/content/dam/support/us/en/documents/intel-nuc/NUC11TN_TechProdSpec.pdf).
The actual ICON NUC model, mass and mounting position still need confirmation.

## Available CAD

Upstream [carbon_board](https://github.com/ZJU-FAST-Lab/Fast-Drone-250/tree/8ff64274b161bb829653faf5946656658e7e2c9f/carbon_board)
contains `底板.STEP`, `底板.STL` (bottom plate), `顶板.STEP` and `顶板.STL`
(top plate). They are support plates, not a complete aircraft assembly. The
guide describes mounting holes for a NUC with its case removed; the requested
cased NUC needs a different mounting approximation.

The binary STL bounds were inspected locally:

| File | Vertex bounds in source axes | Interpreted plate dimensions | SHA-256 |
| --- | --- | --- | --- |
| `底板.STL` | (0, 0, 0) to (96, 4, 74) | 96 × 74 mm, 4 mm thick | `9008c76686c136ca3be783f79a8bfb628e784ea7ce46f497fbe5b708fe115ed0` |
| `顶板.STL` | (0, 0, 0) to (104, 3, 100) | 104 × 100 mm, 3 mm thick | `add973133773460a2e06089647b8506c0888a13f9c0f73ebe592b66b1fe1a457` |

STL itself stores no unit declaration. Millimeters are the plausible hardware
interpretation; the thin source axis is Y. These meshes have not been imported
into the Isaac asset. The current plate dimensions and all mounting heights
are explicitly approximate. The upstream README states restrictions on
commercial use and redistribution; this implementation includes links and an
independently constructed primitive model, rather than copies of its CAD.

## Current approximation

Editable physics and dimensions are in
[`simulation/isaac/models/fast250.json`](../simulation/isaac/models/fast250.json).
The generated manifest also includes the configuration, its hash, references
and approximation notes.

| Quantity | Current default | Evidence or assumption |
| --- | --- | --- |
| Motor diagonal | 0.250 m | FAST-Lab reference |
| Motor layout | Square X; front/back spacing 0.1767767 m | Assumed layout within that diagonal |
| Propeller diameter | 0.12954 m (5.1 in) | Reference propeller family |
| Cased NUC envelope | 0.117 × 0.112 × 0.037 m | Intel NUC11TN slim specification |
| NUC mass | 0.600 kg | Estimate |
| Battery mass | 0.280 kg | Estimate |
| Total camera-free mass | 1.525 kg | Provisional 1.6 kg minus an assumed 0.075 kg D435 |
| Maximum total thrust | 48 N | Uncalibrated motor-model placeholder |

The camera-free mass assumes ICON's recorded 1.6 kg included the camera.
The nominal 75 g camera mass comes from the
[RealSense D400 datasheet, mechanical dimensions table](https://www.realsenseai.com/download/21345/).
Camera mount and cable removal are unmeasured. Component masses in the JSON
are what drive physics; the mass-reference note is provenance, not an automatic
mass adjustment. Do not treat the current values as measurements of the real
vehicle.

Inertia and center of mass are recomputed from the component primitives using
the parallel-axis theorem. Payload links retain the NUC and battery explicitly.
Motor torque constant, maximum speed and response lag are estimates. The model
omits aerodynamic drag and ground effect. Frame outline, square rotor layout,
landing legs, battery size and component mounting positions remain approximate.

Before using this vehicle to represent the real drone in RL, replace the
estimated values with the flight-ready camera-free mass, component positions,
actual NUC dimensions, frame measurements and motor/propeller thrust data.
The initial local SITL takeoff/hover/landing check passed with automatic
disarming. PX4-reported altitude during the sampled hover was 2.884–2.986 m
for a 3 m command, with horizontal displacement below 0.182 m. This validates
basic operation of the approximation, not its equivalence to the hardware.
Repeat flight checks after replacing estimates or attaching the manipulator;
recheck mass, center of mass, inertia and available thrust with the arm included.
