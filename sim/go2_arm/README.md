# Go2 with a three-finger arm

Use an Ubuntu terminal with Gazebo Fortress (Ignition Gazebo 6) and Python 3.10+. The simulator runs locally and does not connect to Go2 hardware. Launch from this folder. The source checkout uses the SDK meshes under `maq-volume/src/go2_robot_sdk`. The portable ZIP instead includes a sibling `go2_robot_sdk` folder. Keep the two folders together.

```bash
bash run.sh
```

The default `go2_arm.urdf` uses Z1 reference lengths. The second file `go2_arm_cad.urdf` uses the shaft spacing from `maqs.zip`. Run `bash run.sh --gui --cad` for that model. Stop the previous server before switching variants. Both files contain the Go2, the complete arm, and the three independent fingers. Keep their `meshes/` directory together with the URDFs.

For the native Gazebo desktop, use `bash run.sh --gui`. This connects to an existing workbench or starts one. It requires a working X display and exits with an error if the display is unavailable. On WSL, check this with `xdpyinfo | head` in Ubuntu. To move the simulated joints while watching Gazebo, run the commands below in a second terminal.

The desktop launcher frames the Go2 in a temporary copy of the Fortress GUI layout. On this WSL laptop it selects NVIDIA D3D12 and mirrors the Mesa GL 4.5 override in the interactive shell. The override changes the version advertised to Ogre2 and is specific to this setup. Check the actual OpenGL renderer after launch with `grep 'GL_RENDERER =' ~/.ignition/rendering/ogre2.log`. If the GPU driver fails, `LIBGL_ALWAYS_SOFTWARE=1 bash run.sh --gui` selects the slower CPU renderer. For orbit, hold the middle mouse button and drag over the robot. Left-drag pans and scrolling zooms.

The default scene fixes the torso to the world for manipulation tests. Use `bash run.sh --free` to let the Go2 stand on its feet under gravity. Both versions hold the legs in a standing pose. No gait controller is included. For server-only simulation add `-s` at the end of the command.

## When no Gazebo window appears

`bash run.sh` checks whether X11 answers within three seconds. If it does not, the launcher starts Gazebo with headless rendering and opens [the live camera](http://127.0.0.1:8765/) on Windows. Use `bash run.sh --web` to force this mode or `bash run.sh --free --web` for the unanchored version. Wait for “Live camera ready” before opening the URL manually. Keep the terminal running and press Ctrl+C there to stop the simulator.

The browser displays a fixed Gazebo camera and five sliders. Release a slider to command the simulation. The values are targets, not measurements. The browser is a local alternative to the desktop GUI and has no world editor. The camera bridge compiles on first launch using g++, pkg-config and the Fortress ignition-transport11 development files. The stream uses Pillow and EGL. Set `GO2_NO_OPEN=1` to skip automatic browser opening.

## Move the arm

From a second Ubuntu terminal in this directory, try these commands one at a time. Angles are in radians. Omitted joints retain their targets.

```bash
python3 move.py --yaw 0.2 --shoulder 0.14 --elbow -0.25 --wrist 0.11
python3 move.py --grip -0.15
python3 move.py --grip 0.08
python3 move.py --home
```

Positive grip curls all three tips inward. The fingers have individual revolute joints. The worm screw is a fixed visual and no gear constraint is simulated. Position commands use Gazebo Transport messages of type `ignition.msgs.Double` on `/go2_arm/<joint_name>`. To inspect the actual angles, use `IGN_IP=127.0.0.1 ign topic -e -t /go2_arm/states -n 1`.

| Joint | Range (rad) |
|---|---|
| arm_yaw | −2.6 to 2.6 |
| arm_shoulder | −0.9 to 1.15 |
| arm_elbow | −1.8 to 0.65 |
| arm_wrist | −1.55 to 1.55 |
| finger_1_joint, finger_2_joint, finger_3_joint | −0.22 to 0.135 |

## Model assumptions

| Distance in mm | Z1 reference (default) | MAQs CAD (`--cad`) |
|---|---:|---:|
| Mount to shoulder height | 103.50 | 126.49 |
| Shoulder to elbow, shaft spacing | 350.00 | 461.41 |
| Elbow to wrist, shaft spacing | 225.30 | 288.95 |

Both models retain the serial four-axis arm with a three-finger hand. The default uses section 2.2.2 of the Z1 manual as a size reference. The stock Z1 has a different wrist, so its rated span does not apply here. The CAD model uses perpendicular distances between parallel shafts from the SolidWorks export. Both models use the simulation's home orientation, with a 0.45 rad forearm lift and compensating wrist offset on the shorter version.

- The SDK's `base_link` is the root. The model omits the map and odometry frames. The 12 fixed rotor links from the Go2 export add 1.068 kg. They contribute mass and inertia, without independent actuators or gear dynamics.
- The two base shells and gripper connector come from `maqs.zip`. The mount is centered 55 mm forward and 75 mm above the Go2 body origin. The connector meets the palm about 39.84 mm below the wrist pivot. The default shortens the lower housing to retain the shoulder height. These placements are simulation estimates.
- The higher-resolution arm, motors, palm, worm screw and separate fingers come from the complete STL ZIP. Link lengths change in the middle of the meshes, preserving 55 mm at each end. Each motor is counted once on its corresponding moving link. The old four connector plates are unused.
- The arm and hand total 2.99125 kg in both variants. The complete model weighs 19.07825 kg. Base, turret, arm and connector centers and tensors are transformed from the archive. The resized links approximate the mass distribution with an axial scaling of the second moments at constant mass.
- The archive gives one mass of 0.55636 kg for the hand. Subtracting individual finger estimates from the supplied inertia yielded an invalid palm tensor. The model therefore distributes that mass by mesh volume and computes separate centers and inertias using uniform density. The worm screw is rigidly attached to the palm.
- Joint limits and simplified collision shapes remain approximate. Self-collision is off. Hardware alignment, payload capacity and grasp performance are unverified.
- `world.py` converts the URDF to SDF, resolves the meshes and adds ideal position controllers. In this demo only, zero thigh and calf positions correspond to +0.74 and −1.48 rad in the SDK URDF. The leg limits shift with the reference frames. The demo uses a high finite effort ceiling for DART velocity control. Its forces do not represent motor capabilities. Use it for pose and reach experiments.

## Verification and rebuilding

```bash
python3 test_sim.py
python3 test_sim.py --free
python3 test_sim.py --cad
python3 test_sim.py --cad --free
```

The tests check the SDF, start isolated headless servers, verify the standing pose and command all seven arm and finger joints. The optional `check_urdf go2_arm.urdf` command checks the source model with ROS tools.

The GUI requires a working display. For WSL without a display, run `bash run.sh -s` and use the same controls. Run `python3 snapshot.py` to render a fresh home pose in a separate headless Gazebo instance using EGL and Pillow. This writes `preview.png` in the current directory. Use `python3 snapshot.py --cad` for `preview_cad.png`.

The generated meshes and URDF are ready to use. Rebuilding requires NumPy and both original ZIP exports. Run `python3 generate.py /path/to/full-STL.zip /path/to/maqs.zip --go2 /path/to/go2_robot_sdk/urdf/go2.urdf` to regenerate them.
