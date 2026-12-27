# Autosim robot assets

Each robot is an independent directory with a primary URDF and its meshes:

```text
robot/<profile>/<profile>.urdf
robot/<profile>/meshes/
robot/<profile>/source.json
```

Existing models: TurtleBot3 Burger and Husky. New articulated models: Google Robot, Unitree G1 (29 DOF), Go2 (12 DOF), and `test_arm` (2-DOF bring-up arm for automanip + MuJoCo). See `docs/source/07_autosim/08_vehicle_stage.md` for the full profile list and usage.

URDF mesh paths are relative to the robot directory. Imported assets retain their upstream geometry, actuated joint definitions, source revision and licenses. `source.json` records file hashes and upstream paths.

```bash
python -m autosim.robot.viewer --profile google_robot
python -m autosim.robot.viewer --profile unitree_g1
python -m autosim.robot.viewer --profile unitree_go2
```

The Habitat viewer exposes joint sliders and numeric inputs, orbit camera controls, reset and PNG export. Bridge configurations are in `config/robots/<profile>.yaml`. `/joint_commands` accepts named JointState position commands and `/joint_states` reports the current pose. These are kinematic joint controls; locomotion policies are a separate integration.

G1 display meshes are converted to GLB and simplified to up to 5000 faces per geometry. Go2 uses full resolution GLB conversion with every original triangle retained. Geometry transforms and joint definitions are retained; texture UVs use nearest original vertices. Original and display hashes and face counts are recorded in source.json. Full resolution assets can be downloaded using scripts/import_robot_assets.py. Google meshes remain unchanged.

Google Robot, G1 and Go2 support /cmd_vel (Autolink TwistStamped) planar forward/backward motion and turning, odometry and TF, with a 0.5-second command watchdog. Viewer drive buttons support hold-to-move. G1 and Go2 also run a visual gait: /cmd_vel scales a leg-joint cycle (trot for Go2, alternating with arm swing for G1), so the legs stride and swing while the base stays on the kinematic plant. It is not a balance controller or a learned locomotion policy; set habitat.robot.gait.enabled: false to return to the frozen-pose slide.
