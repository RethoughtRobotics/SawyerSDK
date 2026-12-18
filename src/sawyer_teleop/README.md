# sawyer_teleop

End-effector teleoperation for Rethink Robotics Sawyer supporting VR, kinesthetic cuff, and policy plan execution.

## Quick start

Launch through `sawyer_bringup`:

```bash
ros2 launch sawyer_bringup robot.launch.py mode:=vr
ros2 launch sawyer_bringup robot.launch.py mode:=hand
ros2 launch sawyer_bringup robot.launch.py mode:=policy
```

Or run the node directly:

```bash
ros2 run sawyer_teleop sawyer_teleop --mode vr --linear-speed 0.3 --angular-speed 1.0
```

## Configuration

- `config/teleop.yaml`: 7-DOF joint limits (`right_j0`..`right_j6`), servo gains, and TCP frame offset.
- `config/vr.yaml`: VR and policy topic mappings and speed defaults.
