# Compute Follow Velocity

The `ComputeFollowVelocity` Behavior in this package converts a Re-ID-selected 2D target, aligned depth image, and camera intrinsics into a base velocity command. It computes median target depth and horizontal bearing, applies linear/angular PID control, and publishes `geometry_msgs/msg/TwistStamped` on `/cmd_vel`.

The default maximum linear speed is 3 m/s. See `src/qrb_followme/objectives/follow_me.xml` for the example Behavior Tree wiring and port values.

## Build

From the configured workspace root, run:

```bash
moveit_pro build user_workspace
```

## Compatibility

The Behavior requires `sensor_msgs/msg/Image` depth (`16UC1` millimeters or `32FC1` meters), `sensor_msgs/msg/CameraInfo`, and a `vision_msgs/msg/Detection2D` target detection. The depth image and detection coordinates must be aligned, and the base controller must accept `TwistStamped` on `/cmd_vel`.

This plugin implements the Follow-Me-specific tracking/control capability; camera acquisition uses MoveIt Pro's existing `GetImage` and `GetCameraInfo` Behaviors.
