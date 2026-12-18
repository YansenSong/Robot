# Official Livox messages, simulation-only packaging

The two `.msg` files are copied **unchanged** from Livox-SDK/livox_ros_driver2
commit `21445540f0d100dc86a7e6df312dd70bbdb4afdf` (MIT):
https://github.com/Livox-SDK/livox_ros_driver2/tree/21445540f0d100dc86a7e6df312dd70bbdb4afdf/msg

Only the local ament packaging is new. This package generates the original
`livox_ros_driver2/msg/CustomMsg` and `CustomPoint` ROS 2 types so simulation
and mapping can share the real driver's interface without installing SDK2
or running an Ethernet device driver. It contains **no hardware executable**.

Do not put this package and the full official driver in the same workspace:
ROS package names must be unique. For hardware, replace this directory with
the full official driver (including its SDK setup), or use a separately built
driver workspace instead of this message-only package. Keep both workspaces
on the same message revision. No alternative message namespace is introduced.
