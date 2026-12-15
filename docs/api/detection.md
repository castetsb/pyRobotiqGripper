# Device detection

Functions used by [`RobotiqGripper`][pyrobotiqgripper.RobotiqGripper] to find
the gripper when `com_port` is `"auto"`. They can also be called directly.

Auto-detection works in three steps:

1. List the USB serial ports. Built-in and Bluetooth serial ports are skipped.
2. On each port, try the Modbus IDs in turn by reading the firmware version.
3. Identify the product from the first 3 characters of the firmware version.
   Only 2F and Hand-E grippers are accepted.

::: pyrobotiqgripper.detection.find_gripper
    options:
      heading_level: 2

::: pyrobotiqgripper.detection.find_devices
    options:
      heading_level: 2

::: pyrobotiqgripper.detection.probe_port
    options:
      heading_level: 2

::: pyrobotiqgripper.detection.list_candidate_ports
    options:
      heading_level: 2

::: pyrobotiqgripper.detection.DetectedDevice
    options:
      heading_level: 2
