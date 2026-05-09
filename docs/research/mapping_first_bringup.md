# Mapping-First Bring-Up Policy

This robot should not be developed by repeatedly sending open-loop drive commands and observing whether it moves. The production target is OAK-D + IMU vision-based indoor mapping and navigation, with no LiDAR dependency, so the correct bring-up order is:

1. Prove OAK-D Pro RGB, stereo depth, IMU, and calibration health.
2. Record repeatable datasets of the restaurant floor while manually moving or carrying the robot.
3. Build and validate visual odometry / SLAM and local obstacle maps from those datasets.
4. Add closed-loop drive only after drive state feedback, odometry, emergency stop, and stop-distance validation exist.

LiDAR is intentionally out of scope for the mapping stack. Any RPLIDAR or Velodyne tooling is hardware reference only and must not become a required mapping input.

## Source-Backed Decisions

- Luxonis StereoDepth computes disparity/depth from the two mono cameras and outputs RAW16 depth in millimeters, with invalid depth set to zero. Our mapping stack must therefore validate depth validity ratio, calibration, and frame synchronization before navigation.
- Luxonis calibration docs state stereo calibration aligns camera extrinsics and enables accurate disparity/depth. The OAK-D Pro is factory calibrated, but mounted-robot validation is still required because physical mounting, vibration, or enclosure issues can degrade usable depth.
- RTAB-Map ROS 2 documents stereo/RGB-D sensor integration examples and Nav2 robot integration examples. That is the production-grade direction for whole-floor mapping: use OAK-D Pro stereo/RGB-D streams to build a map, then connect to Nav2-style localization and planning.
- CiA 402 drive documentation says drive behavior is state-machine based: controlword changes state, statusword indicates state, and accepted commands depend on the current state. Blind open-loop velocity writes are not a production drive contract.

## Immediate Engineering Rule

No more increasing drive distance based only on command acceptance. A CAN command returning successfully only proves USB/CAN transmission, not motor state, torque, wheel rotation, or actual robot displacement.

Real drive motion is blocked from becoming a production feature until we have at least one of:

- decoded drive statusword / actual velocity / actual position feedback from the motor controller, or
- independent odometry from wheel encoders or visual odometry, with a watchdog that confirms motion matches command.

## Next Implementation Work

1. Add a read-only CAN diagnostic that queries status/position feedback and records received CAN frames without commanding motion.
2. Extend OAK-D live recording to create a floor-mapping dataset profile: longer runs, calibration snapshot, IMU stream validation, depth validity metrics, and frame drop reporting.
3. Add a mapping session report that summarizes coverage, depth quality, and local traversability before any autonomous driving.
4. Treat motor drive as a low-level actuator module behind status feedback and safety gates, not as the primary way to discover the environment.
