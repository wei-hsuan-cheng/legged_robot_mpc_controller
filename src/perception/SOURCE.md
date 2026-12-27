# Terrain Perception Source

The CPU elevation mapper, map processing, plane segmentation and ROS conversion helpers are maintained here by Wei-Hsuan Cheng.
This module is built directly by `legged_robot_mpc_controller`; no separate perception repository is needed.
The package license metadata remains undeclared; this note does not assign a new license.

The local module lives in `legged_robot_mpc_controller::perception`.
The two ROS executables run separately from MPC and consume the existing estimated TF and scan topics.
The port preserves the fusion, filtering, deskew and segmentation algorithms and Pineapple parameters.
Simulator scene raycasting and robot-specific planning/control code are not included.

The probabilistic elevation-map design follows [Fankhauser et al., RA-L 2018](https://doi.org/10.1109/LRA.2018.2849506).
The segmentation design follows [Grandia et al., TRO 2023](https://arxiv.org/abs/2208.08373) and RSL's `convex_plane_decomposition` concepts, with OpenCV contours and CPU RANSAC instead of CGAL.
