# Driver sources and licensing

This kit includes the ROS 2 build subset of [ros-drivers/usb_cam, tag 0.8.1](https://github.com/ros-drivers/usb_cam/tree/0.8.1). The Git tree ID is `cb2ae6bc0a312de629f84fef933fb3e07dac1ef8`. ROS 1 code, CI and documentation files are omitted. The ROS 2 build inputs, original license, source notices and authors list are included.

- [BSD terms and disclaimer](driver/usb_cam/LICENSE)
- [Additional upstream source notice](driver/usb_cam/src/LICENSE)
- [Authors](driver/usb_cam/AUTHORS.md)
- [Original file hashes](driver/usb_cam-0.8.1-sha256.json)

The workspace copy changes one expression in `include/usb_cam/utils.hpp` to match [upstream change #338](https://github.com/ros-drivers/usb_cam/pull/338), merged as [501af3d](https://github.com/ros-drivers/usb_cam/commit/501af3d). The resulting header has Git blob ID `acd03d4e63c129fd6480784a9bb05c585a700a60`. The original header also matches the [Humble 0.8.1-1 release source](https://github.com/ros2-gbp/usb_cam-release/blob/release/humble/usb_cam/0.8.1-1/include/usb_cam/utils.hpp).

The kit is an independent local build helper for the C1 and Astra V2 demo. It is not an upstream release. Its verification covers timestamp arithmetic, library selection and diagnostic counters. Robot motion and grasp safety are outside its scope.
