# Source provenance

- Baseline D-Map: `hku-mars/D-Map` at `44680db` plus the local launch, parameter, and experiment snapshot changes present in `catkin_ws/src/D-Map`.
- Improved D-Map: the same upstream commit plus stale occupied-voxel removal and experiment snapshot changes present in `dmap_dynamic_ws/src/D-Map`.
- FAST-LIO2: `hku-mars/FAST_LIO` at `7cc4175de6f8ba2edf34bab02a42195b141027e9`, with the local CMake dependency and Avia launch changes included in this source snapshot.
- FAST-LIO2 iKD-Tree source snapshot: `e2e3f4e9d3b95a9e66b1ba83dc98d4a05ed8a3c4`.
- Livox ROS driver: `Livox-SDK/livox_ros_driver` at `3d240d5666129e1a3052e78ee8487a04b08fdda3`.

The MID-360 bag uses the `livox_ros_driver2/CustomMsg` type name. The local FAST-LIO2 subscriber uses the compatible `livox_ros_driver/CustomMsg` serialization, which was tested with the original bags. The original bags and generated canonical bags are not stored in this repository.
