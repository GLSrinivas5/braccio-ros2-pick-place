# Sources and reuse

- The course simulation supplies the A-to-B routine, world, controller configuration and MoveIt setup. This copy adds launch helpers, repository checks and documentation. Email fields in course manifests use placeholders.
- [Jonathan Balzer’s Braccio description](https://github.com/jonabalzer/braccio_description/tree/162bdc3e83a99df9210a01aa4b3fa25e0039a58f) provides the meshes, robot model and rendering 05. The course copy includes ROS 2 packaging, launch and RViz changes. See the [MIT notice](src/braccio_description/LICENSE).
- [Runtime Link Attacher](https://github.com/PasFar/runtime_link_attacher/tree/3bc594bbb076756b80fc3c3969f3283b94d935d7) is fetched separately at the lab revision. Its package declares Apache-2.0. Upstream terms apply.
- The MoveIt package declares BSD-3-Clause. The Gazebo package had no selected license. No new repository-wide reuse license has been granted. Preserve existing notices and obtain permission for reuse of unlicensed material.
