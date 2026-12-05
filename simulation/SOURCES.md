# Sources and retained notices

This directory bundles simulation code and assets. External PX4, ROS and Gazebo
remain separately configured dependencies. Original notices and model author
metadata are retained. File hashes are recorded in `ASSET_MANIFEST.json`.

| Component | Source/version | Treatment |
| --- | --- | --- |
| `worlds/indoor2.world`, `indoor3.world` | XTDrone `68c2bc61e80261fb870680bd2a6252d32e7fc07b`, `sitl_config/worlds` | Copied as source assets. Runtime preprocessing fixes the ceiling and removes saved state/GUI; collision geometry retained. MIT notice: `licenses/XTDrone-MIT.txt`. |
| `worlds/indoor4.world` | `fuelgazebo-master/src/gazebo_simulator/gazebo_worlds/planning_worlds/indoor4.world` | Copied unchanged as the indoor maze scene. |
| `models/cafe_table`, `mailbox`, `table_marble`, `first_2015_trash_can` | Gazebo model database `bd7bc758fdf82be65b545d614d6a85359ff0e47c` | Selected models, meshes, textures and author metadata retained. Database notice: `licenses/Gazebo-model-database.txt` (CC BY 3.0). |
| `ros/fuel_xtdrone_sim/scan_mode/mid360.csv` | Existing Prometheus P600 model assets, originally recorded as `prometheus_px4/Tools/sitl_gazebo/models` revision `9566172e7c0760f66681304b963d675c5b120daf` | Copied unchanged; SHA-256 `aa1fc08b6a4400608dbd6ee832b7ea3a9c3c37197e734f60f58fe5abf762269a`. Local source did not provide a separate CSV license; no replacement license is assigned. |
| `livox_ode_multiray_shape.cpp/.h` | Existing Prometheus `livox_laser_gazebo_plugins`, Livox laser simulation implementation | Retained with original source attribution. Local source did not provide a separate license; no replacement license is assigned. |
| `mid360_plugin.cpp` and integration | Current `uav_explore` working snapshot based on `971b1c6` | Sensor-local finite-hit-only publisher and common mount configuration. |
| Iris/GPS and PX4 Gazebo plugins | External PX4 v1.12.3, Gazebo submodule `822050a7ab6fd87972e59f16312f451bce217a56` during validation | Not bundled. Read through `PX4_ROOT` and `PX4_BUILD_DIR`; original licenses remain in PX4. |

The `fuel_xtdrone_sim` package name and simulation marker are retained for launch
compatibility; neither requires an XTDrone installation.
