# Legacy Modules integration map

This map was derived from the `Modules.zip` package manifests supplied with the project. It describes the source tree as received; it does not claim that those ROS/C++ components have already been ported to Rust.

## Component families represented

| Source package family | Representative package names | Intended Constantine subsystem boundary |
|---|---|---|
| LiDAR localization | `FAST_LIO` / `fast_lio` | Sensor ingestion and state estimation |
| Swarm trajectory planning | `ego_planner_swarm` packages: `plan_env`, `path_searching`, `bspline_opt`, `traj_utils`, `ego_planner` | Mapping, planning, trajectory generation, swarm coordination |
| Global/local planning | `motion_planning/global_planner`, `motion_planning/local_planner`, `global_planner_ugv` | Navigation and path planning |
| Minimum-snap trajectory | `min_snap`, `traj_server`, `mini_snap_traj_utils` | UAV trajectory representation and tracking |
| UGV control | `ugv_control` and global UGV planner | Ground vehicle adapter/control |
| UAV control | `uav_control`, `uav_control_fmt`, `so3_control` | UAV controller boundary and attitude control |
| Simulation | `so3_quadrotor_simulator`, `uav_simulator`, `simulator_utils`, `future_aircraft` | Deterministic plant and simulator integration |
| Communications and messages | `communication`, `prometheus_msgs`, `quadrotor_msgs`, `rosmsg_tcp_bridge` | Wire protocol and cross-process contracts |
| Perception | `drone_detect` | Detection/perception interface |

## Rust implementation status in this package

- `constantine-navigation`: bounded fixed-grid A* and obstacle repulsion baseline.
- `constantine-control`: bounded PID, UGV velocity and UAV position-to-velocity helpers.
- `constantine-swarm`: bounded position/velocity consensus and formation-offset helpers.
- `constantine-estimation`: IMU complementary attitude baseline.
- `constantine-protocol`: framed payload transport and setpoint encoding.
- `constantine-simulation`: deterministic differential-drive UGV plant.
- `constantine-adapters`: sensor/actuator traits and fail-closed command routing.
- `constantine-safety`: basic freshness, validity and speed checks.

These are not feature-complete ports of FAST_LIO, EGO Planner, SO(3) flight control, perception, ROS message semantics, or real communication/actuator integrations. The reference archives are retained under `legacy-source/` to make source comparisons possible.

## License and provenance gate

The package manifests include explicit declarations such as BSD and LGPLv3, as well as numerous `TODO` license declarations and a communication package declaring `Aomv`. These declarations are not all sufficient to establish redistribution rights. Before translating or redistributing any legacy implementation, review each component's actual license file, upstream provenance, copyright notices, and dependency licenses. A component should not be copied into Constantine Rust sources solely because it appears in the supplied archive.

## Porting sequence recommended from the observed dependency structure

1. Freeze interface definitions and timestamp/frame/unit conventions.
2. Port message contracts and simulation/replay adapters first.
3. Port global/local planning and trajectory math with reference tests.
4. Port state estimation only after source/license review and sensor datasets are available.
5. Build vehicle-specific control adapters behind `constantine-adapters`.
6. Add swarm communication and perception contracts.
7. Validate in simulation and hardware-in-the-loop before any live actuator deployment.

