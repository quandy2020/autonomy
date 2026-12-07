# Native TARE Planner

`tare_planner` is the canonical planner ID. Its point-to-point and `GetPlan`
requests use the existing native FAR owner. The asynchronous exploration lifecycle remains in `autonomy/task/exploration`
and calls algorithm code built by `autonomy_planning`.

## Upstream correspondence

The reference for the frontier and LiDAR depth rules is the supplied TARE source at commit
`8313dfe`. This table records the current implementation and the remaining
algorithm differences.

| Upstream responsibility | Implementation in this directory |
|---|---|
| Exploration path and waypoint roles | [exploration_path.hpp](exploration_path.hpp) and [exploration_node.hpp](exploration_node.hpp). Native Path output carries stamped geometry. Waypoint roles and indices remain in the C++ model. |
| Rolling 3D grid | [RollingGrid](viewpoint/rolling_grid.hpp) preserves slot identity in overlapping cells and enumerates incoming and outgoing slabs. Rolling itself updates three offsets and moves no voxel data. The measured field uses the same checked sizing and indexing, retaining its immutable publication contract. |
| Local graph traversal | [Graph](routing/graph.hpp) supports directed minimum-cost search. It uses a Euclidean heuristic when the edge weights admit it and is available for local algorithms. The running task still gets global route feasibility and path evidence from FAR. |
| Viewpoint representation, generation and visibility | The native sampler and RGB-D/LiDAR visibility models are active. The LiDAR predictor prepares the upstream spherical nearest-return buffer from compatible measured 3-D occupancy. The full upstream viewpoint manager and stacked planning cloud are pending. |
| Planning environment, free-space observations and coverage | The 3-D [frontier extractor](frontier/) applies TARE's occupancy-neighbor and vertical-support predicates followed by metric clustering. It supports the upstream robot-centered window. The [rolling occupancy kernel](observation/rolling_occupancy_grid.hpp) ports TARE's hit-first ray tracing and slot reuse. The live session still uses Autonomy's measured volumes. The upstream point-cloud stack and production wiring of the TARE occupancy kernel and window are pending. |
| Local coverage, global grid world and TSP | The active strategy uses weighted cover sets, native regions and directed ordering from FAR route costs. TARE's local sample-and-select, grid-world state transitions and OR-Tools routing are pending. |
| Keypose graph, lookahead and recovery from route oscillation | The acquisition-keypose ledger and validated FAR route lookahead are active. TARE's keypose edge graph and its bidirectional lookahead over the combined tours are pending. |
| Allowed and excluded navigation areas | [polygon_boundary.hpp](polygon_boundary.hpp) validates and applies native task polygons. |
| Ground coverage node, subscriptions, task lifecycle and visualization | Existing PlannerServer and task integration remain the runtime boundary. Native coverage and route algorithms enter through the headers above. Upstream ROS node, visualizer and event-loop parity are pending. |

The algorithm types and test helpers live in
`autonomy::planning::planner::tare_planner`. Task code refers to those types
at its integration boundary. The algorithms depend on common observation
contracts and the FAR planner. The planner library has no dependency on
task-side runtime implementations.

Each public type has its own header. Options, evidence and result types can
be included independently of the planner that uses them. Private records
remain with the implementation that owns them. The measured coverage ledger
and predicted coverage fusion have separate implementation files, as do the
rolling viewpoint field and its immutable query view.

## Configuration and ownership

- Set `planner_id: "tare_planner"` in native requests. The installed planner
  configuration registers this ID; its current default planner stays as configured.
- Use `tare_planner { far_planner_id: "far_planner" }` when specifying the owner.
  The outer Protobuf field remains number 18, and all inner field numbers are
  preserved. Existing TextFormat configs using `tare_explorer { ... }` should
  rename that key. Explicit legacy plugin IDs and class aliases still resolve.
- `autonomy/task/exploration` owns measured coverage, hierarchical selection,
  observation receipts and the task lifecycle. FAR supplies routes, directed
  costs and evidence. Autolink and automsgs remain the transport contracts.

## Shared option ownership

`ExplorationOptions` is loaded by the native sensor platform and translated once
by `ApplySharedExplorationOptions`:

- keypose acquisition spacing, the independent measured home-arrival threshold,
  and route lookahead/line-of-sight policy belong to `ExplorationSession`; the
  RGB-D platform converts the configured metric viewpoint-grid extent to
  measured-volume cells before allocating its bounded rolling field;
- grid scale, connected frontier minimum size, bounded local cover-set attempts,
  viewpoint spacing/yaw count, robot collision radius, frontier scheduling, and
  measured-motion hysteresis belong to `HierarchicalCoverageStrategy`;
- the configured small-node threshold selects exact directed Held-Karp ordering;
  larger bounded sets use greedy ordering with optional directed two-opt, while
  every edge, asymmetric cost, feasible prefix, and return leg still comes from
  immutable FAR evidence;
- `keypose_connect_dist_m` and FAR graph/edge controls are deliberately not
  translated because acquisition keyposes own no edges and FAR is the sole
  route owner; non-graph FAR behaviors without a native equivalent fail closed;
- completion transitions directly to a FAR-owned return route, so the unsafe
  upstream straight-line rush-home shortcut is neither needed nor reproduced;
- camera/depth calibration and frames are checked against their native owners;
  a conservative shared sensor range becomes the camera visibility limit;
  `use_terrain_height` reuses only measured per-cell floor heights and the
  bounded measured RGB-D volume for 3-D body clearance. Viewpoints and routes
  remain `Pose2d`, and FAR remains the sole route owner; missing measured
  volume support, non-RGB-D terrain sources, or incomplete body collision
  geometry fail explicitly rather than falling back to predicted heights;
  unsupported LiDAR, point-cloud, prior-map, planner-costmap, and task lifecycle
  settings are rejected when non-default rather than ignored;
- file-based boundary/no-go settings are not used as hidden global geometry.
  Runtime `geometry_msgs::Polygon` task geometry is authoritative: allowed and
  no-go polygons are validated as finite, simple, and nondegenerate, computed
  `Bounds2d` values are only a broad phase, and frontier, measured-surface,
  viewpoint, external coverage, and adapted execution candidates use exact
  polygon membership. Every explicit and implicit segment of a successful
  FAR route is checked without replacing its path, cost, or evidence. The
  allowed boundary is inclusive; every no-go polygon is a closed exclusion,
  including its edges and vertices.

The native RGB-D platform requires `exploration_options_json`, so generated TARE
settings cannot silently fall back to unrelated native defaults.

## Evidence and execution semantics

LiDAR coverage prediction uses the reference 180-by-12 angular grid and
nearest-return rule. The prepared buffer projects measured occupied voxel
centers relative to the calibrated sensor origin at the candidate floor height.
Its angular footprint scales with twice the measured voxel resolution. The
depth tolerance is 0.3 m, matching the reference indoor configuration. Native
beam support and planar occlusion checks still apply. Missing, stale or
incompatible 3-D geometry leaves the native predictor in control. The buffer
is built once per LiDAR candidate and reused for its target requirements.

Completion is based only on measured coverage evidence. Sparse 3-D volume
omissions remain unknown. Production extraction creates surface requirements
only for occupied voxel faces adjacent to explicitly measured free voxels.
When a compatible measured volume exists, a frontier candidate is an in-bounds
unknown voxel with a horizontal free neighbor and no vertical free neighbor.
On the isotropic Autonomy lattice, the TARE vertical-surface predicate requires
two neighbors within one cell in XY with absolute height difference strictly
between one and five cells. Filtered candidates are connected within
`frontier_cluster_tolerance_m` (one meter by default). The 3-D path discards
components above 10,000 points as in the reference. Both paths honor the
configured minimum cluster size. The planar grid is used only when no volume
exists. A compatible volume with insufficient vertical support can yield an
empty frontier set.

When supplied with a 3-D robot position in the volume frame, the extractor
applies inclusive voxel-index bounds before testing vertical support. The
horizontal half-extent is the local horizon half-width plus twice the sensor
range. The vertical half-extent is two meters. The runtime session currently
uses its full measured volume for coverage completion.

The planner-local rolling occupancy kernel first registers all in-window hits,
then clears the traversed cells before the first occupied voxel. It retains
overlapping slot contents and clears newly exposed cells on each roll.

The first admitted FAR route remains immutable evidence. Arc-length lookahead
may execute an intermediate waypoint, after which FAR replans from the
measured pose to the same exact final observation pose. Intermediate arrival
never records observation; final position and yaw plus actual sensor evidence
are required.

## Regression targets

`planning.tare_planner_test` checks shared ownership, error propagation,
the retired lifecycle entry, native path conversion, rolling overlap,
occupied-ray stopping and directed graph distances.
`planning.tare_planner_test` also checks LiDAR nearest-return occlusion,
candidate floor alignment and the fallback for stale volumes.
`planning.tare_frontier_test` checks the 3-D frontier rules, robot window and planar fallback.
`autonomy.planning.far_server` checks the canonical and legacy planner IDs
against the actual shared FAR owner.
