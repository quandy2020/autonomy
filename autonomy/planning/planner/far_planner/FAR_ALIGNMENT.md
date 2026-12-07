# CMU FAR Alignment

Reference: `/home/quandy/workspace/github/ros2/autonomous_exploration_development_environment/src/far_planner`

This document is the current, function-level parity summary. Historical replay
numbers from the older 4.3 m/8.8 m fixture are intentionally not repeated here;
use the final AutoSim measurements below.

## Module matrix

| CMU FAR module | Native implementation | Status |
| --- | --- | --- |
| `ContourDetector` | `ContourPolygonExtractor` (padded grid) and `ContourDetector` (optional pixel mode) | Adapted; padded grid is the operational parity path |
| `ContourGraph` | `ContourGraph` ordering, `SurfaceAt`, `LeavesSurface`, `ChainWithinChord` | Ported |
| `FARUtil::IsInCoverageDirPairs` | `ContourGraph::Covers` + node coverage anchors | Ported as state semantics |
| `DynamicGraph` | `DynamicGraph` vote windows, near/wide sets, sticky activation, clear_dumper votes, local reconnection, frontier, traversal, internav, deletion streak | Ported as state semantics |
| `GraphUpdater` | named pipeline in `GraphUpdater` | Ported |
| `GraphPlanner` | `GraphPlanner::PathToGoal`: anchor, adjust, momentum, A*, concave path omission, goal votes, attempted | Ported |
| `TerrainPlanner` | measured 2.5D/3D corridor A* | Ported |
| `MapHandler` | `MapHandler` Costmap snapshot + metadata; native height adjustment | Adapted |
| `ScanHandler` | `ScanHandler` PointCloud2/TF/SCAN/OBS/RAY; dynamic obstacle detection | Ported for the local scan surface |
| `boundary_handler` | `BoundaryHandler` ordered window ring | Ported; robot-enclosing ring is a hole |
| `graph_msger` | `GraphMsger` `FARGRAPH 3` export/import; duplicate edges merge evidence | Native equivalent |
| `PlannerVisualizer` | `PlannerVisualizer` Autoviz markers incl. active/covered, contour polygons and convex hulls | Native equivalent |
| RViz plugins/control panel | Autoviz markers + native CLI/replay probe | Replaced; no ROS |

## Alignment increments

- `RefreshNodeStates` mirrors `UpdateGlobalNearNodes`: `near_node` and
  `wide_near` follow the robot every pass, while `active` follows FAR
  `IsActivateNavNode` and stays set after the first local observation.
- `ReconnectNearbyNodes` mirrors FAR's near-pair re-check for vertices whose
  surroundings changed. The native port bounds the work to observed/affected
  vertices and eight extra candidates, so a rolling map is not rebuilt as a
  complete graph. The initial full build is already covered by `CreateEdges`.
- `CreateEdges` and `ReconnectNearbyNodes` share one
  `IsSimilarConnectInDiection` implementation; contour chords are exempt, the
  remaining chords keep the shorter direction.
- `GraphPlanner` expands with a Euclidean A* heuristic and omits concave
  vertices from the executed path only when the replacement chord passes the
  same polygon and safety checks as a graph edge.
- `ReevaluateCorners` runs on every observation, including a repeated map
  revision. A contour vertex missing from the rebuilt chains accumulates
  `clear_dumper_count` and is removed only after `clear_dumper_thred`
  consecutive misses; boundary/navpoint vertices and a shrunken map window
  follow their own immediate rules.

## Geometry and graph fixes

- Robot-enclosing wall/window rings are marked `hole`: only their boundary
  blocks a chord. A solid free-standing obstacle keeps a filled interior.
- Multi-loop occupied components retain their inner free-space loop; the outer
  wall loop is dropped instead of turning the room into one obstacle.
- Padded contour corners use the padded lattice origin, eliminating the former
  one-cell shift.
- Start-to-goal, start-to-node and node-to-goal chords use the same
  `ReprojectEdge`-style 0.1 m endpoint trim before polygon validation.
- `ChainWithinChord` uses FAR `kNearDist = robot_dim`
  (`surface.near_distance`), not the 12 m dynamic near-set.
- Internavigation points are inserted from robot travel even when the map
  revision is unchanged.
- `FARGRAPH` writes finite clearance sentinels and restores infinity on import;
  navpoint/contour identities are matched by type.

## Final AutoSim measurements

Configuration: `random_room`, seed 510, 141 LiDAR frames, 118,034 points,
180x180 lattice at 0.1 m.

| Mode | Graph | Route |
| --- | --- | --- |
| Native default | 381 vertices / 113 polygons / 7,058 retained edges (736 valid) / 130 contour edges | 11.7547 m, 3 poses, 4 ms, no grid fallback |
| FAR topology near goal | 395 vertices / 1 window contour / 5,020 edges (706 valid) / 115 contour edges | 1.13137 m, success |
| FAR topology 5.6 m goal | same graph | no path |
| FAR topology 12.1 m goal | same graph | no path |

All 54 native tests pass: 35 graph, 8 planner, 2 server, 9 route-service.
The 736 valid edges and the complete default route were sampled at 0.05 m
against the occupancy lattice; no sample hit an occupied cell.

## Known adaptations

1. `is_active` / `is_covered` / `is_finalized` fields, observation counts,
   near/wide membership, local reconnection and `FARGRAPH 3` exchange are
   implemented. `require_covered_nodes` is enabled by default for A*; failed
   searches use a full-graph BFS only for attempted diagnostics.
   FAR's RANSAC surface-direction pool is the remaining non-line-for-line part;
   native mode uses exact polygon convexity for the same classification.
2. Multi-robot graph export/import and position-based merge are implemented and
   covered by `multi_robot_graph_merge`; the ROS `graph_msger` transport loop is
   replaced by task-layer Autolink transport, not by a planner-owned ROS node.
3. FAR's PCL `MapHandler` free/obs grids and dynamic decay are replaced by the
   native Costmap plus ScanHandler planar overlay.
4. RViz plugins/control panel are replaced by Autoviz markers and the native
   replay probe.
5. The optional pixel contour detector remains experimental; padded-grid
   topology is the reproducible parity mode.
6. Native default mode keeps free-standing obstacles and grid fallback; it is
   deliberately more permissive than the FAR topology comparison mode.

## Related documents

- `README.md`: build/test/quick start and final PNG index.
- `FAR_ENGINEERING.md`: Apollo-style layering, performance, common/autolink/automsgs reuse.
- `FAR_COMPATIBILITY.md`: interface/configuration and validation details.
