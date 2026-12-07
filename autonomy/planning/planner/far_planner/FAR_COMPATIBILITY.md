# Vista planner and FAR planner compatibility

Reference implementation: `ros2/autonomous_exploration_development_environment/src/far_planner`
(`contour_detector`, `dynamic_graph`, `contour_graph`, `graph_planner`).

Vista keeps its own contracts (immutable map views, revisioned graph, separate
execution safety) and adopts the FAR planner behaviours that matter for
exploration routing.

| FAR planner concept | Vista implementation |
| --- | --- |
| `NodeFreeDirect` CONVEX / CONCAVE / PILLAR | `ContourDirect` on `VisibilityNode`, derived from the blocked quadrants around each contour cell |
| `CTNode` polygon identity | `VisibilityNode::contour_id`, the minimum cell index of the 4-connected occupied component |
| `NavNode::is_frontier` / boundary handling | `VisibilityNode::frontier` (touches unmapped space) and `boundary` (mapped-area edge) |
| `edge_votes` / `contour_votes` hysteresis | `VisibilityEdge::confirmations` / `rejections` plus `edge_confirmation_votes` |
| attempted paths for unreachable goals | `FarRoute::attempted` / `attempted_distance`, path ends at the reachable node closest to the goal |
| `TerrainPlanner` cylinder A* | `TerrainPlanner` over measured 2.5D/3D evidence, used as a per-edge gate |
| `DynamicGraph` near/wide sets and vote queues | `DynamicGraph` vote windows, near/wide membership, deletion hysteresis |
| `NodeFreeDirect` `surf_dirs` | `ContourGraph` ordered front/back chains with signed surface tangents |
| `trajectory_connects` | `DynamicGraph::RecordTraversal`, re-admits edges inside the driven corridor |
| RViz graph decoder colours | `far_planner_nodes_convex` / `_concave` / `_pillar` / `_frontier` markers, attempted route drawn in orange |

## 2026-12-04 alignment update

Implemented in this pass:

* ContourPolygonExtractor traces every 4-connected obstacle component into a simplified closed polygon (ContourPolygon) with perimeter, pillar flag, robot-inside flag and world bounds.
* VisibilityGraph.polygons keeps the current closed boundaries. GraphUpdater replaces only polygons touching the dirty regions and attaches each contour vertex to its component id.
* Every graph edge is checked against the closed polygons and the costmap lattice (SegmentClearOfPolygons), in addition to the existing footprint sweep.
* A blocked or unknown goal is reprojected to the nearest safe free cell within goal_adjust_radius; the route reports goal_adjusted and the adjusted terminus.
* A goal in open space can connect directly to the start (free-nav), without requiring an intermediate contour node.
* FAR-style momentum: when the robot moves less than momentum_distance and the previous path is still fully valid, the planner reuses its suffix (used_momentum).
* FAR node matching: a contour vertex that shifts within the robot margin keeps its previous node identity instead of being deleted and recreated.
* Autoviz draws closed obstacle polygons (normal cyan, pillar magenta) and colors an adjusted goal differently.
* FarPlannerOptions exposes goal_adjust_radius, momentum_distance, momentum_threshold.

Verified with:

    ./bin/autonomy_native_far_planner_test
    ./bin/autonomy_far_incremental_graph_test
    ./bin/autonomy_far_server_test
    ./bin/autonomy_native_route_service_test

## 2026-12-04 FAR core port

The remaining FAR modules now have native equivalents:

* `contour_ordering.*` reconstructs FAR's closed front/back contour chain from the
  grid polygons, orders every vertex by boundary arclength, and derives signed
  `surf_dirs`. `LeavesSurface` and `AlongContour` port `IsOutReducedDirs` and
  `IsInContourDirPairs`; `ChainWithinChord` ports `IsCTNodesConnectFromContour`,
  so a same-contour shortcut is only recognised when its contour path stays in
  the cylinder around the direct chord.
* `dynamic_graph.*` ports `DynamicGraphParams`: bounded vote windows
  (`votes_size`), finalize/deletion thresholds, near and wide sets, and
  `trajectory_connects`. A successful route records its corridor; edges inside
  that corridor are re-admitted after a map refresh because the platform has
  already driven them.
* `terrain_planner.*` ports `TerrainPlanner`: local terrain occupancy from
  measured 2.5D heights and sparse 3D voxels, point-occupancy queries, and a
  cylinder A* used as `IsOnTerrainConnect`. A planar view keeps the layer empty,
  so "not measured" never becomes "measured clear".
* `GraphUpdater` grows a new vertex into its nearest candidates instead of
  every retained vertex, which keeps the graph at FAR-like locality. The bound
  is `kDefaultMaximumConnections` (24); `SetMaximumConnections(0)` disables it.
* Vote accounting follows FAR exactly: a sliding window of `votes_size`
  observations with a majority rule, plus the strict 2/3 factor exposed for goal
  edges. One blocked observation already drops a two-vote window; a renewed
  valid observation restores the connection.
* Navigation vertices now sit on the footprint-offset contour polygon, one per
  polygon vertex, exactly like FAR's CTNode placement. `SurfaceAt` ports
  `ContourSurfDirs`, `ClassifyConvexity` ports `IsConvexPoint`, and both graph
  chords and start/goal chords obey `IsConvexConnect` / `IsInDirectConstraint`.
* `IsSimilarConnectInDiection` prunes redundant chords that shadow a shorter
  admitted connection within 30 degrees; contour chains are exempt.
* Fixed a latent identity bug: a vertex re-observed at the exact same lattice
  position was consumed by the positional merge pass, which invalidated every
  retained edge on a full refresh and left the graph disconnected.

Vista remains the native global planner. `planner_server` resolves the
`far_planner` alias to `FarPlanner`, and the in-process plugin registration
keeps it independent of ROS. `planning/conf/planner.pb.txt` and
`system/conf/exploration.pb.txt` now select `far_planner` as the default
global planner, with NavFn/Dijkstra/Theta* retained as fallbacks.

Still deliberately different:

* contours come from the costmap lattice by default; `use_image_contours`
  enables FAR `ContourDetector` (findContours, enclosing window wall, OpenCV).
  `TopoFilterContours` is behind `topology_filter`;
* `BoundaryHandler` orders the mapped-window edge into a closed contour in
  topology mode, matching FAR `boundary_handler`; robot-enclosing wall/window
  rings are holes, so only their boundary blocks graph chords;
* `ScanHandler` voxelizes autodriver 3D lidar / RGB-D `PointCloud2` channels
  (`terrain_cloud_channel`, `scan_cloud_channel`, `rgbd_cloud_channel`);
* persistent `is_navpoint` internav vertices are created whenever the robot
  travels farther than `surface.near_distance` (FAR `kNearDist`), including
  unchanged map revisions;
  the start and goal remain the free nodes of one planning request;
* ROS nodes, RViz plugins and FAR's local planner are replaced by the native
  `GlobalPlanner` contract, Autoviz markers and the separate execution-safety
  chain.

`FAR_ALIGNMENT.md` in this directory records the function-level status of every
FAR component, including the remaining gaps.

## AutoSim 3D LiDAR validation

`src/autonomy/autosim/scripts/validate_vista_lidar.py` drives the procedural
AutoSim world with the same `lidar_3d` model that publishes `/points`,
integrates the scans into a 2.5D lattice, then calls the native replay probe in
`autonomy_native_far_planner_test` to plan a global route:

    python3 src/autonomy/autosim/scripts/validate_vista_lidar.py \
        --out artifacts/far_planner_paper

The replay mode is `autonomy_native_far_planner_test --vista-map <map> --start x y
--goal x y [--json out] [--route out]`. It builds a native `GridMap`, runs the
same `FarRoutePlanner` used by the plugin, and prints route and graph
evidence as JSON.

Recorded run (`config/scenarios/coverage/vista_lidar.yaml`, random_room seed
510, 360×16 lidar, 12 m range): 141 scan frames, 118,034 points, 58.6% of the
18 m × 18 m window measured. The native default graph has 381 vertices,
113 polygons and 7,058 retained edges (736 geometrically valid); the global
route to the farthest measured free cell succeeded with 11.7547 m length in
4 ms without the grid fallback. The topology parity graph has 395 vertices,
5,020 edges (706 valid) and 115 contour edges; near goal succeeds, while the 5.6 m and
12.1 m goals have no path. Artifacts: `far_planner_lidar.map`,
`far_planner_plan.json`, `far_planner_route.txt`, `far_planner_graph.txt`,
`far_planner_lidar.png`, `far_planner_graph.png`,
`far_planner_graph_zoom.png`, `far_planner_paper_figure.png`,
`far_planner_paper_map.png`, `far_planner_paper_graph.png`,
`far_planner_paper_zoom.png`, `summary.json`.

All 54 native tests pass: 35 graph, 8 planner, 2 server and 9 route-service
tests. The paper-style figure labels 736 valid edges separately from 7,058
retained edges; every valid edge and route segment was checked against the
occupancy lattice with zero occupied samples.

The replay probe also accepts `--graph <path>` to dump the vertex classes and
every chord flag as `FARGRAPH 3` text (`VISTAGRAPH` 1–2 still readable), which
the screenshot renderer consumes. Version 3 adds active/covered/finalized and
observation count alongside the FAR `is_navpoint` flag.

## Code conventions

The FAR port follows the same conventions as the rest of the module:

* `far_planner_constants.hpp` owns every shared default; no component repeats a
  literal that another component also needs.
* Classes that take more than two limits take one `...Options` value
  (`FarRoutePlannerOptions`, `GraphUpdaterOptions`, `DynamicGraphOptions`,
  `TerrainPlannerOptions`, `FarPlannerSettings`) and keep a compatibility
  constructor only where existing call sites need it.
* `GraphUpdater::Update` is an ordered pipeline of named private steps
  (`ReplacePolygons`, `ReconcileNodes`, `AnnotateSurfaces`,
  `CollectAffectedEdges`, `RefreshAffectedEdges`, `CreateEdges`,
  `AgePendingVotes`), with `EdgeAdmission` owning one chord's polygon, contour,
  terrain and vote policy.
* Every public type and non-obvious member carries a `/** @brief ... */` note;
  identifiers use `kConstant`, `snake_case` files and `PascalCase` types.

## Behaviour

* Contour vertices are generated at convex corners, concave corners, pillars,
  coarse contour samples, frontier cells and mapped-area boundary cells.
* Existing vertices keep their identity across updates by world position; their
  class, contour identity and flags are refreshed every revision.
* An edge becomes usable after `edge_confirmation_votes` consecutive
  geometrically valid observations. `1` reproduces immediate admission; higher
  values suppress flickering depth returns at the cost of a slower graph.
  Pending edges are re-checked on the next map revision.
* Unknown cells are not obstacles for contour classification. Routing through
  them still requires `allow_unknown` and always remains a 2D route model: the
  command gate owns real motion admission.
* When neither the visibility graph nor the grid fallback can reach the goal,
  the planner returns the attempted approach instead of an empty result. It is
  reported as `attempted`, never as `success`.

## Configuration

`autonomy/planning/proto/far_planner.proto`:

```proto
optional uint32 edge_confirmation_votes = 8;   // 1..32, default 1
optional uint32 edge_deletion_votes = 12;      // 1..32, default 1
optional double terrain_corridor_radius = 13;  // default 0.6 m; 0 disables
optional double dynamic_near_distance = 14;    // default 12.0 m
optional double dynamic_wide_distance = 15;    // default 20.0 m
```

The native RGB-D platform forwards an optional YAML key of the same name:

```yaml
far_edge_confirmation_votes: 2   # 0 or absent keeps the planner default
```

The validation harness exposes it as --vista-edge-votes.
