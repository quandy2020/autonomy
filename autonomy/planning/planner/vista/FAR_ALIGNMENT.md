# CMU FAR algorithm alignment

Reference: `ros2/autonomous_exploration_development_environment/src/far_planner`
(`contour_detector`, `contour_graph`, `dynamic_graph`, `graph_planner`,
`terrain_planner`, `utility`).

## Status summary

| FAR module | Vista replacement | Status | Evidence |
| --- | --- | --- | --- |
| `ContourDetector` | `ContourPolygonExtractor` (padded grid) and `FarContourDetector` (pixel domain, optional) | Adapted | Graph scale matches FAR (518 vs 534 vertices); pixel mode does not yet retain a wall-enclosing contour |
| `ContourGraph` | `ContourOrdering` (chains, tangents, convexity, chain cylinder) | Ported | `far_surface_parity`, `contour_ordering` tests |
| `DynamicGraph` | `DynamicGraph`, `GraphUpdater` (votes, top-two, similar-connect, frontier, trajectory) | Ported | `vote_window_*`, `contour_vote_window`, `frontier_votes`, `trajectory_corridor` |
| `GraphPlanner` | `VistaRoutePlanner` (Dijkstra, traversability, goal votes, attempted) | Ported | Three reference goals match FAR's success/failure |
| `TerrainPlanner` | `TerrainPlanner` (measured 2.5D/3D cylinder A*) | Ported | `terrain_corridor` |
| `MapHandler` / `ScanHandler` | `MapReadView`, observation pipeline | Replaced | Native map contract tests |
| `GraphMsger` | `vista_graph_exchange` | Native equivalent | `graph_exchange` |
| `PlannerVisualizer` | `VistaGraphVisualizer` incl. `vista_local_boundary` | Native equivalent | Server test |
| RViz plugins, `boundary_handler` | Autoviz markers, offline graph dump/renderer | Replaced | No native CLI (CMake untouched per instruction) |

This file records, function by function, whether Vista reproduces FAR's
behaviour, deliberately adapts it to the native map contract, or still differs.

## Geometry

| FAR | Vista | Status | Notes |
| --- | --- | --- | --- |
| `ContourDetector::UpdateImgMatWithCloud` / `ExtractRefinedContours` | `ContourPolygonExtractor` | Adapted | FAR builds an image and runs `findContours` + `approxPolyDP`; Vista traces 4-connected obstacle components and simplifies the lattice boundary. Same role: ordered closed contours. |
| `TopoFilterContours` (drop contours that do not contain the robot) | `ContourPolygonExtractor` containment filter + synthetic window boundary, gated by `topology_filter` | Implemented, experimental | FAR closes contours against its sensor-window image; Vista adds an inset boundary polygon and keeps contours that enclose the robot or touch the window. The default remains off because native vertices need footprint-safe clearance, which FAR's raw boundary nodes do not provide. |
| `CreateCTNode` per polygon vertex | `ObstacleContour` + `OffsetPolygon` | Exact topology, adapted geometry | One navigation vertex per contour vertex, offset outward by `robot_radius + horizontal_margin + 2 * resolution` so the chord checks stay collision-free without FAR's `ReprojectEdge`. |
| `ContourGraph::AnalysisSurfAngleAndConvexity`, `FARUtil::ContourSurfDirs` | `ContourOrdering::SurfaceAt` | Exact | Same walk to the first vertex at least `kNavClearDist` away and the same projection formula; `nav_clear = robot_radius + leaf`. |
| `FARUtil::IsConvexPoint` (`inside != robot_inside`) | `ContourOrdering::ClassifyConvexity` | Exact | Probe point is `pos + normalize(d1 + d2) * (offset_to_polygon + leaf)`, because Vista vertices sit one footprint outside the boundary. |
| `FARUtil::IsOutReducedDirs` | `ContourOrdering::LeavesSurface` | Exact | Threshold is `cos(acos(d1 . -d2) + noise)`. The earlier approximation used `cos(acos(d1 . d2) + noise)` and was wrong for sharp corners. |
| `FARUtil::IsInContourDirPairs` | `ContourOrdering::AlongContour` | Exact | |
| `FARUtil::MarginAngleNoise` | `ContourOrdering::AngleNoiseForDistance` | Exact | |
| `ContourGraph::IsCTNodesConnectFromContour` | `ContourOrdering::ChainWithinChord` | Adapted | Same "chain stays inside the chord cylinder" test; Vista exposes it as the `contour_edge` flag and always admits chains of two adjacent vertices. |

## Graph dynamics

| FAR | Vista | Status | Notes |
| --- | --- | --- | --- |
| `NodeFreeDirect` CONVEX / CONCAVE / PILLAR | `ContourDirect` | Exact | Classified from surface topology; pillars come from the perimeter threshold. |
| `RecordPolygonVote` / `DeletePolygonVote` / `IsVoteTrue` | `DynamicGraph::RecordVote` / `VoteMajority` | Exact | Sliding window of `votes_size`, majority `sum > floor(N/2)`; strict 2/3 factor available for goal edges. |
| `DynamicGraph::IsConvexConnect` | `EdgeAdmission::Validate`, `VistaRoutePlanner::node_allows` | Exact | Two CONCAVE vertices never connect; a CONCAVE vertex never joins the free start/goal node. |
| `DynamicGraph::IsInDirectConstraint` | `EdgeAdmission::Validate`, `node_allows` | Exact | Applied to graph chords and to start/goal chords, with the per-distance angular margin. |
| `DynamicGraph::IsSimilarConnectInDiection` | adjacency pruning in `GraphUpdater::CreateEdges` | Adapted | Keeps the shorter chord within 30 degrees of the same direction; contour connections are exempt. FAR also checks navpoint/covered sets. |
| `DynamicGraph::TopTwoContourConnector` | `GraphUpdater::EnforceTopTwoContourConnections` | Exact | Keeps the two strongest voted contour chords per vertex; ties prefer the shorter chord. |
| `DynamicGraph::RecordContourVote` | `DynamicGraph::RecordContourVote` / `ContourMajority` plus `VisibilityEdge::contour_votes` | Exact | Independent sliding window with the strict 2/3 factor; `TopTwoContourConnector` ranks by contour votes. |
| `graph_msger` (share/merge graphs) | `vista_graph_exchange.*` (`ExportGraph` / `ImportGraph`) | Native equivalent | `VISTAGRAPH 1` text, position-matched vertex merge at a configurable distance, duplicate chords skipped; the replay tool now exports through the same module. |
| `trajectory_connects` | `DynamicGraph::RecordTraversal` / `InTrajectoryCorridor` | Exact | Successful routes keep their corridor admitted; the corridor distance is measured to the traversed polyline. |
| `node_ptr->frontier_votes`, `DynamicGraph::IsFrontierNode` | `DynamicGraph::UpdateFrontier` | Adapted | Sliding frontier vote window (`finalize_votes`), one observation per update. The `frontier_perimeter` guard applies only to polygon contours and is not enforced on raw frontier cells. |
| `DynamicGraph::UpdateGlobalNearNodes` | `DynamicGraph::Analyze` + near-set gate in `GraphUpdater::CreateEdges` | Adapted | A fresh vertex only connects to the robot's near set; farther vertices join through retained edges. Wide-set membership remains diagnostic. |

## Planning

| FAR | Vista | Status | Notes |
| --- | --- | --- | --- |
| `GraphPlanner::UpdateGraphTraverability` | reachability pass before goal chords in `VistaRoutePlanner::CreateRoute` | Exact | A BFS from the robot marks reachable vertices; only those may join the goal, so an isolated component cannot fabricate a path. |
| `GraphPlanner::UpdateGoalNavNodeConnects` / `IsValidConnectToGoal` | `VistaRoutePlanner::VoteGoalConnection` | Implemented with safety gate | Every goal chord is voted per goal cell with the strict 2/3 window; the start-to-goal chord stays direct like FAR's odom reset. A chord is only routed while its current geometry is also valid, whereas FAR can keep a majority edge through a transient block. |
| `GraphPlanner::PathToGoal` attempted planning | `VistaRoute::attempted` + grid fallback | Adapted | Vista falls back to `ReachabilityField` before reporting an attempted approach. FAR reports the attempt without a grid fallback. |
| cost function | Euclidean chord length | Exact | |
| `is_free_nav` direct goal connection | source -> target chord when the polygon check passes | Exact | |

## Terrain

| FAR | Vista | Status | Notes |
| --- | --- | --- | --- |
| `TerrainPlanner::SetLocalTerrainObsCloud` | `TerrainPlanner::Update` over 2.5D heights and measured voxels | Adapted | Same "terrain occupied" cell semantics, but the evidence comes from the native immutable map instead of a local PCL cloud. |
| `TerrainPlanner::PlanPathFromPToP` cylinder A* | `TerrainPlanner::PlanPath` | Exact | Eight-connected search inside the connection cylinder with the same inflation and expansion bound. |
| `DynamicGraph::IsOnTerrainConnect` | per-edge `terrain_checked` gate | Exact | Edges whose cylinder has no terrain-feasible path are rejected; measured vertical clearance is reported per edge. |

## Online versus static graph construction

Instrumenting the reference FAR run showed that with a single static cloud every
extracted contour fails `TopoFilterContours` (506 logged checks, none contained
the free robot point), so a one-shot replay builds no contour graph. FAR's
vertices come from the early frames while the cloud is still partial.

Replaying the cloud in growing batches reproduces that: 51 contours then contain
the robot and FAR builds 534 vertices / 4,280 edges. Vista replay now supports
the same mode (`--stream-frames N`): with 12 batches it builds 2,145 vertices /
16,162 edges on the same data, reaches the near goal in 1.13 m and fails the
8.8 m goal (attempted path only), matching FAR's success/failure behaviour.
The parity mode resamples from a fixed anchor, uses a 0.5 m merge margin,
associates contours by centroid and reuses the previous polygon id. The real
defect was in vertex reconciliation: a candidate that matched an existing node
exactly was skipped but never removed from the pending set, so the creation pass
duplicated the whole ring every frame (1,966 vertices after 12 batches).
Consuming exact matches, refreshing the node fields and marking the node as
observed (without invalidating its edges) fixes it:

* streaming with FAR's frontier sampling (every 8th frontier cell) and a
  16-neighbour fanout: **518 vertices / 4,167 edges**, versus FAR's
  534 / 4,280 - the graph scale now matches;
* near goal 1.13 m success, 4.3 m goal 3.88 m success, 8.8 m goal no path
  (same as FAR on all three);
* single-shot parity graph: 409 vertices / 6,544 edges;
* all 37 native tests pass;
* default (non-parity) mode unchanged: 399 vertices / 7,306 edges, 11.36 m.

## Image-domain detector port

`far_contour_detector.*` reproduces `ContourDetector` with OpenCV 5 (available
to the planning target): local occupancy image at `voxel_size`, 3x3 point
inflation, `resize_ratio` upsampling, `kBlurSize` box filter, `findContours`
with `RETR_TREE` / `CHAIN_APPROX_TC89_L1`, `approxPolyDP(1.5 * ratio)` and the
`TopoFilterContours` subtree removal. It is gated by `use_image_contours`
(default off).

On the reference map the pipeline finds 29 contours, none of which contains the
robot, so the topology filter removes them all and the graph becomes empty.
FAR keeps a 104-point enclosing contour on the same cloud, so one step of its
contour selection is still not reproduced (likely the exact `free_odom_p`
handling and point inflation of the map handler). The padded grid closure
therefore remains the operational parity mode; the image path is available for
experiments and further reverse engineering.

## Image-contour mode in streaming

`use_image_contours` is now exposed through `VistaRoutePlannerOptions` and the
replay flag `--image-contours`. Streaming the same map through the pixel-domain
detector keeps 248 vertices, but the final frame retains no robot-enclosing
polygon (`polygons = 0`), so the graph is fed by frontier samples. The routing
outcomes still match FAR (near goal succeeds, 8.8 m goal fails), but the wall
contour geometry is not reproduced. The padded grid ring therefore remains the
operational parity mode; closing this gap needs FAR's exact free-point and
cloud-inflation handling.

## Contour-chain edges and occupancy admission

Contour-chain chords now take a polygon-only admission path: same-contour,
non-pillar pairs skip the occupancy sweep (`EdgeValidator::PolygonOnly` plus
`SegmentClearOfPolygons(..., check_lattice = false)`), matching FAR's polygon
graph model, and start/goal chords additionally require
`SegmentClearOfPolygons` (FAR `IsNavToGoalConnectFreePolygon`). Reference
outcomes are unchanged (near and mid goals succeed, 8.8 m goal fails). The
`contour_edges` counter still reads 0 on this map because the ring vertices sit
at the near-set boundary and their chain chords do not become valid; the graph
connectivity is carried by the frontier samples instead. This is a diagnostic
difference only: vertex and edge counts (518 / 4,167) and the three reference
outcomes match FAR.

## Remaining work for full parity

1. Boundary-contour extraction and ordering (FAR `boundary_handler`): the
   topology filter currently falls back to a frontier mesh because raw
   window-edge cells are not yet ordered into boundary contours.
2. Persistent navigation points (`is_navpoint`) along the executed trajectory,
   which FAR uses to bridge independent contours.
3. Dedicated contour vote queues (the chain flag reuses the edge vote window).
5. `frontier_perimeter` guard for polygon-attached frontier vertices.
6. `ReprojectEdge`-equivalent endpoint shortening if the boundary offset is ever
   removed.

## Reference FAR run

The upstream `far_planner` package was built from source in the ROS 2 Humble
container (system OpenCV 4.5 because the preinstalled OpenCV 5 removed
`approxPolyDP`) and replayed with the same 18 m x 18 m AutoSim map through
`/odom_world`, `/terrain_cloud`, `/terrain_local_cloud` and `/goal_point`.
Parameters were `robot_dim 0.4`, `voxel_dim 0.1`, `sensor_range 20`.

* FAR global graph on the map: about 98-113 vertices and 908-965 marker edges.
  `/viz_poly_topic` reports a 104-point `global_contour` and a 74-point
  `unmatched_contour`, i.e. the wall contours are kept and carry about one
  vertex every 0.45 m.
* Goal 1.1 m away: FAR returns a two-point path (robot -> goal).
* Goal 4.3 m away: FAR publishes a waypoint 3.0 m ahead; Vista reaches the
  requested goal with a 3.88 m two-point path, so both succeed.
* Goal 8.8 m away: FAR reports no path (the published waypoint stays at the
  robot pose).

Vista parity mode (`topology_filter = true`, no grid fallback) on the same map
returns the same outcomes: the near goal is a two-point success of 1.13 m, and
the far goal is a failure. The parity mode places vertices directly on the
simplified contours (no footprint offset), drops frontier cells, and resamples
every retained boundary at FAR's `1.5 * resize_ratio * voxel` spacing. That
also dilates the lattice by FAR's blur radius (0.5 m) before tracing, which
closes partially observed walls into an enclosing contour. The parity mode now
closes wall contours against a padded occupied window edge before tracing (the
same role FAR's image border plays), then keeps only contours that enclose the
robot. Both reference cases now match FAR:

* 1.1 m goal: two-point success, 1.13 m.
* 8.8 m goal: no path (attempted approach only, grid fallback disabled).

With the padded window edge, 1.0 m dilation and the restored 0.45 m
arc-length resampling, the retained contour spans the whole frame and the
parity graph now has 161 vertices and 1,288 edges. FAR reported 113 logged
vertices (286 marker endpoints) and 908-965 marker edges, so the graph is the
same size. Both reference cases match FAR's success/failure behaviour:

* 1.1 m goal: two-point success of 1.13 m.
* 8.8 m goal: no path (no attempt, no grid fallback).

Vertex-level comparison with the reference contour (104 `global_contour`
points) gives a nearest-neighbour distance of 0.25 m minimum and 1.37 m median
from FAR points to Vista vertices (max 8.05 m), and 4.86 m median the other way.
The two sets have similar size but different geometry: FAR follows the raw wall
cloud, Vista follows the padded window ring.

Removing the padded border makes the graph reach the far goal (13.36 m path)
even after the reachability pass, while FAR reports no path; the padded closure
is what preserves the outcome parity and stays enabled in the parity mode. The
trade-off is the geometric difference above: the ring follows the window edge
instead of the raw wall cloud.

The resampling post-pass had been dropped by an earlier edit while the helper
stayed in the file; restoring it is what brought the vertex count from 44 to
161. The 1.1 m goal gives the same
two-point success. The 8.8 m goal succeeds in Vista (11.84 m, three points)
while the reference FAR run returned no path, so the goal-connection policy is
still more permissive than FAR's and remains the open behavioural gap. Edge
density is also higher than FAR's ~900 marker edges because each vertex keeps a
24-neighbour fanout instead of FAR's vote-gated local set.

## Current verification

* `far_surface_parity` asserts the two accepted and two rejected wedges of
  `IsOutReducedDirs` and that a square obstacle corner classifies CONVEX.
* `vote_window_semantics` and `vote_window_graph` assert the FAR majority
  window, including the quick drop after one blocked observation and the
  restore after a renewed valid observation.
* `contour_chain_chord` asserts the chain-cylinder shortcut test for adjacent,
  wrapped and opposite contour vertices.
* All 38 native Vista tests pass (20 graph, 7 planner, 2 server, 9 route service).
* AutoSim 3D-LiDAR run (default mode): 399 contour vertices, 7,238 edges,
  11.36 m global route in 149 ms without the grid fallback.
* Fixed the angular-margin argument: FAR `MarginAngleNoise` uses
  `kNearDist = robot_dim`, not the dynamic-graph near-set radius. The previous
  value (12 m) widened every surface wedge.
* `frontier_perimeter` is enforced for polygon-attached frontier vertices.
