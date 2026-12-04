# Room segmentation map-structure service (pure C++)

Occupancy-grid wall and room extraction for autonomy perception without ROS:

* pure C++17, no Python and no ROS/ROS2 runtime;
* AutoLink **service** with automsgs messages;
* request `automsgs.msgs.map_msgs.OccupancyGrid`;
* response `automsgs.msgs.map_msgs.GridMap`.

## Message contract

The response contains two float layers over the request grid:

| Layer | Values | Meaning |
|---|---|---|
| `clean_occupancy` | `-1`, `0`, `100` | unknown, free, structural wall |
| `room_id` | `0..N` | `0` = no room, `1..N` = room index |

`info.resolution`, `info.length_x/y` and `info.pose` copy the request map
geometry. Room areas/contours can be reconstructed from the `room_id` layer
(`area = pixels * resolution^2`). No custom protobuf messages are introduced.

## Build

```bash
docker exec -it SpaceHero bash
cd /workspace/autonomy
colcon build --packages-up-to autonomy
```

Targets:

* `perception_room_segmentation` — algorithm library;
* `autonomy.perception_room_segmentation` — AutoLink service binary;
* `perception_room_segmentation_client` — demo/test client (PGM map in, PGM/PPM out);
* `autonomy.perception.room_segmentation_test` — algorithm + AutoLink round-trip test
  (only generated when `BUILD_TESTING` is enabled).

## Run the service

```bash
source /workspace/autonomy/install/setup.bash
autonomy.perception_room_segmentation --service /perception/room_segmentation/process_map
```

Optional tuning flags:

```text
--wall-length-m 0.25
--min-wall-area-m2 0.02
--min-room-area-m2 2.0
--merge-width-m 0.75
--seed-spacing-m 2.5
--min-seed-distance-m 0.35
--max-directions 2
```

## Call it with the demo client

```bash
source /workspace/autonomy/install/setup.bash
autonomy.perception_room_segmentation &
perception_room_segmentation_client \
  --map autonomy/perception/room_segmentation/maps/simona-house.yaml \
  --service /perception/room_segmentation/process_map \
  --out-dir /tmp/room_segmentation
```

Outputs:

```text
/tmp/room_segmentation/clean_map.pgm   # structural walls only
/tmp/room_segmentation/rooms.pgm       # room-id raster
/tmp/room_segmentation/overlay.ppm     # original + removed clutter + room colours
```

`overlay.ppm` can be viewed with any PPM reader or converted to PNG. The client
is a validation helper; production consumers should call the AutoLink service
directly with `OccupancyGrid` and read the two `GridMap` layers.

## Algorithm

1. classify automsgs cells (`-1`, `0..19`, `>=65`);
2. projection-Hough dominant wall directions (0.5° bins, circular smoothing);
3. oriented matched-line filter and small-component removal (clean map);
4. Chebyshev distance transform and non-maximum-suppressed room seeds;
5. priority-flood watershed growth, then merge regions across openings wider
   than `--merge-width-m`;
6. trace/simplify contours, sort rooms by area and write the two layers.

## Notes

* Room segmentation uses distance-transform watershed seeds; openings wider
  than `--merge-width-m` are merged into one room.
* The service processes one map per request; it does not subscribe to topics.
* No Python, ROS, OpenCV, SciPy or custom message definitions are required.
