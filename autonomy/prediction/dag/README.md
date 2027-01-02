# prediction/dag

Autolink DAG configuration for `autonomy::prediction::PredictionComponent`.

## Topology

| Direction | Channel | Message Type | Notes |
| --- | --- | --- | --- |
| Reader (DAG) | `/agents` | `automsgs.msgs.nav_msgs.Agents` | Synchronized dynamic agent observations in `planning_frame` |
| Reader (internal) | `/odom` | `automsgs.msgs.nav_msgs.Odometry` | Ego robot pose for intent evaluation (configurable via `odom_topic`) |
| Writer | `/prediction/agents` | `automsgs.msgs.nav_msgs.Agents` | Flattened multi-modal agent velocity hypotheses (configurable via `predicted_agents_topic`) |
| Writer | `/prediction/markers` | `automsgs.msgs.visualization_msgs.MarkerArray` | Probability-weighted predicted ray visualization for autoviz (configurable via `markers_topic`) |

## Usage

### Via `autolink_launch`

```bash
export PATH=$PWD/build/bin:$PATH
export AUTOLINK_LAUNCH_PATH=$PWD/autonomy/prediction/launch
autolink_launch prediction.launch
# or: autolink launch start prediction.launch
```

### Direct `mainboard`

```bash
mainboard -d autonomy/prediction/dag/prediction.dag
```
