# F1TENTH Zandvoort — Follow-the-Gap Controller

**Assigned track:** Zandvoort  
**Middleware:** ROS 2 Humble  
**Language:** Python 3  
**Simulator:** F1TENTH Gym ROS

## Demonstration video

[Watch the F1TENTH demonstration on YouTube](https://youtu.be/nywg761yIbc)

The submitted video should clearly show the car driving on the Zandvoort track, the lap counter, and lap-time evidence.

## Project objective

This project uses a LiDAR-based Follow-the-Gap controller to drive the F1TENTH vehicle around the Zandvoort circuit. The controller reads LaserScan data, finds a navigable free-space region, selects a target direction, smooths steering commands, and changes commanded speed according to steering demand.

The assignment performance goals are 10 collision-free laps and a fast lap time. These goals must be demonstrated by actual simulator output and evidence; the existence of a lap recorder or a configured target of 10 laps is not proof that the run was completed successfully.

## Project files

The local working workspace contains the following relevant files:

| Local path | Purpose |
|---|---|
| `src/f1tenth_gym_ros/maps/Zandvoort_map.yaml` | Original Zandvoort map metadata |
| `src/f1tenth_gym_ros/maps/Zandvoort_map.png` | Original Zandvoort map image |
| `submission/gap_node.py` | Current SafeGap LiDAR controller |
| `submission/lap_recorder.py` | Separate lap counter, lap timer, collision monitor and report writer |
| `assignment_results/lap_times.csv` | Recorded lap data, if produced by a run |
| `assignment_results/final_report.txt` | Summary report, if produced by a run |

The repository's original top-level `gap_follow_node.py` is an earlier controller version. The current working controller described below is `submission/gap_node.py`.

## Current controller: SafeGap

The current local controller defines a ROS 2 node named `safe_gap_controller`.

| Topic | Message type | Direction | Purpose |
|---|---|---|---|
| `/scan` | `sensor_msgs/msg/LaserScan` | Subscribe | LiDAR scan |
| `/drive` | `ackermann_msgs/msg/AckermannDriveStamped` | Publish | Steering and speed command |

### Algorithm

1. Convert incoming LiDAR ranges to a NumPy array.
2. Replace NaN values with zero, positive infinity with 8.0 m, and clip ranges to 0.05–8.0 m.
3. Ignore the outer 80 scan samples at each side.
4. Find the nearest scan return and clear a safety bubble around it. Bubble size is calculated from a 0.4 m clearance distance and the scan angular resolution, bounded between 5 and 30 indices.
5. Mark ranges greater than 1.5 m as free.
6. Find the longest contiguous free-space segment.
7. Select the maximum-range point in that segment as the target. If no sufficiently large gap is found, aim forward.
8. Convert the target scan angle to steering, apply a gain of 0.6, clip it to ±0.35 rad, and smooth it using 80% of the previous steering and 20% of the new steering.
9. Command 2.0, 3.0, or 4.0 m/s depending on steering magnitude.

### Current controller settings

| Setting | Value |
|---|---:|
| LiDAR range clipping | 0.05–8.0 m |
| Ignored scan samples | 80 at each edge |
| Safety-bubble clearance basis | 0.4 m |
| Safety-bubble index limits | 5–30 |
| Free-space threshold | 1.5 m |
| Steering gain | 0.6 |
| Steering limit | ±0.35 rad |
| Steering smoothing | 0.8 previous + 0.2 new |
| Speed commands | 2.0 / 3.0 / 4.0 m/s |

These are commanded speeds, not measured vehicle speeds. The car's actual speed and stability must be checked in the simulator.

## Lap counter and timer

The separate local file `submission/lap_recorder.py` defines a node named `lap_recorder`. It subscribes to:

- `/ego_racecar/odom` for position, heading and measured speed.
- `/drive` to track the maximum commanded speed.
- `/ego_collision` to detect a collision.

It publishes zero-speed commands to `/drive` and a stop signal on `/lap_run_stop` when the run ends. The recorder is configured for 10 laps and a 300-second time limit. It writes:

- `assignment_results/lap_times.csv`
- `assignment_results/final_report.txt`

Lap detection uses a start-position corridor, heading alignment, and a minimum accumulated lap distance. Validate the counter against the vehicle's actual path and the simulator collision monitor before reporting the result.

## Run on Zandvoort

Start the simulator with the Zandvoort map selected. In separate terminals, source the ROS environment and use the same domain ID in each terminal:

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=13
source ~/F1Tenth-Repository/install/setup.bash
```

Run the controller:

```bash
cd ~/F1Tenth-Repository
python3 submission/gap_node.py
```

Run the lap recorder in another terminal:

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=13
cd ~/F1Tenth-Repository
python3 submission/lap_recorder.py
```

Check that the simulator topics are active before starting a run:

```bash
ros2 topic list
ros2 topic echo /ego_collision
```

## Submission evidence checklist

- GitHub documentation identifying Zandvoort and explaining the controller.
- Controller source code and lap-recorder source code.
- Lap counter output showing the count progressing.
- Lap-time CSV and final report from the actual run.
- Video evidence showing the vehicle on Zandvoort and the lap counter/time.
- Evidence that the collision monitor remained active for any collision-free claim.

No 10-lap completion, collision-free result, or fastest-lap time is claimed here until supported by run evidence.

## Individual project defence

Be prepared to explain LiDAR preprocessing, the nearest-obstacle safety bubble, free-gap selection, steering smoothing, speed selection, odometry-based lap detection, collision monitoring, and limitations of the lap-start corridor method.

## Author

**Student:** Rehman Abdul  
**Project:** F1TENTH Follow-the-Gap  
**Assigned track:** Zandvoort
