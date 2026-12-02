# F1TENTH Reactive Controller — Follow-the-Gap

**Competition track:** Zandvoort  
**Middleware:** ROS 2 Humble  
**Language:** Python 3  
**Controller:** Follow-the-Gap using LiDAR (/scan) and Ackermann drive commands (/drive)

## Demonstration video

[Watch the F1TENTH controller demonstration on YouTube](https://youtu.be/nywg761yIbc)

The assignment asks the demonstration to show the vehicle on the assigned track, the lap counter, and the lap-time display. Ensure those items are visible in the submitted video.

## Project objective

This project implements a reactive autonomous-driving controller for the F1TENTH simulator. The controller processes LiDAR measurements, identifies a navigable free-space gap, steers toward the selected gap, and adjusts commanded speed according to steering demand.

The competition brief describes two performance challenges:

1. Complete 10 consecutive laps without colliding with track walls.
2. Achieve the fastest lap time.

Performance results should be reported from the actual simulator run and evidence. This README does not claim a lap count, collision-free result, or fastest-lap time unless supported by the demonstration or recorded results.

## Repository contents

| File | Purpose |
|---|---|
| gap_follow_node.py | ROS 2 Follow-the-Gap controller, LiDAR processing, drive publishing, lap counter and lap-time logging |
| README.md | Project overview, algorithm description and run instructions |

## Controller architecture

The node is named follow_the_gap_node and uses these ROS topics:

| Topic | Message type | Direction | Purpose |
|---|---|---|---|
| /scan | sensor_msgs/msg/LaserScan | Subscribe | LiDAR ranges and scan angles |
| /ego_racecar/odom | nav_msgs/msg/Odometry | Subscribe | Vehicle position for lap detection |
| /drive | ackermann_msgs/msg/AckermannDriveStamped | Publish | Steering angle and target speed |

### Follow-the-Gap algorithm

1. **Read LiDAR data.** The node receives the scan from /scan.
2. **Preprocess ranges.** NaN values are replaced with zero, infinite values are capped at the configured detection distance, and a moving-average filter smooths the readings.
3. **Limit the field of view.** The controller considers a forward field of view of ±75 degrees.
4. **Find the nearest obstacle.** The closest valid LiDAR return inside the field of view is identified.
5. **Create a safety bubble.** A configurable number of scan indices around the nearest obstacle are set to zero so the selected path avoids that region.
6. **Find the largest free gap.** Contiguous non-zero ranges are evaluated and the largest available gap is selected.
7. **Choose a target.** The controller selects the index with the greatest range within the chosen gap and converts that index to a steering angle.
8. **Set speed according to steering.** The configured maximum speed is used for small steering angles, a reduced speed for medium steering angles, and the minimum speed for larger steering angles.
9. **Publish the command.** The steering angle is limited to ±0.4189 rad and the resulting speed and steering command are published to /drive.

### Current controller parameters

The following values are defined in gap_follow_node.py:

| Parameter | Value |
|---|---:|
| LiDAR safety-bubble radius | 8 scan indices |
| Moving-average window | 5 samples |
| Maximum LiDAR detection distance | 5.0 m |
| Forward field of view | ±75° |
| Maximum commanded speed | 6.5 m/s |
| Minimum commanded speed | 2.2 m/s |
| Maximum steering magnitude | 0.4189 rad |
| Lap start-zone entry threshold | 1.5 m |
| Lap start-zone re-arm threshold | 2.5 m |

These are controller command settings, not proof that the vehicle achieves those speeds in every part of the track.

## Lap counter and lap timer

The same ROS 2 node subscribes to /ego_racecar/odom and uses the vehicle's x and y position to track distance from the initially recorded start position.

- The start/finish reference is initialized from the first odometry position.
- The node uses a 1.5 m start-zone threshold and a 2.5 m re-arm threshold.
- The lap counter is printed in the ROS 2 log.
- Elapsed time is measured with the ROS clock and printed when a lap is registered.
- The node prints a target-completion message when its lap counter reaches 10.

**Validation note:** Lap detection depends on the simulator's starting pose and on the vehicle leaving and returning to the configured start zone. Check the log against actual vehicle movement before treating the count and times as final competition results.

## Requirements

- Ubuntu with ROS 2 Humble
- Python 3
- NumPy
- F1TENTH Gym ROS simulator and its dependencies
- Simulator running with /scan, /ego_racecar/odom and /drive topics

## Run the controller

Start the F1TENTH simulator and load the assigned Zandvoort track first. In a new terminal:

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=13

# Source the simulator workspace if it is built in this location:
source ~/F1Tenth-Repository/install/setup.bash

# Run from the directory containing gap_follow_node.py:
python3 gap_follow_node.py
```

If your workspace is in a different directory, change the workspace setup path to match your installation.

To check that the simulator topics are available, use another terminal:

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=13
ros2 topic list
```

## Suggested evidence for the submission

The assignment's Part B evidence rubric asks for documentation, a lap counter, a lap timer and video evidence. The following evidence makes those items easy to verify:

- A screenshot or log showing the lap counter progressing.
- A screenshot or log showing individual lap times.
- A video view showing the vehicle on the assigned track and the lap counter/time clearly.
- Recorded results supporting any claim of 10 consecutive collision-free laps and the fastest lap.

## Individual project defence

Be prepared to explain:

- Why Follow-the-Gap is a reactive LiDAR-based method.
- How the field of view and moving-average filter affect scan processing.
- How the nearest-obstacle safety bubble works.
- How the largest free gap and target steering index are selected.
- How steering angle influences commanded speed.
- How odometry is used for lap detection and timing.
- The limitations of threshold-based lap detection and how you validated the results.

## Author

**Student:** Rehman Abdul  
**Course project:** F1TENTH Reactive Controller Competition  
**Track assigned:** Zandvoort
