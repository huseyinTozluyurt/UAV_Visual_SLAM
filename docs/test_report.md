# Test report, 23 December 2026

141 test cases were run in a test container with 4 processor cores and no graphics card. Ten problems were found and corrected, and everything passes now. The visual SLAM package was still in development and is not covered.

## Problems found and corrected

| # | Problem | Effect | Correction |
|---|---|---|---|
| 1 | `ros2 bag play` lost most images on the way to camera nodes: 10 of 33 arrived | A SLAM system tested on a recording would have performed badly without a visible reason | New `play_dataset.launch.py`; all images arrive |
| 2 | If PX4 started an emergency landing during the climb, `flight_commander` took control back | The UAV could fight its own safety function | It now lets PX4 land, as it already did in normal flight |
| 3 | Velocity commands could carry the UAV about 0.15 m past the height limits | Less distance to ceiling ducts and floor than configured | It slows down before the limit |
| 4 | "Hold" while climbing or descending went past the stopping point and came back | Small bounce | It stops where it comes to rest |
| 5 | A heading given as an unnormalised or empty quaternion was misread | Wrong heading | Normalised; an empty one is ignored |
| 6 | `preflight.sh` and the installation guide did not mention two packages, for stereo depth and for recordings | Missing packages went unnoticed until later | Added |
| 7 | `uav_control` did not declare that it needs `ament_index_python` | Could fail on a minimal ROS installation | Declared |
| 8 | A wrong world name or route file gave a long, unclear error | Hard to understand | One clear line |
| 9 | `check_milestone_3.py` could fail for no good reason at a camera rate below about 10 Hz | False alarm after lowering `frame_rate` | The limit follows the frame rate |
| 10 | `check_milestone_1.py`, started in the background, ended with an error and left a bridge process running | Leftover process, false alarm | It now ends that process reliably |

## Test cases

| Group | Cases | How to repeat |
|---|---|---|
| Flight logic, against a stand-in for PX4 | 34 | `colcon test` |
| UAV model: mass, inertia, motors, frames, cameras, IMU | 21 | `colcon test` |
| Laboratory: files, textures, layout, free space on the tour | 15 | `colcon test` |
| Depth image node | 6 | `colcon test` |
| Packages, launch files, settings and documentation agree | 29 | `colcon test` |
| Wrong, extreme and interrupted commands in flight | 17 | `check_robustness.py` |
| Milestones 1 to 4 and stereo depth, each counted as one | 5 | the check scripts in the [README](../README.md#test) |
| Launch options, wrong file names, recording and playback, crashed flight node, Ctrl+C in flight, clean shutdown | 14 | by hand |

## Limits of these tests

- The cameras ran at 640x480 but mostly at 5 images per second, because there was no graphics card. Speed on a real graphics card is not tested.
- The full tour with stereo depth passed before the corrections. Afterwards only a short route was repeated, because no correction touches the depth computation.
