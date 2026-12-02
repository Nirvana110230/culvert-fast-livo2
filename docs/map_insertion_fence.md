# Map insertion fence

The optional fence controls admission to the LiDAR voxel map, visual map and keyframe/cloud writers. The four `map_insertion_fence.*` parameters are fixed at startup.

| Parameter | Default | Meaning |
| --- | ---: | --- |
| `enabled` | `false` | Keep the existing mapping path unless explicitly enabled. |
| `max_speed_m_s` | `0.0` | A finite, positive scene limit must be supplied when enabled. The gate uses the Euclidean norm of the estimated IMU velocity in `camera_init`, including any lever-arm motion during turns. |
| `match_timeout_s` | `0.5` | Latch when an observed sequence of LiDAR updates stays below the plane support minimum for this many measurement-clock seconds. |
| `min_plane_matches` | `1` | Minimum point-to-plane matches required at the final LIO update. An empty scan or empty downsampled scan is zero matches. |

| Status | Admission |
| --- | --- |
| `initialized` | The filter has no admitted LiDAR update yet. The first deskewed scan can build a tentative seed after a finite bounded prediction. Insufficient matching or an unsafe posterior discards this seed. |
| `normal` | The most recent LIO update met the support minimum and the state passed the numerical and speed checks. Each VIO update must also pass its own check before it can write. |
| `degenerate` | The current LIO update lacks support. Current map writes are suspended. A new valid supported LIO update can end this transient state before the timeout. |
| `untrusted` | Insufficient support timed out or the measurement clock failed validation. Map writes are latched off. |
| `diverged` | A non-finite state or a speed above the configurable bound was detected. Map writes are latched off. |

On an accepted LIO update, voxel insertion, map sliding, keyframe geometry and PCD accumulation retain their normal paths. A rejected VIO update restores the lookup-time reference and LRU metadata, skips visual point/patch insertion and skips pairing imagery with a pending keyframe. Already admitted LiDAR geometry remains eligible for output even if its following same-stamp camera update is rejected. The fence also suppresses navigation-source messages and regular mapping odometry on rejected updates. The IMU-rate publisher uses only the normal admission state; the fence does not send a stop command or define a downstream motion contract.

`Log/map_insertion_fence.csv` carries measurement time, stage, health, reason, admission flag, match count, state finiteness, speed, position/velocity and the first latch time. `prediction` CSV rows report state and health, with the write flag false because writes happen only after an update. After a finite latch the mapper can continue inertial-only diagnostics. `LIO_fenced`, `VIO_fenced` and `*_fenced_prediction` in native state logs remain outside the backend's accepted `LIO` pose stream. A non-finite main state stops estimation after recording the failure so subsequent updates cannot consume it. Old accepted map points remain available for archive output.

Both terminal states are latched for the life of the process. A new map session requires external operator approval and an independently validated initialization or relocalization. Restarting into a new session clears this process state; it does not prove localization recovery or certify existing point placement.

The speed and support gates do not establish observability. Slow, finite drift and wrong-but-supported matches can pass. The support timeout is checked on LiDAR processing events; complete sensor silence requires an independent input watchdog. Finiteness is not a proof of covariance consistency, valid rotation geometry, or point index range for arbitrary finite inputs. The fence intercepts insertion before persistent LiDAR/visual work on a failed frame, without rolling back preceding trusted updates or fixing the estimator.

## Verification

The lightweight C++ regression uses the same fence class as the mapper. Its controlled cases cover disabled behavior, invalid configuration and timestamps, initial state, transient support loss and recovery, match timeout, non-finite states, excessive speed and terminal latching.

```bash
g++ -std=c++17 -O0 -Wall -Wextra -Werror -I src/fast_livo/include \
  tests/map_insertion_fence_regression.cpp -o /tmp/map-fence-test
/tmp/map-fence-test
python3 tests/replay_map_insertion_fence.py /tmp/map-fence-test /tmp/map-fence-results.json \
  historical=/path/to/original/frontend short=/path/to/short/frontend --speed 0.8 --match-timeout 0.5
```

The script applies the production policy to recorded LIO/VIO posteriors and counts which recorded frames the policy would reject. It leaves original logs unchanged. A posterior-only pass does not reproduce prediction behavior, feedback from earlier map admission changes, or the complete running mapper. The test value 0.8 m/s is a loose screening limit for the short simulated route, whose commanded straight speeds are at most 0.34 m/s. Select a physical limit for other scenes before enabling the feature.
