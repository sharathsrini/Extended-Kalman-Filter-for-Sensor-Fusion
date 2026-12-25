<p align="center"><a href="https://sharathsrini.github.io/radar/"><img src="docs/radar.gif" width="100%" alt="A cyclist circles a parked car. With a blurry radar the amber arc bends away from the filter's straight blue outline, until lidar is switched on"></a></p>

**[Bend the radar](https://sharathsrini.github.io/radar/)**: drag a cyclist around a car. Radar knows distance well and direction badly, so each reading is an arc. An extended Kalman filter swaps the arc for a straight line. The page draws both, and shows how sure the filter is and how wrong.

<p><a href="https://github.com/sharathsrini/Extended-Kalman-Filter-for-Sensor-Fusion/actions/workflows/test.yml"><img src="https://github.com/sharathsrini/Extended-Kalman-Filter-for-Sensor-Fusion/actions/workflows/test.yml/badge.svg" alt="Tests"></a></p>

## Where it breaks

Everything in this section comes from [`examples/limits.py`](examples/limits.py). A test fails if the two disagree. All rides and readings are simulated.

<!-- limits:begin -->
Each row is 200 made-up rides past the car, seeds 0 to 199, 20 seconds each. Numbers are the median, with the 10th to 90th percentile in brackets. The first two seconds are left out.

**The bend.** Radar alone, with a blurrier and blurrier angle:

| Angle error | Typical error, m | Largest error in a ride, m | Truth inside the 95% region |
|---|--:|--:|--:|
| 1.5° | 0.33 (0.26–0.42) | 0.99 (0.73–1.42) | 96% (90%–99%) |
| 5° | 0.87 (0.61–1.27) | 2.55 (1.70–3.92) | 91% (77%–98%) |
| 10° | 1.70 (1.00–2.98) | 4.30 (2.80–7.65) | 73% (52%–94%) |
| 20° | 3.60 (1.97–7.21) | 8.95 (5.05–17.96) | 42% (11%–71%) |

*Why it fails:* a blurry angle spreads the target along an arc, and the filter replaces the arc by a straight line. At 20° it still claims to be 95% sure of its region, and the truth is there 42% of the time. A larger error is honest. Being sure of it is the real failure.

**Ordinary trouble:**

| Case | Typical error, m | Largest error in a ride, m | Truth inside the 95% region |
|---|--:|--:|--:|
| Lidar and radar | 0.08 (0.07–0.08) | 0.20 (0.17–0.24) | 96% (92%–99%) |
| Lidar only | 0.09 (0.08–0.10) | 0.21 (0.19–0.24) | 97% (95%–99%) |
| Radar only | 0.33 (0.26–0.42) | 0.99 (0.73–1.42) | 96% (90%–99%) |
| Passing within 0.5 m, both sensors | 0.07 (0.06–0.08) | 0.18 (0.16–0.21) | 97% (94%–99%) |
| Passing within 0.5 m, radar only | 0.29 (0.23–0.37) | 0.90 (0.70–1.31) | 97% (91%–99%) |
| A 90° turn in half a second | 0.13 (0.11–0.16) | 0.73 (0.54–0.95) | 92% (88%–94%) |

*Why the turn hurts:* the filter expects the cyclist to keep going, and needs several readings to believe otherwise.

**A wrong start.** Told with great confidence that the cyclist rides backwards, the filter strays by more than half a metre in 123 of 200 rides, and the slowest needs 0.5 s to come back. With an honest “speed unknown” it strays in 2.

**The classic bug.** An angle of 179° and one of −179° are 2° apart, not 358°. Without that rule the error passed 1 m in 35 of 200 rides, against 0 with it, and the worst reached 15.2 m. The median ride looks the same (0.08 m against 0.08 m), which is why this bug survives testing.

**What I did not expect.** I thought passing right beside the radar would be the worst case, because its slopes grow without limit there. With radar only, the typical error is 0.29 m for close passes and 0.33 m for ordinary ones. Up close, even a poor angle pins the target down. The filter skips radar within 0.5 m, and switching that guard off left the median at 0.29 m. It stays, because at exactly 0 m the slope divides by zero.
<!-- limits:end -->

## How it works

The filter believes a position and a speed, `[x, y, vx, vy]`, and how unsure it is of each.

1. **Between readings** the cyclist is assumed to keep going, give or take a push of 2 m/s². The belief moves and widens.
2. **Lidar** gives x and y directly. Combining it with the belief is exact.
3. **Radar** gives distance, angle and closing speed. Those are curved functions of the position:

   ```
   r = √(x² + y²)        angle = atan2(y, x)        closing speed = (x·vx + y·vy) / r
   ```

   The filter takes the slope of each at its current guess and pretends the curve is that straight line. With `(ux, uy)` pointing at the cyclist and `across = ux·vy − uy·vx`, the slopes are

   ```
                      x               y            vx    vy
   r                  ux              uy           0     0
   angle            −uy/r            ux/r          0     0
   closing speed  −uy·across/r    ux·across/r      ux    uy
   ```

How far off is the straight line? At distance `r` with an angle error `σ`, the arc bends away from it by about `r·(2.45σ)²/2` at the edge of the 95% region. Double the angle error and the gap is four times as large.

## Use it

The library is three small headers with no dependencies, in [`track/include/track`](track/include/track).

```cpp
#include "track/tracker.hpp"

track::Tracker cyclist;
cyclist.start(12.0, 3.0, 0.1);           // first lidar point, good to 10 cm
cyclist.predict(0.05);                   // 50 ms later
cyclist.radar(12.3, 0.24, -4.8);         // metres, radians, metres per second
double x = cyclist.mean[0][0];
```

```bash
git clone https://github.com/sharathsrini/Extended-Kalman-Filter-for-Sensor-Fusion.git
cd Extended-Kalman-Filter-for-Sensor-Fusion
python examples/limits.py                          # builds with CMake, then runs every case above
pip install -r tests/requirements.txt && python -m pytest tests
node --test tests/page.test.mjs                    # the browser's filter against the C++ one
python -m http.server -d playground                # the page, at http://localhost:8000
```

**How it is tested.** A second filter in Python, written in a different form and with slopes measured by nudging the target, must give the same belief at every reading. When the cyclist moves exactly as the filter assumes, its errors must be as large as it says, on average. The page's JavaScript must match the C++ to a millionth.

**What it leaves out.** One target, no false readings, no missed ones, and sensors in the same spot. Deciding which reading belongs to which cyclist is a harder problem than this.

For a filter that handles bends better, see [Kalman Filter for Sensor Fusion](https://github.com/sharathsrini/Kalman-Filter-for-Sensor-Fusion). For one that needs no bell curve at all, see [Particle Filter](https://github.com/sharathsrini/Particle-Filter).

## Credits

[MIT](LICENSE). Until December 2026 this repo held a course project for Udacity's Self-Driving Car Engineer Nanodegree, built on their MIT-licensed starter code and data, and some path-planning drafts, several of which followed [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) by Atsushi Sakai and contributors (MIT). All of it has been replaced. It is still in the git history under those licences.

---

<sub>By <a href="https://github.com/sharathsrini">Sharath Srinivasan</a> · more work at <a href="https://sharathsrini.github.io">sharathsrini.github.io</a></sub>
