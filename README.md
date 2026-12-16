<p align="center"><img src="assets/banner.svg" width="100%" alt="Extended Kalman Filter: Tracking a moving object by fusing lidar and radar"></p>

A pedestrian or bicycle moves around a car. Lidar gives its position in metres; radar gives range, bearing and how fast it is closing in, all in polar coordinates. This filter fuses both into one estimate of position and velocity, in C++.

The catch is that radar is **nonlinear**: converting range and bearing into x and y bends the bell curve. The extended filter handles that by linearising the radar model around the current estimate with a Jacobian at every step.

### How it works

```mermaid
flowchart LR
    L["Lidar<br/>(px, py)"] --> F{"FusionEKF<br/>first reading?"}
    Rd["Radar<br/>(ρ, φ, ρ̇)"] --> F
    F -- yes --> I["Initialise state<br/>from that reading"]
    F -- no --> P["Predict with dt<br/>constant velocity"]
    P --> T{"Sensor type"}
    T -- lidar --> KL["Linear update<br/>H, R_laser"]
    T -- radar --> KR["EKF update<br/>Jacobian Hj, R_radar<br/>angle wrapped to ±π"]
    KL --> O(["px, py, vx, vy"])
    KR --> O
```

### Results

<table>
<tr><td width="80%" align="center"><img src="EKF.png" width="100%" alt="Estimated path (green) against ground truth, dataset 1"><br><sub>Estimated path (green) against ground truth, dataset 1</sub></td></tr>
</table>

| State | RMSE, dataset 1 | RMSE, dataset 2 | Target |
|:--:|:--:|:--:|:--:|
| px | **0.0974** | 0.0726 | 0.11 |
| py | **0.0855** | 0.0967 | 0.11 |
| vx | **0.4517** | 0.4579 | 0.52 |
| vy | **0.4404** | 0.4966 | 0.52 |

### Run it

```bash
git clone https://github.com/sharathsrini/Extended-Kalman-Filter-for-Sensor-Fusion.git
cd Extended-Kalman-Filter-for-Sensor-Fusion
./install-ubuntu.sh          # or install-mac.sh: uWebSockets
mkdir -p build && cd build && cmake .. && make
./ExtendedKF                 # then start the term 2 simulator
```

Input and output formats are described in [`Docs/`](Docs); sample measurements are in [`data/`](data).

### Files

| File | What it does |
|---|---|
| [`FusionEKF.cpp`](FusionEKF.cpp) | Initialises on the first reading, sets Q from elapsed time, routes lidar and radar updates |
| [`kalman_filter.cpp`](kalman_filter.cpp) | `Predict`, `Update` (lidar) and `UpdateEKF` (radar) |
| [`Kalman Intution.md`](Kalman%20Intution.md) | My notes on the intuition behind the filter |
| [`main.cpp`](main.cpp) | Talks to the simulator and prints RMSE |

Built during the Udacity Self-Driving Car Engineer Nanodegree; the simulator and project scaffolding are Udacity's, the filter is mine. The notebooks and `HYB_A_STAR` files in the root are early path-planning experiments from the same time.

---

<sub>By <a href="https://github.com/sharathsrini">Sharath Srinivasan</a> · more work at <a href="https://sharathsrini.github.io">sharathsrini.github.io</a></sub>
