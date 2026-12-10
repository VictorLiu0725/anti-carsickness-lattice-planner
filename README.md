# Motion-Sickness-Aware Multi-Lane Lattice Planner Pro (3 Tiers, 0-Toolbox MATLAB)

[![Full 3-Tier Source on Gumroad](https://img.shields.io/badge/Gumroad-Full%203--Tier%20Source%20%2434%20Launch-FF90E8?style=for-the-badge&logo=gumroad&logoColor=black)](https://gumroadalbert.gumroad.com/l/anti-carsickness-lattice)
[![Free ROS 2 Debug Skill](https://img.shields.io/badge/Free%20%240%2B-ROS%202%20Autonomy%20Debug%20Skill-22C55E?style=for-the-badge)](https://gumroadalbert.gumroad.com/l/autonomy-debug)

> **Showcase & Comfort Benchmark Repository:** This public repository hosts the live 3-tier demonstration media, verified 70 km/h A/B motion-sickness benchmark (`K_MS = 0` vs `40`), and English LaTeX technical manual. Full **Pure Base MATLAB OOP (0 Paid Toolboxes) + Bundled Telemetry CSVs + Python Dark-HUD Replay** source code is available on [Gumroad (Launch price: $34)](https://gumroadalbert.gumroad.com/l/anti-carsickness-lattice).

![Anti-Carsickness Multi-Lane Lattice Planner Live Demo](docs/media/lattice_demo.gif)

---

> 🇨🇳 **国内用户便捷获取（B站小店 · 微信/支付宝）**：欢迎前往 **[B站小店](https://b23.tv/ffNI0de)** 获取对应中文版源码包与实机资料。

## Why Centerline-Hugging Lattice Planners Make Passengers Carsick

Standard Frenet / Lattice planners rigidly track lane centerlines through fast curves, subjecting EV passengers to `3.1+ m/s²` lateral centripetal acceleration.

By introducing **5-point dense intra-lane lateral sampling** (`[-1.0, -0.5, 0, +0.5, +1.0] × W_lane/2`) coupled with an ISO 2631-1 inspired **Motion-Sickness Cost** (`K_MS = 40`), our **Tier 3 Pro Planner** holds dead-center on straights and smoothly discovers natural **outside-inside-outside apex cutting** in high-speed bends — using **Pure Base MATLAB (0 paid toolboxes, custom analytical `pp_deriv`)**.

---

## Verified 70 km/h A/B Comfort Benchmark (`K_MS = 0` vs. `K_MS = 40`)

Measured on the identical `1,422.1 m` 3-lane highway circuit with 5 dynamic & static traffic vehicles (`0 collisions` across all 3 tiers):

| Comfort / Dynamics Metric | Standard Lattice (`K_MS = 0`) | Anti-Carsickness Pro (`K_MS = 40`) | Improvement |
|---|---:|---:|---:|
| **Mean Motion Sickness Index (`a_lon² + a_lat²`)** | `3.35 m²/s⁴` | **`1.29 m²/s⁴`** | **`-61.6%`** |
| **Peak Motion Sickness Index** | `10.66 m²/s⁴` | **`7.14 m²/s⁴`** | **`-33.0%`** |
| **RMS Lateral Centripetal Acceleration (`a_lat`)** | `1.67 m/s²` | **`0.99 m/s²`** | **`-41.0%`** |
| **Peak Lateral Acceleration (`\|a_lat\|`)** | `3.09 m/s²` | **`2.46 m/s²`** | **`-20.4%`** |
| **RMS Lateral Jerk (`da_lat/dt`)** | `1.81 m/s³` | **`1.06 m/s³`** | **`-41.5%`** |
| **Integrated MSDV Dose** | `17.41 m/s^1.5` | **`12.36 m/s^1.5`** | **`-29.0%`** |

### 3-Tier Architecture & A/B Comfort Dashboard

![3-Tier Comfort Showcase](docs/media/03_3Tier_Comfort_Showcase_EN.png)

- **Full Technical Manual (ISO 2631 / MSDV, Quintic/Quartic Polynomials & `pp_deriv`):** [docs/Technical_Manual_Anti_Carsickness_Lattice_Planner.md](docs/Technical_Manual_Anti_Carsickness_Lattice_Planner.md)
- **Full 1080p MP4 Demo:** [docs/media/02_Demo_1080p_Lattice_EN.mp4](docs/media/02_Demo_1080p_Lattice_EN.mp4)

---

## Get the Complete 3-Tier MATLAB + Python Replay Package

👉 **[Download 3-Tier Anti-Carsickness Lattice Source ZIP (Launch price: $34)](https://gumroadalbert.gumroad.com/l/anti-carsickness-lattice)**

---

## Related Autonomous Driving & Robotics Tools

| Project | Highlights | Links |
|---|---|---|
| **PNC-Diag MCP (OSS + Pro)** | Offline ROS 2 `.mcap`/`.db3` root-cause diagnosis & CI KPI gates (`uvx pnc-diag-mcp`) | [GitHub OSS](https://github.com/VictorLiu0725/pnc-diag-mcp) · [Pro ($39)](https://gumroadalbert.gumroad.com/l/pnc-diag-pro) |
| **Autonomy Debug (Agent Skill)** | **FREE ($0+ PWYW)** — 73-file evidence-gated ROS 2 debugging workflow for AI coding agents | [Free Download ($0+)](https://gumroadalbert.gumroad.com/l/autonomy-debug) |
| **3D Spatiotemporal DP + AL-iLQR** | 5-State RK4 (`7.71e-10`), `<= 0.5 mm` stop-line accuracy (`-225x` vs CILQR), >200 Hz 3-Lang | [GitHub Showcase](https://github.com/VictorLiu0725/spatiotemporal-dp-al-ilqr-benchmark) · [Source ($39)](https://gumroadalbert.gumroad.com/l/dp-al-ilqr-3lang) |
| **GameCILQR C++17 (6 Scenes)** | Continuous game-theoretic planner, `0.074–0.101 ms/step`, 60/60 Monte-Carlo 0 collisions | [GitHub Showcase](https://github.com/VictorLiu0725/gamecilqr-autonomous-driving) · [Source ($39)](https://gumroadalbert.gumroad.com/l/gamecilqr-cpp17) |
| **AL-SQP NMPC (Drone + Vehicle)** | Zero-solver C++17 + Pure NumPy + 0-Toolbox MATLAB (`0.22–1.00 ms/step`) | [GitHub Showcase](https://github.com/VictorLiu0725/nmpc-al-sqp-quadrotor-vehicle) · [Source ($39)](https://gumroadalbert.gumroad.com/l/nmpc-al-sqp-3lang) |
| **ROS-Free EUDM Behavioral Planner** | EPSILON-style 5-Layer DCP-Tree, `0.47–1.08 ms/step` C++17 + Python + MATLAB, 6 scenes | [GitHub Showcase](https://github.com/VictorLiu0725/eudm-ros-free-behavior-planner) · [Source ($39)](https://gumroadalbert.gumroad.com/l/eudm-behavior-planner-3lang) |
| **Vehicle Dynamics MPC & Tube-MPC** | Zero-OSQP `2.2 us/step` C++17, `-81.5%` wet+crosswind RMS + 12 Progressive MPC Labs | [GitHub Showcase](https://github.com/VictorLiu0725/vehicle-dynamics-tube-mpc-cpp17) · [Source ($39)](https://gumroadalbert.gumroad.com/l/vehicle-tube-mpc-cpp17) |
| **Anti-Carsickness Lattice Pro** | 3-tier 0-toolbox MATLAB multi-lane Lattice, `-61.6%` mean motion sickness at 70 km/h | [GitHub Showcase](https://github.com/VictorLiu0725/anti-carsickness-lattice-planner) · [Source ($34)](https://gumroadalbert.gumroad.com/l/anti-carsickness-lattice) |
| **Apollo EM Planner + Eigen3 FEM** | Standalone SL+ST closed-loop + `0.29 ms` Zero-OSQP Eigen3 FEM smoother (`-89.8%` peak `\|kappa\|`) | [GitHub Showcase](https://github.com/VictorLiu0725/apollo-em-planner-eigen-fem) · [Source ($34)](https://gumroadalbert.gumroad.com/l/apollo-em-planner-fem) |

> 🇨🇳 **国内用户便捷获取（B站小店 · 微信/支付宝）**：欢迎前往 **[B站小店](https://b23.tv/ffNI0de)** 获取对应中文版源码包与实机资料。
