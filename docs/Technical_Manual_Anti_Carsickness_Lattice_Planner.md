# Technical Manual: Motion-Sickness-Aware Multi-Lane Lattice Trajectory Planning

> Companion theoretical & engineering manual for `Anti_Carsickness_Lattice_Planner_EN` (3-Tier Base MATLAB OOP + Python Dark-HUD Replay). Covers Frenet spatiotemporal lattice sampling, the 5-behavior terminal state machine, geometric apex-cutting centripetal load reduction, ISO 2631-1 inspired motion-sickness cost formulation, and vectorized Base MATLAB acceleration.

---

## 1. Progressive 3-Tier Architecture Overview

| Tier | Directory | Scenario & Algorithmic Upgrade |
|---|---|---|
| **Tier 1** | `01_SingleLane_Oval_Lattice` | Closed single-lane oval track + 4 static obstacles; establishes Frenet cubic-spline reference line, quartic longitudinal + quintic lateral polynomial lattice sampling, and OBB collision baseline |
| **Tier 2** | `02_MultiLane_Dynamic_Lattice` | 3-lane dynamic traffic closed circuit introducing the **5-behavior state machine** (`CRUISE`, `FOLLOW`, `CHANGE_LEFT` / `CHANGE_RIGHT`, static avoidance, and smooth terminal `STOP`) with vectorized spatiotemporal footprint checks |
| **Tier 3** | `03_MultiLane_AntiMotionSickness_Pro` | Scales to a **70 km/h (19.44 m/s), 1,422 m high-speed multi-curve circuit**, adding **5-point dense intra-lane lateral sampling (apex cutting)**, **Motion-Sickness-Aware cost $J_{\text{MS}}$**, adaptive sparse speed grids, and a 6-channel comfort dashboard + A/B benchmark (`compare_anti_ms_demo.m`) |

---

## 2. Frenet Lattice Sampling & 5-Behavior State Machine

Source modules: `StateSampler.m`, `LatticePlanner.m`, `config.m`.

A Frenet lattice planner structures candidate trajectories by sampling semantically meaningful terminal states $\{(\mathbf{s}_T, \mathbf{l}_T, T)\}$ in road-aligned coordinates $(s, l)$, then connecting the current ego state to each terminal state with closed-form minimum-jerk quintic or quartic polynomials.

### 2.1 Lateral Trajectory Sampling (Minimum-Jerk Quintic Polynomial)

Given initial lateral state $(l_0, \dot{l}_0, \ddot{l}_0)$ and zero terminal lateral rate/acceleration ($\dot{l}_T = 0, \; \ddot{l}_T = 0$), the closed-form minimum-jerk lateral curve is:

$$
l(t) = a_0 + a_1 t + a_2 t^2 + a_3 t^3 + a_4 t^4 + a_5 t^5
$$

For a 3-lane highway ($N_{\text{lane}} = 3$, lane width $W_{\text{lane}} = 3.6\text{ m}$), lane centerlines sit at $l_{\text{lane},k} \in \{-3.6,\; 0,\; +3.6\}\text{ m}$. **Tier 3 Pro** expands each lane into 5 intra-lane lateral sample points:

$$
l_T^{(k,j)} = l_{\text{lane}, k} + \Delta l_j, \qquad
\Delta l_j \in \{-1.0,\; -0.5,\; 0,\; +0.5,\; +1.0\} \times \frac{W_{\text{lane}}}{2}
$$

This provides $\pm 1.8\text{ m}$ of lateral geometric freedom inside the safe lane envelope, unlocking smooth curve flattening (apex cutting) without ad-hoc geometric rules.

### 2.2 Longitudinal Multi-Behavior Terminal States

Across planning horizons $T \in [3.0, 8.0]\text{ s}$ ($\Delta T = 1.0\text{ s}$, 6 discrete horizons), `StateSampler` automatically generates longitudinal boundary conditions for each driving behavior:

1. **Cruise (`CRUISE`) — Quintic / Quartic Speed Grid**
   - Samples an adaptive sparse speed grid around $v_{\text{target}}$ (`70 km/h` = `19.44 m/s` on the Tier 3 `'large'` circuit), including cornering slowdown candidates `[0, 0.25, 0.50, 0.75, 1.0] * v_target` with $\ddot{s}_T = 0$.
2. **Dynamic Car Following (`FOLLOW`) — Quintic + Quartic Fallback**
   - Given lead vehicle state $(s_{\text{obs},0}, v_{\text{obs}})$ in the ego physical lane, predicts $s_{\text{obs}}(T) = s_{\text{obs},0} + v_{\text{obs}} T$ and targets a safe headway $D_{\text{follow}} = 15\text{ m}$:
     $$
     s_T = s_{\text{obs}}(T) - D_{\text{follow}}, \qquad \dot{s}_T = v_{\text{obs}}, \qquad \ddot{s}_T = 0
     $$
   - Augments with smooth quartic deceleration trajectories (`t_brk = 2..5 s`) to avoid short-range quintic overshoot behind stopped vehicles.
3. **Lane Change & Overtaking (`CHANGE_LEFT` / `CHANGE_RIGHT`)**
   - Generated automatically by pairing adjacent-lane lateral targets with longitudinal speed/horizon samples; exact spatiotemporal feasibility is enforced by `CollisionChecker`.
4. **Smooth Terminal Stop (`STOP`, Tier 2)**
   - Triggered when remaining distance $s_{\text{rem}} < 60\text{ m}$ (`STOP_TRIGGER_DISTANCE`), ramping target speed smoothly down to zero before the stop line $s_{\text{stop}} = s_{\text{goal}} - 2.0\text{ m}$.

---

## 3. Physics of High-Speed Apex Cutting & Motion-Sickness Cost

Source module: `03_MultiLane_AntiMotionSickness_Pro/LatticePlanner.m`.

### 3.1 Vestibular Triggers of Passenger Carsickness (EVs & AVs)

Per ISO 2631-1 human vibration comfort research and autonomous vehicle motion-sickness studies, passengers are most susceptible to low-frequency ($0.1\text{–}0.5\text{ Hz}$) horizontal accelerations—especially unpredicted lateral centripetal loads and longitudinal brake/throttle oscillations:

- **Longitudinal acceleration:** $a_{\text{lon}}(t) = \ddot{s}(t)$
- **Lateral centripetal acceleration:** $a_{\text{lat}}(t) = \kappa(t)\, v(t)^2 = \dfrac{v(t)^2}{R(t)}$

At highway speeds ($v = 70\text{ km/h} \approx 19.44\text{ m/s}$), strictly hugging a $R_0 = 80\text{ m}$ or $R_0 = 40\text{ m}$ curve centerline drives lateral acceleration toward $3.1\text{–}4.0\text{ m/s}^2$, rapidly elevating motion sickness dose values (MSDV).

### 3.2 Geometric Radius Amplification via Apex Cutting

On a circular arc of centerline radius $R_0$ and sweep angle $\alpha$, shifting smoothly by $\Delta l$ toward the outside on entry, clipping the inside apex, and exiting wide increases the effective path radius $R_{\text{eff}}$:

$$
R_{\text{eff}} \approx R_0 + \frac{2\Delta l}{1 - \cos(\alpha / 2)}
$$

At constant speed $v$, centripetal acceleration drops inversely with $R_{\text{eff}}$:

$$
\frac{a_{\text{lat, eff}}}{a_{\text{lat}, 0}} = \frac{R_0}{R_{\text{eff}}} \approx \frac{1}{1 + \dfrac{2\Delta l}{R_0\bigl(1 - \cos(\alpha / 2)\bigr)}}
$$

Because motion-sickness energy scales with **squared** acceleration ($a_{\text{lat}}^2 \propto 1 / R_{\text{eff}}^2$), even $1\text{–}1.8\text{ m}$ of smooth intra-lane apex cutting yields dramatic quadratic reductions in passenger discomfort.

### 3.3 Motion-Sickness-Aware Composite Cost Function

We define the instantaneous horizontal motion-sickness energy $m_k = a_{\text{lon},k}^2 + a_{\text{lat},k}^2$ and formulate the motion-sickness penalty combining RMS dose energy and peak load suppression:

$$
J_{\text{MS}} = K_{\text{MS}} \left( \frac{1}{N} \sum_{k=1}^{N} \bigl(a_{\text{lon},k}^2 + a_{\text{lat},k}^2\bigr) + 0.25 \max_{1 \le k \le N} \bigl(a_{\text{lon},k}^2 + a_{\text{lat},k}^2\bigr) \right)
$$

The complete 7-term Pareto trajectory objective is:

$$
J_{\text{total}} =
J_{\text{collision}} + J_{\text{lon,jerk}} + J_{\text{lon,obj}} + J_{\text{lat,jerk}} + J_{\text{lat,offset}} + J_{\text{lane\_change}} + J_{\text{MS}}
$$

**Emergent Straight-vs-Curve Behavior (Zero Hardcoded Cornering Rules):**
- **Straight segments ($\kappa_r \approx 0$):** Off-center trajectories yield zero $J_{\text{MS}}$ benefit while incurring $J_{\text{lat,offset}} + J_{\text{lat,jerk}}$, so the vehicle automatically centers cleanly in its lane.
- **High-speed curves ($\kappa_r \neq 0$):** Whenever the motion-sickness savings $\Delta J_{\text{MS}}$ outweigh $\Delta J_{\text{lat,offset}} + \Delta J_{\text{lat,jerk}}$, smooth outside-inside-outside apex cutting and proactive corner entry speed modulation emerge automatically.

---

## 4. Hard Constraints, Spatiotemporal Safety & 0-Toolbox Engineering

### 4.1 Three-Stage Kinematic Pre-Pruning
Before projecting candidates through the cubic spline Frenet-to-Cartesian map, `LatticePlanner` rejects invalid longitudinal polynomials immediately:
1. Speed limit: $-0.5 \le \dot{s}_k \le v_{\max}$ (`80 km/h`)
2. Longitudinal acceleration limit: $-8.0 \le \ddot{s}_k \le +8.0\text{ m/s}^2$
3. Post-projection Ackermann curvature $|\kappa_k| \le \tan(\delta_{\max})/L$ and lateral load $|a_{\text{lat},k}| \le 4.0\text{ m/s}^2$.

### 4.2 Vectorized Spatiotemporal Collision Checking (`CollisionChecker.m`)
Every candidate trajectory is checked simultaneously across all discrete future timestamps $t_k = k \Delta t$ against predicted obstacle positions $s_{\text{obs}}(t_k) = s_{\text{obs},0} + v_{\text{obs}} t_k$ using the asymmetric rear-axle footprint $[-R_b, +R_f] \times [-W/2, +W/2]$ inflated by lateral (`0.25 m`) and longitudinal (`1.00 m`) bumper clearance margins.

### 4.3 Zero Paid Toolboxes (`ReferenceLine.pp_deriv`)
Standard MATLAB tutorials depend on `fnder` from the paid Curve Fitting Toolbox to differentiate cubic splines. `ReferenceLine.m` implements an exact static helper `pp_deriv(pp, dorder)` using pure Base MATLAB `unmkpp` and `mkpp`, pre-caching first and second derivative piecewise polynomials with zero numerical difference vs. `fnder` and zero external licenses.

---

## 5. Reproducing the A/B Comfort Benchmark

Run `compare_anti_ms_demo` inside `03_MultiLane_AntiMotionSickness_Pro/` to execute `K_MOTION_SICKNESS = 0.0` (standard lane-centering Lattice) and `K_MOTION_SICKNESS = 40.0` (Anti-Carsickness Pro) back-to-back on the 1,422 m high-speed circuit and export `results/lattice_ms_compare.png`:

- **Mean MS Index ($a_{\text{lon}}^2 + a_{\text{lat}}^2$):** `3.35 -> 1.29 m^2/s^4` (**-61.6%**)
- **Peak MS Index:** `10.66 -> 7.14 m^2/s^4` (**-33.0%**)
- **RMS Lateral Acceleration ($a_{\text{lat}}$):** `1.67 -> 0.99 m/s^2` (**-41.0%**)
- **Peak Lateral Acceleration ($\lvert a_{\text{lat}}\rvert$):** `3.09 -> 2.46 m/s^2` (**-20.4%**)
