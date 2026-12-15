# Engineering Notes & Design Rationale

This document summarizes the key robotics engineering decisions, hardware constraints, and Nav2 tuning strategies validated on the **1/10-scale Ackermann F1TENTH racecar (NVIDIA Jetson TX2, ROS 2 Humble)**.

---

## 1. Dual-Map Architecture (`/map` vs `/costmap_map`)
A common failure mode in indoor autonomous racing is placing virtual track markings (islands, stop bays, parking dividers) directly into the AMCL localization map. Because those virtual walls do not physically exist, the LiDAR never sees them and AMCL's `likelihood_field` penalizes valid scans, causing localization drift.

**Solution:**
- **`/map` (`ss1.yaml`):** Contains **only the 4 real physical arena walls** (`9.33 m × 4.19 m`). Consumed exclusively by AMCL (`nav2_amcl`).
- **`/costmap_map` (`ss1_track.yaml`):** Contains the drawn virtual island, curved corners, stop bay, and center parking bay. Served by a second `nav2_map_server` (`costmap_map_server`) with `bond_timeout: 0.0` on its dedicated lifecycle manager to prevent spurious deactivation under TX2 load.

---

## 2. 4-Sensor EKF Hierarchy & VESC FOC Physics
- **Trust Priority (`config/ekf_fusion.yaml`):**
  `2× BNO055 UART IMU (0.0025)` > `rf2o LiDAR Odometry (0.05)` > `VESC Wheel Odometry (0.25 / 0.50)`.
  Wheel slip during hard Ackermann turns is absorbed by the dual-IMU + LiDAR layers.
- **VESC FOC Static Friction / Torque Floor:**
  On this brushless FOC powertrain, commands below `~0.55 m/s` (especially in reverse with steering turned) cannot reliably overcome static friction and cause `SimpleProgressChecker` timeouts. All controllers enforce `min_approach_linear_velocity ≥ 0.60 m/s` (and `BackUp ≥ 0.72 m/s`) alongside `velocity_smoother` acceleration ramping.

---

## 3. Ackermann-Safe Behavior Trees
Standard Nav2 Behavior Trees include `Spin` recovery (which is physically impossible for an Ackermann vehicle and stalls the steering servo) and run `RemovePassedGoals` inside a slow `RateController` (causing hesitation at waypoints).

- **`behavior_trees/navigate_through_poses_circuit.xml` (Set 1 — 2-Lap Stop + Park):**
  - `RemovePassedGoals` (`radius="0.65"`) runs at **50 Hz outside `RateController`** for fluid non-stop cornering.
  - `RateController` runs at `0.5 Hz` to keep Jetson TX2 CPU load predictable.
  - Recovery uses `ClearEntireCostmap` + short Ackermann `BackUp` — **zero `Spin`**.
- **`behavior_trees/navigate_dynamic_obstacle.xml` (Sets 2 & 3 — Empty-Room Dynamic Obstacles):**
  - Replans at `1.5 Hz` for fast reaction to newly placed/moving obstacles.
  - 1st recovery clears costmaps with **0 s wait** so the vehicle resumes immediately once a pedestrian/obstacle clears.

---

## 4. Navigation Algorithm Sets (Comparison Matrix)

| Set | Config File | Global Planner | Local Controller | Best Use Case |
| :--- | :--- | :--- | :--- | :--- |
| **Set 1** *(Production)* | `config/nav2_orin_tx2.yaml` | `SmacPlannerHybrid` (`REEDS_SHEPP`) | `RegulatedPurePursuitController` | 2-lap virtual track + 10 s stop bay + center park bay (`ss1_mission.yaml`) |
| **Set 2** *(Fast 2D)* | `config/nav2_dynamic_obstacle_tx2.yaml` | `SmacPlanner2D` | `RegulatedPurePursuitController` | Low-CPU empty-room dynamic obstacle avoidance without 360° loops |
| **Set 3** *(Predictive)* | `config/nav2_mppi_obstacle_tx2.yaml` | `ThetaStarPlanner` (Any-angle A\*) | `MPPIController` (`Ackermann`, `batch_size: 450`, `10 Hz`) | Predictive dynamic obstacle dodging & sudden-obstacle response on TX2 |

---

## 5. Hardware Wiring — FTDI FT232R ↔ BNO055 (UART Mode)

| FTDI FT232R Pin | BNO055 Pin | Notes |
| :--- | :--- | :--- |
| `VCC` (3.3V jumper) | `Vin` + `PS1` | **`PS1` must be tied HIGH (3.3V)** to enable UART mode; otherwise BNO055 defaults to I2C and returns 0 bytes |
| `GND` | `GND` | Common ground |
| `TX` (`TXD`) | `SCL` (UART RX) | Crossed |
| `RX` (`RXD`) | `SDA` (UART TX) | Crossed |
| `DTR`, `CTS` | *(Unconnected)* | Leave open |

---

## 6. Production Troubleshooting Checklist
1. **TX2 running slow / missed control loops:** Run `sudo jetson_clocks` on the TX2 host so all 6 cores lock to `2.035 GHz`.
2. **RViz2 crashes on Intel/Mesa laptops:** Launch with `QT_QPA_PLATFORM=xcb LIBGL_ALWAYS_SOFTWARE=1`.
3. **Lab Wi-Fi DDS interference:** Keep `ROS_DOMAIN_ID=17` on both TX2 and host laptop.
4. **Vehicle ignores Nav2 goals:** Check `pkill -9 -f klavye` (`command_gate` prioritizes manual teleop over autonomous `/cmd_vel`).
5. **Dynamic obstacles leave ghost cells in costmaps:** Ensure `ObstacleLayer` uses `inf_is_valid: true` and `raytrace_max_range: 9.5` (matching the `9.33 m` room length).
