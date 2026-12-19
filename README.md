# Autonomous 1/10 Ackermann Racecar — Jetson TX2 (ROS 2 Humble)

[![Docker Image](https://img.shields.io/badge/Docker%20Hub-ssnrgz%2Fracecar__tx2-2496ED?logo=docker&logoColor=white)](https://hub.docker.com/r/ssnrgz/racecar_tx2)
[![Demo Video](https://img.shields.io/badge/YouTube-Demo%20Video-FF0000?logo=youtube&logoColor=white)](https://www.youtube.com/shorts/8OzuCFO0N6Y)
[![ROS 2](https://img.shields.io/badge/ROS%202-Humble-22314E?logo=ros&logoColor=white)](https://docs.ros.org/en/humble/)
[![Platform](https://img.shields.io/badge/Platform-Jetson%20TX2%20(aarch64)-76B900?logo=nvidia&logoColor=white)](https://developer.nvidia.com/embedded/jetson-tx2)
[![Language](https://img.shields.io/badge/Runtime-C%2B%2B17-00599C?logo=cplusplus&logoColor=white)](https://isocpp.org/)
[![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)

> **English** | **[Türkçe](#-türkçe)**

---

## English

### Overview
Production-ready **ROS 2 Humble** autonomous driving stack for a 1/10-scale Ackermann F1TENTH racecar running on **NVIDIA Jetson TX2 (`aarch64`)**, packaged as a ready-to-run Docker image:

```bash
docker pull ssnrgz/racecar_tx2:latest
```

All real-time runtime nodes (sensor drivers, filtering, EKF fusion, Nav2, safety gate, and mission execution) are implemented in **C++ / C++17**; Python is used only for ROS 2 launch files.

### Repository Status
- **The tested system is the Docker image** [`ssnrgz/racecar_tx2:latest`](https://hub.docker.com/r/ssnrgz/racecar_tx2) (`sha256:3518fa62...`). The demo video was recorded with it on the vehicle.
- **This repository is a reference copy of the main sources**: C++ nodes, configuration, launch files and the behavior tree. Build files (`package.xml`, `CMakeLists.txt`), headers, maps and third-party drivers live only in the image, so the stack cannot be built from this repository alone. Use the image to run it.
- **Autonomous reversing is disabled on purpose.** `command_gate` sets every reverse command from Nav2 to zero, in line with the no-reverse rule of the TEKNOFEST Robotaksi Passenger Autonomous Vehicle Competition (ready-made vehicle category). The Nav2 settings that can produce reverse motion (`allow_reversing: true`, `REEDS_SHEPP`, the `BackUp` recovery) were kept as they were tested; the gate blocks their output, so the car never reverses autonomously. Manual keyboard reverse is still allowed.

### System Architecture & Algorithms

```text
  [VESC] ──► vesc_to_odom (idle deadband) ──┐
  [RPLIDAR] ─► scan_filter ─► rf2o_odom ────┼─► 4-Sensor EKF (robot_localization) ─► odom → base_link
  [2× BNO055 IMU] (/imu0, /imu1) ───────────┘

  [/map (ss1.yaml — 4 real walls)] ─────────► AMCL (Particle Filter) ──────────────► map → odom
  [/costmap_map (ss1_track.yaml — lanes)] ──► Global & Local Costmaps (Dual Map Server)

  mission_runner (C++17, NavigateThroughPoses)
     └─► BT (50 Hz RemovePassedGoals, Ackermann-safe BackUp, no Spin)
         └─► SmacPlannerHybrid (Hybrid A*, REEDS_SHEPP)
             └─► RegulatedPurePursuitController ─► velocity_smoother ─► command_gate ─► VESC
```

| Layer | Component | Key Details |
|---|---|---|
| **Sensor Preprocessing** | `scan_filter` (C++17), `vesc_to_odom` | Masks rear chassis hits (`-60°..+60°`), VESC idle FOC deadband |
| **Odometry Fusion** | `robot_localization` (EKF) | Strict trust priority: **2× IMU (`0.0025`) > LiDAR `rf2o` (`0.05`) > Wheel (`0.25/0.50`)** |
| **Dual-Map Localization** | AMCL + Dual `map_server` | `/map` (`ss1.yaml`, real walls) for AMCL; `/costmap_map` (`ss1_track.yaml`, virtual island/bays) for costmaps |
| **Global Planner** | `SmacPlannerHybrid` (Hybrid A*) | Ackermann kinematics (`REEDS_SHEPP`), C² gradient path smoothing |
| **Local Controller** | `RegulatedPurePursuitController` | Constant damped lookahead, VESC torque-floor speed protection, `command_gate` safety stop |
| **Mission Runner** | `mission_runner` (C++17) | 3 non-overlapping `NavigateThroughPoses` legs: **Lap 1 → 10 s stop bay dwell → Lap 2 (bypass stop) → Park bay (`COMPLETED`)** |

### Test Arena & Vehicle Specifications
- **Real Test Arena Dimensions:** `9.33 m × 4.19 m` (measured ground truth; occupancy map resolution `0.05 m/px`, `326 × 197 px`)
- **Vehicle Platform:** 1/10-scale Ackermann F1TENTH (`wheelbase: 0.33 m`, `max_steering: 0.42 rad`, `body: 0.55 m × 0.40 m`)
- **Compute & Sensors:** NVIDIA Jetson TX2 (`aarch64`), VESC (`speed_to_erpm_gain: 3850`), RPLIDAR (`+0.28 m` forward of rear axle), 2× BNO055 UART IMUs

### Demo Video
Autonomous 2-lap mission (**Lap 1 → 10 s stop bay dwell → Lap 2 bypass → Park bay**) running live on Jetson TX2:

[![Watch on YouTube](https://img.shields.io/badge/YouTube-Watch%20Demo%20Video-FF0000?style=for-the-badge&logo=youtube&logoColor=white)](https://www.youtube.com/shorts/8OzuCFO0N6Y)

- **YouTube:** https://www.youtube.com/shorts/8OzuCFO0N6Y
- **Direct MP4 (in-repo):** [media/autonomous_2lap_demo.mp4](media/autonomous_2lap_demo.mp4)

### Quick Start on Jetson TX2

#### 1. Pull & Start the Docker Container
```bash
docker pull ssnrgz/racecar_tx2:latest
chmod +x run_docker.sh
./run_docker.sh
```
*(Inside the container, `/root/.bashrc` automatically sources ROS 2 Humble, `/home/jetson/racecar_ws/install/setup.bash`, and sets `ROS_DOMAIN_ID=17`.)*

#### 2. Launch Sequence (Inside Container)

**Terminal 1 — Sensors, 4-Sensor EKF & Safety Gate:**
```bash
ros2 launch racecar_bringup fusion_bringup.launch.py
```

**Terminal 2 — Dual-Map Nav2 Stack:**
```bash
ros2 launch racecar_bringup fusion_navigation.launch.py
```
*(Wait until `Managed nodes are active` appears.)*

**Terminal 3 — Visualization (RViz2 on Host / Laptop with `ROS_DOMAIN_ID=17`):**
```bash
QT_QPA_PLATFORM=xcb LIBGL_ALWAYS_SOFTWARE=1 ros2 run rviz2 rviz2 -d rviz/racecar.rviz
```

> Set the initial vehicle pose using **2D Pose Estimate** (`/initialpose`) and verify the red `/scan_filtered` aligns with the outer walls.

**Terminal 4 — 2-Lap Stop + Park Mission Runner:**
```bash
ros2 launch racecar_autonomy mission_tour.launch.py
```

**Start / Control the Mission:**
```bash
ros2 service call /mission/start std_srvs/srv/Trigger {}
ros2 service call /mission/pause std_srvs/srv/Trigger {}
ros2 service call /mission/resume std_srvs/srv/Trigger {}
ros2 service call /mission/stop std_srvs/srv/Trigger {}
```

**Manual Keyboard Teleop (Optional):**
```bash
ros2 run racecar_bringup klavye
```
> Close `klavye` (`pkill -9 -f klavye`) before running autonomous Nav2 — manual teleop has higher priority in `command_gate`.

### Workspace Layout (`/home/jetson/racecar_ws`)
- `src/racecar_autonomy/` — C++17 `scan_filter`, `mission_runner`, `circuit_runner`, `waypoint_loader`
- `src/racecar_control/` — C++17 `command_gate` (50 Hz safety watchdog, manual/autonomous arbitration, hard obstacle stop)
- `config/` — `nav2_orin_tx2.yaml`, `ekf_fusion.yaml`, `vehicle.yaml`, `ss1_mission.yaml`
- `behavior_trees/` — Ackermann-safe `navigate_through_poses_circuit.xml` (50 Hz `RemovePassedGoals`, `BackUp`, zero `Spin`)
- `launch/` — `fusion_bringup.launch.py`, `fusion_navigation.launch.py`, `mission_tour.launch.py`, `circuit_tour.launch.py`
- `scripts/preflight_check.sh` — Pre-flight verification for USB serial sensors, `jetson_clocks`, thermals, and `ROS_DOMAIN_ID=17`
- `docs/ENGINEERING_NOTES.md` — Deep-dive on Dual-Map rationale, EKF hierarchy, VESC FOC torque floor, FTDI↔BNO055 wiring, and troubleshooting

---

## Türkçe

### Genel Bakış
**NVIDIA Jetson TX2 (`aarch64`)** üzerinde çalışan 1/10 ölçekli Ackermann F1TENTH otonom araç için geliştirilmiş, **ROS 2 Humble** tabanlı ve doğrudan çalıştırılabilir Docker imajı:

```bash
docker pull ssnrgz/racecar_tx2:latest
```

Çalışma zamanındaki tüm gerçek zamanlı düğümler (sensör sürücüleri, filtreleme, 4-sensörlü EKF füzyonu, Nav2, güvenlik kapısı ve görev yöneticisi) **C++ / C++17** ile çalışır; Python yalnızca launch dosyalarında kullanılır.

### Repo Durumu
- **Test edilen sistem Docker imajıdır:** [`ssnrgz/racecar_tx2:latest`](https://hub.docker.com/r/ssnrgz/racecar_tx2) (`sha256:3518fa62...`). Demo videosu bu imajla, araç üzerinde çekildi.
- **Bu repo ana kaynakların referans kopyasıdır:** C++ düğümleri, ayar ve launch dosyaları ile davranış ağacı. Derleme dosyaları (`package.xml`, `CMakeLists.txt`), başlık dosyaları, haritalar ve üçüncü taraf sürücüler yalnızca imajda bulunur; bu yüzden sistem tek başına bu repodan derlenemez. Çalıştırmak için imajı kullanın.
- **Otonom geri gitme bilinçli olarak kapalıdır.** TEKNOFEST Robotaksi Binek Otonom Araç Yarışması Hazır Araç Kategorisi'ndeki geri gitmeme kuralı gereği `command_gate`, Nav2'den gelen tüm geri komutlarını sıfırlar. Geri hareket üretebilen Nav2 ayarları (`allow_reversing: true`, `REEDS_SHEPP`, `BackUp` kurtarması) test edildiği haliyle bırakıldı; kapı bunların çıktısını engellediği için araç otonom modda geri gitmez. Manuel klavye ile geri sürüş açıktır.

### Sistem Mimarisi ve Algoritmalar

```text
  [VESC] ──► vesc_to_odom (boşta deadband) ──┐
  [RPLIDAR] ─► scan_filter ─► rf2o_odom ─────┼─► 4-Sensörlü EKF (robot_localization) ─► odom → base_link
  [2× BNO055 IMU] (/imu0, /imu1) ────────────┘

  [/map (ss1.yaml — 4 gerçek duvar)] ────────► AMCL (Parçacık Filtresi) ─────────────► map → odom
  [/costmap_map (ss1_track.yaml — pist)] ────► Global & Local Costmap (Çift Harita Sunucusu)

  mission_runner (C++17, NavigateThroughPoses)
     └─► Davranış Ağacı (50 Hz RemovePassedGoals, Ackermann BackUp, Spin yok)
         └─► SmacPlannerHybrid (Hybrid A*, REEDS_SHEPP)
             └─► RegulatedPurePursuitController ─► velocity_smoother ─► command_gate ─► VESC
```

| Katman | Bileşen | Öne Çıkan Detaylar |
|---|---|---|
| **Sensör Ön İşleme** | `scan_filter` (C++17), `vesc_to_odom` | Arka şasi yansımalarını maskeler (`-60°..+60°`), VESC boşta FOC gürültü deadband filtresi |
| **Odometri Füzyonu** | `robot_localization` (EKF) | Güven önceliği: **2× IMU (`0.0025`) > LiDAR `rf2o` (`0.05`) > Tekerlek (`0.25/0.50`)** |
| **Çift Haritalı Lokalizasyon** | AMCL + Çift `map_server` | `/map` (`ss1.yaml`, gerçek 4 duvar) AMCL için; `/costmap_map` (`ss1_track.yaml`, çizili ada/cep) costmap'ler için |
| **Global Planlayıcı** | `SmacPlannerHybrid` (Hybrid A*) | Ackermann kinematiği (`REEDS_SHEPP`), C² gradyan yol yumuşatma |
| **Yerel Kontrolcü** | `RegulatedPurePursuitController` | Sabit sönümlü `lookahead`, VESC tork alt sınırı hız koruması, `command_gate` acil fren |
| **Görev Yöneticisi** | `mission_runner` (C++17) | 3 çakışmasız `NavigateThroughPoses` etabı: **1. Tur → Durakta 10 sn bekle → 2. Tur (durağı pas geç) → Orta Park (`COMPLETED`)** |

### Çalışma Alanı ve Araç Özellikleri
- **Gerçek Test Alanı Boyutları:** `9.33 m × 4.19 m` (ölçülen gerçek oda; harita çözünürlüğü `0.05 m/px`, `326 × 197 px`)
- **Araç Platformu:** 1/10 ölçekli Ackermann F1TENTH (`dingil mesafesi: 0.33 m`, `maks. direksiyon: 0.42 rad`, `gövde: 0.55 m × 0.40 m`)
- **Bilgisayar & Sensörler:** NVIDIA Jetson TX2 (`aarch64`), VESC (`speed_to_erpm_gain: 3850`), RPLIDAR (arka akstan `+0.28 m` önde), 2× BNO055 UART IMU

### Demo Videosu
Jetson TX2 üzerinde gerçek zamanlı çalışan 2 turlu otonom görev (**1. Tur → Durakta 10 sn bekleme → 2. Tur durağı pas geçme → Orta Park**):

[![YouTube'da İzle](https://img.shields.io/badge/YouTube-Demo%20Videosunu%20%C4%B0zle-FF0000?style=for-the-badge&logo=youtube&logoColor=white)](https://www.youtube.com/shorts/8OzuCFO0N6Y)

- **YouTube:** https://www.youtube.com/shorts/8OzuCFO0N6Y
- **Doğrudan MP4 (repo içi):** [media/autonomous_2lap_demo.mp4](media/autonomous_2lap_demo.mp4)

### Hızlı Kurulum ve Çalıştırma (Jetson TX2)

#### 1. Docker İmajını Çek ve Başlat
```bash
docker pull ssnrgz/racecar_tx2:latest
chmod +x run_docker.sh
./run_docker.sh
```
*(Container açıldığında `/root/.bashrc` otomatik olarak ROS 2 Humble, `racecar_ws` ve `ROS_DOMAIN_ID=17` ayarlarını yükler.)*

#### 2. Çalıştırma Sırası

**1. Sekme (Container içi — Sensörler + 4-Sensörlü EKF + Güvenlik Kapısı):**
```bash
ros2 launch racecar_bringup fusion_bringup.launch.py
```

**2. Sekme (Container içi — Çift Haritalı Nav2):**
```bash
ros2 launch racecar_bringup fusion_navigation.launch.py
```
*(Bu sekmede `Managed nodes are active` yazısını bekle.)*

**3. Sekme (Görselleştirme — Bilgisayarda RViz2, `ROS_DOMAIN_ID=17` ile):**
```bash
QT_QPA_PLATFORM=xcb LIBGL_ALWAYS_SOFTWARE=1 ros2 run rviz2 rviz2 -d rviz/racecar.rviz
```

> **2D Pose Estimate** (`/initialpose`) ile aracın başlangıç konumunu ver ve `/scan_filtered` lazer noktalarının 4 duvarla oturduğunu doğrula.

**4. Sekme (Container içi — 2 Turlu Durak + Park Görev Düğümü):**
```bash
ros2 launch racecar_autonomy mission_tour.launch.py
```

**Görevi Başlatma / Kontrol:**
```bash
ros2 service call /mission/start std_srvs/srv/Trigger {}
ros2 service call /mission/pause std_srvs/srv/Trigger {}
ros2 service call /mission/resume std_srvs/srv/Trigger {}
ros2 service call /mission/stop std_srvs/srv/Trigger {}
```

**Manuel Klavye Sürüşü (Opsiyonel):**
```bash
ros2 run racecar_bringup klavye
```
> Otonom Nav2 sürüşüne geçmeden önce `klavye` sürecini kapat (`pkill -9 -f klavye`); aksi halde `command_gate` manuel öncelikten dolayı Nav2'yi kilitler.

### Repo ve Workspace Yapısı

| Klasör / Dosya | İçerik |
| :--- | :--- |
| `src/racecar_autonomy/` | C++17 `scan_filter`, `mission_runner`, `circuit_runner`, `waypoint_loader` |
| `src/racecar_control/` | C++17 `command_gate` (50 Hz güvenlik kapısı, manuel öncelik, sensör zaman aşımı, yakın engel freni) |
| `config/` | `nav2_orin_tx2.yaml`, `ekf_fusion.yaml`, `vehicle.yaml`, `ss1_mission.yaml` |
| `behavior_trees/` | Ackermann uyumlu `navigate_through_poses_circuit.xml` (50 Hz `RemovePassedGoals`, `BackUp`, `Spin` yok) |
| `launch/` | `fusion_bringup.launch.py`, `fusion_navigation.launch.py`, `mission_tour.launch.py`, `circuit_tour.launch.py` |
| `scripts/preflight_check.sh` | Uçuş/sürüş öncesi USB sensör (`/dev/serial/by-id`), `jetson_clocks`, sıcaklık ve `ROS_DOMAIN_ID=17` kontrol betiği |
| `docs/ENGINEERING_NOTES.md` | Çift harita mimarisi, EKF güven hiyerarşisi, VESC tork eşiği, FTDI↔BNO055 pin şeması ve sorun giderme rehberi |

### Rota ve Parametre Düzenleme (Derleme Gerektirmez)
`racecar_bringup` ve `racecar_autonomy` paketleri `--symlink-install` ile kuruludur. İlgili YAML dosyasını düzenleyip sadece o launch sekmesini yeniden başlatman yeterlidir; detaylı mühendislik notları ve sorun giderme için [docs/ENGINEERING_NOTES.md](docs/ENGINEERING_NOTES.md) dosyasına bakabilirsin.
