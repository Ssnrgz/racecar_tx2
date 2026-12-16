# `racecar_autonomy`

Ackermann araçlar için Nav2 tabanlı, C++17 ile yazılmış modüler otonom tur paketi.

## Mimari
- `include/racecar_autonomy/waypoint.hpp`: Saf geometri & yönelim (yaw) yardımcıları.
- `include/racecar_autonomy/waypoint_loader.hpp` / `src/waypoint_loader.cpp`: Sıfır dış bağımlılıklı dosya & YAML rota yükleyici/kaydedici.
- `include/racecar_autonomy/circuit_runner_node.hpp` / `src/circuit_runner_node.cpp`: Sonlu durum makinesi (`IDLE → RUNNING → PAUSED → COMPLETED`), `advance_radius_m` ile duraksamasız viraj geçişi, yeniden deneme/atlama koruması, RViz marker (`/circuit/markers`) ve durum yayını (`/circuit/status`).
- `config/saitv1_circuit.yaml`: `saitv1` haritası için kayıtlı 7 noktalı kapalı pist.
- `launch/circuit_tour.launch.py`: Tek komutluk başlatma dosyası.

## Çalıştırma (3 Temiz Terminal)
```bash
# Terminal 1 — Donanım + 2 IMU + LiDAR + Teker EKF
ros2 launch racecar_bringup fusion_bringup.launch.py

# Terminal 2 — Nav2 (saitv1.yaml)
ros2 launch racecar_bringup fusion_navigation.launch.py

# Terminal 3 — 7 Noktalı C++ Otonom Tur
ros2 launch racecar_autonomy circuit_tour.launch.py
```

RViz'de **2D Pose Estimate** ile konumu verdikten sonra:
```bash
ros2 service call /circuit/start  std_srvs/srv/Trigger   # Turu başlat
ros2 service call /circuit/pause  std_srvs/srv/Trigger   # Duraklat
ros2 service call /circuit/resume std_srvs/srv/Trigger   # Devam et
ros2 service call /circuit/stop   std_srvs/srv/Trigger   # Durdur (başa sar)
```
