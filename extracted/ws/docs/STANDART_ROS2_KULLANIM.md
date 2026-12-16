# racecar_ws: standart ROS 2 komutları

Bu çalışma alanı `/home/jetson/racecar_ws` konumundadır. Komutlar araçtaki
`osman` Docker konteynerinin içinde çalıştırılır. Eski `ros2_ws` ortamını source etmeyin.

## Güncellemeden sonra bir defa derleme

Çalışan IMU veya bringup terminalinde Ctrl+C ile sürücüleri durdurun.

```bash
bash /home/jetson/racecar_ws/tools/build_imu.sh
```

Beklenen sürüm: `dual-imu-uart-r3`. Derleme sürücüleri başlatmaz.

## Her yeni terminalde ortam

```bash
bash /home/jetson/racecar_ws/tools/clean_shell.sh
```

Bu komut yalnız `/opt/ros/humble` ve `racecar_ws` ortamını yükleyen bir terminal
açar; sensör başlatmaz. Sonraki komutlar normal `ros2 launch`, `ros2 run` ve
`ros2 topic` komutlarıdır. Terminalde yeniden eski workspace'i source etmeyin.

## Yalnız IMU'lar

İkisini birlikte başlatın:

```bash
ros2 launch racecar_bringup imu.launch.py
```

Alternatif olarak tek sensör seçin. Bunlar birlikte başlatma komutuna ek olarak
çalıştırılmamalıdır; aynı seri porta ikinci bir sürücü açmayın.

```bash
ros2 launch racecar_bringup imu.launch.py sensor:=imu0
```

```bash
ros2 launch racecar_bringup imu.launch.py sensor:=imu1
```

IMU0: B003AGB1 seri numaralı adaptör, `/imu0`, `imu_link`.
IMU1: A50285BI seri numaralı adaptör, `/imu1`, `imu1_link`.
Hız, eksen ve kalibrasyon ayarları mevcut `src/racecar_bringup/config/vehicle.yaml`
dosyasından alınır. İkinci sensör otomatik olarak EKF'ye eklenmez.

İkinci, ortamı hazırlanmış terminalde sırayla ölçün. Her hız ölçümünden sonra
Ctrl+C yalnız ölçümü durdurur; sürücü ilk terminalde çalışmaya devam eder.

```bash
ros2 topic hz /imu0
```

```bash
ros2 topic hz /imu1
```

```bash
ros2 topic echo /racecar/imu_status --once
```

```bash
ros2 topic echo /racecar/imu1_status --once
```

Sensörleri kalibrasyon sırasında sabit tutun. Normal topic yayını için sürücünün
gyro kalibrasyon eşiği korunur. `/imu0/raw` ve `/imu1/raw` tanı içindir.

## Tüm araç için mevcut standart girişler

Önce yalnız IMU başlatmasını Ctrl+C ile kapatın. Kamera takılı değilken motor
komutlarını kapalı tutarak bütün diğer sürücüleri incelemek için:

```bash
ros2 launch racecar_bringup bringup.launch.py enable_motors:=false enable_zed:=false
```

Başka hazırlanmış terminalde, bütün araç sürücüleri çalışırken:

```bash
ros2 run racecar_bringup preflight --live --vehicle-config /home/jetson/racecar_ws/src/racecar_bringup/config/vehicle.yaml
```

Yalnız IMU başlatılmışsa bu tam araç kontrolü LiDAR ve odometriyi eksik bildirir.

Motorlu normal başlatma (kamera takılı değilken):

```bash
ros2 launch racecar_bringup normal.launch.py enable_zed:=false
```

Bu komut motor komutlarına izin verir; sürüş kapısı taze sensör ve TF verisi
istemeye devam eder. Önceki bringup/IMU başlatmasını kapatmadan çalıştırmayın.
Klavye kontrolünü başka hazırlanmış terminalde açın:

```bash
ros2 run racecar_bringup keyboard --vehicle-config /home/jetson/racecar_ws/src/racecar_bringup/config/vehicle.yaml
```

Kamera yeniden bağlandığında `enable_zed:=true` kullanılabilir. Kamera SDK/display
ayarları bu güncelleme tarafından değiştirilmez.

## UART düzeltmesinin sınırı

`EE 07` yanıtında aynı istek, toplam en fazla üç gönderim olacak şekilde yeniden
denenir. Yeniden denemeler mevcut zaman aşımı süresini uzatmaz. Yanıt alınmayan
veya belirsiz yazmalar tekrarlanmaz. Geçersiz ölçüm yayınlanmaz ve kalibrasyon
kontrolü atlanmaz. Bu değişiklik araç üzerinde henüz doğrulanmamıştır.
