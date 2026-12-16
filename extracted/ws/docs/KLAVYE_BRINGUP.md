# Bütün sürücüler ve yalnız klavye ile sürüş

Bu güncellemeden sonra bringup ve normal launch varsayılan olarak
`manual_only:=true` kullanır. VESC motor/servo sürücüleri, iki BNO055, LiDAR,
EKF, TF ve ZED kamera başlatılır. Motorun açık olması hareket komutu olduğu
anlamına gelmez. Taze `/cmd_vel_manual` komutu yokken sıfır hız gönderilir;
`/cmd_vel` navigasyon kanalına kontrol düğümü abone olmaz.

Araçtaki `osman` konteynerinde, eski IMU/bringup çalışmasını Ctrl+C ile kapatın.
İlk kurulumdan sonra bir defa:

```bash
bash /home/jetson/racecar_ws/tools/build_tx2.sh
```

Her yeni Docker terminalinde ROS ortamını açın:

```bash
bash /home/jetson/racecar_ws/tools/clean_shell.sh
```

Birinci terminalde bütün sürücüleri açın:

```bash
ros2 launch racecar_bringup bringup.launch.py enable_motors:=true enable_zed:=true manual_only:=true
```

Kontrol düğümünün başlangıç çıktısında
`Drive inputs: keyboard only (cmd_vel_manual); no fresh command means zero speed`
görünmelidir. Kamera fiziksel olarak takılı değilse `enable_zed:=false` kullanın.
Kamera başlatılması görüntü izleme penceresi açılması anlamına gelmez.

İkinci Docker terminalinde, ortamı aynı şekilde açtıktan sonra:

```bash
ros2 run racecar_bringup preflight --live --vehicle-config /home/jetson/racecar_ws/src/racecar_bringup/config/vehicle.yaml
```

Bu kontrol hareket komutu göndermez. Ardından klavyeyi açın:

```bash
ros2 run racecar_bringup keyboard --vehicle-config /home/jetson/racecar_ws/src/racecar_bringup/config/vehicle.yaml
```

`w`: ileri, `s`: geri, `a`: sola ilerle, `d`: sağa ilerle, boşluk: dur,
Ctrl+C: klavyeyi kapat. Hareket tuşunu basılı tutun. Klavye programını açmak
tek başına hareket komutu üretmez. Tuş tekrarı kesildiğinde klavye programı
sıfır hız gönderir. Program bağlantısı kesilirse kontrol düğümünün komut zaman
aşımı aracı durdurur; mevcut profilde bu süre 0.25 saniyedir. Gerçek duruş süresi
kontrol döngüsü, iletişim ve mekanik koşullara da bağlıdır.

Taze ana IMU, LiDAR, odometri ve gerekli TF yoksa hareket engellenir. İkinci IMU
ayrı ölçüm yayınlar; EKF'ye otomatik eklenmez. Mevcut hız/servo kalibrasyonu ve
engel kontrolleri korunur. Başka bir sürüş yazılımını aynı anda çalıştırmayın:
bu ayar doğrudan VESC komut topiclerine yazan bağımsız programları denetlemez.

Harita üzerinden hedefe gitmek için kullanılan navigation launch, navigasyon
komutlarını kabul etmeye devam eder. Bu güncelleme haritalama veya otonom hedef
göndermeyi kendiliğinden başlatmaz.

Doğrulama: 37 Python testi, 28 C++ kontrol testi ve fiziksel cihaz kullanmayan
yerel ROS testi geçti. Yerel ROS testinde başlangıçta sıfır hız, navigasyon
komutlarının yok sayılması, klavye komutunun kabulü ve klavye komutu kesildiğinde
navigasyon komutu sürse bile durma kontrol edildi. Araç üzerinde motor testi
yapılmadı.
