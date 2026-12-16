# Kademeli klavye sürüşü — 2026-12-02

ros2 run racecar_bringup klavye --vehicle-config /home/jetson/racecar_ws/src/racecar_bringup/config/vehicle.yaml

- Başlangıçta hız ve açı sıfır.
- w: hızı 0.20 m/s artırır; s: hızı 0.20 m/s azaltır. İleri giderken s önce yavaşlatır; sıfırdan sonra geri gider. Geri giderken w önce yavaşlatır.
- a: direksiyonu sola 0.15 rad; d: sağa 0.15 rad değiştirir. z düzleştirir.
- Boşluk veya x: hız ve direksiyon hedefini sıfırlar.
- Ctrl+C: çıkar. e kullanılmaz.
- Tuş bırakılınca hareket komutu DEVAM EDER. Klavye açıkken hedef 20 Hz yayınlanır. İşletim sistemi tuş tekrarı da artış/azalış sayılır.
- Program kapanır veya bağlantısı kesilirse command_gate ve VESC sürücü zaman aşımı kontrolleri geçerlidir.
- Mevcut sınırlar profilden okunur: ileri/geri 0.60 m/s, direksiyon ±0.42 rad. Sınırlar aşılmaz.
- Direksiyon hedefi Twist dönüş hızına çevrilir: omega = v*tan(delta)/0.33. Bu yol araç dururken bağımsız servo konumlama sağlamaz; açı hareket sırasında uygulanır.
- Sadece bir klavye programı açık tutun; eski keyboard ve yeni klavye aynı anda kullanılmaz.

## Hareketi engelleyen koşulların analizi

VESC sorgusu firmware 5.2, s_pid_min_erpm=1800 gösterdi. Kalibrasyon gain=3850, offset=0:
0.20 m/s = 770 ERPM ve 0.40 m/s = 1540 ERPM eşik altında.
0.60 m/s = 2310 ERPM eşik üstünde; kullanıcı araç hareketini doğruladı.
Yaklaşık eşik 1800/3850 = 0.468 m/s komutudur; bu fiziksel hız ölçümü değildir.
Bu güncelleme VESC ayarını veya hızı gizlice yükseltmez. İlk iki w basışında motor dönmeyebilir; üçüncü basışta +0.60 seçilir ve hareket başlayabilir.
Eski ros2_ws dönüştürücüsü düşük pozitif hızları 0.53 m/s'ye yükseltiyordu. Yeni klavye bu otomatik yükseltmeyi uygulamaz.

Korunan command_gate durumları:
- motors_disabled: motor izni kapalı.
- stop_latched: durdurma kilidi etkin.
- command_publisher_conflict_or_discovery: komut yayıncısı çakışması/keşif.
- sensor_or_tf_timeout: IMU, tarama, odometri veya TF hazır değil/güncel değil.
- obstacle: hareket yönünde engel.
- stopped: sıfır veya süresi dolmuş komut.
- manual: manuel komut kabul edildi; tek başına fiziksel motor dönüşünü kanıtlamaz.
VESC sürücüsü komutu kendi hız sınırına kırpar, komut kesilince sıfır gönderir. Donanımın kendi firmware zaman aşımı da ayrıdır. Bu kontroller kaldırılmadı.

## Güncellemeyi kullanma

Klavye terminalinde boşluk, sonra Ctrl+C. Bringup terminalinde Ctrl+C.
Docker içinde:

    bash /home/jetson/racecar_ws/tools/build_tx2.sh
    bash /home/jetson/racecar_ws/tools/clean_shell.sh
    ros2 launch racecar_bringup bringup.launch.py enable_motors:=true enable_zed:=false manual_only:=true

Ayrı Docker terminalinde:

    bash /home/jetson/racecar_ws/tools/clean_shell.sh
    ros2 run racecar_bringup klavye --vehicle-config /home/jetson/racecar_ws/src/racecar_bringup/config/vehicle.yaml

Kamera bağlı ve kullanılacaksa enable_zed:=true seçilebilir.
Yeni başlangıç mesajı: "Komut tuş bırakılınca DEVAM EDER". Eski e mesajı görünüyorsa eski kurulum/terminal çalışıyordur.

## Test

Dört durum testi ve yerel ROS/sanal terminal testi: adımlı ileri/geri, hız/açı sınırları, e olmadan komutun devamı, boşluk/x ile sıfır, doğru dönüş hızı, Ctrl+C ile çıkış. Fiziksel araç başlatılmadı. Kaynak güncellemesi öncesi dosyalar yedeklendi; vehicle.yaml ve motor ayarları korunuyor.
