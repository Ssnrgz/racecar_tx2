# Racecar TX2 — bağımsız ROS paket alanı

Bu dağıtım yalnız hazırlanmış kaynak içerir. Derlenmedi, test edilmedi veya araçta çalıştırılmadı. Kaynak kökenleri ve kalibrasyon korunarak `/home/jetson/racecar_ws` oluşturulur. Mevcut `/home/jetson/ros2_ws` ve `/home/jetson/racecar_tx2_ws` değiştirilmez.

Önceki normal launch yeni kontrol/IMU paketleriyle birlikte eski alandaki LiDAR, ZED ve bazı bağımlılıkları kullanıyordu. Eski yolun logda görünmesi tek başına sensör hatasının nedeni değildir. Son logda IMU yeni alandan açıldığı hâlde başarısızdır; VESC bağlanır, LiDAR hata verir. Bu dağıtım paket kökenlerini açıkça denetlemek için hazırlandı; sensör iletişiminin düzeldiği henüz doğrulanmadı.

Paketin altı ana kaynağı: `racecar_control`, `racecar_sensors`, `racecar_bringup`, `vesc_msgs`, `vesc_driver`, `vesc_ackermann`. Hazırlama aracı ihtiyaç duyulan LiDAR/ZED/EKF/SLAM/Nav2 paketlerini, koşullu bağımlılıklarıyla birlikte araçtaki kaynaklardan yeni alanın `src/vendor` dizinine kopyalar veya `/opt/ros/humble` sistem paketlerini seçer. LiDAR/ZED kaynakları varsa bunlar yeni alanda derlenir. Araçtaki ZED SDK/CUDA/JetPack korunur. Eski alanda yalnız derlenmiş hâli bulunan ama kaynağı/sistem kopyası olmayan gerekli ROS paketinde hazırlık durur; eski alana otomatik geri dönüş yapılmaz.

Mevcut araç profili `racecar_tx2_ws/src/racecar_bringup/config/vehicle.yaml` dosyasından byte olarak kopyalanır ve SHA256 ile doğrulanır. Paket içindeki genel örnek profil araca uygulanmaz. Portlar, servo merkezi, sensör montajları ve geometri korunur; fiziksel kalibrasyon kabulü beklenir.

`tools/prepare_standalone.py` varsayılan olarak yalnız plan gösterir. `--apply` yalnız yeni kaynak alanını oluşturur; derleme veya başlatma yapmaz. `STANDALONE.json` seçilen kaynakları ve bağımlılıkları kaydeder. İşletim sistemi kütüphaneleri/çözülemeyen bağımlılıklar ayrıca raporlanır; kurulum aracı otomatik paket indirme yapmaz.

`tools/build_tx2.sh` temiz ortamda, `/opt/ros/humble` tabanıyla sıralı Release derlemesi yapar. Eski build/install önbellekleri taşınmaz. `tools/clean_shell.sh` yalnız yeni install ve sistem Humble ortamını açar; araç çalıştırmaz. Bu terminalde normal kullanım `ros2 launch racecar_bringup normal.launch.py` şeklindedir. Başlatma tüm görünür ROS paketlerinin kökenlerini denetler; eski paket veya bilinen eski kütüphane yolu varsa sensör süreçlerini oluşturmadan durur. `tools/racecar` komutları da aynı temiz ortamı kullanır.

Normal başlatmada motor izni ve ZED açıktır, RViz araçta kapalıdır. Klavye ayrı terminalde açılır. Motor komutları sensör/odometri/TF ve zaman aşımı korumalarından geçer; bu korumalar kaldırılmadı. Haritalama ve navigasyon ayrı launch modlarıdır.

IMU başlangıcı kimlik doğrulamasını yapılandırmadan önce yapar; başlangıç zamanı 100 ms, çalışma zaman aşımı mevcut profile göredir. Eski pySerial ile uyumlu DTR/RTS ve akış kontrolü ayarları kullanılır. Hatalarda aşama/başlık baytları yazılır. Bu sürümün araçta doğrulanması beklenir.

Bilinen SHA256 ile birebir eşleşen LiDAR SDK kaynağı kopyalanırsa, yalnız yeni kopyadaki `openChannelAndBind` değişken gölgelemesi düzeltilir. Böylece kanal açma hatası üst kata kaybolmadan iletilir. Başka SDK sürümü otomatik yamalanmaz; sonuç `STANDALONE.json` içinde kayıtlıdır. Bu yazılım düzeltmesi USB/UART arızasının giderildiği anlamına gelmez.

Komutları tek tek açıklayan ana talimat: `docs/TEMIZ_WS_KURULUM.txt`. Test kaynakları vardır ancak bu dağıtım için hiçbir test veya derleme çalıştırılmadı. Eski sürümün geçmiş test başarıları bu dağıtıma atfedilemez.
