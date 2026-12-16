# Racecar bringup

Bu paket TX2 kaynak dağıtımının başlatma ve operatör katmanıdır. Kendi başına sensör veya motor sürücüsü değildir. Yüksek frekanslı komut ve IMU işlemleri `racecar_control` ve `racecar_sensors` C++ paketlerindedir.

`config/vehicle.yaml` araç geometri ve kalibrasyonunun tek kaynağıdır. `config/nav2.yaml` dengeli, `nav2_quality.yaml` daha yoğun lokalizasyon profilidir. Başlatma sırasında footprint, dönüş yarıçapı ve hız sınırları araç dosyasından türetilir. `hardware`, `mapping`, `navigation` modları aynı donanım zincirini kullanır; bunlardan yalnız biri aynı anda çalıştırılır.

Kurulum ve komut açıklamaları dağıtımın kökündeki `docs/KULLANIM.txt`, mimari ve TF sahipliği `docs/MIMARI.md` dosyasındadır. Eski kaynakların üzerine kopyalayarak kurmayın. Ayrı çalışma alanını hazırlayan `tools/prepare_workspace.py` ve komutları doğru ortamda açan `tools/racecar` kullanılmalıdır.
