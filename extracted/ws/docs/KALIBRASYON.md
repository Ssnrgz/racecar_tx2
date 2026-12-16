# Araç üzerinde ölçüm ve kabul

Bu işlem araçta henüz yapılmadı. Her aşamada yeni sonuçları `data/runs` altında tarihli bir kayıtla saklayın. Fotoğraf cetvel yerine kullanılmadı; aşağıdaki varsayımları doğrulamadan otonom sürüş kabulü tamamlanmış değildir.

| Parametre | Şimdiki değer | Durum |
|---|---:|---|
| Aks mesafesi | .33 m | Kullanıcı ölçümü |
| Ön iz genişliği | .25 m | Teker merkezi aralığı olarak yorumlandı |
| Toplam boy | .55 m | Kullanıcı ölçümü |
| Lastikler dahil dış genişlik | .40 m | Geçici |
| Arka aks merkezinden en arka uç | .11 m | Geçici |
| Ön aks önündeki çıkıntı | .11 m | Boydan türetildi |
| Sanal bisiklet direksiyon sınırı | .42 rad | Kalibrasyon gerekir |
| ERPM / hız | 3850 | Önceki dosyadan; ölçülmeli |
| Servo merkez / kazanç | .57 / −1.0 | Önceki dosyadan; ölçülmeli |
| Lazer x y z yaw | .15 0 .10 π | Önceki dosyadan; ölçülmeli |
| IMU x y z yaw | −.10 .04 .10 0 | Önceki dosyadan; ölçülmeli |

1. Tekerlekler havadayken mevcut fiziksel durdurma yöntemini ve VESC haberleşme zaman aşımını doğrulayın. USB çıkarma veya sürücü sürecinin kilitlenmesi halinde firmware'in motoru durdurduğu görülmeli. Yazılımdaki watchdog tek başına donanım koruması değildir.
2. `ls -l /dev/serial/by-id/` ile IMU, LiDAR ve VESC'yi eşleştirin; varsa kalıcı bağlantıları `vehicle.yaml` içindeki portlara yazın. ttyUSB0/1 sırası her açılışta değişebilir. LiDAR baud/scan_mode değerleri eski dosyadan geldi; fotoğraf model doğrulaması sağlamaz.
3. Arka aks merkezi referans alınarak lastiklerin en dış eni, gerçek tampon uçları ve sensör merkezlerini ölçün. Gövde ve kablo çıkıntıları dahil footprint'i güncelleyin. Lazerin önündeki duvarın RViz'de x+ tarafında görünmesini doğrulayın; lazer yaw π varsayımı yanlışsa düzeltin. Çerçeve ve yazılımsal eksen remap'ini iki kez uygulamayın.
4. Motor kapalı gözlemde IMU'yu sabit tutun; gyro_cal ≥ 2 olmalı. Durgunken gyro z sıfıra yakın, toplam ivme yaklaşık 9.81 m/s² olmalı. Aracı üstten bakarak sola döndürün: base_link'e çevrilmiş gyro z pozitif olmalı. EKF yalnız gyro z kullandığı için manyetik yaw'ın düzgün görünmesi tek başına yeterli değildir.
5. Tekerlekler havadayken düşük hızlı manuel komutta w ileri, s geri, a sol, d sağ olmalı. İşaret yanlışsa ilgili VESC kazancını düzeltin. Servo merkezi düz sürüşü vermeli, uç değerlerde mekanik dayama zorlanmamalı. `.42 rad`, tek ön teker açısı değil eşdeğer bisiklet model açısıdır.
6. Güvenli düz zeminde ölçülmüş kısa mesafe boyunca yavaş sürün. Teker odometrisinde gidilen mesafeyi yer ölçümüyle karşılaştırın. Offset sıfırken yeni ERPM kazancı ≈ eski kazanç × odometri mesafesi / gerçek mesafe. Servo merkezini düzelttikten sonra birkaç hız/noktada tekrar ölçün. Daha sonra direksiyon açısı ve dönüş yarıçapını doğrulayın.
7. İlk denemelerde hız .10 m/s gibi daha düşük bir değere indirilebilir; manual_speed ve max_speed limitlerini tutarlı güncelleyin. Donanım duruş mesafesi ölçülmeden hız ve fren varsayımı artırılmamalı. Sensör ve komut veri kesintisinde sıfır komutun gönderildiğini ve gerçek aracın durduğunu görün.
8. Geniş bir kapalı döngü haritasında başlangıca dönüşü, duvar hizasını ve odometri/harita kaymasını kontrol edin. Sonra harita üzerindeki serbest alanda erişilebilir yönü olan tek hedef, ardından iki hedef deneyin. Dar alan veya imkânsız son yön için hedefin başarısız olması normaldir; spin açarak çözmeyin.

Her kabul kaydında tarih, imaj kimliği, ROS sürümü, firmware, ölçülen dış boyutlar, değiştirilen katsayılar, sensör yönleri, sıcaklık, CPU/RAM kaydı ve duruş denemesi sonucu bulunmalı. Şimdiki sınırlı yerel test raporu `DOGRULAMA.md` içindedir.
