# Algoritma tasarımı (onaylandı, 13 Aralık 2026)

## 1. Önce bir bulgu: eski sensör seti bu mesafelerde çalışmaz
`docs/sample_flight.jsonl` kaydında MIUS ile TF-X arasındaki mesafe:

| Mesafe | Uçuş örneklerinin oranı |
|---|---|
| 50 m altı (derinlik kamerası) | %0 |
| 500 m altı (küçük LIDAR) | %2,9 |
| 2 km altı | %42,8 |
| 8 km altı | %66 |
| 20 km altı | %100 |

Menzil sınırları yaklaşık kabullerdir. Öneri: derinlik kamerasını ve LIDAR'ı çıkarıp EO/IR tareti modellemek.

## 2. Sensörler
Değerler veri sayfasından değil, benim başlangıç kabulümdür. Hepsi ayar dosyasından değiştirilebilir olacak.

| Sensör | Ölçtüğü | Gürültü (1σ) | Menzil | Hız |
|---|---|---|---|---|
| IR (IRST) | yan açı, yükseliş açısı | 0,5 mrad | 20 km | 20 Hz |
| EO kamera | yan açı, yükseliş açısı | 0,3 mrad | 10 km | 20 Hz |
| Lazer mesafe ölçer | mesafe | 5 m | 8 km | 1 Hz |
| Kendi konumu (GPS+IMU) | konum / yönelim | 1 m beyaz + 3 m yavaş sapma (τ = 600 s) / 0,1° | - | 20 Hz |

- EO ve IR görüş alanı: burun yönüne göre sınırlı bir koni (ilk kabul ±60°). Dışında ölçüm yok.
- Kendi durumu için ilk sürümde ayrı GPS/IMU EKF'i yok, doğrudan hatalı konum ve yönelim üretilir. Ayrı filtre sonraki adım.
- GPS hatası: her örnekte yeni beyaz gürültü + araç başına yavaş değişen sapma (Gauss-Markov). Filtre sapmayı
  tahmin etmez, belirsizliğini ve tahminle korelasyonunu taşır (Schmidt-Kalman).
- Henüz yok: gecikme, saat kayması, açı sensörlerinde sapma, hava koşulları.

## 3. Filtre
- Durum: hedefin konumu ve hızı `[x, y, z, vx, vy, vz]`, simülatör eksenlerinde; IMM'de dönüş hızı da var.
  Her aracın GPS sapması "consider" durum olarak eklenir (tahmin edilmez, belirsizliği taşınır).
- Hareket modeli: IMM (sabit hız + yatay düzlemde koordineli dönüş, dönüş hızı durumda). Sabit hız tek başına
  `model="cv"` ile seçilebilir. Karşılaştırma `docs/sonuclar.md` içinde.
- Ölçüm modeli: yan açı, yükseliş açısı, varsa mesafe. Açı farkları ±180°'de sarılır.
- Başlatma: ilk lazer ölçümü, ya da iki araçtan açı kesişimi.
- `ekf_module.py` yeniden yazılır (`predict` ve `update` ayrı). İlk sürüm `filterpy` kullanıyordu; GPS sapması için
  Schmidt-Kalman (sapmalar "consider" durum) gerektiğinden filtre artık doğrudan numpy ile yazılı.

## 4. Füzyon
- Ana yöntem: her MIUS kendi EKF'ini çalıştırır, sonuçlar **Covariance Intersection** ile birleştirilir. Diyagramdaki yapıyla aynıdır ve tahminler arasındaki bilinmeyen korelasyona karşı güvenlidir.
- Karşılaştırma için: tüm ölçümleri alan tek merkezi EKF.

## 5. Değerlendirme
Tek araç, üç araç (CI) ve merkezi EKF için konum ve hız RMSE'si, ayrıca tutarlılık testi (NEES). Her senaryo en az 20 farklı gürültü tohumu ile.

Filtresiz, tek anlık geometriden kaba tahmin (yukarıdaki açı ve mesafe kabulleri, medyan konum hatası):

| Ölçüm | Tek araç | Üç araç |
|---|---|---|
| Yalnız açı | çözülemez | 136 m |
| Açı + lazer (8 km içinde) | 10,4 m | 6,5 m |

Sonuç: üç aracın asıl farkı pasif (yalnız açı) durumda görünür. İki durumu da raporlamayı öneriyorum. Uzakta üç aracın bakış doğrultuları neredeyse paralel olduğu için hata büyüktür.

## 6. Kodlama sırası
1. `source/sensors.py`: kayıttan ölçüm üretir. Simülatör gerekmez, tekrarlanabilir, test edilebilir.
2. `source/ekf_module.py`: filtre ve testleri.
3. `source/fusion.py` ve `source/evaluate.py`: CI, merkezi EKF, tablo ve grafik.
4. Panel ve kayıt: ölçüm, tahmin ve gerçek ayrı.
5. Takip: `update_IA_fight` gerçek konum yerine füzyon sonucunu kullanır (açılıp kapatılabilir). 6/7/8 numara bağımlılığı da burada düzeltilir.

1-3 sistemi bozmaz. 4-5 simülatörde denenmelidir.

## Kararlar
1. LIDAR ve derinlik kamerası çıkarıldı.
2. Füzyon: Covariance Intersection, karşılaştırma için merkezi EKF.
