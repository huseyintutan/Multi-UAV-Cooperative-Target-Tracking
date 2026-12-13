# Eski diyagramlar (bitirme çalışması, 2024)

İlk tasarımı gösterirler; güncel akış README'deki "tracking chain" diyagramındadır.

| Dosya | Ne gösteriyor | Bugün |
|---|---|---|
| `finaldiagram.png` | Her MIUS'ta LIDAR + derinlik kamerası, EKF, istatistiksel füzyon | LIDAR ve derinlik kamerası bu mesafelerde işe yaramadığı için EO/IR + lazer ile değiştirildi; füzyon Covariance Intersection ve merkezi filtre |
| `miusekf.png`, `tfxekf.png` | GPS + IMU ile MIUS'un kendi konumu için EKF | Ayrı GPS/IMU filtresi yok; GPS hatası (gürültü + sapma) hedef filtresinde hesaba katılıyor |
| `diagrammm.png` | Telemetri: sensör verisi, UDP, Flask, arayüz | Hâlâ geçerli; README'deki mimari diyagramında güncel hâli var |
| `test.drawio` | Yukarıdakilerin draw.io kaynağı | |

Not: `web diagram` dosyası `diagrammm.png` ile aynıydı, silindi.
