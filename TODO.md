# Proje Notları ve TODO

Son güncelleme: 20 Aralık 2026.

## 1. Projenin amacı

Üç insansız hava aracı (MIUS), hareket eden başka bir uçağı (TF-X) izliyor.
Amaç, üç araçtan gelen veriyi birleştirerek hedefin konumunu tek bir aracın
yapabileceğinden daha doğru hesaplamak.

Proje, İTÜ Uçak Mühendisliği bitirme çalışması olarak 2024'te teslim edildi
(UCK4901-UCK4902). Dogfight Sandbox simülatörü üzerine kurulu.
Buradaki liste, teslimden sonraki geliştirme içindir.

### Hedeflenen akış
Orijinal diyagramlar: `docs/eski_diyagramlar/` (`miusekf.png`, `finaldiagram.png`). Güncel akış README'de.

1. Her MIUS, GPS ve IMU ile **kendi** konumunu ve yönelimini hesaplar.
2. Her MIUS, EO/IR kamera (yan ve yükseliş açısı) ve lazer mesafe ölçer ile **hedefi** ölçer.
3. Her MIUS bu ölçümlerden hedef için bir tahmin üretir (EKF).
4. Üç tahmin Covariance Intersection ile birleştirilir.
5. Uçaklar hedefi bu sonuca göre takip eder.

Ayrıntılar: `docs/tasarim_onerisi.md`. Orijinal diyagramlar
LIDAR ve derinlik kamerası gösterir. Örnek uçuştaki mesafelerde bu ikisi işe yaramadığı için çıkarıldı.

### Şu anki durum
| Adım | Durum |
|---|---|
| Simülasyon, 3 MIUS ve 1 TF-X | Çalışıyor |
| Telemetri, panel, kayıt, tekrar oynatma, grafik | Çalışıyor |
| 1-2: Sensörler | Çalışıyor, simülatörde denendi |
| 3: Filtre (IMM, GPS sapması, yeniden başlatma) | Çalışıyor, simülatörde denendi |
| 4: Füzyon | Çalışıyor, simülatörde denendi |
| Uçuş modeli (6 serbestlik derecesi, rüzgâr, türbülans) | `--six-dof` ile; simülatörde denendi, uçak verileri tahmini |
| 5: Takip | Hedefle dönen formasyon; varsayılan gerçek konum; `--follow` ile hedef için tahmin, kendisi için GPS konumu; simülatörde denendi |
| Simülatör içi kod (`source/mius_ai.py`) | Sandbox'tan ayrıldı; simülatörde denendi |

### Sıradaki adımlar
1. Boş kütle, atalet ve aerodinamik tablolar için uçak tipine özgü deney verisi gerekiyor. [Kaynaklar ve varsayımlar](docs/aircraft_sources.md).
2. Yeni formasyonu farklı rota tohumları ve hava koşullarında değerlendir. Manevralarda ortak görüş süresi azaldı.

### 20 Aralık kontrolleri
- [x] Üç uçuşta beş sensör tohumu ile CV ve IMM karşılaştırıldı. [Sonuçlar ve mesafeler](docs/profile_results.md).
- [x] Kalkış kütlesi, yük, atalet ve aerodinamik tablolar için fiziksel tutarlılık denetimi eklendi.
- [x] İniş takımı animasyonları için eksik sahne izleri eklendi. Çarpışma kutularının eski düğüm referansları düzeltildi.
- [x] Windows x64 Python 3.12 için yerel Harfang paketi `tools/windows_setup.py` ile hazırlanıyor. `pip check` geçti.
- [x] Ağ istemcisinin bağlantısı kapanınca sunucu kısmi paket beklemeyi bırakıyor. Başlatıcı alt süreçlerin kapanmasını bekliyor.
- [x] Üç MIUS'lu gemi kalkışında ilk dönüşler birbirine çok yakındı. Kalkış komutları artık 2, 8 ve 14 saniye gecikmeli.

## 2. Sistem nasıl işliyor

1. `start.py` önce sunucuyu, sonra simülatörü açar.
2. Simülatör `source/scripts/network_mission_config.json` dosyasını okur,
   uçakları gemilere yerleştirir.
3. `client_sample.py` TCP 50888 üzerinden simülatöre bağlanır. TF-X'i kaldırır
   ve otopilota verir, MIUS'ların yapay zekâ kontrolünü açar.
4. Her uçak saniyede 20 kez durumunu UDP 1234'e gönderir (`telemetry.py`).
5. `server.py` bu veriyi `recordings/` klasörüne kaydeder ve panele sunar.
6. Panel `http://127.0.0.1:8181` adresinden saniyede yaklaşık 5 kez güncellenir.
7. Simülatör penceresi kapanınca hepsi kapanır.

### Dosyalar
| Dosya | Görevi |
|---|---|
| `start.py` | Hepsini birlikte başlatır |
| `source/main.py`, `master.py`, `states.py` | Simülatörün ana döngüsü, kameralar, menü |
| `source/Physics.py` | Sandbox'ın basit uçuş fiziği (varsayılan) |
| `source/environment.py` | Atmosfer (USSA 1976), yerçekimi (WGS84), rüzgâr, Dryden türbülansı |
| `source/six_dof.py`, `aircraft.json` | 6 serbestlik dereceli model ve uçak verileri |
| `source/flight_control.py` | Bu modelin otopilotu ve kumandası |
| `source/flight_link.py` | Modelin simülatöre bağlanması, Monte Carlo dağılımları |
| `source/pursuit_report.py` | Kayıtlarda takibin ne kadar iyi olduğu |
| `source/Machines.py` | Uçak sınıfları |
| `source/MachineDevice.py` | Uçak cihazları: otopilot, yapay zekâ, hedefleme (sandbox'taki ile aynı) |
| `source/mius_ai.py` | Projeye özel yapay zekâ: telemetri, formasyonda takip (`Machines.py` bunu kullanır) |
| `source/telemetry.py` | Telemetri paketleri ve koordinat dönüşümü |
| `source/server.py` | Veri alma, kayıt, panel sunucusu |
| `source/replay.py` | Kayıt okuma ve oynatma |
| `source/plot_flight.py` | Kayıttan CSV ve grafik |
| `source/scenario.py`, `source/scenarios/` | Senaryo biçimi, denetimi ve örnekler |
| `run_batch.py` | Senaryoları penceresiz, arka arkaya uçurup kaydeder |
| `source/flight.py` | Senaryoyu simülatörün içinde uçurur |
| `source/sensors.py`, `sensors.json` | Kayıttan sensör ölçümü üretme |
| `source/ekf_module.py` | Hedef takip filtresi (IMM-EKF, GPS sapması Schmidt-Kalman ile) |
| `source/fusion.py`, `source/evaluate.py` | Füzyon ve gerçek değerle karşılaştırma |
| `source/tracking.py` | Simülasyon sırasında canlı tahmin |
| `source/pursuit.py` | MIUS'ların takip komutları |
| `source/split_view.py` | Ekranı dörde bölüp dört uçağı birden gösterme (F4) |
| `network_client_example/client_sample.py` | Uçuş betiği |
| `tests/` | Otomatik testler |

### Koordinatlar ve birimler
- Simülatörde `x` doğu, `y` yukarı, `z` kuzey. Birim metre.
- Yön (heading) derece, kuzey 0, doğu 90.
- Simülatörün içinde hız m/s, telemetride km/h.
- Enlem ve boylam temsilî. Simülatörün başlangıç noktası gerçek bir yere denk gelmiyor.

### Bir kayıt satırında ne var
`recordings/*.jsonl` dosyasında her satır bir uçağın bir andaki durumudur:
`t`, `id`, `model`, `side`, `sim_time`, `position`, `latitude`, `longitude`,
`altitude`, `speed_kmh`, `heading`, `pitch`, `roll`, `yaw_rate`.
Hepsi gerçek değerdir, ölçüm değildir. `t` kayıt zamanı, `sim_time` simülasyon zamanıdır.
İki uçuşu karşılaştırırken `sim_time` kullan.
İlk satır başlıktır: `{"header": {"scenario", "version", "created"}}`. Başlığı olmayan eski kayıtlar da açılır.

## 3. Yapılacaklar: algoritma

Tasarım `docs/tasarim_onerisi.md` dosyasında. Sırayla yapılacak; 1-3 sistemi bozmaz,
4-5 simülatörde denenmeli. Gürültü ve menzil değerleri başlangıç kabulüdür.

### 1. Sensör modelleri (`source/sensors.py`)
- [x] Kayıttan ölçüm üret: IR (0,5 mrad, 20 km), EO (0,3 mrad, 10 km), lazer (5 m, 8 km, 1 Hz).
- [x] EO ve IR için görüş alanı sınırı (ilk kabul ±60°).
- [x] Kendi konumu ve yönelimi için GPS + IMU hatası (ilk sürüm 3 m bağımsız, şimdi 1 m + 3 m yavaş sapma; 0,1°).
  Ayrı GPS/IMU filtresi yok.
- [x] Değerler ayar dosyasından değişsin, gürültü tohumu verilebilsin, testleri olsun.

### 2. Filtre (`source/ekf_module.py`)
- [x] Yeniden yazıldı: durum `[x, y, z, vx, vy, vz]`, açı ve mesafe ölçümü. `filterpy` yerine doğrudan numpy.
- [x] Açı farklarını ±180°'de sar. İlk lazer ölçümü veya iki araçtan açı kesişimi ile başlat.
- [x] Testlerini yaz.
- [x] IMM (sabit hız + koordineli dönüş). Yapay dönüşlü uçuşta 15°/s'de hata 15 m'den 7 m'ye iniyor; varsayılan model bu.

### 3. Füzyon ve değerlendirme (`source/fusion.py`, `source/evaluate.py`)
- [x] Üç EKF sonucunu Covariance Intersection ile birleştir.
- [x] Karşılaştırma için tüm ölçümleri alan merkezi EKF.
- [x] Tek araç, üç araç (CI) ve merkezi EKF: konum ve hız RMSE'si, NEES, en az 20 tohum. Projenin asıl iddiası bu.
- [x] Yalnız açı ve açı + lazer durumlarını ayrı raporla.
- [x] Yalnız açı durumunda ana yöntem merkezi EKF, lazerle CI. Canlı tahmin buna göre kendisi seçiyor.
- [x] GPS hatası: 1 m beyaz + 3 m yavaş sapma (Gauss-Markov, τ = 600 s). Filtre sapmayı Schmidt-Kalman ile taşıyor;
  sapmayı bilmeyen filtrede NEES 11-23, şimdi 1,4-2,4 (`docs/sonuclar.md`).
- [x] `run_batch.py` ile diğer senaryolar kaydedilip değerlendirildi (5 tohum, `docs/sonuclar.md`).

### 4. Panel ve kayıt
- [x] Ölçüm, tahmin ve gerçek değeri ayrı göster (kayda `measurement`, `estimate`, `guidance` alanları eklendi).
- [x] Panele füzyon sonucu için yer ekle.
- [x] README'deki durum tablosunu güncelle.

### 5. Takip
- [x] `update_IA_fight` `--follow` ile hedefin gerçek konumu yerine tahmini kullanıyor. Kullanılabilir tahmin yokken (1σ > 500 m veya hiç yok) gerçek konuma döner.
- [x] 6, 7 ve 8 numara bağımlılığı kaldırıldı, formasyondaki yer uçak adından geliyor (`source/pursuit.py`).
- [x] Canlı pencerede varsayılan ve `--follow --passive` uçuşları `--no-browser` ile denendi.
  `--follow` daha önce denenmişti. İlk pasif denemede kalkış başarısız oldu.
  Ağ istemcisinin fizik adımı sabitlenince tekrarında TF-X 600 m'ye ulaştı.
- [x] `air_turns` kayıtlarında her MIUS 119,90 s içinde lazerli 1,65 s, pasif 2,35 s gerçek konumu kullandı.
- [x] `--follow` ile MIUS kendi konumu için de GPS ölçümünü kullanıyor (`pursuit.own_position`).

## 4. Yapılacaklar: yazılım ve depo

- [ ] `.git` klasörü 684 MB. Derlenmiş dosyalar takipten çıktı ama geçmişte duruyor. Küçültmek geçmişi yeniden yazmayı gerektirir, önce yedek al.
- [x] README'ye `air_reactive` telemetrisinden oluşturulan uçuş GIF'i eklendi.
- [x] Yeni akış diyagramı README'de (Mermaid). Eski diyagramların açıklaması `docs/eski_diyagramlar/README.md`.
- [x] Eski diyagram dosyaları `docs/eski_diyagramlar/` altına taşındı; `diagrammm.png` ile aynı olan `web diagram` silindi.
- [x] Linux'ta simülatörsüz kısım denendi: testlerin hepsi Python 3.13 ile geçiyor.
- [ ] Simülatörü Linux/macOS'ta dene. `harfang` pip'te yalnız Windows için hazır paket veriyor; diğerlerinde kaynaktan
  derleme ya da harfang sürümlerindeki SDK arşivi gerekir.
- [x] `harfang` 3.2.7 değerlendirildi: 3.2.6'da `CaptureTexture` imzası değişti (projede kullanılmıyor) ve
  `GetPixelRGBA` düzeltildi (`tools.py` arazi yüksekliğini bununla okuyor); 3.2.7 yalnız alan derinliği efekti ekliyor.
- [x] Harfang 3.2.7 kuruldu. Penceresiz kalkış, tepkili uçuş, 6-DOF ve canlı uçuş denendi. Arazi yüksekliği ayrıca karşılaştırılmadı.

### Geliştirme fikirleri
Öncelik sırasıyla:

- [x] **Otomatik test:** `.github/workflows/tests.yml` GitHub'da çalışıyor.
- [x] **Kod ayrımı:** Projeye özel yapay zekâ `source/mius_ai.py` içinde, `MachineDevice.py` sandbox'taki ile aynı.
  `Machines.py`'de iki satır farkı var (import ve cihazın oluşturulması). Hata ayıklama `print`'leri kaldırıldı.

### Hareket ve takip algoritmaları: fikirler
Kod bugün şöyle: hedef için IMM (sabit hız + yatay koordineli dönüş), üç araç arasında CI veya merkezi filtre;
takipte her MIUS hedefin arkasında, onunla dönen bir noktayı tutar; yetişemiyorsa en yüksek hızda kesişme rotası uçar.
Her grup kendi içinde öncelik sırasında. Çoğu, simülatörden kayıt alındıktan sonra anlam kazanır.

**Hedef hareket modeli ve filtre**
- [ ] IMM ayarlarını (mod süreleri, süreç gürültüleri) `run_batch.py` kayıtlarıyla seç; şimdiki değerler başlangıç kabulü.
- [ ] Ölçüm kapısı (Mahalanobis gating): beklenmedik büyük artıklı ölçümü at. Şu an her ölçüm kabul ediliyor.
- [x] İz kaybı ve yeniden başlatma: 10 s ölçüm yoksa ya da filtre ıraksadıysa silinip baştan başlıyor (`TargetTracker.healthy`,
  `Fusion._drop_lost`). Öncesinde `air_turns` uçuşunda canlı tahmin çöküyordu.
- [ ] IMM'e üçüncü mod: tırmanırken dönüş veya sabit ivme (Singer). `air_turns` senaryosu irtifa da değiştiriyor.
- [ ] Yalnız açıyla tek araç filtresi ıraksıyor, CI bu yüzden pasif durumda işe yaramıyor. Menzil parametreli EKF
  (birkaç menzil varsayımıyla paralel filtre), UKF veya modifiye kutupsal koordinatlar dene.
- [ ] Açı sensörlerinde ve IMU yöneliminde sabit sapma (montaj hatası); GPS sapması gibi "consider" durum olarak.
- [ ] Ölçüm gecikmesi ve sırası bozuk ölçümler (OOSM); araçlar arası veri gecikmesi ve paket kaybı.
- [ ] Değerlendirme için RTS düzleştirici: uçuş sonrası en iyi kestirim, filtre hatasını ayırmaya yarar.

**Füzyon**
- [ ] CI çok temkinli. Inverse Covariance Intersection (ICI) veya ortak bilgiyi izleyen kanal filtresi dene.
- [ ] Ölçüm göndermek ile tahmin göndermek arasında bant genişliği / doğruluk karşılaştırması.

**Takip ve güdüm (`source/pursuit.py`)**
- [x] Formasyon noktası hedefin kendi eksenlerinde ve dönüşü hesaba katıyor.
- [x] Öncülü takip: hedefin hızı hesaba katılıyor, uzaktan kesişme rotası uçuluyor.
- [x] Hız 250/500 aç-kapa yerine boşluğa ve frenleme payına göre.
- [x] Hedef sensörün görüş alanında tutuluyor (burundan en çok 50°).
- [ ] Gözlenebilirliğe göre yerleşim: yalnız açıda doğruluk bakış doğrultularının kesişme açısına bağlı.
  MIUS'ları geometriyi iyileştirecek şekilde yay (ör. GDOP veya Fisher bilgisini en iyileyen açılar).
- [x] Hedef kaybolunca 20 s son tahmin izleniyor, gerçek konuma ancak ondan sonra dönülüyor. Ayrı arama düzeni yok.
- [ ] Sensör yönetimi: hangi MIUS'un lazer kullanacağına geometri ve belirsizliğe göre karar ver.
- [x] MIUS'lar 950 m içinde uzaklaşmaya başlıyor. Komşu formasyon noktaları arasında 150 m irtifa farkı var.
- [x] Kapalı döngü ölçütleri (`source/pursuit_report.py`): görüş süresi, uzaklıklar, tahmin hatası.

### Kaçan ve takip eden uçak: ayrı davranışlar
TF-X sabit rota veya manevra profili kullanıyor. MIUS'ların hepsi aynı kuralla formasyon tutuyor.

**Kaçan uçak (TF-X)**
- [x] `air_random` ile tohumlu zikzak, hız ve irtifa değişimi.
- [x] `air_reactive` ve `evader.py` ile 10–18 saniyede bir en yakın MIUS'un gerçek konumuna göre dik dönüş ve alçalma komutu.
- [ ] Sensörden kaçma: MIUS'ların görüş alanından ve lazer menzilinden çıkmaya çalışma.
- [x] Uçuş zarfı sınırları (`--six-dof`): yük faktörü, hücum açısı, Mach, motor gücü.
- [x] Düz, manevralı ve tepkili senaryolar için `evaluate.py <klasör> --compare` ile ayrı rapor.
- [x] CV ve IMM, üç simülatör kaydında ortak zamanlarda karşılaştırıldı (beş sensör tohumu).

**Takip eden uçaklar (MIUS)**
- [ ] Roller: biri öncü (lazer, yakın takip), ikisi kanat (açıyla ölçüm, geometri için yanlara açılır).
  Roller duruma göre değişebilsin (ör. öncü görüşü kaybederse).
- [ ] Hedef manevra yapınca tepki: tahmin edilen dönüş yönüne göre içten kesme, dışarıda kalan ise geniş tutar.
- [ ] Görüş kaybında davranış: son tahmine ve belirsizliğine göre arama (spiral veya sektör tarama).
- [ ] MIUS'ların da bir uçuş zarfı var (hız, dönüş): hedef daha çevikse kovalamak yerine önünü kesmeye çalışsın.
- [ ] Yukarıdaki "Takip ve güdüm" maddeleri (formasyonun hedef ekseninde olması, öncülü takip, hız denetimi,
  görüş alanı, gözlenebilirliğe göre yerleşim) bu rollerin temeli.

## 5. Tamamlananlar

- [x] Tek komutla başlatma ve temiz kapanış
- [x] Enlem ve boylamın ters yazılması düzeltildi
- [x] Aynı verinin dört kez gönderilmesi düzeltildi
- [x] Yeni panel: harita, grafikler, bağlantı durumu, yakınlaştırma
- [x] Uçuş kaydı, tekrar oynatma, CSV ve grafik çıktısı
- [x] Dört bölmeli ekran: F4 ya da `python start.py --split`; uçuşu değiştirmiyor
- [x] F2 ve F3 ile kamera ve uçak değiştirme, füzesiz görev seçeneği
- [x] Tekrarlanabilir uçuş (`python start.py --repeatable`): iki uçuş karşılaştırıldı, ilk 100 saniyede konum farkı 0
- [x] Senaryo dosyaları: başlangıç konumu, hız ve TF-X rotası `source/scenarios/` içinde, 3 örnek
- [x] Penceresiz toplu uçuş (`run_batch.py`): 100 saniyelik uçuş yaklaşık 15 saniyede, pencereli uçuşla karşılaştırıldı
- [x] Kayıt başlığı: her kaydın ilk satırında senaryo adı, tarih ve kod sürümü
- [x] Kayıt listesi: panelden kayıt açma ve canlı görünüme dönme
- [x] Panelde 3B görünüm: döndürme, yakınlaştırma, yerdeki gölge ve irtifa çizgileri
- [x] TF-X'in havada açık kalan iniş takımı düzeltildi (`flight.stop_gear_animations`)
- [x] 6 serbestlik dereceli uçuş modeli, rüzgâr ve türbülans, Monte Carlo (`--six-dof`, `--weather`, `--runs`)
- [x] Python 3.12 ile yerel `.venv` ortamı kuruldu. 131 test için `.venv\Scripts\python.exe -m pytest tests -q`.
- [x] Lisans GPL v3 olarak düzeltildi (sandbox bu lisansla dağıtılıyor)

## 6. Komutlar

```bash
python start.py                                                        # hepsini başlat
python start.py --repeatable                                           # her seferinde aynı uçuş
python start.py --scenario air_turns                                   # senaryo uçur
python start.py --follow                                               # MIUS'lar tahmini takip eder
python start.py --split                                                # dört uçak aynı ekranda
python start.py --scenario air_weave --split --six-dof --weather light # gerçekçi model, rüzgârlı
python run_batch.py --six-dof --weather moderate --runs 10             # Monte Carlo
python start.py --passive                                              # lazersiz, yalnız açı
python run_batch.py                                                    # tüm senaryolar, penceresiz
pip install pytest && pytest tests                                     # testler

cd source
python server.py --replay ../docs/sample_flight.jsonl                  # örnek uçuşu izle
python plot_flight.py ../docs/sample_flight.jsonl ../out               # CSV ve grafik
python evaluate.py ../docs/sample_flight.jsonl ../out                  # filtre ve füzyon hataları
python evaluate.py ../docs/sample_flight.jsonl ../out --model cv       # IMM yerine sabit hız
python evaluate.py ../docs/sample_flight.jsonl ../out --ignore-gps-bias  # GPS sapmasını bilmeyen filtre
```

## 7. Kaynaklar

- Roger Labbe, *Kalman and Bayesian Filters in Python* (ücretsiz, `filterpy` yazarından)
- Bar-Shalom, Li, Kirubarajan, *Estimation with Applications to Tracking and Navigation*
- Dogfight Sandbox: https://github.com/harfang3d/dogfight-sandbox-hg2
