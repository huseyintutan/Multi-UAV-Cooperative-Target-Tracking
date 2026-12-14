# Sonuçlar (13 Aralık 2026, IMM + GPS sapması + yeniden başlatma)

`docs/sample_flight.jsonl`, 20 gürültü tohumu. Sensör değerleri `source/sensors.json` içindeki kabullerdir.
Komut (`source/` içinden): `python evaluate.py ../docs/sample_flight.jsonl ../out`

GPS hatası artık iki parçalı: her örnekte 1 m beyaz gürültü + araç başına 3 m, yavaş değişen sapma (τ = 600 s).
Filtreler IMM (sabit hız + koordineli dönüş) ve sapmayı Schmidt-Kalman ile hesaba katıyor.

| Durum | Yöntem | Konum RMSE (m) | Medyan hata (m) | Hız RMSE (m/s) | NEES (medyan) |
|---|---|---|---|---|---|
| Açı + lazer | Tek araç (üçünün ortalaması) | 7,8 | 6,3 | 3,2 | 2,1 |
| Açı + lazer | Üç araç, CI | 5,2 | 4,5 | 2,4 | 1,4 |
| Açı + lazer | Merkezi EKF | 4,6 | 4,0 | 2,9 | 2,3 |
| Yalnız açı | Tek araç | 6203 | 1615 | 168 | 51 |
| Yalnız açı | Üç araç, CI | 23,8 | 8,3 | 27 | 1,4 |
| Yalnız açı | Merkezi EKF | 16,8 | 4,9 | 3,4 | 2,4 |

NEES medyanı 3 serbestlik derecesinde yaklaşık 2,4 olmalı (ortalaması 3). Çok büyükse filtre kendinden fazla emin.

![Konum hatası](sonuclar.png)

## Simülatör senaryoları
`run_batch.py` ile 120 s'lik kayıtlar (MIUS'lar gerçek konumu izliyor), 5 tohum, konum RMSE / medyan (m):

| Senaryo | Durum | Tek araç | Üç araç, CI | Merkezi EKF |
|---|---|---|---|---|
| `air_straight` | Açı + lazer | 11,0 / 6,3 | 4,9 / 4,0 | 4,9 / 3,9 |
| `air_turns` | Açı + lazer | 194 / 7,0 | 8,5 / 5,0 | 7,5 / 4,3 |
| `carrier_takeoff` | Açı + lazer | 8,8 / 5,8 | 5,1 / 4,2 | 4,3 / 3,7 |
| `air_straight` | Yalnız açı | 2679 / 1677 | 249 / 6,6 | 36,5 / 4,5 |
| `air_turns` | Yalnız açı | 1728 / 770 | 72,9 / 17,4 | 13,7 / 5,9 |
| `carrier_takeoff` | Yalnız açı | 3870 / 2130 | 33,5 / 9,6 | 6,2 / 3,9 |

**Dikkat:** `evaluate.py` yalnız bütün filtrelerin çalıştığı anları karşılaştırır. Bir araç hedefi 10 s'den uzun
görmezse filtresi silinir ve o süre tabloya girmez; yani sayılar görüş kaybı anlarını içermez.

**Yeniden başlatma:** 10 s ölçüm almayan ya da ıraksayan filtre (ölçümlerle üst üste 5 kez çelişen, imkânsız hız
veya dönüş hızı veren) silinir ve yeni ölçümle baştan başlar. Bundan önce `air_turns` kaydında, hedefi 39 s görmeyen
aracın filtresi ıraksıyor ve canlı tahmin 72,6. saniyede tamamen kapanıyordu.

## Takip algoritması ve uçuş modeli (14 Aralık 2026)
`--follow` ile penceresiz uçuşlar; ölçüm `source/pursuit_report.py`. "Görme", bir MIUS'un hedefi görüş alanında ve
menzilinde tuttuğu sürenin üç araç ortalaması; "kör", hiçbirinin görmediği süre. Her satır tek uçuştur.

| Senaryo | Takip | Fizik | Görme | Üçü birden | Kör | Hedefe en yakın (m) | Canlı hata medyan / %95 (m) |
|---|---|---|---|---|---|---|---|
| `air_turns` | Eski | Sandbox | %77 | %50 | %6,4 | 53 | 5,9 / 59,9 |
| `air_turns` | Yeni | Sandbox | %97 | %90 | %0,0 | 110 | 4,5 / 11,4 |
| `air_turns` | Yeni | 6 serbestlik, ses altı MIUS | %100 | %100 | %0,0 | 243 | 4,4 / 7,9 |
| `air_turns` | Yeni | 6 serbestlik, hızlı MIUS | %100 | %100 | %0,0 | 225 | 4,3 / 7,5 |
| `air_weave` | Eski | Sandbox | %79 | %44 | %0,1 | 49 | 6,5 / 28,0 |
| `air_weave` | Yeni | Sandbox | %85 | %67 | %1,4 | 151 | 6,9 / 47,5 |
| `air_weave` | Yeni | 6 serbestlik, ses altı MIUS | %100 | %100 | %0,0 | 370 | 5,0 / 10,3 |
| `air_weave` | Yeni | 6 serbestlik, hızlı MIUS | %97 | %92 | %0,0 | 161 | 5,3 / 8,6 |

Simülasyonda artık hızlı MIUS uçuyor (`source/aircraft.json`): 79 kN art yakıcılı motor, 600 kg daha ağır gövde,
1800 kg yakıt, daha az dalga sürüklemesi, en çok 1,3 Mach. **Varsayımsal bir sürümdür.** Eski değerler dosyadaki nottadır.
Hedefin 2 km yakınına üç aracın da girdiği an (`--follow`, uçuş başından itibaren):

| Senaryo | Rüzgâr | Ses altı MIUS (s) | Hızlı MIUS (s) |
|---|---|---|---|
| `carrier_takeoff` | Hafif | 174 | 105 |
| `air_turns` | Yok | 42 | 35 |

Bedeli: zikzakta MIUS'lar hedefe daha çok yaklaşıyor ve onu biraz daha az görüyor.

- Takibin kendi katkısı, aynı fizikteki eski ve yeni satırların farkıdır. Eski takip yeni fizikle uçurulmadı.
- Sandbox fiziğiyle `air_weave` hâlâ zor: hedef o modelde 60°/s'ye varan, gerçekte mümkün olmayan dönüşler yapıyor.
  Orada yeni takip daha çok görüyor, ama tahmin hatasının büyük değerleri eskisinden kötü.
- Monte Carlo (6 serbestlik, orta rüzgâr, `--follow`, `air_turns` ve `air_weave` 5'er uçuş): hızlı MIUS ile
  görme en az %96, kör süre %0, canlı hata medyanı en çok 4,6 m, %95'i en çok 10,1 m; hedefe en az 104 m,
  iki MIUS arası en az 144 m.
- Uçak verileri (`source/aircraft.json`) tahmindir; yeni fizikle alınan sayılar gerçek uçakların başarımı sayılmaz.

Aşağıdaki ve yukarıdaki diğer tablolar eski takip koduyla alınmış kayıtlardandır.

## Neyin etkisi ne
Bu tablo yeniden başlatma eklenmeden önce alındı.

Aynı uçuş ve tohumlarla, yalnız bir şey değiştirilerek (konum RMSE m / NEES):

| Durum | Yöntem | Sapmayı bilmeyen filtre | Schmidt, sabit hız | Schmidt + IMM (şimdiki) |
|---|---|---|---|---|
| Açı + lazer | Üç araç, CI | 6,0 / 11,1 | 5,8 / 1,4 | 5,2 / 1,4 |
| Açı + lazer | Merkezi EKF | 5,4 / 18,8 | 5,2 / 2,3 | 4,6 / 2,3 |
| Yalnız açı | Merkezi EKF | 16,3 / 22,5 | 18,1 / 2,4 | 16,6 / 2,4 |

- **GPS sapması:** Sapmayı bilmeyen filtre her GPS örneğini bağımsız sanıyor; hata pek değişmiyor ama NEES 11-23'e
  çıkıyor, yani bildirdiği belirsizlik gerçeğin birkaç katı küçük. Schmidt-Kalman ile NEES yeniden 1,4-2,4.
  Takipte "kullanılabilir tahmin" kararı (1σ < 500 m) bu belirsizliğe dayandığı için bu önemli.
- **IMM:** Örnek uçuşta hedef çoğunlukla düz uçuyor; yine de hata %10 civarı düşüyor.

## Dönüşte IMM (yapay uçuş)
Simülatör kaydı olmadığından, 222 m/s hızla iki kez 90° dönen bir hedef üretildi (`tests/test_tracking.py` içinde
benzeri var). Açı + lazer, merkezi EKF, 4 tohum, dönüş anları (konum RMSE m / ortalama NEES):

| Dönüş hızı | Sabit hız | IMM |
|---|---|---|
| 3°/s | 7,1 / 3,1 | 5,5 / 2,9 |
| 8°/s | 10,7 / 5,3 | 6,0 / 3,1 |
| 15°/s | 15,0 / 9,0 | 7,1 / 3,5 |

Sabit hız modeli sert dönüşte hem hata hem güven kaybediyor; IMM ikisini de düz uçuş düzeyine yakın tutuyor.

## Sınırlar
- Üç araç da hedefi kısa süre kaybedince tahmin hatası birkaç yüz metreye, bazen 1 km'nin üstüne çıkabiliyor.
- Senaryolar yalnız 5 tohumla ve birer kayıtla değerlendirildi.
- Sonuçlar ilk ortak tahminden 5 s sonra başlar (lazerle 48. s, yalnız açıyla 64. s).
- Kayıt yaklaşık 5 Hz olduğu için açı ölçümleri 20 Hz değil 5 Hz.
- Açı sensörlerinde sapma, gecikme ve saat kayması yok.

## Canlı tahmin
Örnek uçuşun paketleri `tracking.py`'ye sırayla verildiğinde (tek tohum) medyan konum hatası lazerle 5,4 m, lazersiz 6,1 m.
İlk tahmin lazerle 39. s, lazersiz 58. s'de oluşuyor; ilk 10 saniyede hata lazerle 31 m'ye, lazersiz 184 m'ye çıkabiliyor.
Bu, kaydın yeniden oynatılmasıdır, simülatörde kapalı döngü takip denemesi değildir.

## Önceki sonuçlar
İlk sürüm (sabit hız, GPS hatası her örnekte bağımsız 3 m) aynı uçuşta lazerle tek araç / CI / merkezi için
10,7 / 4,8 / 4,3 m, yalnız açıyla merkezi için 11,4 m vermişti. Sayılar doğrudan karşılaştırılamaz, çünkü
GPS hata modeli değişti: bağımsız gürültü ortalamayla küçülür, sapma küçülmez.
