# Üç uçuşta CV ve IMM karşılaştırması

## Beş sensör tohumu ile tekrar

20 Aralık 2026'da ilk deneydeki üç kayıt 0–4 tohumlarıyla yeniden işlendi.
Aşağıdaki konum RMSE değerleri metre cinsindendir. Her satırda CV ve IMM
aynı tohum için ortak zamanlarda puanlandı. Örnekler birleştirilerek
hesaplandı. [36 satırlık sonuç tablosu](profile_comparison.csv) örnek sayılarını,
hız hatasını, medyanları ve NEES değerlerini de içeriyor.

| Senaryo | Yalnız açı, merkezi CV | Merkezi IMM | Açı ve lazer, CI ile CV | CI ile IMM |
|---|---:|---:|---:|---:|
| air_straight | 4,96 | 4,78 | 4,61 | 4,25 |
| air_random | 6,28 | 7,53 | 7,77 | 13,27 |
| air_reactive | 7,50 | 8,53 | 11,44 | 17,54 |

Düz uçuşta IMM, manevralı uçuşlarda CV daha düşük hata verdi. Burada yalnızca
sensör gürültüsü değiştirildi. Her senaryoda tek rota kullanıldığı için sonuçlar
başka manevralara genellenemez. Bu kayıtlar formasyon mesafeleri değiştirilmeden
önce alındı.

## İlk deney

19 Aralık 2026, Windows, Python 3.12, Harfang 3.2.5, standart fizik,
`--follow`, 90 saniye. Üç senaryoda başlangıç durumları aynı.
Üretilen manevralarda tohum 42. Kayıtlar üzerinde sensör ölçümleri
tek tohumla (0) yeniden üretildi. Her iki filtre aynı ölçümleri kullandı.
İlk ortak kestirimden sonraki 5 saniye puanlamaya katılmadı.

Tablo, konum hatalarının karelerinin ortalamasının karekökünü (RMSE) metre cinsinden gösteriyor.

| Senaryo | Yalnız açı, merkezi CV | Merkezi IMM | Açı ve lazer, CI ile CV | CI ile IMM |
|---|---:|---:|---:|---:|
| air_straight | 7,40 | 7,27 | 6,35 | 5,78 |
| air_random | 7,81 | 8,74 | 7,81 | 13,11 |
| air_reactive | 8,56 | 9,28 | 11,64 | 17,82 |

Bu tabloda canlı sistemin her ölçüm türünde tercih ettiği yöntem gösteriliyor.
Tepkili uçuşta yalnız açıyla CI kullanıldığında CV 77,51 m, IMM 44,75 m
hata verdi. Her ikisi de aynı kayıttaki merkezi filtrenin gerisinde kaldı.
Tek tohumla hangi modelin genel olarak üstün olduğu söylenemez.
Kayıtları yeniden değerlendirmek, model değiştiğinde uçuş rotasının nasıl
değişeceğini ölçmez.

## Takip sırasında gerçek konum kullanımı

13 Aralık tarihli `duzeltme_follow` ve `duzeltme_follow_passive` klasörlerindeki
`air_turns.jsonl` kayıtlarında her MIUS için 119,90 s etiketli süre vardı.
Gerçek konum lazerli uçuşta 1,65 s (%1,38), pasif uçuşta 2,35 s (%1,96)
kullanıldı. Her iki kayıtta da araç başına iki mod değişikliği oldu.

## Formasyon mesafeleri

20 Aralık 2026'da Harfang 3.2.7 ile 90 saniyelik üç yeni `--follow`
uçuşu kaydedildi. Yatay formasyon noktaları 2.600–2.900 m geriye,
kanatlar 1.400 m yana, yükseklikler hedefin 650–950 m üzerine alındı.
Uçaklar 950 m içinde birbirinden uzaklaşmaya başlıyor. Bu kural
500 m ayrımı garanti etmiyor.

| Uçuş | Hedefe en yakın mesafe, eski → yeni | İki MIUS arası en az, eski → yeni | Üçünün birlikte görüşü, eski → yeni | Yeni medyan konum hatası |
|---|---:|---:|---:|---:|
| air_straight | 963 → 2.637 m | 846 → 1.418 m | %100 → %100 | 5,3 m |
| air_random | 93 → 633 m | 232 → 634 m | %67 → %32 | 8,0 m |
| air_reactive | 243 → 899 m | 339 → 695 m | %70 → %36 | 7,4 m |

`pursuit_report.py` mesafeleri ilk 5 saniyeden sonra 0,1 s aralıkla
ölçüyor. Üç yeni uçuşta en az bir MIUS hedefi her örnekte gördü.
Manevralarda ortak görüş süresi kısaldı. Bu ayarlar yakın geçişleri
azaltmaya öncelik veriyor. Eski kayıtlar Harfang 3.2.5 ile alındığı
için farkların tümü yalnızca formasyon ayarlarına bağlanamaz.
Tablodaki medyan canlı hatalar, yukarıdaki çevrimdışı RMSE ölçümlerinden
ayrı değerlendirilmelidir.

## Gemiden kalkış kontrolü

Pasif canlı denemede ilk iki MIUS ilk dönüşte çok yaklaştı ve ikinci aracın
hızı 5 km/sa seviyesine düştü. Kalkış komutları arasına 6 saniye kondu.
Yeni canlı kayıtta üç MIUS sırasıyla 10,58, 16,38 ve 22,55 saniyede 25 m'yi
geçti. Canlı denemede ve 70 saniyelik penceresiz tekrarda dört uçak da
havada kaldı. Gemideki 20 m başlangıç aralığı ile havada başlayan senaryoların
mesafeleri karşılaştırılmamalıdır. Dört uçak da 100 m'yi geçtikten sonraki
en küçük örneklenmiş mesafe canlı kayıtta yaklaşık 376 m, penceresiz
kayıtta 372 m idi. Kalkışta 500 m ayrım hedefine henüz ulaşılmadı.

## Tekrarlama

```powershell
python run_batch.py air_straight air_random air_reactive --follow --duration 90 --output recordings/profiles
python source/pursuit_report.py recordings/profiles
python source/evaluate.py recordings/profiles --compare --seeds 5
```

Her kayıt, ölçüm türü, model ve yöntem için bir satır
`recordings/profiles/comparison.csv` dosyasına yazılır.
Güncel bağımlılıklarda Harfang 3.2.7 kullanılıyor. Sürüm değişikliği
nedeniyle yeni uçuşlarda sonuçlar farklı olabilir.
