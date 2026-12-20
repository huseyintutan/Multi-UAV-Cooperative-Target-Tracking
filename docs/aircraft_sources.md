# Uçuş modeli verilerinin dayanağı

20 Aralık 2026 tarihinde kontrol edilen üretici verileri yalnızca
`--six-dof` modelinin girdileridir.

| Model | Alan | Değer | Kaynak ve yorum |
|---|---|---:|---|
| TFX | span_m | 13,4 m | [TUSAŞ KAAN](https://www.tusas.com/urunler/ucak/ozgun-gelistirme/kaan) |
| TFX | mtow_kg | 34.750 kg | [TUSAŞ teknik verileri](https://www.tusas.com/en/products/aircraft/indigenous-development/tf), azami kalkış kütlesi |
| TFX | wing_area_m2 | 71,6 m² | Aynı teknik veri tablosu |
| TFX | max_load_factor | 9 | Aynı tablodaki pozitif G sınırı |
| TFX | thrust_reheat_n | 257.915 N | 2 × 13.150 kgf × 9,80665 N/kgf. Yayımlanan itkiyi modelin azami itki girdisi olarak kullandık. |
| Miuss | span_m | 10 m | [Baykar KIZILELMA teknik broşürü, s. 2](https://cdn.baykartech.com/media/upload/userFormUpload/qSPIXVS5hO9cw8cmXdshAqKWNeCCdGM0.pdf#page=2) |
| Miuss | mtow_kg | 8.500 kg | Aynı broşürdeki azami kalkış kütlesi |
| Miuss | max_payload_kg | 1.500 kg | Aynı broşürdeki faydalı yük üst sınırı |

Modelde boş kütle, yakıt ve yük toplamı TFX için 22.000 kg, Miuss için
7.200 kg. Her iki değer de yayımlanan üst sınırın altında kalıyor.
`six_dof.validate_aircraft` her araç oluşturulduğunda yük ve yakıt sınırlarını,
asal atalet momentlerinin pozitifliğini ve üçgen eşitsizliğini, aerodinamik
tabloların sıralamasını ve sürükleme katsayılarının işaretini kontrol eder.
Bu denetimler sayısal tutarsızlıkları yakalar. Üretici ölçümlerinin yerini tutmaz.

Diğer alanlar model varsayımlarıdır. Kütle dağılımı, atalet tensörü, yakıt tüketimi
ve aerodinamik katsayılar doğrulanmadı. KAAN için 40.000 ft irtifada belirtilen
Mach 1,8 değeri tüm irtifalara uygulanmadı. Mach 1,6 sınırı bir simülasyon
tercihidir. Miuss, Mach 1,3 sınırı olan varsayımsal bir varyanttır.
Bu uçuşlardan gerçek uçak performansı çıkarılamaz.
