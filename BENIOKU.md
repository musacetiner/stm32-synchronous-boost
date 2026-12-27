# Senkron Boost Dönüştürücü 5 V → 12 V, 24 W, 100 kHz

Kendimi geliştirmek için yaptığım kişisel proje. English: [README.md](README.md). STM32F303RE Nucleo, IR2110 sürücü ve 2 × IRFZ44N ile delikli plaket üzerinde kuruldu.

## Klasörler

- **01_Report**: Teknik rapor (İngilizce PDF ve Word); Türkçe asıl rapor `Turkish/` klasöründe.
- **02_Simulation**
  - PLECS: açık çevrim, kapalı çevrim ve yük basamağı modelleri, IR2110 test modeli.
  - LTspice: IRFZ44N modelli devre.
  - Plots: raporda kullanılan PLECS grafikleri.
- **03_Firmware**: PlatformIO projeleri.
  - ir2110_test_pio: sürücü testi, 100 kHz tamamlayıcı PWM, düğmeyle görev oranı.
  - boost_v2_pio: açık çevrim, ADC ve OPAMP ölçümü, seri çıktı.
  - boost_v3_pio: kapalı çevrim PI, yumuşak kalkış, giriş algılama, OCP ve OVP. **Son sürüm budur.**
- **04_Schematic_and_Layout**
  - Devre şeması: raporda kullanılan IEEE tarzı şema.
  - 60 × 80 mm plaket yerleşimi ve 3B görünümü (board_3d.html tarayıcıda açılır).
- **05_Measurements**
  - Scope_PNG: adlandırılmış ve büyütülmüş osiloskop görüntüleri.
  - Scope_Original: FNIRSI DPOX180H'den alınan BMP ve dalga dosyaları.
- **06_Photos**: Devrenin fotoğrafları.

## Özet sonuçlar

| Büyüklük | Değer |
| --- | --- |
| Tasarım/benzetim verimi (24 W) | %95,5 |
| Prototip verimi (13,6 W, delikli plaket) | %86 ± 2 |
| Ölü zaman (ayarlanan / ölçülen) | 156 ns / 182 ns |
| Bobin | T80-26, 28 sarım, 36 µH (boşta) |


Raporun yazımında ve simülasyon modellerinin kurulmasında yapay zekâ asistanı (Claude) desteği alındı. Tasarım hesapları, yazılım, donanım ve ölçümler bana aittir.
