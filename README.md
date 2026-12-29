# Akıllı Kumanda

Eski klimayı ESP32 ile akıllı hale getiren kumanda projesi. ESP32, klimanın kendi kumandasını kızılötesi (IR) ile taklit eder. Kendi kumandanız da çalışmaya devam eder, ama onunla yaptığınız değişiklikleri ESP32 göremez.

Klimayı üç yerden yönetebilirsiniz:

- Telefon veya bilgisayar tarayıcısı
- Telegram
- Home Assistant (MQTT)

![Kontrol ekranı](resimler/arayuz.png)

> Kişisel bir hobi projesidir, resmî Baymak ürünü değildir. Kod, yapay zekâ yardımıyla geliştirilmiştir.

## Özellikler

- Soğutma, ısıtma, nem alma, fan ve otomatik mod
- Sıcaklık, fan hızı, sessiz, turbo ve üfleme yönü
- Süreye, saate ve oda sıcaklığına göre çalışan 6 görev
- Üfleme ve oda sıcaklığı ölçümü (DS18B20)
- Kapanmadan önce iç üniteyi fanla kurutma (küf ve koku için)
- Eco ve iClean (klima destekliyorsa)
- Telegram'dan tuşlu kumanda paneli
- Home Assistant'ta kendiliğinden görünme (MQTT Discovery)
- Bilgisayara bağlamadan, tarayıcıdan güncelleme

## Hangi klimalarda çalışır?

Kod, `ELECTRA_AC` kızılötesi protokolünü kullanır. Yalnızca kendi **Baymak Elegant Plus** klimamda denendi. Aynı protokolü kullanan başka klimalarda da çalışabilir ama garanti değildir.

**Planlanan:** Diğer marka ve modeller için kumandayı otomatik tanıma özelliği eklemeyi planlıyorum. Klimanızın marka ve modelini **Issues** bölümüne ya da videonun yorumlarına yazarsanız önceliği ona göre belirlerim.

Klimanızın protokolünü öğrenmek için bir IR alıcı (örneğin VS1838B) ve [IRremoteESP8266](https://github.com/crankyoldgit/IRremoteESP8266) kütüphanesindeki `IRrecvDumpV3` örneğini kullanabilirsiniz.

## Malzemeler

| Parça | Not |
|---|---|
| ESP32 DevKit | 4 MB flash |
| IR LED (940 nm) | Klimanın alıcısını görecek yere |
| BC547 transistör | IR LED'i sürmek için |
| Direnç 1 kΩ, 47 Ω, 4,7 kΩ | Aşağıdaki şemaya bakın |
| DS18B20 | İsteğe bağlı, sıcaklık ölçümü için |
| 5 V besleme | USB adaptör veya klimanın 5 V hattı |

## Bağlantı

```
GPIO4  ── 1 kΩ ── BC547 beyz
                  BC547 emiter ── GND
                  BC547 kolektör ── IR LED (−)
5V     ── 47 Ω ── IR LED (+)

GPIO32 ── DS18B20 DATA     (DATA ile 3V3 arasına 4,7 kΩ)
3V3    ── DS18B20 VDD
GND    ── DS18B20 GND
```

GPIO2, kartın üzerindeki durum LED'idir.

> ⚠️ **Dikkat:** Klimanın iç ünitesinde 220 V vardır. Kapağı açmadan önce sigortadan elektriği kesin. Bu konuda deneyiminiz yoksa ESP32'yi klimanın içinden değil, ayrı bir USB adaptörden besleyin.

## Kurulum

1. [Arduino IDE](https://www.arduino.cc/en/software)'yi kurun, Kart Yöneticisi'nden **esp32 (Espressif)** paketini ekleyin.
2. Kütüphane Yöneticisi'nden şunları kurun:

   | Kütüphane | Denenen sürüm |
   |---|---|
   | IRremoteESP8266 | 2.9.0 |
   | WiFiManager (tzapu) | 2.0.17 |
   | PubSubClient | 2.8 |
   | OneWire | 2.3.8 |
   | DallasTemperature | 4.1.0 |

3. `baymak_klima_esp32` klasöründeki `baymak_klima_esp32.ino` dosyasını açın. `page.h` aynı klasörde kalmalı.
4. **Araçlar** menüsünden kartı **ESP32 Dev Module**, **Partition Scheme** ayarını **Minimal SPIFFS (1.9MB APP with OTA)** seçin.
5. Kartı USB ile bağlayıp yükleyin.

## İlk açılış

1. Telefondan **Akilli-Kumanda** adlı Wi-Fi ağına bağlanın.
2. Tarayıcıda `192.168.4.1` adresini açın, **Configure WiFi** ile kendi ağınızı seçip şifrenizi girin.
3. Cihaz ağınıza bağlanınca `http://akilli-kumanda.local` adresini açın. Açılmazsa modeminizin arayüzünden cihazın IP adresine bakın.

## Telegram

1. Telegram'da **@BotFather** ile yeni bir bot oluşturun.
2. Verdiği anahtarı **Ayarlar > Telegram** bölümüne yapıştırıp kaydedin.
3. 10 dakika içinde bota bir mesaj yazın. İlk yazan kişi eşleşir, bot ondan sonra yalnızca ona cevap verir.

Bot anahtarınızı kimseyle paylaşmayın.

## Home Assistant

1. Home Assistant'ta MQTT kurulu olsun (örneğin Mosquitto).
2. **Ayarlar > MQTT Sunucu** alanına sunucunun adresini yazıp kaydedin.
3. Klima, Home Assistant'ta kendiliğinden görünür.

MQTT kullanıcı adı ve şifresi desteklenmez. Alanı boş bırakırsanız MQTT kapalı kalır.

## Güncelleme

1. Arduino IDE'de **Taslak (Sketch)** menüsündeki **Export Compiled Binary** seçeneğiyle `.bin` dosyasını oluşturun.
2. **Ayarlar > WiFi Kurulumu (AP Modu)** düğmesine basın.
3. **Akilli-Kumanda** ağına bağlanıp `192.168.4.1` adresinde **Update**'i açın ve `.bin` dosyasını yükleyin.

## Güvenlik

- Web arayüzünde şifre yoktur. Cihazı internete açmayın (port yönlendirme yapmayın), yalnızca ev ağınızda kullanın.
- Kurulum ağı şifresizdir ve en fazla 5 dakika açık kalır.

## Arayüzü değiştirmek

`page.h` sıkıştırılmıştır, elle düzenlenmez. `arayuz/page-kaynak.html` dosyasını düzenleyip şunu çalıştırın:

```
python arayuz/page_h_uret.py
```

## Lisans

[MIT](LICENSE). Kullanabilir, değiştirebilir ve paylaşabilirsiniz. Sorumluluk kullanana aittir.
