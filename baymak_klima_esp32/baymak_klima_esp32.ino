/*
 * AKILLI KUMANDA (klima) v18.9
 * ESP32 DevKit | IR LED: GPIO4 | DS18B20: GPIO32 | LED: GPIO2
 * Protokol: ELECTRA_AC (IRremoteESP8266 kutuphanesi ESP32 de calisir)
 *
 * v17 degisiklikleri:
 * - Olu kod temizligi: favori/uyku/saglik/sv komutlari ve degiskenleri kaldirildi
 * - JSON uretimi String yerine snprintf (heap parcalanmasi onlendi -> stabilite)
 * - MQTT availability/LWT: cihaz offline olunca HA aninda gorur
 * - NTP zaman (UTC+3 sabit): boot'ta hemen, sonra 2 gunde bir yenilenir
 * - Zamanlayici 3 tip: sure / saat (gunler) / oda sicakligi esigi (sadece ac)
 * - Gorev sayisi 4 -> 6
 * - AP modu komutu: arayuzden WiFiManager kurulum portali baslatilabilir
 * - Sensor: klima kapandiktan 8 dk sonra oda sicakligi (ufleme degil) raporlanir
 * - Soguk varsayilan 23, dogrulama referansi guvenilir oda sicakligi
 * - cur=null icin HA sablon korumasi
 *
 * v17.1 (kurut-kapat geri-yukleme):
 * - Kurutma bitince VEYA yarida kesilince (dryoff/guc/HA-off/gorev) klima
 *   kurutma oncesi moduna (soguk vb.) geri doner, kapali kalir.
 * - Boylece tekrar acilista fan degil eski modda baslar.
 * - g_preDryMode/Fan/Temp + finishDrying() eklendi.
 *
 * v17.2 (WiFi TX gucu duzeltmesi):
 * - setTxPower setup'ta WiFi baslamadan cagriliyordu -> ETKISIZDI.
 * - applyWifiTxPower() eklendi; baglanti KURULDUKTAN sonra uygulanir.
 * - Boot, yeniden baglanma ve AP portali donusunde tekrar uygulanir.
 * - Guc 19.5dBm (bkz. v17.4).
 *
 * v17.3 (kurut-kapat kapsam duzeltmesi):
 * - Kurut-kapat artik NEM ALMA modundan kapanista da devreye girer
 *   (yogusma sogutma ve nem alma modlarinda olusur -> kuf/koku riski).
 * - Kullanici kurutma sirasinda mod degistirirse kurut-kapat iptal olur:
 *   klima KAPANMAZ, mod geri DEGISMEZ, secilen modda calismaya devam eder.
 * - cancelDrying() eklendi (web mode / MQTT mod / gorev AC noktalarinda).
 *
 * v17.4 (saat kurtarma + varsayilanlar):
 * - Boot'ta WiFi yoksa (or. elektrik kesintisinde modem gec acilinca) NTP hic
 *   baslamiyordu -> saat yeniden baslatana kadar gelmiyordu. Artik WiFi gelince
 *   saat yoksa hemen, sonra saat gelene kadar 5 dk'da bir yeniden istenir.
 * - Isitma varsayilani 30 -> 28.
 * - WiFi TX gucu 19.5dBm (en yuksek). Bu cihazda isinma/tuketim etkisi ihmal
 *   edilebilir; dusuk guc baglantiyi tek yonlu zayiflatir.
 *
 * v18 (Telegram):
 * - Ayarlar'dan bot anahtari girilince Telegram'dan mod,
 *   sicaklik, fan, sessiz, durum ve kapatma. Komutlar HA ile ayni yoldan gecer.
 * - Ayri gorevde calisir; yalnizca eslesen kisiye cevap verir.
 * - Dogrulama hatasi olusunca Telegram'a uyari gider.
 * - Gorunen ad Ayarlar'dan degisir (varsayilan: Akilli Kumanda).
 * - MQTT/HA kimligi her cihazda farkli (cip numarasi); eski kurulumlar kimligini korur.
 * - MQTT adresi bos gelir (bosken MQTT kapali), hata algilama kapali gelir.
 *
 * v18.8 (kararlilik):
 * - iClean iptali klimaya da gider (denendi: kapatma sinyali iClean'i durduruyor).
 * - Her IR sinyali temiz baslar: Eco/iClean izleri sonraki komutlarda kalmaz.
 * - Ayni mod tekrar secilince dogrulama bastan baslamaz (bosuna kapanma onlendi).
 * - Sensor yok/bozuk ya da 85C hatali okumada gorev ve dogrulama calismaz.
 * - Sensor beklemeden okunur; sure hesaplari 49 gunluk sayac donusunden etkilenmez.
 * - MQTT adresi denetlenir.
 *
 * v18.9 (yeniden baslama):
 * - ESP guncelleme/hata sonrasi yeniden baslayinca klimanin durumu, kurutma/iClean
 *   suresi ve sureli gorevler geri yuklenir; klimaya sinyal gonderilmez.
 * - Kayit RTC belleginde: flash yipranmaz, elektrik kesilince silinir.
 * - Elektrik kesintisinden sonra klima kapali kabul edilir, 8 dk oda sicakligi
 *   gosterilmez. (Eski "sensor 8C altindaysa sogutmayi ac" kurali kaldirildi.)
 *
 * Telegram (devam):
 * - Otomatik eslesme: anahtar kaydedilince 10 dk icinde bota ilk yazan sahip olur.
 * - Gonderim basarisizsa bir kez daha denenir; son olay Ayarlar'da gorunur.
 */

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <WiFiManager.h>
#include <NetworkClientSecure.h>
#include <HTTPClient.h>
#include <Preferences.h>
#include <IRremoteESP8266.h>
#include <IRsend.h>
#include <ir_Electra.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <PubSubClient.h>
#include <ESPmDNS.h>
#include <esp_bt.h>
#include <time.h>
#include "esp_sntp.h"
#include "page.h"

// ─── Varsayilanlar ─────────────────────────────────────────────────────────
#define MQTT_SERVER_DEFAULT ""        // bos = MQTT kapali (Ayarlar'dan girilir)
#define MQTT_PORT_DEFAULT   1883
#define CLEAN_MIN_DEFAULT   30
#define VERIFY_EN_DEFAULT   false     // sensor ufleme agzinda degilse yanlislikla kapatir
#define DRY_MIN_DEFAULT     15

// ─── MQTT Topic'leri ───────────────────────────────────────────────────────
char MQTT_STATE[40];   // <kok>/state
char MQTT_CSTATE[40];   // <kok>/climate/state
char MQTT_MODE_CMD[40];   // <kok>/climate/set
char MQTT_TEMP_CMD[40];   // <kok>/climate/temp/set
char MQTT_FAN_CMD[40];   // <kok>/fan/set
char MQTT_VPOS_CMD[40];   // <kok>/vpos/set
char MQTT_ADRY_CMD[40];   // <kok>/autodry/set
char MQTT_AVAIL[40];   // <kok>/availability
const char* DISC_PFX      = "homeassistant";
char DEVICE_ID[24];        // setIdentity() doldurur
const char* DEVICE_NAME   = "Akıllı Kumanda";   // varsayilan ad (Ayarlar'dan degisir: g_devName)

// ─── Pin Tanimlari ─────────────────────────────────────────────────────────
const uint16_t IR_PIN   = 4;
const uint8_t  DS18_PIN = 32;
const uint8_t  LED_PIN  = 2;

// ─── Kalici Ayarlar ────────────────────────────────────────────────────────
Preferences prefs;
char  g_mqttServer[64] = MQTT_SERVER_DEFAULT;
int   g_cleanMin       = CLEAN_MIN_DEFAULT;
bool  g_verifyEn       = VERIFY_EN_DEFAULT;
bool  g_autoDry        = false;
int   g_dryMin         = DRY_MIN_DEFAULT;   // kurut-kapat fan suresi (dk)

char  g_devName[52]    = "Akıllı Kumanda"; // gorunen ad: arayuz, Telegram, Home Assistant

// Telegram ayarlari. Telegram gorevi de okur -> degisiklikler g_tgMux ile korunur.
bool  g_tgEn           = false;
char  g_tgToken[64]    = "";
char  g_tgChat[24]     = "";   // eslesen sohbet
char  g_tgName[40]     = "";   // eslesen kisinin adi
char  g_tgNote[112]    = "";   // son olay (yalniz ASCII, tirnaksiz)
SemaphoreHandle_t g_tgMux = xSemaphoreCreateMutex();
// Arduino oto-prototipleri ilk fonksiyondan once gelir; struct burada tanimli olmali
#define TG_CMD_LEN   12
#define TG_TEXT_LEN  320
#define TG_TOAST_LEN 96
struct TgReply { char toast[TG_TOAST_LEN]; char text[TG_TEXT_LEN]; bool drying; };

// Bitis anina kalan sure (ms), bittiyse 0. millis() 49 gunde bir basa donse de dogru
// sonuc verir (24 gunden kisa sureler icin).
unsigned long timeLeft(unsigned long end) {
  int32_t d = (int32_t)(end - millis());
  return d > 0 ? (unsigned long)d : 0;
}

// MQTT sunucu adresi: yalniz harf, rakam, nokta, tire, alt cizgi, iki nokta. Bos = kapali.
// Baska karakter (or. tirnak) arayuze giden JSON'u bozardi.
bool setMqttAddr(const String& s) {
  if (s.length() >= sizeof(g_mqttServer)) return false;
  for (unsigned int i = 0; i < s.length(); i++)
    if (!isalnum((unsigned char)s[i]) && !strchr(".-_:", s[i])) return false;
  s.toCharArray(g_mqttServer, sizeof(g_mqttServer));
  return true;
}

// MQTT adresleri ve HA kimligi. Yeni cihazda cip numarasindan uretilir (klima_a1b2c3):
// ayni evdeki iki cihaz karismaz. Eski "baymak_klima" kimligi aynen korunur.
void setIdentity(const char* id) {
  strlcpy(DEVICE_ID, id, sizeof(DEVICE_ID));
  const char* root = strcmp(id, "baymak_klima") ? DEVICE_ID : "baymak";
  snprintf(MQTT_STATE,    sizeof(MQTT_STATE),    "%s/state", root);
  snprintf(MQTT_CSTATE,   sizeof(MQTT_CSTATE),   "%s/climate/state", root);
  snprintf(MQTT_MODE_CMD, sizeof(MQTT_MODE_CMD), "%s/climate/set", root);
  snprintf(MQTT_TEMP_CMD, sizeof(MQTT_TEMP_CMD), "%s/climate/temp/set", root);
  snprintf(MQTT_FAN_CMD,  sizeof(MQTT_FAN_CMD),  "%s/fan/set", root);
  snprintf(MQTT_VPOS_CMD, sizeof(MQTT_VPOS_CMD), "%s/vpos/set", root);
  snprintf(MQTT_ADRY_CMD, sizeof(MQTT_ADRY_CMD), "%s/autodry/set", root);
  snprintf(MQTT_AVAIL,    sizeof(MQTT_AVAIL),    "%s/availability", root);
}

// Ilk acilista kimligi bir kez belirleyip saklar; sonra hep ayni kalir.
// Diger ayarlar yazilmadan ONCE cagrilmali (eski kurulum onlardan taniniyor).
void loadIdentity() {
  prefs.begin("baymak", false);
  String id = prefs.getString("dev_id", "");
  if (!id.length()) {
    if (prefs.isKey("mqtt_srv") || prefs.isKey("tasks")) id = "baymak_klima";   // v18.6 ve oncesi
    else {
      char b[16];                                    // son 3 bayt cihaza ozel
      snprintf(b, sizeof(b), "klima_%06x", (unsigned)((ESP.getEfuseMac() >> 24) & 0xFFFFFF));
      id = b;
    }
    prefs.putString("dev_id", id);
  }
  prefs.end();
  setIdentity(id.c_str());
  Serial.printf("Kimlik: %s\n", DEVICE_ID);
}

// Adi temizleyip kaydeder. Ad JSON, HTML ve Telegram icinde gecer: " \\ < > & atilir.
// Bos kalirsa varsayilan ada doner.
void setDevName(const String& s) {
  size_t o = 0;
  for (unsigned int i = 0; i < s.length() && o < sizeof(g_devName) - 1; i++) {
    unsigned char ch = s[i];
    if (ch < 32 || ch == 127 || strchr("\"\\<>&", ch)) continue;
    if (!o && ch == ' ') continue;
    g_devName[o++] = ch;
  }
  if (o == sizeof(g_devName) - 1) {            // sigmadi: Turkce harfi/emojiyi ortadan bolme
    while (o && ((unsigned char)g_devName[o - 1] & 0xC0) == 0x80) o--;
    if (o && (unsigned char)g_devName[o - 1] >= 0xC0) o--;
  }
  while (o && g_devName[o - 1] == ' ') o--;
  g_devName[o] = 0;
  if (!o) strlcpy(g_devName, DEVICE_NAME, sizeof(g_devName));
}

void loadPrefs() {
  prefs.begin("baymak", true);
  setDevName(prefs.getString("dev_name", DEVICE_NAME));
  String s = prefs.getString("mqtt_srv", MQTT_SERVER_DEFAULT);
  s.trim();
  if (!setMqttAddr(s)) g_mqttServer[0] = 0;      // eskiden bozuk kaydedildiyse kapali baslat
  g_cleanMin = prefs.getInt("clean_min", CLEAN_MIN_DEFAULT);
  g_verifyEn = prefs.getBool("verify_en", VERIFY_EN_DEFAULT);
  g_autoDry  = prefs.getBool("autodry",   false);
  g_dryMin   = prefs.getInt("dry_min",    DRY_MIN_DEFAULT);
  g_tgEn     = prefs.getBool("tg_en",     false);
  prefs.getString("tg_token", "").toCharArray(g_tgToken, sizeof(g_tgToken));
  prefs.getString("tg_chat",  "").toCharArray(g_tgChat,  sizeof(g_tgChat));
  prefs.getString("tg_name",  "").toCharArray(g_tgName,  sizeof(g_tgName));
  prefs.end();
  Serial.printf("Prefs yuklendi: mqtt=%s clean=%ddk verify=%d autodry=%d dry=%ddk\n",
    g_mqttServer, g_cleanMin, g_verifyEn, g_autoDry, g_dryMin);
}

void savePrefs() {
  prefs.begin("baymak", false);
  prefs.putString("mqtt_srv",  g_mqttServer);
  prefs.putInt("clean_min",    g_cleanMin);
  prefs.putBool("verify_en",   g_verifyEn);
  prefs.putBool("autodry",     g_autoDry);
  prefs.putInt("dry_min",      g_dryMin);
  char tk[sizeof(g_tgToken)], ch[sizeof(g_tgChat)], nm[sizeof(g_tgName)];
  xSemaphoreTake(g_tgMux, portMAX_DELAY);
  strcpy(tk, g_tgToken); strcpy(ch, g_tgChat); strcpy(nm, g_tgName);
  xSemaphoreGive(g_tgMux);
  prefs.putString("dev_name",  g_devName);
  prefs.putBool("tg_en",       g_tgEn);
  prefs.putString("tg_token",  tk);
  prefs.putString("tg_chat",   ch);
  prefs.putString("tg_name",   nm);
  prefs.end();
  Serial.println("Prefs kaydedildi");
}

// ─── Donanim ───────────────────────────────────────────────────────────────
OneWire           oneWire(DS18_PIN);
DallasTemperature sensors(&oneWire);
IRElectraAc       ac(IR_PIN);
WebServer         server(80);
WiFiClient        wifiClient;
PubSubClient      mqtt(wifiClient);

// ─── Klima Durumu ──────────────────────────────────────────────────────────
bool    g_power   = false;
uint8_t g_temp    = 23;
uint8_t g_mode    = kElectraAcCool;
uint8_t g_fan     = kElectraAcFanLow;
bool    g_swingV  = false;
bool    g_swingH  = false;
bool    g_turbo   = false;
bool    g_quiet   = false;
bool    g_clean   = false;
uint8_t g_vpos    = 0;
bool    g_eco     = false;

unsigned long g_cleanEnd = 0;

// ─── Sicaklik ──────────────────────────────────────────────────────────────
float         g_roomTemp     = 0.0;   // ham sensor (klima acikken = ufleme)
unsigned long g_lastTempRead = 0;

// Sensor klimanin ufleme agzinda. Klima acikken ufleme sicakligini okur;
// kapandiktan 8 dk sonra oda sicakligina gelir. Bu pencerede deger gosterilmez.
float         g_roomBaseline = 0.0;   // guvenilir oda sicakligi (dogrulama referansi)
unsigned long g_acOffTime    = 0;     // klimanin kapandigi an (0 = boot'tan beri kapali)
bool          g_curValid     = false; // gosterilen sicaklik anlamli mi (8 dk penceresinde false)
uint8_t       g_sensorMode   = 2;     // 0=ufleme, 1=oda, 2=gecis(olculuyor), 3=sensor yok
const unsigned long ROOM_SETTLE_MS = 8UL * 60UL * 1000UL; // kapaniş sonrasi oda sicakligina gelme suresi

float readDS18B20() {
  sensors.requestTemperatures();
  float t = sensors.getTempCByIndex(0);
  if (t == DEVICE_DISCONNECTED_C) return -99.0;
  return t;
}

// Okumayi isler. Sensor yoksa -127, donusum yapilmadiysa 85.0 gelir: ikisi de sayilmaz.
// 5 kotu okuma ust uste gelirse sensor yok kabul edilir, ilk iyi okumada geri doner.
bool g_sensorOk = false;
void sensorSample(float t) {
  static uint8_t bad = 0;
  if (t > -50 && t < 80) { g_roomTemp = t; g_sensorOk = true; bad = 0; }
  else if (bad < 5 && ++bad == 5) g_sensorOk = false;
}

// 3 sn'de bir: onceki olcumun sonucunu al, yenisini baslat (beklemeden)
void readTemp() {
  if (millis() - g_lastTempRead <= 3000) return;
  g_lastTempRead = millis();
  sensorSample(sensors.getTempCByIndex(0));
  static uint8_t scan = 0;
  if (!g_sensorOk && ++scan >= 10) { scan = 0; sensors.begin(); }   // kablo sonradan duzeldiyse bul
  sensors.requestTemperatures();
}

// Sensor durum makinesi (sensor uflemededir):
//  - Sicaklik DEGISTIREN mod (sogut/isit/nem/oto, acik) -> ufleme canli, baseline donar
//  - Fan modu (acik) veya KAPALI -> sensor odayi okur; ama az once sicaklik
//    degistiriyorsak ufleme henuz soguk/sicak oldugu icin 8 dk settle beklenir
//  - Settle sonrasi -> deger = oda sicakligi, baseline onu takip eder
void updateSensorMode() {
  static bool prevTempChg = false;
  static bool synced      = false;

  // Su an outlet havasinin sicakligini degistiriyor muyuz?
  // (fan modu havayi soguk/sicak yapmaz -> oda sicakligi okunur)
  bool tempChanging = g_power && (g_mode != kElectraAcFan);

  if (!synced) { prevTempChg = tempChanging; synced = true; } // boot: sahte kenar uretme

  // Sicaklik-degistiren -> degistirmeyen gecisi (kapanma VEYA fan'a gecis): settle baslat
  if (prevTempChg && !tempChanging) g_acOffTime = millis();
  prevTempChg = tempChanging;

  if (tempChanging) {
    g_curValid = true; g_sensorMode = 0;    // ufleme (soguk/sicak) canli
  } else if (g_acOffTime != 0 && millis() - g_acOffTime < ROOM_SETTLE_MS) {
    g_curValid = false; g_sensorMode = 2;   // gecis penceresi: ufleme henuz oda degil
  } else {
    g_acOffTime = 0;
    if (g_roomTemp > 40) {                  // oda olamaz: klima bizden habersiz isitiyor olabilir
      g_curValid = false; g_sensorMode = 2;
    } else {
      g_curValid = true; g_sensorMode = 1;  // oda modu (fan veya kapali, settle gecti)
      if (g_sensorOk) g_roomBaseline = g_roomTemp;   // guvenilir oda sicakligini guncelle
    }
  }
  if (!g_sensorOk) { g_curValid = false; g_sensorMode = 3; }   // sensor yok: deger gosterme
}

// ─── IR Dogrulama ──────────────────────────────────────────────────────────
bool          g_verifyActive = false;
unsigned long g_verifyStart  = 0;
float         g_verifyRef    = 0.0;
bool          g_verifyError  = false;
uint8_t       g_verifyMode   = 0xFF;
String        g_errorMsg     = "";

const unsigned long VERIFY_COOL_MS    = 5UL  * 60UL * 1000UL;
const unsigned long VERIFY_HEAT_MS    = 8UL  * 60UL * 1000UL;
const unsigned long VERIFY_AUTO_MS    = 30UL * 1000UL; // hata sonrasi kontrol
const float         VERIFY_COOL_DELTA = 7.0;
const float         VERIFY_HEAT_DELTA = 10.0;
const float         VERIFY_AUTO_DELTA = 1.5; // otomatik temizleme icin min degisim

void startVerify() {
  if (g_mode != kElectraAcCool && g_mode != kElectraAcHeat) return;
  // Gecerli bir oda referansi yoksa (boot/ufleme-soguk durumu) dogrulama yapma.
  if (!g_sensorOk || g_roomBaseline < 5.0) return;
  // Ayni modda dogrulama hala suruyorsa (ve hata yoksa) yeniden baslatma.
  // Boylece zaten sogutan klimaya tekrar "sogut" basilinca referans/zaman sifirlanmaz.
  if (g_verifyActive && !g_verifyError && g_verifyMode == g_mode) return;
  g_verifyMode   = g_mode;
  g_verifyRef    = g_roomBaseline;   // referans = guvenilir oda sicakligi (ufleme degil!)
  g_verifyStart  = millis();
  g_verifyActive = true;
  g_errorMsg     = "";
  Serial.printf("Dogrulama basladi. Ref(oda)=%.1fC mod=%d\n", g_verifyRef, g_mode);
}

void clearError() {
  g_verifyError  = false;
  g_errorMsg     = "";
  g_verifyActive = false;
}

// Mod komutundan sonra: klima zaten ayni modda calisiyorsa dogrulamaya dokunma.
// (Oda hedefe ulasmisken bastan baslarsa "sogutmuyor" sanip klimayi kapatabiliyordu.)
void verifyAfterMode(bool wasOn, uint8_t oldMode) {
  if (wasOn && g_power && oldMode == g_mode && !g_verifyError) return;
  clearError();
  if (g_power) startVerify();
}

// ─── Zamanlayici ───────────────────────────────────────────────────────────
// type: 0=sure(tek seferlik), 1=saat(secili gunlerde), 2=sicaklik(sadece ac)
// action: 0=kapat, 1=ac    mode (ac iken): 0=soguk,1=sicak,4=oto
struct Task {
  bool          active    = false;
  uint8_t       type      = 0;
  uint8_t       action    = 0;
  uint8_t       mode      = 0;
  unsigned long triggerAt = 0;   // type 0
  uint8_t       hh        = 0;   // type 1
  uint8_t       mm        = 0;   // type 1
  int8_t        temp      = 0;   // type 2 (esik C)
  uint8_t       dir       = 0;   // type 2: 0=altina,1=ustune
  uint8_t       days      = 0;   // type 1,2 bit0=Pzt..bit6=Paz
  int16_t       lastFireDay = -1;// type 1 ayni gun cift tetik engeli
  bool          condPrev  = false;// type 2 yukselen kenar algilama
};
const int MAX_TASKS = 6;
Task tasks[MAX_TASKS];

volatile bool g_apRequested = false;   // AP modu talebi (handleCmd -> loop)

// Gorevleri kalici hafizaya yaz/oku (Preferences blob)
void saveTasks() {
  prefs.begin("baymak", false);
  prefs.putBytes("tasks", tasks, sizeof(tasks));
  prefs.end();
}
void loadTasks() {
  prefs.begin("baymak", true);
  size_t len = prefs.getBytesLength("tasks");
  if (len == sizeof(tasks)) prefs.getBytes("tasks", tasks, sizeof(tasks));
  prefs.end();
  // Sure (tip 0) gorevleri reboot sonrasi anlamsiz (millis sifirlanir) -> kapat.
  // Tekrarli gorevlerde gun/kenar durumunu sifirla.
  for (int i = 0; i < MAX_TASKS; i++) {
    if (tasks[i].type == 0) tasks[i].active = false;
    tasks[i].lastFireDay = -1;
    tasks[i].condPrev    = false;
  }
}

// ─── Kurutma ───────────────────────────────────────────────────────────────
bool          g_drying = false;
unsigned long g_dryEnd = 0;
uint8_t       g_preDryMode = kElectraAcCool;  // kurutma oncesi mod (bitince geri donmek icin)
uint8_t       g_preDryFan  = kElectraAcFanLow;
uint8_t       g_preDryTemp = 23;
bool          g_preDryQuiet = false;         // sessiz mod ayri bayrak -> ayrica kaydet
bool          g_preDryTurbo = false;

bool wifiOk() { return WiFi.status() == WL_CONNECTED; }

// WiFi TX gucu: SURUCU BASLADIKTAN SONRA uygulanmali. Baglanti/yeniden
// baglanti/AP portali sonrasi sifirlandigi icin her seferinde tekrar cagrilir.
void applyWifiTxPower() {
  if (WiFi.status() != WL_CONNECTED) return;   // surucu hazir degilse anlamsiz
  WiFi.setSleep(false);                        // guc tasarrufu kapali (gecikme azalir)
  WiFi.setTxPower(WIFI_POWER_19_5dBm);         // en yuksek guc: menzil/kararlilik
  Serial.printf("WiFi TxPower ayarlandi (okunan: %d)\n", (int)WiFi.getTxPower());
}

// ─── NTP Zaman ─────────────────────────────────────────────────────────────
// Turkiye sabit UTC+3 (yaz saati yok). Boot'ta hemen ceker, sonra 2 gunde bir
// otomatik yeniler (SNTP arka plan senkronu).
void ntpSetup() {
  configTime(3 * 3600, 0, "pool.ntp.org", "time.google.com");
  sntp_set_sync_interval(172800000UL); // 2 gun (ms)
  sntp_restart();
  Serial.println("NTP: yapilandirildi (UTC+3, 2 gunde bir yenileme)");
}

// Gecerli yerel saati doldurur. Zaman henuz alinmadiysa false doner.
bool g_timeValid = false;
bool getNow(struct tm* out) {
  if (!getLocalTime(out, 50)) return false;       // 50ms bekle
  return (out->tm_year + 1900) >= 2021;           // gecerli yil kontrolu
}

// ─── IR ────────────────────────────────────────────────────────────────────
const uint8_t VPOS_BITS[6] = {0x06, 0x01, 0x02, 0x03, 0x04, 0x05};

void calcChecksum(uint8_t* s) {
  uint8_t chk = 0;
  for (int i = 0; i < kElectraAcStateLength - 1; i++) chk += s[i];
  s[kElectraAcStateLength - 1] = chk;
}

void prepareAC() {
  ac.stateReset();          // onceki sinyalden (Eco, iClean) iz kalmasin
  ac.setPower(g_power);   ac.setTemp(g_temp);
  ac.setMode(g_mode);     ac.setFan(g_fan);
  ac.setSwingV(g_swingV); ac.setSwingH(g_swingH);
  ac.setTurbo(g_turbo);   ac.setQuiet(g_quiet);
  ac.setClean(g_clean);
}

void sendAC() {
  prepareAC();
  uint8_t s[kElectraAcStateLength];
  memcpy(s, ac.getRaw(), kElectraAcStateLength);
  if (g_power && g_vpos > 0 && !g_swingV) {
    s[1] = (s[1] & 0xF8) | VPOS_BITS[g_vpos];
    if (g_mode == kElectraAcHeat) s[9] |= 0x10;
  }
  if (g_power && g_eco) s[9] |= 0x08;
  calcChecksum(s);
  ac.setRaw(s); ac.send();
  Serial.printf("IR: %s mod=%d temp=%d fan=%d vpos=%d\n",
    g_power?"ON":"OFF", g_mode, g_temp, g_fan, g_vpos);
}

void sendVPos(uint8_t pos) {
  if (pos > 5) return;
  prepareAC(); ac.setSwingV(false);
  uint8_t s[kElectraAcStateLength];
  memcpy(s, ac.getRaw(), kElectraAcStateLength);
  s[1] = (s[1] & 0xF8) | VPOS_BITS[pos];
  if (g_mode == kElectraAcHeat) s[9] |= 0x10;
  if (g_eco) s[9] |= 0x08;
  calcChecksum(s); ac.setRaw(s); ac.send();
}

void sendEco() {
  prepareAC(); ac.setSwingV(false); ac.setTurbo(false); ac.setClean(false);
  uint8_t s[kElectraAcStateLength];
  memcpy(s, ac.getRaw(), kElectraAcStateLength);
  if (g_eco) s[9] |= 0x08; else s[9] &= ~0x08;
  calcChecksum(s); ac.setRaw(s); ac.send();
}

void sendIClean() {
  uint8_t s[kElectraAcStateLength] = {
    0xC3,0x87,0xE0,0x00,0x60,0x00,0x40,0x00,0x00,0x04,0x00,0x19,0xE7
  };
  ac.setRaw(s); ac.send();
}

// iClean'i klimada da durdurur. Klimada denenen kapatma sinyalinin aynisi: tus kodu (0x19)
// iClean sinyalindekiyle ayni birakilir.
void stopIClean() {
  g_clean = false; g_cleanEnd = 0; g_power = false;
  prepareAC();
  uint8_t s[kElectraAcStateLength];
  memcpy(s, ac.getRaw(), kElectraAcStateLength);
  s[11] = 0x19;
  calcChecksum(s); ac.setRaw(s); ac.send();
  Serial.println("iClean durduruldu");
}

// ─── Yardimcilar ───────────────────────────────────────────────────────────
int modeToInt() {
  if (g_mode == kElectraAcCool) return 0;
  if (g_mode == kElectraAcHeat) return 1;
  if (g_mode == kElectraAcDry)  return 2;
  if (g_mode == kElectraAcFan)  return 3;
  if (g_mode == kElectraAcAuto) return 4;
  return 0;
}

int fanToInt() {
  if (g_fan == kElectraAcFanAuto) return 0;
  if (g_fan == kElectraAcFanLow)  return 1;
  if (g_fan == kElectraAcFanMed)  return 2;
  if (g_fan == kElectraAcFanHigh) return 3;
  return 1;
}

void applyModeTemp(uint8_t m) {
  if (m == kElectraAcCool) g_temp = 23;
  if (m == kElectraAcHeat) g_temp = 28;
}

void startDrying() {
  // Kurutma yeni basliyorsa mevcut modu hatirla (zaten kuruturken tekrar
  // cagrilirsa uzerine yazip fan'i kaydetmeyelim).
  if (!g_drying) {
    g_preDryMode = g_mode; g_preDryFan = g_fan; g_preDryTemp = g_temp;
    g_preDryQuiet = g_quiet; g_preDryTurbo = g_turbo;   // sessiz/turbo durumunu da hatirla
  }
  g_power = true; g_mode = kElectraAcFan; g_fan = kElectraAcFanLow;
  g_turbo = false; g_quiet = false;
  g_drying = true; g_dryEnd = millis() + (unsigned long)g_dryMin * 60000UL;
}

// Kurutmayi bitir: klimayi eski moduna dondur ama KAPALI birak.
// Boylece kullanici tekrar acinca fan degil eski modunda baslar.
void finishDrying() {
  g_drying = false; g_power = false;
  g_mode = g_preDryMode; g_fan = g_preDryFan; g_temp = g_preDryTemp;
  g_quiet = g_preDryQuiet; g_turbo = g_preDryTurbo;   // sessiz/turbo dahil tam geri yukleme
}

// Kullanici kurutma sirasinda mod degistirdi: kurut-kapat devre disi kalir.
// Sayac iptal edilir; klima KAPANMAZ ve mod geri DEGISMEZ - kullanici ne
// sectiyse o modda calismaya devam eder. (Kurut-kapat yalnizca sogutma/nem
// alma modundan kapanista anlamlidir; kullanici baska moda gectiyse gecersiz.)
void cancelDrying() {
  if (!g_drying) return;
  g_drying = false;
  Serial.println("Mod degistirildi - kurut-kapat iptal edildi (klima calismaya devam ediyor)");
}

// Gorev dizisini JSON olarak yazar (web ve MQTT ortak kullanir). Heap-guvenli.
void buildTasks(char* out, size_t n) {
  size_t pos = 0;
  pos += snprintf(out + pos, n - pos, "[");
  for (int i = 0; i < MAX_TASKS && pos < n; i++) {
    Task& t = tasks[i];
    long rem = 0;
    if (t.active && t.type == 0)
      rem = (long)(timeLeft(t.triggerAt) / 1000UL);
    pos += snprintf(out + pos, n - pos,
      "%s{\"a\":%d,\"ty\":%d,\"ac\":%d,\"md\":%d,\"rem\":%ld,"
      "\"hh\":%d,\"mm\":%d,\"tmp\":%d,\"dir\":%d,\"days\":%d}",
      i ? "," : "", t.active ? 1 : 0, t.type, t.action, t.mode, rem,
      t.hh, t.mm, (int)t.temp, t.dir, t.days);
  }
  if (pos < n) snprintf(out + pos, n - pos, "]");
}

// ─── Yeniden baslama kaydi (RTC bellegi) ───────────────────────────────────
// RTC bellegi yazilimsal yeniden baslamada korunur, elektrik kesilince silinir.
// Flash kullanilmaz. Ozet tutmazsa kayit yok sayilir.
struct RtcState {
  uint32_t magic;
  uint8_t  power, mode, temp, fan, vpos, swingV, swingH, turbo, quiet, eco;
  uint8_t  drying, preMode, preFan, preTemp, preQuiet, preTurbo, clean, settled, conds;
  float    baseline;
  uint32_t dryLeft, cleanLeft, taskLeft[MAX_TASKS];   // kalan sureler (ms)
  uint32_t sum;
};
const uint32_t RTC_MAGIC = 0x4B560000UL + sizeof(RtcState);
RTC_NOINIT_ATTR RtcState g_rtc;
RTC_NOINIT_ATTR uint32_t g_rtcBoots;       // 1 dk calisamadan ust uste kac kez baslandi

uint32_t rtcSum() {
  const uint8_t* p = (const uint8_t*)&g_rtc;
  uint32_t h = 2166136261UL;
  for (size_t i = 0; i < offsetof(RtcState, sum); i++) h = (h ^ p[i]) * 16777619UL;
  return h;
}

void saveRtc() {                           // loop()'tan saniyede bir
  memset(&g_rtc, 0, sizeof(g_rtc));
  g_rtc.magic = RTC_MAGIC;
  g_rtc.power = g_power;   g_rtc.mode = g_mode;     g_rtc.temp = g_temp;    g_rtc.fan = g_fan;
  g_rtc.vpos  = g_vpos;    g_rtc.swingV = g_swingV; g_rtc.swingH = g_swingH;
  g_rtc.turbo = g_turbo;   g_rtc.quiet = g_quiet;   g_rtc.eco = g_eco;
  g_rtc.drying = g_drying; g_rtc.preMode = g_preDryMode; g_rtc.preFan = g_preDryFan;
  g_rtc.preTemp = g_preDryTemp; g_rtc.preQuiet = g_preDryQuiet; g_rtc.preTurbo = g_preDryTurbo;
  g_rtc.clean = g_clean;
  g_rtc.settled  = (g_sensorMode == 1);
  g_rtc.baseline = g_roomBaseline;
  g_rtc.dryLeft   = g_drying ? timeLeft(g_dryEnd)   : 0;
  g_rtc.cleanLeft = g_clean  ? timeLeft(g_cleanEnd) : 0;
  for (int i = 0; i < MAX_TASKS; i++) {
    if (tasks[i].active && tasks[i].type == 0) g_rtc.taskLeft[i] = timeLeft(tasks[i].triggerAt);
    if (tasks[i].condPrev) g_rtc.conds |= 1 << i;
  }
  g_rtc.sum = rtcSum();
  if (millis() > 60000UL) g_rtcBoots = 0;
}

// loadTasks()'tan SONRA cagrilir. Kayit gecerliyse durumu yukler; klimaya sinyal gitmez.
void restoreRtc() {
  esp_reset_reason_t why = esp_reset_reason();
  bool soft = (why == ESP_RST_SW || why == ESP_RST_PANIC || why == ESP_RST_INT_WDT ||
               why == ESP_RST_TASK_WDT || why == ESP_RST_WDT);
  if (!soft || g_rtcBoots > 100) g_rtcBoots = 0;
  if (soft && ++g_rtcBoots > 3) g_rtc.magic = 0;   // ust uste cokuyor: kayit suclu olabilir, kullanma
  if (!soft || g_rtc.magic != RTC_MAGIC || g_rtc.sum != rtcSum() ||
      g_rtc.temp < 16 || g_rtc.temp > 32 || g_rtc.vpos > 5) {
    g_acOffTime = millis() | 1;            // klima kapali sayilir; ufleme 8 dk oda sayilmaz
    Serial.printf("Baslangic: kayit yok, klima kapali kabul edildi (neden %d)\n", (int)why);
    return;
  }
  g_power = g_rtc.power;   g_mode = g_rtc.mode;     g_temp = g_rtc.temp;    g_fan = g_rtc.fan;
  g_vpos  = g_rtc.vpos;    g_swingV = g_rtc.swingV; g_swingH = g_rtc.swingH;
  g_turbo = g_rtc.turbo;   g_quiet = g_rtc.quiet;   g_eco = g_rtc.eco;
  g_drying = g_rtc.drying; g_preDryMode = g_rtc.preMode; g_preDryFan = g_rtc.preFan;
  g_preDryTemp = g_rtc.preTemp; g_preDryQuiet = g_rtc.preQuiet; g_preDryTurbo = g_rtc.preTurbo;
  g_clean = g_rtc.clean;
  g_roomBaseline = g_rtc.baseline;
  unsigned long now = millis();
  g_dryEnd = now + g_rtc.dryLeft; g_cleanEnd = now + g_rtc.cleanLeft;
  for (int i = 0; i < MAX_TASKS; i++) {
    tasks[i].condPrev = (g_rtc.conds >> i) & 1;
    if (tasks[i].type == 0 && g_rtc.taskLeft[i]) {
      tasks[i].active = true; tasks[i].triggerAt = now + g_rtc.taskLeft[i];
    }
  }
  if (!g_rtc.settled) g_acOffTime = now | 1;
  Serial.printf("Baslangic: durum geri yuklendi (klima %s, mod %d, %d C)\n",
                g_power ? "ACIK" : "kapali", g_mode, g_temp);
}

// ─── MQTT Publish ──────────────────────────────────────────────────────────
void mqttPublish() {
  if (!mqtt.connected()) return;

  const char* haMode = "off";
  if (g_power) {
    if      (g_mode == kElectraAcCool) haMode = "cool";
    else if (g_mode == kElectraAcHeat) haMode = "heat";
    else if (g_mode == kElectraAcDry)  haMode = "dry";
    else if (g_mode == kElectraAcFan)  haMode = "fan_only";
    else if (g_mode == kElectraAcAuto) haMode = "heat_cool";
  }
  const char* fanStr = "Dusuk";
  if      (g_turbo)                    fanStr = "Turbo";
  else if (g_quiet)                    fanStr = "Sessiz";
  else if (g_fan == kElectraAcFanMed)  fanStr = "Orta";
  else if (g_fan == kElectraAcFanHigh) fanStr = "Yuksek";

  const char* vpn[] = {"Swing","En Ust","2. Nokta","Orta","4. Nokta","En Alt"};
  const char* vpStr = vpn[g_vpos <= 5 ? g_vpos : 0];
  String ip = wifiOk() ? WiFi.localIP().toString() : "0.0.0.0";

  // HA climate state
  char curTok[12];
  if (g_curValid) snprintf(curTok, sizeof(curTok), "%.1f", g_roomTemp);
  else            strcpy(curTok, "null");
  char cBuf[320];
  snprintf(cBuf, sizeof(cBuf),
    "{\"mode\":\"%s\",\"temp\":%d,\"cur\":%s,"
    "\"fan\":\"%s\",\"vpos\":\"%s\","
    "\"adry\":\"%s\",\"err\":%d,\"ip\":\"%s\"}",
    haMode, g_temp, curTok, fanStr, vpStr,
    g_autoDry ? "ON" : "OFF",
    g_verifyError ? 1 : 0, ip.c_str()
  );
  mqtt.publish(MQTT_CSTATE, cBuf, true);

  // Web/genel durum (uzun, okunur anahtarlar) - snprintf, heap-guvenli
  int drm   = g_drying ? (int)(timeLeft(g_dryEnd)   / 60000UL) : 0;
  int clRem = g_clean  ? (int)(timeLeft(g_cleanEnd) / 1000UL)  : 0;

  char tasksBuf[720];
  buildTasks(tasksBuf, sizeof(tasksBuf));

  char rtTok[12];
  if (g_curValid) snprintf(rtTok, sizeof(rtTok), "%.1f", g_roomTemp);
  else            strcpy(rtTok, "-99");

  char jBuf[1100];
  snprintf(jBuf, sizeof(jBuf),
    "{\"power\":%d,\"temp\":%d,\"mode\":%d,\"fan\":%d,"
    "\"swing_v\":%d,\"swing_h\":%d,\"vpos\":%d,"
    "\"turbo\":%d,\"quiet\":%d,\"clean\":%d,\"clean_rem\":%d,\"eco\":%d,"
    "\"dry_shutdown\":%d,\"dry_rem\":%d,\"sensor\":%s,"
    "\"wifi\":%d,\"mqtt\":%d,\"verr\":%d,\"vmsg\":\"%s\","
    "\"adry\":%d,\"veren\":%d,\"clmin\":%d,\"mqsrv\":\"%s\",\"tasks\":%s}",
    g_power?1:0, g_temp, modeToInt(), fanToInt(),
    g_swingV?1:0, g_swingH?1:0, g_vpos,
    g_turbo?1:0, g_quiet?1:0, g_clean?1:0, clRem, g_eco?1:0,
    g_drying?1:0, drm, rtTok,
    wifiOk()?1:0, mqtt.connected()?1:0, g_verifyError?1:0,
    g_verifyError ? g_errorMsg.c_str() : "",
    g_autoDry?1:0, g_verifyEn?1:0, g_cleanMin, g_mqttServer, tasksBuf);
  mqtt.publish(MQTT_STATE, jBuf, true);
}

// ─── MQTT Discovery ────────────────────────────────────────────────────────
void mqttDiscovery() {
  if (!mqtt.connected()) return;

  String dev = String("{\"ids\":[\"") + DEVICE_ID + "\"],"
               "\"name\":\"" + g_devName + "\","
               "\"mf\":\"ESP32\",\"mdl\":\"IR Klima\",\"sw\":\"v18.9\"}";

  // Tum varliklara eklenecek availability (LWT) parcasi
  String avty = String("\"avty_t\":\"") + MQTT_AVAIL +
                "\",\"pl_avail\":\"online\",\"pl_not_avail\":\"offline\",";

  // Climate
  {
    String t = String(DISC_PFX) + "/climate/" + DEVICE_ID + "/config";
    String p = String("{")
      + "\"name\":null,"
      + "\"uniq_id\":\"" + DEVICE_ID + "_climate\","
      + "\"mode_stat_t\":\"" + MQTT_CSTATE + "\","
      + "\"mode_stat_tpl\":\"{{ value_json.mode }}\","
      + "\"mode_cmd_t\":\"" + MQTT_MODE_CMD + "\","
      + "\"modes\":[\"off\",\"cool\",\"heat\",\"dry\",\"fan_only\",\"heat_cool\"],"
      + "\"temp_stat_t\":\"" + MQTT_CSTATE + "\","
      + "\"temp_stat_tpl\":\"{{ value_json.temp }}\","
      + "\"temp_cmd_t\":\"" + MQTT_TEMP_CMD + "\","
      + "\"curr_temp_t\":\"" + MQTT_CSTATE + "\","
      + "\"curr_temp_tpl\":\"{{ value_json.cur if value_json.cur is not none else '' }}\","
      + "\"fan_mode_stat_t\":\"" + MQTT_CSTATE + "\","
      + "\"fan_mode_stat_tpl\":\"{{ value_json.fan }}\","
      + "\"fan_mode_cmd_t\":\"" + MQTT_FAN_CMD + "\","
      + "\"fan_modes\":[\"Sessiz\",\"Dusuk\",\"Orta\",\"Yuksek\",\"Turbo\"],"
      + "\"min_temp\":16,\"max_temp\":32,\"temp_step\":1,"
      + "\"icon\":\"mdi:air-conditioner\","
      + avty
      + "\"dev\":" + dev + "}";
    mqtt.publish(t.c_str(), p.c_str(), true); delay(60);
  }
  // Select: Ufleme Yonu
  {
    String t = String(DISC_PFX) + "/select/" + DEVICE_ID + "/vpos/config";
    String p = String("{\"name\":\"Ufleme Yonu\","
               "\"uniq_id\":\"") + DEVICE_ID + "_vpos\","
               "\"stat_t\":\"" + MQTT_CSTATE + "\","
               "\"val_tpl\":\"{{ value_json.vpos }}\","
               "\"cmd_t\":\"" + MQTT_VPOS_CMD + "\","
               "\"options\":[\"Swing\",\"En Ust\",\"2. Nokta\",\"Orta\",\"4. Nokta\",\"En Alt\"],"
               "\"icon\":\"mdi:arrow-up-down\","
               + avty +
               "\"dev\":" + dev + "}";
    mqtt.publish(t.c_str(), p.c_str(), true); delay(60);
  }
  // Switch: Otomatik Kurut
  {
    String t = String(DISC_PFX) + "/switch/" + DEVICE_ID + "/autodry/config";
    String p = String("{\"name\":\"Otomatik Kurut Kapat\","
               "\"uniq_id\":\"") + DEVICE_ID + "_autodry\","
               "\"stat_t\":\"" + MQTT_CSTATE + "\","
               "\"val_tpl\":\"{{ value_json.adry }}\","
               "\"cmd_t\":\"" + MQTT_ADRY_CMD + "\","
               "\"payload_on\":\"ON\",\"payload_off\":\"OFF\","
               "\"icon\":\"mdi:air-filter\","
               + avty +
               "\"dev\":" + dev + "}";
    mqtt.publish(t.c_str(), p.c_str(), true); delay(60);
  }
  // Binary sensor: Hata
  {
    String t = String(DISC_PFX) + "/binary_sensor/" + DEVICE_ID + "/error/config";
    String p = String("{\"name\":\"Hata\","
               "\"uniq_id\":\"") + DEVICE_ID + "_error\","
               "\"stat_t\":\"" + MQTT_CSTATE + "\","
               "\"val_tpl\":\"{{ value_json.err }}\","
               "\"payload_on\":1,\"payload_off\":0,"
               "\"dev_cla\":\"problem\","
               "\"icon\":\"mdi:alert\","
               + avty +
               "\"dev\":" + dev + "}";
    mqtt.publish(t.c_str(), p.c_str(), true); delay(60);
  }
  // Sensor: Yerel Yonetim (IP)
  {
    String t = String(DISC_PFX) + "/sensor/" + DEVICE_ID + "/ip/config";
    String p = String("{\"name\":\"Yerel Yonetim\","
               "\"uniq_id\":\"") + DEVICE_ID + "_ip\","
               "\"stat_t\":\"" + MQTT_CSTATE + "\","
               "\"val_tpl\":\"http://{{ value_json.ip }}\","
               "\"icon\":\"mdi:web\","
               + avty +
               "\"dev\":" + dev + "}";
    mqtt.publish(t.c_str(), p.c_str(), true); delay(60);
  }

  Serial.println("MQTT Discovery gonderildi (v18.9)");
}

// ─── MQTT Callback ─────────────────────────────────────────────────────────
void mqttCallback(char* topic, byte* payload, unsigned int length) {
  String msg;
  for (unsigned int i = 0; i < length; i++) msg += (char)payload[i];
  String t = String(topic);

  // iClean aktifken hicbir komut gecemez
  if (g_clean) return;

  if (t == MQTT_ADRY_CMD) {
    g_autoDry = (msg == "ON");
    savePrefs();
    mqttPublish(); return;
  }
  if (t == MQTT_FAN_CMD) {
    if      (msg == "Sessiz") { g_quiet = true;  g_turbo = false; }
    else if (msg == "Dusuk")  { g_fan = kElectraAcFanLow;  g_quiet = false; g_turbo = false; }
    else if (msg == "Orta")   { g_fan = kElectraAcFanMed;  g_quiet = false; g_turbo = false; }
    else if (msg == "Yuksek") { g_fan = kElectraAcFanHigh; g_quiet = false; g_turbo = false; }
    else if (msg == "Turbo") {
      if (g_mode == kElectraAcCool || g_mode == kElectraAcHeat) {
        g_turbo = true; g_fan = kElectraAcFanHigh; g_quiet = false;
      } else return;
    }
    if (g_power) sendAC();
    mqttPublish(); return;
  }
  if (t == MQTT_VPOS_CMD) {
    const char* vn[] = {"Swing","En Ust","2. Nokta","Orta","4. Nokta","En Alt"};
    for (int i = 0; i <= 5; i++) {
      if (msg == vn[i]) {
        g_vpos = i; g_swingV = (i == 0);
        if (g_power) sendVPos(i);
        mqttPublish(); break;
      }
    }
    return;
  }
  if (t == MQTT_MODE_CMD) {
    if (msg == "off") {
      if (g_drying) {
        finishDrying();               // kuruyorsa: durdur -> eski moda don
      } else if (g_autoDry && (g_mode == kElectraAcCool || g_mode == kElectraAcDry) && g_power) {
        startDrying();                // sogutma/nem alma -> yogusma var, once kurut
      } else {
        g_power = false;
        g_drying = false; g_quiet = false;
        g_eco   = false; g_verifyActive = false;
      }
      clearError();
      sendAC(); mqttPublish(); return;
    }
    cancelDrying();               // kullanici mod sectiyse kurut-kapat gecersiz
    bool wasOn = g_power; uint8_t oldMode = g_mode;
    g_power = true;
    if      (msg == "cool")     { g_mode = kElectraAcCool; applyModeTemp(g_mode); }
    else if (msg == "heat")     { g_mode = kElectraAcHeat; applyModeTemp(g_mode); }
    else if (msg == "dry")      { g_mode = kElectraAcDry;  }
    else if (msg == "fan_only") { g_mode = kElectraAcFan;  }
    else if (msg == "heat_cool"){ g_mode = kElectraAcAuto; }
    if (g_mode != kElectraAcCool && g_mode != kElectraAcHeat) g_turbo = false;
    if (g_mode != kElectraAcCool) { g_eco = false; }
    verifyAfterMode(wasOn, oldMode);
    sendAC(); mqttPublish(); return;
  }
  if (t == MQTT_TEMP_CMD) {
    int newTemp = msg.toInt();
    if (newTemp >= 16 && newTemp <= 32 &&
        g_mode != kElectraAcFan && g_mode != kElectraAcAuto &&
        g_mode != kElectraAcDry) {
      g_temp = newTemp;
      if (g_power) sendAC();
      mqttPublish();
    }
    return;
  }
}

// ─── MQTT Baglanti ─────────────────────────────────────────────────────────
void mqttConnect() {
  if (!g_mqttServer[0] || !wifiOk() || mqtt.connected()) return;   // adres bos: MQTT kapali
  mqtt.setServer(g_mqttServer, MQTT_PORT_DEFAULT);
  if (mqtt.connect(DEVICE_ID, MQTT_AVAIL, 0, true, "offline")) {
    Serial.printf("MQTT baglandi: %s\n", g_mqttServer);
    mqtt.publish(MQTT_AVAIL, "online", true);
    mqtt.subscribe(MQTT_MODE_CMD);
    mqtt.subscribe(MQTT_TEMP_CMD);
    mqtt.subscribe(MQTT_FAN_CMD);
    mqtt.subscribe(MQTT_VPOS_CMD);
    mqtt.subscribe(MQTT_ADRY_CMD);
    mqttDiscovery();
    mqttPublish();
  } else {
    Serial.printf("MQTT baglanti hatasi: %s\n", g_mqttServer);
  }
}

// ─── Telegram ──────────────────────────────────────────────────────────────
// Ayri gorevde (cekirdek 0) calisir: internet yavas/kopuk olsa da loop() takilmaz.
// Gorev klima degiskenlerine DOKUNMAZ; dugme komutunu kuyrukla loop()'a verir,
// loop() uygular ve cevabi yine kuyrukla dondurur.

// api.telegram.org sertifikasini dogrulayan kok sertifikalar
// (Go Daddy G2: bugun kullanilan. ISRG X1 ve DigiCert G2: degisirse diye yedek)
static const char TG_ROOT_CA[] PROGMEM = R"PEM(
-----BEGIN CERTIFICATE-----
MIIDxTCCAq2gAwIBAgIBADANBgkqhkiG9w0BAQsFADCBgzELMAkGA1UEBhMCVVMx
EDAOBgNVBAgTB0FyaXpvbmExEzARBgNVBAcTClNjb3R0c2RhbGUxGjAYBgNVBAoT
EUdvRGFkZHkuY29tLCBJbmMuMTEwLwYDVQQDEyhHbyBEYWRkeSBSb290IENlcnRp
ZmljYXRlIEF1dGhvcml0eSAtIEcyMB4XDTA5MDkwMTAwMDAwMFoXDTM3MTIzMTIz
NTk1OVowgYMxCzAJBgNVBAYTAlVTMRAwDgYDVQQIEwdBcml6b25hMRMwEQYDVQQH
EwpTY290dHNkYWxlMRowGAYDVQQKExFHb0RhZGR5LmNvbSwgSW5jLjExMC8GA1UE
AxMoR28gRGFkZHkgUm9vdCBDZXJ0aWZpY2F0ZSBBdXRob3JpdHkgLSBHMjCCASIw
DQYJKoZIhvcNAQEBBQADggEPADCCAQoCggEBAL9xYgjx+lk09xvJGKP3gElY6SKD
E6bFIEMBO4Tx5oVJnyfq9oQbTqC023CYxzIBsQU+B07u9PpPL1kwIuerGVZr4oAH
/PMWdYA5UXvl+TW2dE6pjYIT5LY/qQOD+qK+ihVqf94Lw7YZFAXK6sOoBJQ7Rnwy
DfMAZiLIjWltNowRGLfTshxgtDj6AozO091GB94KPutdfMh8+7ArU6SSYmlRJQVh
GkSBjCypQ5Yj36w6gZoOKcUcqeldHraenjAKOc7xiID7S13MMuyFYkMlNAJWJwGR
tDtwKj9useiciAF9n9T521NtYJ2/LOdYq7hfRvzOxBsDPAnrSTFcaUaz4EcCAwEA
AaNCMEAwDwYDVR0TAQH/BAUwAwEB/zAOBgNVHQ8BAf8EBAMCAQYwHQYDVR0OBBYE
FDqahQcQZyi27/a9BUFuIMGU2g/eMA0GCSqGSIb3DQEBCwUAA4IBAQCZ21151fmX
WWcDYfF+OwYxdS2hII5PZYe096acvNjpL9DbWu7PdIxztDhC2gV7+AJ1uP2lsdeu
9tfeE8tTEH6KRtGX+rcuKxGrkLAngPnon1rpN5+r5N9ss4UXnT3ZJE95kTXWXwTr
gIOrmgIttRD02JDHBHNA7XIloKmf7J6raBKZV8aPEjoJpL1E/QYVN8Gb5DKj7Tjo
2GTzLH4U/ALqn83/B2gX2yKQOC16jdFU8WnjXzPKej17CuPKf1855eJ1usV2GDPO
LPAvTK33sefOT6jEm0pUBsV/fdUID+Ic/n4XuKxe9tQWskMJDE32p2u0mYRlynqI
4uJEvlz36hz1
-----END CERTIFICATE-----
-----BEGIN CERTIFICATE-----
MIIFazCCA1OgAwIBAgIRAIIQz7DSQONZRGPgu2OCiwAwDQYJKoZIhvcNAQELBQAw
TzELMAkGA1UEBhMCVVMxKTAnBgNVBAoTIEludGVybmV0IFNlY3VyaXR5IFJlc2Vh
cmNoIEdyb3VwMRUwEwYDVQQDEwxJU1JHIFJvb3QgWDEwHhcNMTUwNjA0MTEwNDM4
WhcNMzUwNjA0MTEwNDM4WjBPMQswCQYDVQQGEwJVUzEpMCcGA1UEChMgSW50ZXJu
ZXQgU2VjdXJpdHkgUmVzZWFyY2ggR3JvdXAxFTATBgNVBAMTDElTUkcgUm9vdCBY
MTCCAiIwDQYJKoZIhvcNAQEBBQADggIPADCCAgoCggIBAK3oJHP0FDfzm54rVygc
h77ct984kIxuPOZXoHj3dcKi/vVqbvYATyjb3miGbESTtrFj/RQSa78f0uoxmyF+
0TM8ukj13Xnfs7j/EvEhmkvBioZxaUpmZmyPfjxwv60pIgbz5MDmgK7iS4+3mX6U
A5/TR5d8mUgjU+g4rk8Kb4Mu0UlXjIB0ttov0DiNewNwIRt18jA8+o+u3dpjq+sW
T8KOEUt+zwvo/7V3LvSye0rgTBIlDHCNAymg4VMk7BPZ7hm/ELNKjD+Jo2FR3qyH
B5T0Y3HsLuJvW5iB4YlcNHlsdu87kGJ55tukmi8mxdAQ4Q7e2RCOFvu396j3x+UC
B5iPNgiV5+I3lg02dZ77DnKxHZu8A/lJBdiB3QW0KtZB6awBdpUKD9jf1b0SHzUv
KBds0pjBqAlkd25HN7rOrFleaJ1/ctaJxQZBKT5ZPt0m9STJEadao0xAH0ahmbWn
OlFuhjuefXKnEgV4We0+UXgVCwOPjdAvBbI+e0ocS3MFEvzG6uBQE3xDk3SzynTn
jh8BCNAw1FtxNrQHusEwMFxIt4I7mKZ9YIqioymCzLq9gwQbooMDQaHWBfEbwrbw
qHyGO0aoSCqI3Haadr8faqU9GY/rOPNk3sgrDQoo//fb4hVC1CLQJ13hef4Y53CI
rU7m2Ys6xt0nUW7/vGT1M0NPAgMBAAGjQjBAMA4GA1UdDwEB/wQEAwIBBjAPBgNV
HRMBAf8EBTADAQH/MB0GA1UdDgQWBBR5tFnme7bl5AFzgAiIyBpY9umbbjANBgkq
hkiG9w0BAQsFAAOCAgEAVR9YqbyyqFDQDLHYGmkgJykIrGF1XIpu+ILlaS/V9lZL
ubhzEFnTIZd+50xx+7LSYK05qAvqFyFWhfFQDlnrzuBZ6brJFe+GnY+EgPbk6ZGQ
3BebYhtF8GaV0nxvwuo77x/Py9auJ/GpsMiu/X1+mvoiBOv/2X/qkSsisRcOj/KK
NFtY2PwByVS5uCbMiogziUwthDyC3+6WVwW6LLv3xLfHTjuCvjHIInNzktHCgKQ5
ORAzI4JMPJ+GslWYHb4phowim57iaztXOoJwTdwJx4nLCgdNbOhdjsnvzqvHu7Ur
TkXWStAmzOVyyghqpZXjFaH3pO3JLF+l+/+sKAIuvtd7u+Nxe5AW0wdeRlN8NwdC
jNPElpzVmbUq4JUagEiuTDkHzsxHpFKVK7q4+63SM1N95R1NbdWhscdCb+ZAJzVc
oyi3B43njTOQ5yOf+1CceWxG1bQVs5ZufpsMljq4Ui0/1lvh+wjChP4kqKOJ2qxq
4RgqsahDYVvTH9w7jXbyLeiNdd8XM2w9U/t7y0Ff/9yi0GE44Za4rF2LN9d11TPA
mRGunUHBcnWEvgJBQl9nJEiU0Zsnvgc/ubhPgXRR4Xq37Z0j4r7g1SgEEzwxA57d
emyPxgcYxn/eR44/KJ4EBs+lVDR3veyJm+kXQ99b21/+jh5Xos1AnX5iItreGCc=
-----END CERTIFICATE-----
-----BEGIN CERTIFICATE-----
MIIDjjCCAnagAwIBAgIQAzrx5qcRqaC7KGSxHQn65TANBgkqhkiG9w0BAQsFADBh
MQswCQYDVQQGEwJVUzEVMBMGA1UEChMMRGlnaUNlcnQgSW5jMRkwFwYDVQQLExB3
d3cuZGlnaWNlcnQuY29tMSAwHgYDVQQDExdEaWdpQ2VydCBHbG9iYWwgUm9vdCBH
MjAeFw0xMzA4MDExMjAwMDBaFw0zODAxMTUxMjAwMDBaMGExCzAJBgNVBAYTAlVT
MRUwEwYDVQQKEwxEaWdpQ2VydCBJbmMxGTAXBgNVBAsTEHd3dy5kaWdpY2VydC5j
b20xIDAeBgNVBAMTF0RpZ2lDZXJ0IEdsb2JhbCBSb290IEcyMIIBIjANBgkqhkiG
9w0BAQEFAAOCAQ8AMIIBCgKCAQEAuzfNNNx7a8myaJCtSnX/RrohCgiN9RlUyfuI
2/Ou8jqJkTx65qsGGmvPrC3oXgkkRLpimn7Wo6h+4FR1IAWsULecYxpsMNzaHxmx
1x7e/dfgy5SDN67sH0NO3Xss0r0upS/kqbitOtSZpLYl6ZtrAGCSYP9PIUkY92eQ
q2EGnI/yuum06ZIya7XzV+hdG82MHauVBJVJ8zUtluNJbd134/tJS7SsVQepj5Wz
tCO7TG1F8PapspUwtP1MVYwnSlcUfIKdzXOS0xZKBgyMUNGPHgm+F6HmIcr9g+UQ
vIOlCsRnKPZzFBQ9RnbDhxSJITRNrw9FDKZJobq7nMWxM4MphQIDAQABo0IwQDAP
BgNVHRMBAf8EBTADAQH/MA4GA1UdDwEB/wQEAwIBhjAdBgNVHQ4EFgQUTiJUIBiV
5uNu5g/6+rkS7QYXjzkwDQYJKoZIhvcNAQELBQADggEBAGBnKJRvDkhj6zHd6mcY
1Yl9PMWLSn/pvtsrF9+wX3N3KjITOYFnQoQj8kVnNeyIv/iPsGEMNKSuIEyExtv4
NeF22d+mQrvHRAiGfzZ0JFrabA0UWTW98kndth/Jsw1HKj2ZL7tcu7XUIOGZX1NG
Fdtom/DzMNU+MeKNhJ7jitralj41E6Vf8PlwUHBHQRFXGU7Aj64GxJUTFy8bJZ91
8rGOmaFvE7FBcf6IKshPECBV1/MUReXgRPTqh5Uykw7+U0b6LJ3/iyK5S9kJRaTe
pLiaWN0bfVKfjllDiIGknibVb63dDcY3fe0Dkhvld1927jyNxF1WW6LZZm6zNTfl
MrY=
-----END CERTIFICATE-----
)PEM";

QueueHandle_t     g_tgCmdQ   = nullptr;   // gorev -> loop: dugme komutu
QueueHandle_t     g_tgRepQ   = nullptr;   // loop -> gorev: cevap
QueueHandle_t     g_tgAlertQ = nullptr;   // loop -> gorev: uyari metni
volatile uint8_t  g_tgState  = 0;         // 0=kapali 1=baglaniyor 2=bagli 3=anahtar hatali 4=baglanti yok
volatile bool     g_tgSave   = false;     // eslesme oldu -> loop() kalici kaydetsin
volatile bool     g_tgPairing = false;    // eslesme penceresi (tgPairOpen ile bakin)
volatile unsigned long g_tgPairAt = 0;
const unsigned long TG_PAIR_MS = 600000UL;   // 10 dk

bool tgPairOpen() { return g_tgPairing && millis() - g_tgPairAt < TG_PAIR_MS; }
// Eski sahibi siler, 10 dk boyunca ilk yazan kisiyi sahip yapmak uzere bekler
void tgPairStart() {
  xSemaphoreTake(g_tgMux, portMAX_DELAY);
  g_tgChat[0] = 0; g_tgName[0] = 0; g_tgNote[0] = 0;
  g_tgPairAt = millis(); g_tgPairing = true;
  xSemaphoreGive(g_tgMux);
}

// Bot anahtari yalnizca "rakam:harf/rakam/_-" icerebilir (adrese ekleniyor)
bool tgTokenValid(const String& s) {
  int c = s.indexOf(':');
  if (c < 5 || s.length() < 30 || s.length() >= sizeof(g_tgToken)) return false;
  for (unsigned int i = 0; i < s.length(); i++) {
    char ch = s[i];
    if ((int)i == c) continue;
    if ((int)i < c ? !isdigit(ch) : !(isalnum(ch) || ch == '_' || ch == '-')) return false;
  }
  return true;
}

// --- loop() tarafi ---------------------------------------------------------
void tgHaCmd(const char* topic, const char* msg) {   // HA ile ayni yoldan gecir
  mqttCallback((char*)topic, (byte*)msg, strlen(msg));
}

const char* tgModeName() {
  if (g_mode == kElectraAcCool) return "❄️ Soğutma";
  if (g_mode == kElectraAcHeat) return "🔥 Isıtma";
  if (g_mode == kElectraAcDry)  return "💧 Nem alma";
  if (g_mode == kElectraAcFan)  return "🌀 Fan modu";
  return "🔄 Otomatik";
}
const char* tgFanName() {
  if (g_turbo) return "Turbo";
  if (g_quiet) return "Sessiz";
  if (g_fan == kElectraAcFanMed)  return "Orta";
  if (g_fan == kElectraAcFanHigh) return "Yüksek";
  return "Düşük";
}

void tgPanel(char* out, size_t n) {
  char line1[128], cur[48];
  bool tempMode = (g_mode == kElectraAcCool || g_mode == kElectraAcHeat);
  if (g_clean)       strcpy(line1, "🧹 <b>iClean çalışıyor</b>");
  else if (g_drying) snprintf(line1, sizeof(line1), "🟡 <b>KURUTUYOR</b>, yaklaşık %d dk kaldı",
                       max(1, (int)((timeLeft(g_dryEnd) + 59999UL) / 60000UL)));
  else if (!g_power) snprintf(line1, sizeof(line1), "🔴 <b>KAPALI</b> (son mod: %s)", tgModeName());
  else if (tempMode) snprintf(line1, sizeof(line1), "🟢 <b>AÇIK</b>\n%s, hedef <b>%d°C</b>", tgModeName(), g_temp);
  else               snprintf(line1, sizeof(line1), "🟢 <b>AÇIK</b>\n%s", tgModeName());

  if (g_curValid) snprintf(cur, sizeof(cur), "%s: %.1f°C", g_sensorMode == 0 ? "Üfleme" : "Oda", g_roomTemp);
  else            strcpy(cur, g_sensorOk ? "Oda: ölçülüyor" : "Sensör yok");

  snprintf(out, n, "%s\n%s\n🌡 %s\n💨 Fan hızı: %s%s", g_devName, line1, cur, tgFanName(),
           g_verifyError ? "\n⚠️ Doğrulama hatası var" : "");
}

void tgExec(const char* c, char* toast) {
  toast[0] = 0;
  if (!strcmp(c, "st")) { strcpy(toast, "Bilgiler güncel"); return; }
  if (g_clean) {
    if (!strcmp(c, "off")) { stopIClean(); mqttPublish(); strcpy(toast, "iClean durduruldu"); }
    else strcpy(toast, "iClean çalışıyor. Durdurmak için Kapat'a basın");
    return;
  }
  bool tempMode = (g_mode == kElectraAcCool || g_mode == kElectraAcHeat);

  if      (!strcmp(c, "cool")) { tgHaCmd(MQTT_MODE_CMD, "cool"); strcpy(toast, "Soğutma açıldı"); }
  else if (!strcmp(c, "heat")) { tgHaCmd(MQTT_MODE_CMD, "heat"); strcpy(toast, "Isıtma açıldı"); }
  else if (!strcmp(c, "fanm")) { tgHaCmd(MQTT_MODE_CMD, "fan_only"); strcpy(toast, "Fan modu açıldı"); }
  else if (!strcmp(c, "off")) {
    // Eski bir paneldeki "Kapat"a ikinci kez basilinca kurutma yarida kesilmesin
    if (g_drying) { strcpy(toast, "Zaten kurutuyor, bitince kapanacak"); return; }
    // Kapali gorunurken de sinyal gider: klima kendi kumandasiyla acilmis olabilir
    bool was = g_power;
    tgHaCmd(MQTT_MODE_CMD, "off");
    strcpy(toast, !was ? "Kapatma sinyali gönderildi" : g_drying ? "Kurutma başladı, bitince kapanacak" : "Klima kapatıldı");
  }
  else if (!strcmp(c, "stop")) {
    if (!g_drying) { strcpy(toast, "Kurutma çalışmıyor"); return; }
    tgHaCmd(MQTT_MODE_CMD, "off");
    strcpy(toast, "Kurutma durduruldu, klima kapandı");
  }
  else if (!strcmp(c, "up") || !strcmp(c, "down")) {
    if (!tempMode) { strcpy(toast, "Sıcaklık yalnızca soğutma ve ısıtmada ayarlanır"); return; }
    char v[6]; snprintf(v, sizeof(v), "%d", g_temp + (c[0] == 'u' ? 1 : -1));
    tgHaCmd(MQTT_TEMP_CMD, v);            // 16-32 siniri orada denetleniyor
    snprintf(toast, TG_TOAST_LEN, "Hedef %d°C", g_temp);
  }
  else if (!strcmp(c, "quiet") || !strcmp(c, "fan")) {
    if (g_drying) { strcpy(toast, "Kurutma sırasında fan değiştirilemez"); return; }
    const char* next;
    if (c[0] == 'q' && !g_quiet)          next = "Sessiz";
    else if (c[0] == 'q')                 next = g_fan == kElectraAcFanHigh ? "Yuksek"
                                               : g_fan == kElectraAcFanMed  ? "Orta" : "Dusuk";
    else if (g_quiet || g_turbo)          next = "Dusuk";
    else if (g_fan == kElectraAcFanLow)   next = "Orta";
    else if (g_fan == kElectraAcFanMed)   next = "Yuksek";
    else                                  next = "Dusuk";
    tgHaCmd(MQTT_FAN_CMD, next);
    snprintf(toast, TG_TOAST_LEN, "Fan hızı: %s", tgFanName());
  }
}

// loop()'tan her tur cagrilir; is yoksa hemen doner
void tgLoop() {
  if (!g_tgCmdQ) return;
  if (g_tgSave) { g_tgSave = false; savePrefs(); }
  char c[TG_CMD_LEN];
  if (xQueueReceive(g_tgCmdQ, c, 0) == pdTRUE) {
    static TgReply r;
    tgExec(c, r.toast);
    tgPanel(r.text, sizeof(r.text));
    r.drying = g_drying;
    xQueueOverwrite(g_tgRepQ, &r);
  }
  static bool prevErr = false;           // hata yeni olustuysa haber ver
  if (g_verifyError && !prevErr) {
    char a[TG_TEXT_LEN];
    snprintf(a, sizeof(a), "⚠️ %s\n%s",
      g_verifyMode == kElectraAcHeat ? "Klima ısıtmıyor: sıcaklık yeterince yükselmedi."
                                     : "Klima soğutmuyor: sıcaklık yeterince düşmedi.",
      g_verifyEn ? "Klima kapatıldı." : "Klima çalışmaya devam ediyor.");
    xQueueOverwrite(g_tgAlertQ, a);
  }
  prevErr = g_verifyError;
}

// --- Telegram gorevi tarafi ------------------------------------------------
// obj konumundaki JSON nesnesinde, YALNIZCA o seviyedeki anahtarin degerini bulur.
// Mesaj metnine yazilan sahte JSON'a kanmaz. Bulamazsa -1.
int tgJson(const String& s, int obj, const char* key) {
  if (obj < 0 || obj >= (int)s.length() || s[obj] != '{') return -1;
  int depth = 0, kl = strlen(key);
  for (int i = obj; i < (int)s.length(); i++) {
    char ch = s[i];
    if (ch == '"') {
      int b = i + 1;
      for (i = b; i < (int)s.length() && s[i] != '"'; i++) if (s[i] == '\\') i++;
      if (depth == 1 && i + 1 < (int)s.length() && s[i + 1] == ':' &&
          i - b == kl && !strncmp(s.c_str() + b, key, kl)) return i + 2;
    }
    else if (ch == '{' || ch == '[') depth++;
    else if (ch == '}' || ch == ']') { if (--depth == 0) return -1; }
  }
  return -1;
}
// Sayi ya da kacissiz metin degerini okur
String tgVal(const String& s, int p) {
  if (p < 0) return "";
  if (s[p] == '"') { int e = s.indexOf('"', p + 1); return e < 0 ? String("") : s.substring(p + 1, e); }
  int e = p;
  while (e < (int)s.length() && (isdigit(s[e]) || s[e] == '-')) e++;
  return s.substring(p, e);
}

// Kisi adini okur: \\uXXXX kodlarini UTF-8'e cevirir, tirnak/ters egik cizgiyi atar
void tgReadName(const String& s, int p, char* out, size_t n) {
  size_t o = 0; uint32_t hi = 0;
  if (p >= 0 && s[p] == '"') for (int i = p + 1; i < (int)s.length() && s[i] != '"'; i++) {
    uint32_t c = (uint8_t)s[i];
    bool uni = false;
    if (c == '\\') {
      if (s[++i] != 'u' || i + 4 >= (int)s.length()) continue;
      c = strtoul(s.substring(i + 1, i + 5).c_str(), nullptr, 16); i += 4; uni = true;
      if (c >= 0xD800 && c < 0xDC00) { hi = c; continue; }
      if (c >= 0xDC00 && c < 0xE000) { if (!hi) continue; c = 0x10000 + ((hi - 0xD800) << 10) + (c - 0xDC00); }
      hi = 0;
    }
    char b[4]; int k = 0;
    if (!uni || c < 0x80) { if (c < 32 || strchr("\"\\<>&", c)) continue; b[k++] = c; }
    else if (c < 0x800)   { b[k++] = 0xC0 | c >> 6; b[k++] = 0x80 | (c & 63); }
    else if (c < 0x10000) { b[k++] = 0xE0 | c >> 12; b[k++] = 0x80 | (c >> 6 & 63); b[k++] = 0x80 | (c & 63); }
    else { b[k++] = 0xF0 | c >> 18; b[k++] = 0x80 | (c >> 12 & 63); b[k++] = 0x80 | (c >> 6 & 63); b[k++] = 0x80 | (c & 63); }
    if (o + k >= n) break;
    memcpy(out + o, b, k); o += k;
  }
  out[o] = 0;
}

// Cagri yapar; HTTP kodunu dondurur (baglanti yoksa negatif)
int tgCall(NetworkClientSecure& net, HTTPClient& http, const char* token,
           const char* method, const String& body, String* out) {
  String url = String("https://api.telegram.org/bot") + token + "/" + method;
  if (!http.begin(net, url)) return -1;
  http.addHeader("Content-Type", "application/json");
  int code = http.POST(body);
  String r = code > 0 ? http.getString() : String("");
  if (out) *out = r;
  http.end();
  return code;
}

// Ayarlar ekraninda gorunen son olay (or. "Panel gonderildi" ya da Telegram'in hatasi)
void tgNote(const char* a, const char* b = "") {
  xSemaphoreTake(g_tgMux, portMAX_DELAY);
  snprintf(g_tgNote, sizeof(g_tgNote), "%s%s", a, b);
  for (char* p = g_tgNote; *p; p++) if (*p == '"' || *p == '\\' || (uint8_t)*p < 32 || (uint8_t)*p > 126) *p = ' ';
  xSemaphoreGive(g_tgMux);
  Serial.printf("Telegram: %s%s\n", a, b);
}

// Mesaj gonderir: baglanti kopmussa bir kez daha dener, sonucu ekrana yazar
bool tgSend(NetworkClientSecure& net, HTTPClient& http, const char* token,
            const char* method, const String& body, const char* okNote) {
  String res;
  int code = tgCall(net, http, token, method, body, &res);
  if (code < 0) { net.stop(); code = tgCall(net, http, token, method, body, &res); }
  if (code == 200) { if (okNote) tgNote(okNote); return true; }
  String d = tgVal(res, tgJson(res, 0, "description"));
  if (d.indexOf("not modified") >= 0) return true;      // panel zaten ayni: hata degil
  char b[96]; snprintf(b, sizeof(b), "Gonderilemedi (%d) ", code);
  tgNote(b, d.c_str());
  return false;
}

String tgEsc(const char* t) {
  String o;
  for (; *t; t++) {
    if (*t == '\n') o += "\\n";
    else { if (*t == '"' || *t == '\\') o += '\\'; o += *t; }
  }
  return o;
}

String tgKeyboard(bool drying) {
  return String("\"parse_mode\":\"HTML\",\"reply_markup\":{\"inline_keyboard\":["
    "[{\"text\":\"❄️ Soğut\",\"callback_data\":\"cool\"},{\"text\":\"🔥 Isıt\",\"callback_data\":\"heat\"},{\"text\":\"🌀 Fan\",\"callback_data\":\"fanm\"}],"
    "[{\"text\":\"➖\",\"callback_data\":\"down\"},{\"text\":\"🔄 Yenile\",\"callback_data\":\"st\"},{\"text\":\"➕\",\"callback_data\":\"up\"}],"
    "[{\"text\":\"🔉 Sessiz\",\"callback_data\":\"quiet\"},{\"text\":\"💨 Hız\",\"callback_data\":\"fan\"},") +
    (drying ? "{\"text\":\"⏹ Durdur\",\"callback_data\":\"stop\"}" : "{\"text\":\"🔴 Kapat\",\"callback_data\":\"off\"}") +
    "]]}";
}

// Komutu loop()'a ver, cevabi bekle
bool tgAsk(const char* cmd, TgReply* r) {
  char c[TG_CMD_LEN]; strlcpy(c, cmd, sizeof(c));
  xQueueReset(g_tgRepQ);
  xQueueOverwrite(g_tgCmdQ, c);
  if (xQueueReceive(g_tgRepQ, r, pdMS_TO_TICKS(8000)) == pdTRUE) return true;
  xQueueReset(g_tgCmdQ);   // loop mesgul (or. AP portali): komut dakikalar sonra uygulanmasin
  return false;
}

void tgTask(void*) {
  static NetworkClientSecure net;
  static HTTPClient http;
  static TgReply r;
  net.setCACert(TG_ROOT_CA);
  net.setHandshakeTimeout(20);
  http.setReuse(true);
  http.setConnectTimeout(10000);
  http.setTimeout(35000);

  char   token[sizeof(g_tgToken)] = "", chat[sizeof(g_tgChat)] = "";
  long   offset = 0;
  bool   fresh  = true;                  // true: bekleyen eski dugme komutlarini uygulama
  unsigned long lastOk = 0;
  int    fails = 0;

  for (;;) {
    bool en;
    xSemaphoreTake(g_tgMux, portMAX_DELAY);
    en = g_tgEn;
    if (strcmp(token, g_tgToken)) { strcpy(token, g_tgToken); offset = 0; fresh = true; fails = 0; g_tgState = 1; }
    strcpy(chat, g_tgChat);
    xSemaphoreGive(g_tgMux);

    if (!en || !token[0]) { g_tgState = 0; net.stop(); fresh = true; vTaskDelay(pdMS_TO_TICKS(1000)); continue; }
    if (!wifiOk())        { g_tgState = 4; net.stop(); vTaskDelay(pdMS_TO_TICKS(2000)); continue; }
    if (g_tgState == 0) g_tgState = 1;

    // Bekleyen uyari
    if (chat[0] && g_tgState == 2) {
      char a[TG_TEXT_LEN];
      if (xQueuePeek(g_tgAlertQ, a, 0) == pdTRUE) {
        if (tgSend(net, http, token, "sendMessage",
              String("{\"chat_id\":") + chat + ",\"text\":\"" + tgEsc(a) + "\"}", "Uyari gonderildi")) xQueueReset(g_tgAlertQ);
      }
    }

    // 60 sn'den uzun koptuysak birikmis dugme basislari artik gecersiz
    if (lastOk && millis() - lastOk > 60000UL) fresh = true;
    String body = String("{\"limit\":1,\"timeout\":") + (fresh ? 0 : 20) +
                  ",\"offset\":" + (fresh ? -1L : offset) +
                  ",\"allowed_updates\":[\"message\",\"callback_query\"]}";
    String res;
    int code = tgCall(net, http, token, "getUpdates", body, &res);
    if (code != 200) {
      g_tgState = (code == 401 || code == 404) ? 3 : 4;
      net.stop();
      if (fails < 6) fails++;
      for (int i = 0; i < fails * 10; i++) {       // 10-60 sn bekle; ayar degisirse hemen don
        vTaskDelay(pdMS_TO_TICKS(1000));
        xSemaphoreTake(g_tgMux, portMAX_DELAY);
        bool chg = strcmp(token, g_tgToken) || !g_tgEn;
        xSemaphoreGive(g_tgMux);
        if (chg) break;
      }
      continue;
    }
    bool stale = fresh;
    fails = 0; fresh = false; lastOk = millis(); g_tgState = 2;

    int p = tgJson(res, 0, "result");
    if (p < 0) {                          // cevap okunamadi (or. bellek yetmedi): hizli donguye girme
      net.stop(); fresh = true;           // takilan mesaji atla
      vTaskDelay(pdMS_TO_TICKS(5000)); continue;
    }
    if (p < 0 || p + 1 >= (int)res.length() || res[p] != '[' || res[p + 1] != '{') continue;
    int upd = p + 1;
    offset = tgVal(res, tgJson(res, upd, "update_id")).toInt() + 1;

    int cb  = tgJson(res, upd, "callback_query");
    int msg = cb >= 0 ? tgJson(res, cb, "message") : tgJson(res, upd, "message");
    String from = tgVal(res, tgJson(res, tgJson(res, msg, "chat"), "id"));
    if (!from.length()) continue;
    xSemaphoreTake(g_tgMux, portMAX_DELAY);   // beklerken numara kaydedilmis olabilir
    strcpy(chat, g_tgChat);
    xSemaphoreGive(g_tgMux);

    if (!chat[0]) {                       // sahibi yok: eslesme
      if (cb >= 0 || tgVal(res, tgJson(res, tgJson(res, msg, "chat"), "type")) != "private") continue;
      String to = String("{\"chat_id\":") + from + ",\"text\":\"";
      if (!tgPairOpen()) {
        tgSend(net, http, token, "sendMessage", to + "Eşleşme kapalı. Klima arayüzünde Ayarlar > Telegram bölümünden Eşleştir'e basın, sonra tekrar yazın.\"}",
               "Mesaj geldi ama eslesme kapali");
        continue;
      }
      if (stale) {                        // bekleyen eski mesajla kimse sahip olmasin
        tgSend(net, http, token, "sendMessage", to + "Eşleşmek için şimdi bir mesaj daha yazın.\"}", "Bir mesaj daha bekleniyor");
        continue;
      }
      char nm[sizeof(g_tgName)];
      tgReadName(res, tgJson(res, tgJson(res, msg, "chat"), "first_name"), nm, sizeof(nm));
      xSemaphoreTake(g_tgMux, portMAX_DELAY);
      bool won = !g_tgChat[0] && from.length() < sizeof(g_tgChat) && !strcmp(token, g_tgToken);
      if (won) {
        strcpy(g_tgChat, from.c_str()); strcpy(g_tgName, nm); strcpy(chat, g_tgChat);
        g_tgPairing = false;
      }
      xSemaphoreGive(g_tgMux);
      if (!won) continue;
      g_tgSave = true;
      if (tgAsk("st", &r))
        tgSend(net, http, token, "sendMessage", to + "✅ Eşleşti, merhaba " + tgEsc(nm) + "!\\n\\n" + tgEsc(r.text) + "\"," +
               tgKeyboard(r.drying) + "}", "Panel gonderildi");
      else
        tgSend(net, http, token, "sendMessage", to + "✅ Eşleşti. Panel için bir mesaj daha yazın.\"}", "Klima mesgul, panel hazirlanamadi");
      continue;
    }
    if (from != chat) {                   // izinsiz sohbet: cevap verme, ekranda goster
      tgNote("Baskasi yazdi, cevap verilmedi");
      continue;
    }

    if (cb < 0) {                         // herhangi bir mesaj: paneli gonder
      if (tgAsk("st", &r))
        tgSend(net, http, token, "sendMessage", String("{\"chat_id\":") + chat + ",\"text\":\"" +
               tgEsc(r.text) + "\"," + tgKeyboard(r.drying) + "}", "Panel gonderildi");
      else
        tgSend(net, http, token, "sendMessage", String("{\"chat_id\":") + chat +
               ",\"text\":\"Klima şu an meşgul, birazdan tekrar yazın.\"}", "Klima mesgul, panel hazirlanamadi");
      continue;
    }
    String data = tgVal(res, tgJson(res, cb, "data"));
    String cbId = tgVal(res, tgJson(res, cb, "id"));
    String mid  = tgVal(res, tgJson(res, msg, "message_id"));
    bool ok = tgAsk(stale ? "st" : data.c_str(), &r);
    const char* toast = !ok ? "Klima şu an meşgul, birazdan Yenile'ye basın"
                      : stale ? "Bağlantı yokken gelen komut uygulanmadı, tekrar basın" : r.toast;
    tgCall(net, http, token, "answerCallbackQuery",
           "{\"callback_query_id\":\"" + cbId + "\",\"text\":\"" + tgEsc(toast) + "\"}", nullptr);
    if (ok) tgSend(net, http, token, "editMessageText", String("{\"chat_id\":") + chat + ",\"message_id\":" + mid +
                   ",\"text\":\"" + tgEsc(r.text) + "\"," + tgKeyboard(r.drying) + "}", "Panel guncellendi");
  }
}

// Gorevi yalnizca Telegram ilk acildiginda baslatir (kapaliyken bellek harcamaz)
void tgStart() {
  if (g_tgCmdQ || !g_tgEn || !g_tgToken[0]) return;
  g_tgRepQ   = xQueueCreate(1, sizeof(TgReply));
  g_tgAlertQ = xQueueCreate(1, TG_TEXT_LEN);
  g_tgCmdQ   = xQueueCreate(1, TG_CMD_LEN);
  xTaskCreatePinnedToCore(tgTask, "telegram", 10240, nullptr, 1, nullptr, 0);
  Serial.println("Telegram gorevi baslatildi");
}

// ─── Web JSON ──────────────────────────────────────────────────────────────
String makeJson() {
  int drm   = g_drying ? (int)(timeLeft(g_dryEnd)   / 60000UL) : 0;
  int clRem = g_clean  ? (int)(timeLeft(g_cleanEnd) / 1000UL)  : 0;

  char tasksBuf[720];
  buildTasks(tasksBuf, sizeof(tasksBuf));

  char rtTok[12];
  if (g_curValid) snprintf(rtTok, sizeof(rtTok), "%.1f", g_roomTemp);
  else            strcpy(rtTok, "-99");

  char buf[1536];
  char note[sizeof(g_tgNote)], who[sizeof(g_tgName)];
  xSemaphoreTake(g_tgMux, portMAX_DELAY);
  strcpy(note, g_tgNote);
  bool paired = g_tgChat[0];
  strcpy(who, g_tgName[0] ? g_tgName : g_tgChat);
  xSemaphoreGive(g_tgMux);
  snprintf(buf, sizeof(buf),
    "{\"p\":%d,\"t\":%d,\"m\":%d,\"f\":%d,\"sv\":%d,\"sh\":%d,\"vp\":%d,"
    "\"tr\":%d,\"qu\":%d,\"cl\":%d,\"clr\":%d,\"ec\":%d,\"dry\":%d,\"drm\":%d,"
    "\"rt\":%s,\"smode\":%d,\"wifi\":%d,\"mqtt\":%d,\"verr\":%d,\"vmsg\":\"%s\","
    "\"adry\":%d,\"veren\":%d,\"clmin\":%d,\"drymin\":%d,\"ntp\":%d,\"mqsrv\":\"%s\","
    "\"nm\":\"%s\",\"tge\":%d,\"tgk\":%d,\"tgs\":%d,\"tgp\":%d,\"tgc\":\"%s\",\"tgn\":\"%s\",\"tasks\":%s}",
    g_power?1:0, g_temp, modeToInt(), fanToInt(), g_swingV?1:0, g_swingH?1:0, g_vpos,
    g_turbo?1:0, g_quiet?1:0, g_clean?1:0, clRem, g_eco?1:0, g_drying?1:0, drm,
    rtTok, g_sensorMode, wifiOk()?1:0, mqtt.connected()?1:0, g_verifyError?1:0,
    g_verifyError ? g_errorMsg.c_str() : "",
    g_autoDry?1:0, g_verifyEn?1:0, g_cleanMin, g_dryMin, g_timeValid?1:0, g_mqttServer,
    g_devName, g_tgEn?1:0, g_tgToken[0]?1:0, (int)g_tgState, paired ? 1 : (tgPairOpen() ? 2 : 0), who, note, tasksBuf);   // anahtarin kendisi gonderilmez
  return String(buf);
}

// ─── HTTP ──────────────────────────────────────────────────────────────────
void respond(int code = 200) {
  server.send(code, "application/json", makeJson());
}

void handleRoot() {
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.sendHeader("Content-Encoding", "gzip");   // sayfa sikistirilmis saklanir
  server.send_P(200, "text/html", (PGM_P)PAGE_HTML_GZ, PAGE_HTML_GZ_LEN);
}

void handleCmd() {
  server.sendHeader("Access-Control-Allow-Origin", "*");
  if (!server.hasArg("c")) { respond(); return; }
  String c = server.arg("c");

  if (c == "s") { respond(); return; }
  // iClean aktifken hicbir komut gecemez
  if (g_clean && c != "clean") { respond(); return; }

  // GUC
  if (c == "power") {
    g_verifyError = false; g_errorMsg = "";
    g_power = !g_power;
    if (!g_power) {
      if (g_drying) {
        finishDrying();                 // kuruyorsa: durdur -> eski moda don
      } else if (g_autoDry && (g_mode == kElectraAcCool || g_mode == kElectraAcDry)) {
        startDrying();                  // sogutma/nem alma -> yogusma var, once kurut
      } else {
        g_drying = false; g_quiet  = false;
        g_eco    = false; g_verifyActive = false;
      }
    } else {
      startVerify();
    }
    sendAC(); mqttPublish(); respond(); return;
  }
  // SICAKLIK
  else if (c == "tu" || c == "td") {
    if (g_mode == kElectraAcFan || g_mode == kElectraAcAuto ||
        g_mode == kElectraAcDry) { respond(); return; }
    if (c == "tu" && g_temp < 32) g_temp++;
    if (c == "td" && g_temp > 16) g_temp--;
    if (g_power) sendAC();
    mqttPublish(); respond(); return;
  }
  // MOD
  else if (c == "mode") {
    int v = server.hasArg("v") ? server.arg("v").toInt() : 0;
    const uint8_t ms[] = {
      kElectraAcCool, kElectraAcHeat, kElectraAcDry,
      kElectraAcFan,  kElectraAcAuto
    };
    if (v >= 0 && v <= 4) {
      cancelDrying();          // kullanici mod sectiyse kurut-kapat gecersiz
      uint8_t oldMode = g_mode;
      g_mode = ms[v];
      applyModeTemp(g_mode);
      if (g_mode != kElectraAcCool && g_mode != kElectraAcHeat) g_turbo = false;
      if (g_mode != kElectraAcCool) { g_eco = false; }
      verifyAfterMode(g_power, oldMode);
      if (!g_power) { respond(); return; }
    }
    sendAC(); mqttPublish(); respond(); return;
  }
  // FAN
  else if (c == "fan") {
    int v = server.hasArg("v") ? server.arg("v").toInt() : 1;
    const uint8_t fs[] = {
      kElectraAcFanAuto, kElectraAcFanLow,
      kElectraAcFanMed,  kElectraAcFanHigh
    };
    if (v >= 1 && v <= 3) { g_fan = fs[v]; g_turbo = false; g_quiet = false; }
    if (g_power) sendAC();
    mqttPublish(); respond(); return;
  }
  // TURBO
  else if (c == "turbo") {
    if (g_mode != kElectraAcCool && g_mode != kElectraAcHeat) {
      respond(); return;
    }
    g_turbo = !g_turbo;
    if (g_turbo) {
      g_fan = kElectraAcFanHigh; g_quiet = false;
      g_eco  = false;
    }
    if (g_power) sendAC();
    mqttPublish(); respond(); return;
  }
  // UFLEME NOKTASI
  else if (c == "vpos") {
    int v = server.hasArg("v") ? server.arg("v").toInt() : 0;
    if (v >= 0 && v <= 5) {
      g_vpos = v; g_swingV = (v == 0);
      if (g_power) sendVPos(v);
      mqttPublish(); respond(); return;
    }
    respond(); return;
  }
  // SWING (yatay) - dikeyden bagimsiz
  else if (c == "sh") {
    g_swingH = !g_swingH;
    if (g_power) sendAC();
    mqttPublish(); respond(); return;
  }
  // SESSIZ
  else if (c == "quiet") {
    g_quiet = !g_quiet;
    if (g_quiet) g_turbo = false;
    if (g_power) sendAC();
    mqttPublish(); respond(); return;
  }
  // ECO - fan hizindan bagimsiz
  else if (c == "eco") {
    if (g_mode != kElectraAcCool) { respond(); return; }
    g_eco = !g_eco;
    if (g_eco) g_turbo = false;   // turbo ile celisir; fan hizina dokunma
    if (g_power) sendEco();
    mqttPublish(); respond(); return;
  }
  // iCLEAN - ikinci basis klimada da durdurur; sure kendi dolarsa sinyal gitmez
  else if (c == "clean") {
    if (!g_clean) {
      if (g_power) { respond(); return; }
      g_clean    = true;
      g_cleanEnd = millis() + (unsigned long)g_cleanMin * 60000UL;
      sendIClean();
    } else {
      stopIClean();                          // klimada da durdur
    }
    mqttPublish(); respond(); return;
  }
  // MANUEL KURUT
  else if (c == "dryon") {
    startDrying(); sendAC(); mqttPublish(); respond(); return;
  }
  else if (c == "dryoff") {
    if (g_drying) finishDrying();   // kuruyorsa: eski moda don, kapali kal
    else { g_drying = false; g_power = false; }
    sendAC(); mqttPublish(); respond(); return;
  }
  // OTO KURUT TOGGLE
  else if (c == "autodry") {
    g_autoDry = !g_autoDry;
    savePrefs(); mqttPublish(); respond(); return;
  }
  // AYARLAR: MQTT sunucu
  else if (c == "setmqtt") {
    if (server.hasArg("v")) {
      String v = server.arg("v"); v.trim();
      if (!setMqttAddr(v)) { respond(400); return; }
      {                                      // bos: MQTT kapatilir
        savePrefs();
        if (mqtt.connected()) mqtt.publish(MQTT_AVAIL, "offline", true);
        mqtt.disconnect();
        mqtt.setServer(g_mqttServer, MQTT_PORT_DEFAULT);
      }
    }
    respond(); return;
  }
  // AYARLAR: gorunen ad. MQTT adresleri ve kimlik degismez, HA yalnizca adi gunceller
  else if (c == "setname") {
    if (!server.hasArg("k")) { respond(400); return; }
    setDevName(server.arg("k"));
    savePrefs(); mqttDiscovery();
    respond(); return;
  }
  // AYARLAR: Telegram (k=bot anahtari). Kaydedince eslesme penceresi acilir.
  else if (c == "settg") {
    String k = server.arg("k"); k.trim();
    if (!tgTokenValid(k)) { respond(400); return; }
    xSemaphoreTake(g_tgMux, portMAX_DELAY);
    k.toCharArray(g_tgToken, sizeof(g_tgToken));
    g_tgEn = true;
    xSemaphoreGive(g_tgMux);
    tgPairStart();
    savePrefs(); tgStart();
    respond(); return;
  }
  // Eslesmeyi sifirla / yeniden ac
  else if (c == "tgpair") {
    if (g_tgToken[0]) { tgPairStart(); savePrefs(); }
    respond(); return;
  }
  else if (c == "tgen") {
    if (g_tgToken[0]) {
      xSemaphoreTake(g_tgMux, portMAX_DELAY);
      g_tgEn = !g_tgEn;
      xSemaphoreGive(g_tgMux);
      savePrefs(); tgStart();
    }
    respond(); return;
  }
  // AYARLAR: iClean suresi
  else if (c == "setclean") {
    if (server.hasArg("v")) {
      int v = server.arg("v").toInt();
      if (v >= 5 && v <= 60) {
        g_cleanMin = v;
        savePrefs();
      }
    }
    respond(); return;
  }
  // AYARLAR: Kurut-kapat fan suresi
  else if (c == "setdry") {
    if (server.hasArg("v")) {
      int v = server.arg("v").toInt();
      if (v >= 5 && v <= 30) {
        g_dryMin = v;
        savePrefs();
      }
    }
    respond(); return;
  }
  // AYARLAR: Hata algilama toggle
  else if (c == "setverify") {
    g_verifyEn = !g_verifyEn;
    savePrefs(); mqttPublish(); respond(); return;
  }
  // ZAMANLAYICI: gorev ekle/guncelle
  else if (c == "settask") {
    int i = server.hasArg("i") ? server.arg("i").toInt() : -1;
    if (i < 0 || i >= MAX_TASKS) { respond(); return; }
    int ty = server.hasArg("ty") ? server.arg("ty").toInt() : 0;
    int ac = server.hasArg("ac") ? server.arg("ac").toInt() : 0;
    int md = server.hasArg("md") ? server.arg("md").toInt() : 0;
    Task t;
    t.type   = (uint8_t)constrain(ty, 0, 2);
    t.action = (t.type == 2) ? 1 : (uint8_t)constrain(ac, 0, 1); // sicaklik = sadece ac
    t.mode   = (md == 1 || md == 4) ? (uint8_t)md : 0;
    if (t.type == 0) {                       // SURE (tek seferlik)
      long sec = server.hasArg("sec") ? atol(server.arg("sec").c_str()) : 0;
      if (sec <= 0 || sec > 1728000L) { respond(); return; }   // en fazla 20 gun
      t.triggerAt = millis() + (unsigned long)sec * 1000UL;
    } else if (t.type == 1) {                // SAAT
      t.hh   = (uint8_t)constrain(server.arg("hh").toInt(), 0, 23);
      t.mm   = (uint8_t)constrain(server.arg("mm").toInt(), 0, 59);
      t.days = server.hasArg("days") ? (uint8_t)server.arg("days").toInt() : 0;
      if (!t.days) { respond(); return; }
      t.lastFireDay = -1;
    } else {                                 // SICAKLIK
      t.temp = (int8_t)constrain(server.arg("tmp").toInt(), 10, 35);
      t.dir  = server.hasArg("dir") ? (server.arg("dir").toInt() ? 1 : 0) : 0;
      t.days = server.hasArg("days") ? (uint8_t)server.arg("days").toInt() : 0;
      if (!t.days) { respond(); return; }
      t.condPrev = false;
    }
    t.active = true;
    tasks[i] = t;
    saveTasks();
    respond(); return;
  }
  else if (c == "deltask") {
    int i = server.hasArg("i") ? server.arg("i").toInt() : 0;
    if (i >= 0 && i < MAX_TASKS) tasks[i].active = false;
    saveTasks();
    respond(); return;
  }
  // AP MODU: WiFiManager kurulum portali (loop icinde calistirilir)
  else if (c == "apmode") {
    g_apRequested = true;
    respond(); return;
  }

  respond();
}

// ─── Periyodik: Dogrulama ──────────────────────────────────────────────────
void checkVerify() {
  if (!g_sensorOk) { g_verifyActive = false; return; }   // olcum yoksa karar verme
  // Hata varsa: sicaklik dogru yonde gidiyorsa otomatik temizle
  if (g_verifyError && g_power) {
    bool clearing = false;
    if (g_mode == kElectraAcCool && g_roomTemp < g_verifyRef - VERIFY_AUTO_DELTA)
      clearing = true;
    if (g_mode == kElectraAcHeat && g_roomTemp > g_verifyRef + VERIFY_AUTO_DELTA)
      clearing = true;
    if (clearing) {
      Serial.println("Hata otomatik temizlendi, sicaklik degisiyor");
      clearError();
      startVerify();
      mqttPublish();
    }
    return;
  }

  if (!g_verifyActive || !g_power) { g_verifyActive = false; return; }
  if (g_mode != kElectraAcCool && g_mode != kElectraAcHeat) {
    g_verifyActive = false; return;
  }

  unsigned long elapsed = millis() - g_verifyStart;
  unsigned long limit   = (g_mode == kElectraAcCool) ? VERIFY_COOL_MS : VERIFY_HEAT_MS;
  if (elapsed < limit) return;

  g_verifyActive = false;
  float delta = (g_mode == kElectraAcCool) ? VERIFY_COOL_DELTA : VERIFY_HEAT_DELTA;
  bool  ok    = (g_mode == kElectraAcCool)
    ? (g_roomTemp < g_verifyRef - delta)
    : (g_roomTemp > g_verifyRef + delta);

  if (!ok) {
    g_verifyError = true;
    g_errorMsg    = (g_mode == kElectraAcCool)
      ? "Sogutma dogrulanamadi! Sicaklik yeterince dusmedi."
      : "Isitma dogrulanamadi! Sicaklik yeterince yukselmedi.";
    Serial.println("HATA: " + g_errorMsg);
    if (g_verifyEn) {
      // Hata algilama aktif: klimayi kapat
      g_power = false;
      sendAC();
    }
    mqttPublish();
  } else {
    Serial.println("Dogrulama basarili.");
  }
}

// ─── Periyodik: iClean ─────────────────────────────────────────────────────
void checkClean() {
  if (!g_clean) return;
  if (!timeLeft(g_cleanEnd)) {
    // Sure doldu: sadece paneli serbest birak, IR gonderme
    g_clean = false; g_cleanEnd = 0;
    mqttPublish();
    Serial.println("iClean suresi doldu");
  }
}

// ─── Periyodik: Kurutma ────────────────────────────────────────────────────
void checkDrying() {
  if (g_drying && !timeLeft(g_dryEnd)) {
    finishDrying();               // eski moda (sogut) don, kapali kal
    sendAC(); mqttPublish();
    Serial.println("Kurutma bitti - eski moda donuldu (kapali)");
  }
}

// ─── Periyodik: Zamanlayici ────────────────────────────────────────────────
// Not: parametre olarak indeks alir (Task& alirsa Arduino oto-prototip uretimi
// struct'tan once gelip derleme hatasi veriyor).
void execTaskAction(int i) {
  Task& t = tasks[i];
  if (t.action == 0) {                       // KAPAT
    // Kurut-kapat aktif ve sogutma calisiyorsa: once 15 dk fan ile kurut,
    // sonra checkDrying otomatik kapatir. Aksi halde direkt kapat.
    if (g_drying) {
      finishDrying();               // zaten kuruyorsa: durdur -> eski moda don
    } else if (g_autoDry && (g_mode == kElectraAcCool || g_mode == kElectraAcDry) && g_power) {
      startDrying();              // sogutma/nem alma -> yogusma var, once kurut
    } else {
      g_power = false; g_drying = false;
    }
    clearError();
    sendAC(); mqttPublish();
  } else {                                   // AC (mod: 0 soguk,1 sicak,4 oto)
    cancelDrying();             // gorev mod sectiyse kurut-kapat gecersiz
    uint8_t m = (t.mode == 1) ? kElectraAcHeat
              : (t.mode == 4) ? kElectraAcAuto
              : kElectraAcCool;
    bool wasOn = g_power; uint8_t oldMode = g_mode;
    g_mode = m; applyModeTemp(g_mode);
    if (g_mode != kElectraAcCool && g_mode != kElectraAcHeat) g_turbo = false;
    if (g_mode != kElectraAcCool) g_eco = false;
    g_power = true;
    verifyAfterMode(wasOn, oldMode);
    sendAC(); mqttPublish();
  }
}

void checkTasks() {
  struct tm now;
  bool timeOk = getNow(&now);
  g_timeValid = timeOk;
  int curDayBit = -1, curMin = -1, curYday = -1;
  if (timeOk) {
    curDayBit = (now.tm_wday == 0) ? 6 : (now.tm_wday - 1); // Pzt=0..Paz=6
    curMin    = now.tm_hour * 60 + now.tm_min;
    curYday   = now.tm_yday;
  }

  for (int i = 0; i < MAX_TASKS; i++) {
    Task& t = tasks[i];
    if (!t.active) continue;
    if (g_clean)  continue;   // iClean aktifken gorev tetikleme

    if (t.type == 0) {                        // SURE (tek seferlik)
      if (!timeLeft(t.triggerAt)) {
        t.active = false;
        execTaskAction(i);
      }
    } else if (t.type == 1) {                 // SAAT (secili gunlerde)
      if (!timeOk) continue;
      if (!(t.days & (1 << curDayBit))) continue;
      if (curMin == (t.hh * 60 + t.mm) && t.lastFireDay != curYday) {
        t.lastFireDay = curYday;
        execTaskAction(i);
      }
    } else {                                  // SICAKLIK (sadece klima KAPALIYKEN, ac)
      if (!timeOk) continue;
      if (!(t.days & (1 << curDayBit))) continue;
      // Sensor sadece klima kapali ve oda degeri gecerliyken odayi olcer.
      if (g_power || !g_curValid) continue;
      bool cond = (t.dir == 1) ? (g_roomTemp > t.temp) : (g_roomTemp < t.temp);
      if (cond && !t.condPrev) execTaskAction(i);   // yukselen kenar -> ac
      t.condPrev = cond;
    }
  }
}

// ─── LED ───────────────────────────────────────────────────────────────────
void updateLED() {
  static unsigned long lastToggle = 0;
  static bool ledState = false;
  if (wifiOk()) {
    if (ledState) { ledState = false; digitalWrite(LED_PIN, LOW); }
  } else {
    if (millis() - lastToggle >= 200) {
      lastToggle = millis();
      ledState   = !ledState;
      digitalWrite(LED_PIN, ledState ? HIGH : LOW);
    }
  }
}

// ─── WiFiManager Callback ──────────────────────────────────────────────────
bool shouldSaveMqtt = false;
void saveConfigCallback() { shouldSaveMqtt = true; }

// ─── AP Modu (talep uzerine kurulum portali) ───────────────────────────────
void enterConfigPortal() {
  Serial.println("AP modu: kurulum portali baslatiliyor (Akilli-Kumanda)...");
  saveRtc();              // portalde guncelleme yapilirsa durum korunsun
  mqtt.disconnect();
  server.stop();          // port 80'i serbest birak (portal de 80 kullanir)
  MDNS.end();
  WiFiManagerParameter custom_mqtt("mqtt_srv", "MQTT Sunucu (IP veya hostname)",
                                   g_mqttServer, 63);
  WiFiManager wm;
  wm.setTitle(g_devName);
  wm.addParameter(&custom_mqtt);
  wm.setSaveConfigCallback(saveConfigCallback);
  wm.setConfigPortalTimeout(300); // 5 dk
  shouldSaveMqtt = false;
  wm.startConfigPortal("Akilli-Kumanda");   // bloklar (portal kapanana/timeout'a kadar)
  if (shouldSaveMqtt) {
    String ns = custom_mqtt.getValue(); ns.trim();
    if (ns.length() > 0 && setMqttAddr(ns)) savePrefs();
  }
  // Portal kapandi: ana web sunucusunu ve mDNS'i geri ac
  server.begin();
  if (MDNS.begin("akilli-kumanda")) MDNS.addService("http", "tcp", 80);
  mqtt.setServer(g_mqttServer, MQTT_PORT_DEFAULT);
  if (wifiOk()) { applyWifiTxPower(); ntpSetup(); mqttConnect(); }
  Serial.println("AP modu bitti, normale donuldu.");
}

// ─── Setup ─────────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  Serial.println("\n=== AKILLI KUMANDA v18.9 ===");

  // CPU frekansini duşur - isinma azaltma
  setCpuFrequencyMhz(80);
  Serial.println("CPU: 80MHz");

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  esp_bt_controller_disable();
  esp_bt_controller_deinit();
  btStop();
  Serial.println("Bluetooth: KAPALI");

  sensors.begin();
  Serial.println("DS18B20: Hazir");
  ac.begin();

  // Kalici ayarlari yukle (autoDry dahil)
  loadIdentity();
  loadPrefs();
  loadTasks();
  restoreRtc();

  // NOT: WiFi.setTxPower BURADA cagrilmaz - surucu henuz baslamadigi icin
  // etkisiz kalir. Baglanti kurulduktan sonra applyWifiTxPower() ile uygulanir.

  WiFiManagerParameter custom_mqtt("mqtt_srv", "MQTT Sunucu (IP veya hostname)",
                                   g_mqttServer, 63);
  WiFiManager wm;
  wm.setTitle(g_devName);
  wm.addParameter(&custom_mqtt);
  wm.setSaveConfigCallback(saveConfigCallback);
  wm.setConfigPortalTimeout(300); // 5 dakika
  wm.setConnectTimeout(15);
  wm.setConnectRetries(3);

  bool connected = wm.autoConnect("Akilli-Kumanda");
  if (connected) {
    Serial.println("WiFi baglandi: " + WiFi.localIP().toString());
    applyWifiTxPower();   // guc ayari: surucu basladiktan SONRA
    ntpSetup();   // zaman: boot'ta hemen cek
  } else {
    Serial.println("WiFi baglananamadi - devam ediliyor");
  }

  if (shouldSaveMqtt) {
    String newSrv = custom_mqtt.getValue();
    newSrv.trim();
    if (newSrv.length() > 0 && setMqttAddr(newSrv)) savePrefs();
  }

  mqtt.setBufferSize(1536);
  mqtt.setCallback(mqttCallback);
  mqtt.setServer(g_mqttServer, MQTT_PORT_DEFAULT);
  mqttConnect();

  server.on("/",    handleRoot);
  server.on("/cmd", handleCmd);
  server.begin();
  Serial.println("Web sunucu hazir");

  if (MDNS.begin("akilli-kumanda")) {
    MDNS.addService("http", "tcp", 80);
    Serial.println("mDNS: akilli-kumanda.local hazir");
  }

  float bootTemp = readDS18B20();
  sensorSample(bootTemp);
  sensors.setWaitForConversion(false);   // bundan sonra beklemeden oku (readTemp)
  sensors.requestTemperatures(); g_lastTempRead = millis();
  updateSensorMode();
  Serial.printf("Boot: sensor %.1fC\n", bootTemp);

  tgStart();   // Telegram ayarliysa

  mqttPublish();
  Serial.println("Hazir.");
}

// ─── Loop ──────────────────────────────────────────────────────────────────
unsigned long lastRtc    = 0;
unsigned long lastVerify = 0;
unsigned long lastClean  = 0;
unsigned long lastDry    = 0;
unsigned long lastTask   = 0;
unsigned long lastWiFi   = 0;
unsigned long lastMqtt   = 0;

void loop() {
  server.handleClient();

  if (g_apRequested) {          // AP modu talebi: portali calistir, sonra don
    g_apRequested = false;
    enterConfigPortal();
    return;
  }

  readTemp();
  updateSensorMode();
  updateLED();
  tgLoop();

  if (millis() - lastRtc    >  1000UL) { lastRtc    = millis(); saveRtc();     }
  if (millis() - lastVerify >  5000UL) { lastVerify = millis(); checkVerify(); }
  if (millis() - lastClean  > 10000UL) { lastClean  = millis(); checkClean();  }
  if (millis() - lastDry    > 10000UL) { lastDry    = millis(); checkDrying(); }
  if (millis() - lastTask   >  5000UL) { lastTask   = millis(); checkTasks();  }

  if (millis() - lastWiFi > 30000UL) {
    lastWiFi = millis();
    static bool wasConnected = false;
    static unsigned long lastNtpTry = 0;
    bool nowConnected = wifiOk();
    if (!nowConnected) {
      Serial.println("WiFi koptu, yeniden baglaniliyor...");
      WiFi.reconnect();
    } else if (!wasConnected) {
      // Kopukluktan yeni donuldu: TX gucu sifirlanmis olabilir -> tekrar uygula
      applyWifiTxPower();
      // Boot'ta WiFi yoksa NTP hic baslatilmamistir -> saat yoksa simdi iste
      if (!g_timeValid) { ntpSetup(); lastNtpTry = millis(); }
    } else if (!g_timeValid && millis() - lastNtpTry > 300000UL) {
      // Bagli ama saat hala yok (or. internet hatti gec hazir oldu) -> 5 dk'da bir dene
      ntpSetup(); lastNtpTry = millis();
    }
    wasConnected = nowConnected;
  }

  if (millis() - lastMqtt > 60000UL) {
    lastMqtt = millis();
    if (!mqtt.connected()) mqttConnect();
    else mqttPublish();
  }
  if (mqtt.connected()) mqtt.loop();
  delay(1);
}
