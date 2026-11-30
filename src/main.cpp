/*
 * ZED Ofis Kapısı — ESP32-CAM (AI Thinker)
 * Hareket algılama + Telegram albüm + canlı yayın
 *
 * Mimari:
 *  - Kameraya YALNIZCA cameraTask erişir (tek tüketici). Son geçerli kareyi
 *    paylaşılan PSRAM tamponuna kopyalar ve hareketi değerlendirir.
 *  - Port 81 yayın handler'ı kameraya dokunmaz; paylaşılan tampondan okur
 *    (lru_purge + timeout + Cache-Control korumalı).
 *  - Burst (3 kare) çekimi loop() içinde yapılır; bu sırada cameraTask duraklatılır.
 *    Telegram yüklemesi sırasında cameraTask devam eder, canlı yayın donmaz.
 *  - Yapışık kareler realJpegLen() ile ilk JPEG'e kırpılır.
 *  - Sürekli kayan medyan referans + GLITCH_RATIO + dakika başı albüm sınırı.
 *  - Sınır dolunca olay sessizce kaybolmaz: pencere başına tek bir metin bildirimi gider.
 *
 * secrets.h içinde tanımlı olmalı:
 *   #define WIFI_SSID      "..."
 *   #define WIFI_PASS      "..."
 *   #define TELEGRAM_TOKEN "..."
 *   #define TELEGRAM_CHAT  "..."
 *
 * Arduino-ESP32 2.x çekirdeği içindir (ledcSetup / esp_task_wdt_init(30, true)).
 */

#include "esp_camera.h"
#include "esp_http_server.h"
#include "esp_task_wdt.h"
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <WebServer.h>
#include <time.h>
#include "secrets.h"

// --- SABİT IP VE DNS AYARLARI ---
IPAddress local_IP(192, 168, 1, 103);
IPAddress gateway(192, 168, 1, 1);
IPAddress subnet(255, 255, 255, 0);
IPAddress primaryDNS(8, 8, 8, 8);
IPAddress secondaryDNS(1, 1, 1, 1);

// --- DONANIM ---
#define FLASH_LED_PIN           4
#define FLASH_PWM_CHANNEL       2
#define FLASH_BRIGHTNESS        90       // ~%35

// --- ALGILAMA ---
#define CAM_LOOP_MS             100UL    // Kamera görevi periyodu (~10 FPS yayın + kontrol)
#define DIFF_RATIO_THRESHOLD    0.12f    // Referansın %12'si
#define MIN_DIFF_BYTES          900      // Karanlık sahne alt sınırı
#define REQUIRED_CONFIRM_HITS   2        // Ardışık onay sayısı
#define MEDIAN_WINDOW           7        // Sürekli kayan medyan referans penceresi
#define WARMUP_MIN_FRAMES       5        // İlk referans kurulumu için minimum kare
#define GLITCH_RATIO            1.8f     // Referansın 1.8 katından büyük kare = sürücü hatası
#define GLITCH_RESET_COUNT      20       // Bu kadar ardışık "glitch" = sahne kalıcı değişti, referansı sıfırla

// --- BURST / TELEGRAM ---
#define BURST_TOTAL_SHOTS       3
#define BURST_INTERVAL_MS       400UL
#define COOLDOWN_MS             5000UL
#define MAX_ALBUMS_PER_WINDOW   5        // Bu pencerede en fazla bu kadar otomatik albüm
#define ALBUM_WINDOW_MS         60000UL  // 1 dakika

// --- AI THINKER ESP32-CAM PİNLERİ ---
#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27
#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5
#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22

WebServer server(80);
httpd_handle_t stream_httpd = NULL;

// --- Paylaşılan son kare (cameraTask yazar, Port 81 yayın okur) ---
SemaphoreHandle_t frameMutex = NULL;
uint8_t* latestJpg = nullptr;
size_t latestLen = 0;
size_t latestCap = 0;
volatile uint32_t frameSeq = 0;

// --- Görevler arası bayraklar ---
volatile bool pauseCamTask = false;
volatile bool camTaskPaused = false;
volatile bool isCapturingBurst = false;
volatile bool manualTriggerRequested = false;
volatile bool motionPending = false;
volatile bool refResetRequested = false;
volatile int pendingDiff = 0;
volatile int pendingThresh = 0;
volatile unsigned long cooldownUntilMs = 0;

// --- Hareket durumu (yalnızca cameraTask yazar) ---
volatile size_t refFrameSize = 0;
volatile size_t lastFrameSize = 0;
volatile int lastDiffBytes = 0;
volatile int currentDynamicThresh = 0;
volatile uint32_t glitchTotal = 0;
volatile uint32_t gluedTotal = 0;
int confirmStreak = 0;
int glitchStreak = 0;

size_t refWindow[MEDIAN_WINDOW] = {0};
int refWindowCount = 0;
int refWindowIdx = 0;

// --- Loop durumu ---
String lastEventTime = "Henüz yok";
uint32_t sentAlbumCount = 0;
uint32_t skippedAlbumCount = 0;
unsigned long albumTimes[MAX_ALBUMS_PER_WINDOW] = {0};
int albumTimesIdx = 0;
bool limitNoticeSent = false;
unsigned long lastWifiCheckMs = 0;

// ---------------------------------------------------------------------------
// Yardımcılar
// ---------------------------------------------------------------------------

void setFlashLed(bool on) {
  ledcWrite(FLASH_PWM_CHANNEL, on ? FLASH_BRIGHTNESS : 0);
}

void getFormattedTimeBuf(char* buf, size_t len) {
  struct tm ti;
  if (!getLocalTime(&ti, 50)) {
    snprintf(buf, len, "--.--.---- --:--:--");
    return;
  }
  snprintf(buf, len, "%02d.%02d.%04d %02d:%02d:%02d",
           ti.tm_mday, ti.tm_mon + 1, ti.tm_year + 1900,
           ti.tm_hour, ti.tm_min, ti.tm_sec);
}

// İlk JPEG'in gerçek uzunluğu. FF D9 sıkıştırılmış verinin içinde geçemez,
// bu yüzden ilk FF D9 ilk resmin sonudur. Geçersiz karede 0 döner.
static size_t realJpegLen(const uint8_t* b, size_t len) {
  if (!b || len < 4 || b[0] != 0xFF || b[1] != 0xD8) return 0;
  for (size_t i = 2; i + 1 < len; i++) {
    if (b[i] == 0xFF && b[i + 1] == 0xD9) return i + 2;
  }
  return 0;
}

static void pushRefSample(size_t sz) {
  refWindow[refWindowIdx] = sz;
  refWindowIdx = (refWindowIdx + 1) % MEDIAN_WINDOW;
  if (refWindowCount < MEDIAN_WINDOW) refWindowCount++;
}

static size_t medianOfWindow() {
  if (refWindowCount == 0) return 0;
  size_t t[MEDIAN_WINDOW];
  for (int i = 0; i < refWindowCount; i++) t[i] = refWindow[i];
  for (int i = 1; i < refWindowCount; i++) {
    size_t k = t[i];
    int j = i - 1;
    while (j >= 0 && t[j] > k) {
      t[j + 1] = t[j];
      j--;
    }
    t[j + 1] = k;
  }
  return t[refWindowCount / 2];
}

// ---------------------------------------------------------------------------
// Hareket değerlendirme (yalnızca cameraTask çağırır)
// ---------------------------------------------------------------------------

static void evaluateMotion(size_t sz) {
  lastFrameSize = sz;

  if (refResetRequested) {
    refResetRequested = false;
    refWindowCount = 0;
    refWindowIdx = 0;
    refFrameSize = 0;
    confirmStreak = 0;
    glitchStreak = 0;
  }

  // İlk referansı kayan medyanla kur
  if (refWindowCount < WARMUP_MIN_FRAMES) {
    pushRefSample(sz);
    if (refWindowCount == WARMUP_MIN_FRAMES) {
      refFrameSize = medianOfWindow();
      Serial.printf("[REF] Medyan referans kuruldu: %u byte\n", (unsigned)refFrameSize);
    }
    return;
  }

  // Sürücü hatası (kırpmaya rağmen anormal büyük kare)
  if (sz > (size_t)(refFrameSize * GLITCH_RATIO)) {
    glitchTotal++;
    if (++glitchStreak >= GLITCH_RESET_COUNT) {
      Serial.println("[REF] Sahne kalici olarak degisti, referans yeniden kuruluyor.");
      refResetRequested = true;
    }
    return;
  }
  glitchStreak = 0;

  int thr = (int)(refFrameSize * DIFF_RATIO_THRESHOLD);
  if (thr < MIN_DIFF_BYTES) thr = MIN_DIFF_BYTES;
  currentDynamicThresh = thr;

  int diff = abs((int)sz - (int)refFrameSize);
  lastDiffBytes = diff;

  // Soğuma: referansı sahneye uydur, tetikleme yapma
  if ((long)(millis() - cooldownUntilMs) < 0) {
    pushRefSample(sz);
    refFrameSize = medianOfWindow();
    confirmStreak = 0;
    return;
  }

  if (motionPending) return; // loop henüz önceki tetiği işlemedi

  if (diff >= thr) {
    confirmStreak++;
    Serial.printf("Aday Hareket (%d/%d) | Boyut: %u | MedyanRef: %u | Fark: %d / %d\n",
                  confirmStreak, REQUIRED_CONFIRM_HITS,
                  (unsigned)sz, (unsigned)refFrameSize, diff, thr);
    if (confirmStreak >= REQUIRED_CONFIRM_HITS) {
      confirmStreak = 0;
      pendingDiff = diff;
      pendingThresh = thr;
      motionPending = true;
    }
  } else {
    confirmStreak = 0;
    pushRefSample(sz);
    refFrameSize = medianOfWindow();
  }
}

// ---------------------------------------------------------------------------
// Kamera görevi: tek tüketici
// ---------------------------------------------------------------------------

void cameraTask(void*) {
  for (;;) {
    if (pauseCamTask) {
      camTaskPaused = true;
      vTaskDelay(pdMS_TO_TICKS(20));
      continue;
    }
    camTaskPaused = false;

    camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) {
      vTaskDelay(pdMS_TO_TICKS(20));
      continue;
    }

    size_t rl = realJpegLen(fb->buf, fb->len);
    if (rl > 0) {
      if (rl < fb->len - 16) gluedTotal++; // yapışık kare kırpıldı

      xSemaphoreTake(frameMutex, portMAX_DELAY);
      if (rl > latestCap) {
        free(latestJpg);
        latestCap = rl + 16384;
        latestJpg = (uint8_t*)ps_malloc(latestCap);
        if (!latestJpg) latestCap = 0;
      }
      if (latestJpg) {
        memcpy(latestJpg, fb->buf, rl);
        latestLen = rl;
        frameSeq++;
      }
      xSemaphoreGive(frameMutex);
    }
    esp_camera_fb_return(fb); // tampon hemen geri

    if (rl > 0) evaluateMotion(rl);

    vTaskDelay(pdMS_TO_TICKS(CAM_LOOP_MS));
  }
}

// ---------------------------------------------------------------------------
// Port 81 canlı yayın (kameraya dokunmaz)
// ---------------------------------------------------------------------------

static esp_err_t stream_handler(httpd_req_t* req) {
  esp_err_t res = httpd_resp_set_type(req, "multipart/x-mixed-replace;boundary=frame");
  if (res != ESP_OK) return res;
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Cache-Control", "no-cache, no-store, must-revalidate");

  uint8_t* local = nullptr;
  size_t localCap = 0, len = 0;
  uint32_t lastSeq = 0;
  char hdr[128];

  while (res == ESP_OK) {
    if (frameSeq == lastSeq) {
      vTaskDelay(pdMS_TO_TICKS(20));
      continue;
    }

    xSemaphoreTake(frameMutex, portMAX_DELAY);
    if (latestLen > localCap) {
      free(local);
      localCap = latestCap;
      local = (uint8_t*)ps_malloc(localCap);
      if (!local) localCap = 0;
    }
    if (local && latestJpg && latestLen > 0) {
      memcpy(local, latestJpg, latestLen);
      len = latestLen;
    } else {
      len = 0;
    }
    lastSeq = frameSeq;
    xSemaphoreGive(frameMutex);

    if (!local || len == 0) {
      vTaskDelay(pdMS_TO_TICKS(20));
      continue;
    }

    size_t h = snprintf(hdr, sizeof(hdr),
                        "\r\n--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n",
                        (unsigned)len);
    res = httpd_resp_send_chunk(req, hdr, h);
    if (res == ESP_OK) res = httpd_resp_send_chunk(req, (const char*)local, len);
  }

  free(local);
  return res;
}

void startStreamServer() {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.server_port = 81;
  config.ctrl_port = 32769;
  config.stack_size = 6144;
  config.lru_purge_enable = true;
  config.send_wait_timeout = 3;
  config.recv_wait_timeout = 3;

  httpd_uri_t stream_uri = {
    .uri      = "/stream",
    .method   = HTTP_GET,
    .handler  = stream_handler,
    .user_ctx = NULL
  };

  if (httpd_start(&stream_httpd, &config) == ESP_OK) {
    httpd_register_uri_handler(stream_httpd, &stream_uri);
    Serial.println("Canli yayin sunucusu Port 81'de baslatildi.");
  } else {
    Serial.println("[HATA] Yayin sunucusu baslatilamadi.");
  }
}

// ---------------------------------------------------------------------------
// Telegram: JSON metin kaçışı
// ---------------------------------------------------------------------------

static String jsonEscape(const char* s) {
  String out = String(s);
  out.replace("\\", "\\\\");
  out.replace("\"", "\\\"");
  out.replace("\n", "\\n");
  return out;
}

// Yanıtın HTTP durum satırını bekleyip 200 olup olmadığını döndürür
static bool readTelegramOk(WiFiClientSecure& client) {
  unsigned long t0 = millis();
  while (client.connected() && !client.available() && millis() - t0 < 15000) {
    esp_task_wdt_reset();
    delay(25);
  }
  String statusLine = client.available() ? client.readStringUntil('\n') : "";
  bool ok = statusLine.startsWith("HTTP/1.1 200") || statusLine.startsWith("HTTP/1.0 200");
  if (!ok) Serial.printf("[UYARI] Telegram yaniti: '%s'\n", statusLine.c_str());
  return ok;
}

// ---------------------------------------------------------------------------
// Telegram metin mesajı (sendMessage)
// ---------------------------------------------------------------------------

bool sendTextToTelegram(const char* text) {
  WiFiClientSecure client;
  client.setInsecure();
  client.setTimeout(10000);

  if (!client.connect("api.telegram.org", 443)) {
    Serial.println("[HATA] Telegram sunucusuna baglanilamadi (metin).");
    return false;
  }

  String body = "{\"chat_id\":\"" + String(TELEGRAM_CHAT) + "\",\"text\":\"" + jsonEscape(text) + "\"}";

  client.printf("POST /bot%s/sendMessage HTTP/1.1\r\n", TELEGRAM_TOKEN);
  client.print("Host: api.telegram.org\r\n");
  client.print("Connection: close\r\n");
  client.print("Content-Type: application/json\r\n");
  client.printf("Content-Length: %u\r\n\r\n", (unsigned)body.length());
  client.print(body);

  bool ok = readTelegramOk(client);
  client.stop();
  if (ok) Serial.println("[OK] Metin bildirimi gonderildi.");
  return ok;
}

// ---------------------------------------------------------------------------
// Telegram albüm gönderimi (sendMediaGroup)
// ---------------------------------------------------------------------------

bool sendAlbumToTelegram(uint8_t** bufs, size_t* lens, int count, const char* caption) {
  WiFiClientSecure client;
  client.setInsecure();
  client.setTimeout(15000);

  if (!client.connect("api.telegram.org", 443)) {
    Serial.println("[HATA] Telegram sunucusuna baglanilamadi.");
    return false;
  }

  String escCap = jsonEscape(caption);

  String mediaJson = "[";
  for (int i = 0; i < count; i++) {
    if (i > 0) mediaJson += ",";
    mediaJson += "{\"type\":\"photo\",\"media\":\"attach://photo" + String(i) + "\"";
    if (i == 0) mediaJson += ",\"caption\":\"" + escCap + "\"";
    mediaJson += "}";
  }
  mediaJson += "]";

  const char* boundary = "----ZEDMediaGroupBoundary9X7K2L";
  String head;
  head += "--" + String(boundary) + "\r\n";
  head += "Content-Disposition: form-data; name=\"chat_id\"\r\n\r\n" + String(TELEGRAM_CHAT) + "\r\n";
  head += "--" + String(boundary) + "\r\n";
  head += "Content-Disposition: form-data; name=\"media\"\r\n\r\n" + mediaJson + "\r\n";

  String partHeaders[BURST_TOTAL_SHOTS];
  size_t total = head.length();
  for (int i = 0; i < count; i++) {
    partHeaders[i] = "--" + String(boundary) + "\r\n"
                     "Content-Disposition: form-data; name=\"photo" + String(i) +
                     "\"; filename=\"kapi_" + String(i + 1) + ".jpg\"\r\n"
                     "Content-Type: image/jpeg\r\n\r\n";
    total += partHeaders[i].length() + lens[i] + 2;
  }
  String tail = "--" + String(boundary) + "--\r\n";
  total += tail.length();

  client.printf("POST /bot%s/sendMediaGroup HTTP/1.1\r\n", TELEGRAM_TOKEN);
  client.print("Host: api.telegram.org\r\n");
  client.print("Connection: close\r\n");
  client.printf("Content-Length: %u\r\n", (unsigned)total);
  client.printf("Content-Type: multipart/form-data; boundary=%s\r\n\r\n", boundary);
  client.print(head);

  for (int i = 0; i < count; i++) {
    client.print(partHeaders[i]);
    const uint8_t* p = bufs[i];
    size_t rem = lens[i];
    while (rem > 0) {
      esp_task_wdt_reset();
      size_t chunk = rem > 2048 ? 2048 : rem;
      size_t w = client.write(p, chunk);
      if (w == 0) {
        Serial.println("[HATA] Yukleme sirasinda baglanti koptu.");
        client.stop();
        return false;
      }
      p += w;
      rem -= w;
    }
    client.print("\r\n");
  }
  client.print(tail);

  bool ok = readTelegramOk(client);
  client.stop();
  if (ok) Serial.println("[OK] Album Telegram'a gonderildi.");
  return ok;
}

// ---------------------------------------------------------------------------
// Albüm hız sınırı
// ---------------------------------------------------------------------------

bool albumRateAllows() {
  unsigned long oldest = albumTimes[albumTimesIdx];
  return oldest == 0 || (millis() - oldest) >= ALBUM_WINDOW_MS;
}

void recordAlbumTime() {
  albumTimes[albumTimesIdx] = millis();
  if (albumTimes[albumTimesIdx] == 0) albumTimes[albumTimesIdx] = 1;
  albumTimesIdx = (albumTimesIdx + 1) % MAX_ALBUMS_PER_WINDOW;
}

// ---------------------------------------------------------------------------
// Burst çekim + gönderim (loop çağırır)
// ---------------------------------------------------------------------------

void executeBurstCaptureAndSend(bool manual, int diffVal, int threshVal) {
  if (isCapturingBurst) return;

  if (!manual) {
    if (!albumRateAllows()) {
      skippedAlbumCount++;
      Serial.println("[SINIR] Dakikalik album sinirina ulasildi, gonderim atlandi.");
      cooldownUntilMs = millis() + COOLDOWN_MS;

      // Pencere başına tek metin bildirimi: olay sessizce kaybolmasın
      if (!limitNoticeSent) {
        char timeStr[32];
        getFormattedTimeBuf(timeStr, sizeof(timeStr));
        char msg[220];
        snprintf(msg, sizeof(msg),
                 "⚠️ ZED Ofis Kapısı\n🕒 %s\nYoğun hareket: dakikalık albüm sınırı (%d) doldu, "
                 "sonraki olaylar 1 dk içinde fotoğrafsız atlanacak.",
                 timeStr, MAX_ALBUMS_PER_WINDOW);
        if (sendTextToTelegram(msg)) limitNoticeSent = true;
        cooldownUntilMs = millis() + COOLDOWN_MS;
      }
      return;
    }
    limitNoticeSent = false; // pencere boşaldı, bir sonraki sınırda yine bildirilsin
  }

  isCapturingBurst = true;

  // cameraTask'ı duraklat ve elindeki kareyi bırakmasını bekle
  pauseCamTask = true;
  unsigned long w0 = millis();
  while (!camTaskPaused && millis() - w0 < 500) delay(5);

  char timeStr[32];
  getFormattedTimeBuf(timeStr, sizeof(timeStr));
  lastEventTime = String(timeStr);

  if (manual) Serial.println("MANUEL TEST -> 3 kare cekiliyor...");
  else Serial.printf("HAREKET ONAYLANDI (Fark: %d / %d B) -> 3 kare cekiliyor...\n", diffVal, threshVal);

  uint8_t* bufs[BURST_TOTAL_SHOTS] = {nullptr};
  size_t lens[BURST_TOTAL_SHOTS] = {0};
  int captured = 0;

  setFlashLed(true);
  delay(150);

  // Eski kareyi at
  camera_fb_t* stale = esp_camera_fb_get();
  if (stale) esp_camera_fb_return(stale);

  for (int i = 0; i < BURST_TOTAL_SHOTS; i++) {
    esp_task_wdt_reset();

    for (int attempt = 0; attempt < 3; attempt++) {
      camera_fb_t* fb = esp_camera_fb_get();
      if (!fb) continue;
      size_t rl = realJpegLen(fb->buf, fb->len);
      if (rl > 0) {
        uint8_t* mem = (uint8_t*)ps_malloc(rl);
        if (mem) {
          memcpy(mem, fb->buf, rl);
          bufs[captured] = mem;
          lens[captured] = rl;
          captured++;
          Serial.printf("  Kare %d/%d alindi (%u byte%s)\n", i + 1, BURST_TOTAL_SHOTS,
                        (unsigned)rl, (rl < fb->len - 16) ? ", kirpildi" : "");
        }
        esp_camera_fb_return(fb);
        break;
      }
      esp_camera_fb_return(fb);
    }

    if (i < BURST_TOTAL_SHOTS - 1) {
      unsigned long t0 = millis();
      while (millis() - t0 < BURST_INTERVAL_MS) {
        esp_task_wdt_reset();
        delay(15);
      }
    }
  }

  setFlashLed(false);

  // Kamerayı hemen cameraTask'a geri ver; Telegram yüklenirken canlı yayın aksın.
  // Referans SIFIRLANMAZ: LED'li kareler cameraTask duraklatıldığı için referansa
  // hiç girmedi; soğuma süresince kayan medyan sahneyi kendisi takip eder.
  cooldownUntilMs = millis() + COOLDOWN_MS;
  pauseCamTask = false;

  if (captured > 0) {
    char caption[200];
    if (manual) {
      snprintf(caption, sizeof(caption), "🚪 ZED Ofis Kapısı — Manuel Test\n🕒 %s", timeStr);
    } else {
      snprintf(caption, sizeof(caption),
               "🚪 ZED Ofis Kapısı\n🕒 %s\n👁️ Fark: %d B (Eşik: %d B)",
               timeStr, diffVal, threshVal);
    }
    if (sendAlbumToTelegram(bufs, lens, captured, caption)) {
      sentAlbumCount++;
      if (!manual) recordAlbumTime();
    }
  } else {
    Serial.println("[HATA] Hic gecerli kare alinamadi.");
  }

  for (int i = 0; i < captured; i++) free(bufs[i]);

  cooldownUntilMs = millis() + COOLDOWN_MS; // soğuma gönderim bittikten sonra başlasın
  isCapturingBurst = false;
  Serial.println("Islem tamamlandi. Soguma basladi.");
}

// ---------------------------------------------------------------------------
// Port 80: arayüz ve durum
// ---------------------------------------------------------------------------

void handle_status() {
  char json[320];
  snprintf(json, sizeof(json),
           "{\"size\":%u,\"ref\":%u,\"diff\":%d,\"thresh\":%d,\"recording\":%s,"
           "\"lastEvent\":\"%s\",\"sentCount\":%u,\"skipped\":%u,\"glued\":%u,\"glitch\":%u}",
           (unsigned)lastFrameSize, (unsigned)refFrameSize, lastDiffBytes, currentDynamicThresh,
           isCapturingBurst ? "true" : "false", lastEventTime.c_str(),
           sentAlbumCount, skippedAlbumCount, gluedTotal, glitchTotal);
  server.send(200, "application/json", json);
}

void handle_root() {
  static const char html[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="tr">
<head>
  <meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
  <title>ZED Ofis Kapısı</title>
  <style>
    body{margin:0;background:#0f172a;color:#f8fafc;font-family:system-ui,sans-serif;padding:14px;display:flex;flex-direction:column;align-items:center}
    .card{width:100%;max-width:760px;background:#1e293b;border:1px solid #334155;border-radius:10px;padding:14px;box-sizing:border-box}
    .row{display:flex;flex-wrap:wrap;gap:10px;align-items:center;justify-content:space-between}
    .btn{padding:10px 15px;border:none;border-radius:6px;color:#fff;font-weight:600;cursor:pointer;font-size:13px}
    img.view{width:100%;border-radius:8px;border:2px solid #334155;background:#020617;display:block;margin:12px 0;min-height:240px}
    .badge{padding:5px 10px;border-radius:5px;font-size:12px;font-weight:700}
    .meta{font-size:12px;color:#94a3b8;margin-top:8px}
  </style>
</head>
<body>
  <div class="card">
    <div class="row">
      <h3 style="margin:0">ZED Ofis Kapısı</h3>
      <span id="mBadge" class="badge" style="background:#15803d">👁️ FARK: -- / -- B</span>
    </div>
    <img id="camView" class="view" alt="Canlı Kamera Yayını">
    <div class="row">
      <div style="display:flex;gap:8px;flex-wrap:wrap">
        <button class="btn" style="background:#059669" onclick="startStream()">Yayını Yenile</button>
        <button class="btn" style="background:#2563eb" onclick="fetch('/test_telegram')">Test: 3 Kare Albüm At</button>
      </div>
      <div style="font-size:13px;color:#94a3b8">
        Son Olay: <strong id="lastEv">--</strong> | Gönderilen: <strong id="cnt">0</strong>
      </div>
    </div>
    <div class="meta">Ref: <span id="ref">--</span> B · Kırpılan yapışık kare: <span id="glued">0</span> · Atılan hatalı kare: <span id="glitch">0</span> · Sınırdan atlanan albüm: <span id="skip">0</span></div>
  </div>
<script>
  const streamUrl = location.protocol + '//' + location.hostname + ':81/stream';
  let retryTimer = null;

  function startStream(){
    if(retryTimer){ clearTimeout(retryTimer); retryTimer = null; }
    const img = document.getElementById('camView');
    img.onerror = ()=>{
      if(!retryTimer){ retryTimer = setTimeout(startStream, 2000); }
    };
    img.removeAttribute('src');
    setTimeout(()=>{ img.src = streamUrl + '?t=' + Date.now(); }, 150);
  }
  setInterval(()=>{
    fetch('/status').then(r=>r.json()).then(d=>{
      lastEv.innerText = d.lastEvent; cnt.innerText = d.sentCount;
      ref.innerText = d.ref; glued.innerText = d.glued; glitch.innerText = d.glitch; skip.innerText = d.skipped;
      const b = document.getElementById('mBadge');
      if(d.recording){ b.style.background='#dc2626'; b.innerText='🔴 ÇEKİLİYOR / GÖNDERİLİYOR...'; }
      else if(d.thresh>0 && d.diff>=d.thresh){ b.style.background='#d97706'; b.innerText='🟠 HAREKET: '+d.diff+' B'; }
      else{ b.style.background='#15803d'; b.innerText='👁️ FARK: '+d.diff+' / '+d.thresh+' B'; }
    }).catch(()=>{});
  }, 700);
  window.addEventListener('load', startStream);
</script>
</body>
</html>
)rawliteral";
  server.send_P(200, "text/html", html);
}

// ---------------------------------------------------------------------------
// Kurulum
// ---------------------------------------------------------------------------

void setup() {
  // Not: Brownout koruması kapalı. Kararlı 5V 2A besleme + 470-1000 µF kondansatör
  // kullanıyorsan bu satırı kaldırıp korumayı açık bırakman daha sağlıklı.
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);

  Serial.begin(115200);
  delay(300);

  ledcSetup(FLASH_PWM_CHANNEL, 5000, 8);
  ledcAttachPin(FLASH_LED_PIN, FLASH_PWM_CHANNEL);
  setFlashLed(false);

  esp_task_wdt_init(30, true);
  esp_task_wdt_add(NULL);

  // --- Wi-Fi ---
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);              // yayın gecikmesini azaltır
  WiFi.setAutoReconnect(true);
  WiFi.config(local_IP, gateway, subnet, primaryDNS, secondaryDNS);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  unsigned long ws = millis();
  while (WiFi.status() != WL_CONNECTED) {
    esp_task_wdt_reset();
    if (millis() - ws > 20000UL) {
      Serial.println("Wi-Fi zaman asimi, yeniden baslatiliyor...");
      ESP.restart();
    }
    delay(400);
  }
  Serial.println("Wi-Fi Baglandi.");

  configTime(3 * 3600, 0, "pool.ntp.org", "time.nist.gov");
  struct tm ti;
  getLocalTime(&ti, 2000);

  // --- Kamera ---
  pinMode(PWDN_GPIO_NUM, OUTPUT);
  digitalWrite(PWDN_GPIO_NUM, HIGH); delay(100);
  digitalWrite(PWDN_GPIO_NUM, LOW);  delay(100);

  camera_config_t config = {};
  config.ledc_channel = LEDC_CHANNEL_0; config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM; config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM; config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM; config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM; config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM; config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM; config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM; config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM; config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 10000000;    // 20 MHz yerine 10 MHz: yapışık kareleri azaltır
  config.pixel_format = PIXFORMAT_JPEG;
  config.frame_size = FRAMESIZE_VGA;
  config.jpeg_quality = 12;
  config.fb_count = 2;
  config.fb_location = CAMERA_FB_IN_PSRAM;
  config.grab_mode = CAMERA_GRAB_LATEST;

  if (esp_camera_init(&config) != ESP_OK) {
    Serial.println("[HATA] Kamera baslatilamadi, yeniden baslatiliyor...");
    delay(2000);
    ESP.restart();
  }

  // Sensör ısınması (otomatik pozlama otursun)
  for (int i = 0; i < 6; i++) {
    camera_fb_t* w = esp_camera_fb_get();
    if (w) esp_camera_fb_return(w);
    delay(100);
  }

  // --- Görev ve sunucular ---
  frameMutex = xSemaphoreCreateMutex();
  xTaskCreatePinnedToCore(cameraTask, "camTask", 4096, NULL, 1, NULL, tskNO_AFFINITY);

  startStreamServer();

  server.on("/", HTTP_GET, handle_root);
  server.on("/status", HTTP_GET, handle_status);
  server.on("/test_telegram", HTTP_GET, []() {
    manualTriggerRequested = true;
    server.send(200, "text/plain", "Tetik kuyruga alindi");
  });
  server.on("/favicon.ico", HTTP_GET, []() { server.send(204); });
  server.begin();

  Serial.println("ZED Ofis Kapisi Hazir -> http://192.168.1.103 (Yayin: :81/stream)");
}

// ---------------------------------------------------------------------------
// Ana döngü
// ---------------------------------------------------------------------------

void loop() {
  esp_task_wdt_reset();

  if (WiFi.status() != WL_CONNECTED) {
    if (millis() - lastWifiCheckMs > 10000UL) {
      lastWifiCheckMs = millis();
      WiFi.reconnect();
    }
    delay(50);
    return;
  }

  server.handleClient();

  if (manualTriggerRequested) {
    manualTriggerRequested = false;
    executeBurstCaptureAndSend(true, 0, 0);
    return;
  }

  if (motionPending) {
    int d = pendingDiff, t = pendingThresh;
    executeBurstCaptureAndSend(false, d, t);
    motionPending = false;
    return;
  }

  delay(2);
}
