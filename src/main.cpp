/*
 * ZED Ofis Kapısı — ESP32-CAM (AI Thinker)
 * Üretim Sürümü v2.2 (Web OTA /update + ArduinoOTA + Donanım Duraklatma)
 */

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <HTTPUpdateServer.h>
#include <Preferences.h>
#include <ArduinoOTA.h>
#include "esp_camera.h"
#include "img_converters.h"
#include "esp_task_wdt.h"
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"
#include "secrets.h"

IPAddress localIP(192, 168, 1, 103);
IPAddress gateway(192, 168, 1, 1);
IPAddress subnet(255, 255, 255, 0);
IPAddress dns1(8, 8, 8, 8);
IPAddress dns2(1, 1, 1, 1);

// ---- Sabit Donanım & Zamanlama ----
#define CAM_PERIOD_MS     80
#define COOLDOWN_MS       6000UL
#define AE_SETTLE_MS      1200UL
#define BOOT_SETTLE_MS    4000UL
#define FLASH_PIN         4
#define FLASH_CH          2
#define PULSE_MS          120UL
#define PULSE_COUNT       3
#define CONFIRM_HITS      2

#define W 80
#define H 60
#define N (W * H)

// ---- Canlı Ayarlanabilir & NVS Kalıcı Parametreler ----
int pixelThreshold  = 18;   // 10 - 50
int motionPermille  = 20;   // 5 - 150
int lightPermille   = 650;  // 300 - 900
int flashDuty       = 110;  // 20 - 255

Preferences prefs;
WebServer server(80);
HTTPUpdateServer httpUpdater;
SemaphoreHandle_t frameMutex;

const size_t JPG_CAP = 100 * 1024;
uint8_t *latestJpg = nullptr;
uint8_t *sendJpg   = nullptr;
size_t latestLen   = 0;

uint16_t *rgb  = nullptr;
uint8_t  *luma = nullptr;
uint16_t *bg   = nullptr;

volatile bool motionPending = false;
volatile bool alertActive   = false;
volatile bool resetBgReq    = false;
volatile bool otaUpdating   = false;

volatile uint32_t ignoreStartMs = 0;
volatile uint32_t ignoreDurMs   = 0;
volatile uint32_t aeStartMs     = 0;
volatile uint32_t aeDurMs       = 0;

volatile int score = 0, peak = 0;
volatile uint32_t gluedFrames = 0;
uint32_t alertCount = 0;

static inline bool isWindowActive(uint32_t startMs, uint32_t durMs) {
  return durMs > 0 && (uint32_t)(millis() - startMs) < durMs;
}

static size_t realJpegLen(const uint8_t *b, size_t len) {
  if (!b || len < 4 || b[0] != 0xFF || b[1] != 0xD8) return 0;
  for (size_t i = 2; i + 1 < len; i++) {
    if (b[i] == 0xFF && b[i + 1] == 0xD9) return i + 2;
  }
  return 0;
}

void prepareForOTA() {
  if (otaUpdating) return;
  otaUpdating = true;
  ledcWrite(FLASH_CH, 0);
  vTaskDelay(pdMS_TO_TICKS(120));
  esp_camera_deinit();
  Serial.println("[OTA] Kamera durduruldu, yazma hazir.");
}

void detectMotion(const uint8_t *jpg, size_t len) {
  static bool ready = false;
  static int hits = 0;

  if (resetBgReq) {
    resetBgReq = false;
    ready = false;
    hits = 0;
  }

  if (!jpg2rgb565(jpg, len, (uint8_t *)rgb, JPG_SCALE_8X)) return;

  int32_t offsetSum = 0;
  for (int i = 0; i < N; i++) {
    uint16_t c = rgb[i];
    int r = (c >> 11) << 3;
    int g = ((c >> 5) & 0x3F) << 2;
    int b = (c & 0x1F) << 3;
    luma[i] = (r * 77 + g * 150 + b * 29) >> 8;
    if (!ready) bg[i] = luma[i] * 16;
    offsetSum += (int)luma[i] - (int)(bg[i] / 16);
  }
  if (!ready) { ready = true; return; }

  if (alertActive || isWindowActive(aeStartMs, aeDurMs)) {
    hits = 0;
    return;
  }
  aeDurMs = 0;

  int offset = offsetSum / N;
  int changed = 0;
  int pThr = pixelThreshold;
  for (int i = 0; i < N; i++) {
    if (abs((int)luma[i] - (int)(bg[i] / 16) - offset) > pThr) {
      changed++;
    }
  }

  score = changed * 1000 / N;
  bool lightJump = score > lightPermille;
  bool moving    = (score >= motionPermille) && !lightJump;
  bool ignored   = isWindowActive(ignoreStartMs, ignoreDurMs);
  if (!ignored) ignoreDurMs = 0;

  int rate = lightJump ? 4 : (moving ? 64 : 16);
  for (int i = 0; i < N; i++) {
    bg[i] += ((int)luma[i] * 16 - (int)bg[i]) / rate;
  }

  if (!ignored && score > peak) peak = score;

  if (ignored || !moving) {
    hits = 0;
    return;
  }

  if (++hits >= CONFIRM_HITS) {
    hits = 0;
    motionPending = true;
  }
}

void cameraTask(void *) {
  esp_task_wdt_add(NULL);
  for (;;) {
    if (otaUpdating) {
      esp_task_wdt_reset();
      vTaskDelay(pdMS_TO_TICKS(100));
      continue;
    }
    camera_fb_t *fb = esp_camera_fb_get();
    if (fb) {
      size_t rl = realJpegLen(fb->buf, fb->len);
      if (rl > 0 && rl <= JPG_CAP) {
        if (rl < fb->len - 16) gluedFrames++;
        esp_task_wdt_reset();

        xSemaphoreTake(frameMutex, portMAX_DELAY);
        memcpy(latestJpg, fb->buf, rl);
        latestLen = rl;
        xSemaphoreGive(frameMutex);

        detectMotion(fb->buf, rl);
      }
      esp_camera_fb_return(fb);
    }
    vTaskDelay(pdMS_TO_TICKS(CAM_PERIOD_MS));
  }
}

void startAlert() {
  if (alertActive || otaUpdating) return;
  alertActive = true;
  alertCount++;
  Serial.printf("[UYARI #%u] Alan: binde %d (Esik: %d)\n",
                (unsigned)alertCount, score, motionPermille);
}

void updateAlert() {
  static bool running = false;
  static uint32_t start = 0;
  if (!alertActive) return;

  if (!running) {
    running = true;
    start = millis();
  }

  uint32_t step = (uint32_t)(millis() - start) / PULSE_MS;
  if (step < PULSE_COUNT * 2 - 1) {
    ledcWrite(FLASH_CH, (step % 2 == 0) ? flashDuty : 0);
  } else {
    ledcWrite(FLASH_CH, 0);
    uint32_t now  = millis();
    aeStartMs     = now;
    aeDurMs       = AE_SETTLE_MS;
    ignoreStartMs = now;
    ignoreDurMs   = COOLDOWN_MS;
    alertActive   = false;
    running       = false;
    motionPending = false;
  }
}

void alertTask(void *) {
  for (;;) {
    if (motionPending) {
      motionPending = false;
      startAlert();
    }
    updateAlert();
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

void handleJpg() {
  if (otaUpdating) {
    server.send(503, "text/plain", "OTA guncellemesi suruyor");
    return;
  }
  xSemaphoreTake(frameMutex, portMAX_DELAY);
  size_t len = latestLen;
  if (len > 0) memcpy(sendJpg, latestJpg, len);
  xSemaphoreGive(frameMutex);

  if (!len) {
    server.send(503, "text/plain", "Kare hazir degil");
    return;
  }
  server.sendHeader("Cache-Control", "no-cache, no-store, must-revalidate");
  server.send_P(200, "image/jpeg", (const char *)sendJpg, len);
}

void handleStatus() {
  char s[260];
  snprintf(s, sizeof(s),
           "{\"score\":%d,\"peak\":%d,\"thresh\":%d,\"pthr\":%d,\"lthr\":%d,\"duty\":%d,"
           "\"alerts\":%u,\"glued\":%u,\"active\":%s}",
           score, peak, motionPermille, pixelThreshold, lightPermille, flashDuty,
           (unsigned)alertCount, (unsigned)gluedFrames,
           alertActive ? "true" : "false");
  server.send(200, "application/json", s);
}

void handleConfig() {
  if (server.hasArg("thresh")) {
    motionPermille = constrain(server.arg("thresh").toInt(), 5, 150);
    prefs.putInt("thresh", motionPermille);
  }
  if (server.hasArg("pthr")) {
    pixelThreshold = constrain(server.arg("pthr").toInt(), 10, 50);
    prefs.putInt("pthr", pixelThreshold);
  }
  if (server.hasArg("lthr")) {
    lightPermille = constrain(server.arg("lthr").toInt(), 300, 900);
    prefs.putInt("lthr", lightPermille);
  }
  if (server.hasArg("duty")) {
    flashDuty = constrain(server.arg("duty").toInt(), 20, 255);
    prefs.putInt("duty", flashDuty);
  }
  server.send(200, "text/plain", "Kaydedildi");
}

const char PAGE[] PROGMEM = R"html(<!DOCTYPE html>
<html lang="tr">
<head>
  <meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
  <title>ZED Ofis Kapısı</title>
  <style>
    body{margin:0;background:#0b0f14;color:#f1f5f9;font-family:system-ui,sans-serif;padding:14px;display:flex;justify-content:center}
    .box{width:100%;max-width:680px;background:#131a22;border:1px solid #1e293b;border-radius:12px;padding:14px}
    .top{display:flex;justify-content:space-between;align-items:center;margin-bottom:10px}
    .badge{padding:6px 10px;border-radius:6px;font-weight:700;font-size:13px;background:#15803d}
    img{width:100%;border-radius:8px;border:1px solid #334155;background:#000;display:block}
    .bar{height:8px;background:#1e293b;border-radius:4px;overflow:hidden;margin:10px 0}
    .fill{height:100%;width:0%;background:#38bdf8;transition:width 0.15s}
    .row{display:flex;flex-wrap:wrap;gap:8px;align-items:center;justify-content:space-between;margin-top:10px}
    button,a.btn{padding:9px 14px;border:none;border-radius:7px;color:#fff;font-weight:600;cursor:pointer;text-decoration:none;font-size:13px;display:inline-block}
    .ctrl{display:grid;grid-template-columns:1fr 1fr;gap:12px;margin-top:12px;padding-top:12px;border-top:1px solid #1e293b;font-size:13px}
    input[type=range]{width:100%}
  </style>
</head>
<body>
<div class="box">
  <div class="top">
    <strong>ZED Ofis Kapısı (OTA Aktif)</strong>
    <span id="bdg" class="badge">Alan: 0 / 20</span>
  </div>
  <img id="v" alt="Canlı Yayın">
  <div class="bar"><div id="fl" class="fill"></div></div>
  <div class="row">
    <div style="display:flex;flex-wrap:wrap;gap:8px">
      <button style="background:#d97706" onclick="fetch('/test')">🚨 Test Uyarı</button>
      <button style="background:#334155" onclick="fetch('/reset')">Tepe Sıfırla</button>
      <button style="background:#0284c7" onclick="fetch('/rebg')">Arka Planı Yenile</button>
      <a class="btn" style="background:#7c3aed" href="/ota-prep">⬆️ Yazılım Yükle</a>
    </div>
    <div style="font-size:13px;color:#94a3b8">
      Tepe: <strong id="pk" style="color:#fff">0</strong> | Uyarı: <strong id="al" style="color:#38bdf8">0</strong>
    </div>
  </div>
  <div class="ctrl">
    <div>
      <label>Alan Eşiği (Binde): <strong id="tv">20</strong></label>
      <input id="ts" type="range" min="5" max="150" value="20" onchange="saveCfg()">
    </div>
    <div>
      <label>Piksel Hassasiyeti: <strong id="pv">18</strong></label>
      <input id="ps" type="range" min="10" max="50" value="18" onchange="saveCfg()">
    </div>
    <div>
      <label>Işık Sıçrama Limiti: <strong id="lv">650</strong></label>
      <input id="ls" type="range" min="300" max="900" step="10" value="650" onchange="saveCfg()">
    </div>
    <div>
      <label>Flaş Şiddeti: <strong id="dv">110</strong></label>
      <input id="ds" type="range" min="20" max="255" value="110" onchange="saveCfg()">
    </div>
  </div>
</div>
<script>
  let initDone = false;
  function f(){ v.src='/jpg?t='+Date.now(); }
  v.onload = ()=>setTimeout(f, 200);
  v.onerror = ()=>setTimeout(f, 1000);
  f();

  function saveCfg(){
    tv.textContent = ts.value;
    pv.textContent = ps.value;
    lv.textContent = ls.value;
    dv.textContent = ds.value;
    fetch(`/cfg?thresh=${ts.value}&pthr=${ps.value}&lthr=${ls.value}&duty=${ds.value}`);
  }

  setInterval(()=>fetch('/status').then(r=>r.json()).then(d=>{
    if(!initDone){
      ts.value = d.thresh; tv.textContent = d.thresh;
      ps.value = d.pthr;   pv.textContent = d.pthr;
      ls.value = d.lthr;   lv.textContent = d.lthr;
      ds.value = d.duty;   dv.textContent = d.duty;
      initDone = true;
    }
    pk.textContent = d.peak;
    al.textContent = d.alerts;
    fl.style.width = Math.min(100, (d.score / (d.thresh * 2)) * 100) + '%';
    if(d.active){ bdg.style.background='#dc2626'; bdg.textContent='🚨 UYARI ÇAKIYOR'; }
    else if(d.score >= d.thresh){ bdg.style.background='#d97706'; bdg.textContent=`🟠 HAREKET: ${d.score} / ${d.thresh}`; }
    else{ bdg.style.background='#15803d'; bdg.textContent=`👁️ ALAN: ${d.score} / ${d.thresh}`; }
  }).catch(()=>{}), 500);
</script>
</body>
</html>)html";

bool initCamera() {
  pinMode(32, OUTPUT);
  digitalWrite(32, HIGH); delay(100);
  digitalWrite(32, LOW);  delay(100);

  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_0; c.ledc_timer = LEDC_TIMER_0;
  c.pin_d0 = 5;  c.pin_d1 = 18; c.pin_d2 = 19; c.pin_d3 = 21;
  c.pin_d4 = 36; c.pin_d5 = 39; c.pin_d6 = 34; c.pin_d7 = 35;
  c.pin_xclk = 0; c.pin_pclk = 22; c.pin_vsync = 25; c.pin_href = 23;
  c.pin_sccb_sda = 26; c.pin_sccb_scl = 27;
  c.pin_pwdn = 32; c.pin_reset = -1;
  c.xclk_freq_hz = 10000000;
  c.pixel_format = PIXFORMAT_JPEG;
  c.frame_size = FRAMESIZE_VGA;
  c.jpeg_quality = 12;
  c.fb_count = 2;
  c.fb_location = CAMERA_FB_IN_PSRAM;
  c.grab_mode = CAMERA_GRAB_LATEST;
  return esp_camera_init(&c) == ESP_OK;
}

void setupOTA() {
  ArduinoOTA.setHostname("zed-kapi-cam");
  ArduinoOTA.onStart([]() {
    prepareForOTA();
  });
  ArduinoOTA.onEnd([]() {
    Serial.println("\n[OTA] Tamamlandi, yeniden baslatiliyor.");
  });
  ArduinoOTA.onError([](ota_error_t error) {
    Serial.printf("[OTA HATA] Kod: %u — yeniden baslatiliyor\n", error);
    delay(500);
    ESP.restart();
  });
  ArduinoOTA.begin();
}

void setup() {
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);
  Serial.begin(115200);
  delay(200);

  prefs.begin("zedcam", false);
  motionPermille = prefs.getInt("thresh", 20);
  pixelThreshold = prefs.getInt("pthr",   18);
  lightPermille  = prefs.getInt("lthr",   650);
  flashDuty      = prefs.getInt("duty",   110);

  ledcSetup(FLASH_CH, 5000, 8);
  ledcAttachPin(FLASH_PIN, FLASH_CH);
  ledcWrite(FLASH_CH, 0);

  latestJpg  = (uint8_t *)ps_malloc(JPG_CAP);
  sendJpg    = (uint8_t *)ps_malloc(JPG_CAP);
  rgb        = (uint16_t *)ps_malloc(N * 2);
  luma       = (uint8_t *)ps_malloc(N);
  bg         = (uint16_t *)ps_malloc(N * 2);
  frameMutex = xSemaphoreCreateMutex();

  if (!latestJpg || !sendJpg || !rgb || !luma || !bg || !initCamera()) {
    Serial.println("[HATA] Kamera/PSRAM baslatilamadi!");
    delay(2000);
    ESP.restart();
  }

  for (int i = 0; i < 4; i++) {
    camera_fb_t *w = esp_camera_fb_get();
    if (w) esp_camera_fb_return(w);
    delay(50);
  }

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.config(localIP, gateway, subnet, dns1, dns2);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  server.enableCORS(true);
  server.on("/", []() { server.send_P(200, "text/html", PAGE); });
  server.on("/jpg", handleJpg);
  server.on("/status", handleStatus);
  server.on("/cfg", handleConfig);
  server.on("/test", []() { startAlert(); server.send(200, "text/plain", "OK"); });
  server.on("/reset", []() { peak = 0; server.send(200, "text/plain", "OK"); });
  server.on("/rebg", []() { resetBgReq = true; peak = 0; server.send(200, "text/plain", "OK"); });
  server.on("/ota-prep", []() {
    prepareForOTA();
    server.sendHeader("Location", "/update");
    server.send(302, "text/plain", "");
  });
  server.begin();

  httpUpdater.setup(&server, "/update");
  setupOTA();

  ignoreStartMs = millis();
  ignoreDurMs   = BOOT_SETTLE_MS;

  esp_task_wdt_init(30, true);
  esp_task_wdt_add(NULL);
  xTaskCreatePinnedToCore(cameraTask, "cam", 8192, NULL, 1, NULL, 1);
  xTaskCreatePinnedToCore(alertTask, "alert", 3072, NULL, 2, NULL, 1);
}

void loop() {
  static uint32_t lastWifi = 0;
  esp_task_wdt_reset();

  if (WiFi.status() == WL_CONNECTED) {
    ArduinoOTA.handle();
    server.handleClient();
  } else if (millis() - lastWifi > 15000UL) {
    lastWifi = millis();
    WiFi.reconnect();
  }
  delay(2);
}