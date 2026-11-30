# esp32-telegram-cam

AI Thinker **ESP32-CAM (OV2640 + PSRAM)** için geliştirilmiş; harici ağır Telegram/JSON kütüphanesi kullanmadan çalışan **hareket algılamalı Telegram albüm (3 kare)** ve **Port 81 canlı MJPEG yayın** sistemi (v1).

## Özellikler

- **Tek Tüketici (Single-Consumer) Kamera Mimarisi:** Kameraya yalnızca ayrı bir FreeRTOS görevi (`cameraTask`) erişir; Port 81 canlı yayını kameraya dokunmadan PSRAM'deki paylaşılan tampondan okur. Telegram yüklemesi sırasında canlı yayın donmaz.
- **Yapışık Kare Kırpma (`realJpegLen`):** OV2640/DMA kaynaklı yapışık (2–3 kat boyutlu) JPEG karelerini ilk `FF D8 ... FF D9` bloğuna kırparak sahte alarmları ve bozuk fotoğrafları engeller.
- **Kayan Medyan Referans + Glitch Filtresi:** Son 7 sakin karenin medyanını referans alır; `GLITCH_RATIO` (1.8×) ile anormal sürücü sıçramalarını eler, sahne kalıcı değiştiğinde referansı otomatik yeniler.
- **3 Karelik Telegram Albümü (`sendMediaGroup`):** Hareket onaylandığında flaş LED'i yakarak 3 temiz kareyi PSRAM'e çeker, LED'i kapatır ve tek TLS isteğiyle (`WiFiClientSecure`) Telegram'a albüm olarak gönderir.
- **Dakika Başı Albüm Sınırı + Uyarı Bildirimi:** Otomatik gönderimler dakikada en fazla 5 albümle sınırlandırılır; sınır dolduğunda olay sessizce kaybolmaz, pencere başına tek bir Telegram metin uyarısı gider. Manuel test butonu bu sınıra takılmaz.
- **Canlı Web Paneli (Port 80 + Port 81):** Canlı yayın, anlık fark/referans göstergesi, kırpılan/atılan kare teşhis sayaçları ve tek tıkla manuel 3 kare test albümü butonu.
- **NTP Zaman Damgası (UTC+3):** `pool.ntp.org` üzerinden Türkiye saati ile her albüme tarih/saat ekler.

## Donanım Gereksinimleri

- **AI Thinker ESP32-CAM** (OV2640 + PSRAM)
- Kararlı **5V 2A** güç kaynağı (brownout yaşamamak için önerilir)
- Programlama için USB-TTL dönüştürücü (FTDI / CP2102 / ESP32-CAM-MB)

## Kurulum

1. Repoyu klonlayın:
   ```bash
   git clone https://github.com/devrimq/esp32-telegram-cam.git
   cd esp32-telegram-cam
   ```

2. Örnek gizli ayar şablonunu kopyalayıp kendi Wi-Fi ve Telegram bilgilerinizi girin:
   ```bash
   cp src/secrets.h.example src/secrets.h
   ```
   > **Not:** `src/secrets.h` dosyası `.gitignore` içinde hariç tutulmuştur; şifre ve token bilgileriniz Git'e gönderilmez.

3. Gerekirse `src/main.cpp` içindeki sabit IP ayarlarını (`local_IP`, `gateway`, `subnet`) kendi yerel ağınıza göre düzenleyin.

4. **PlatformIO** (VS Code eklentisi veya CLI) ile derleyip karta yükleyin:
   ```bash
   pio run -t upload
   pio device monitor
   ```

5. Tarayıcıdan web panelini açın:
   - Web Paneli: `http://192.168.1.103`
   - Canlı MJPEG Akışı: `http://192.168.1.103:81/stream`

## Temel Parametreler (`src/main.cpp`)

| Parametre | Varsayılan | Açıklama |
| :--- | :--- | :--- |
| `DIFF_RATIO_THRESHOLD` | `0.12f` | Medyan referansa göre hareket eşiği (%12) |
| `MIN_DIFF_BYTES` | `900` | Karanlık sahneler için minimum byte farkı |
| `REQUIRED_CONFIRM_HITS` | `2` | Hareket onayı için gereken ardışık kare sayısı |
| `MEDIAN_WINDOW` | `7` | Kayan medyan referans penceresi |
| `BURST_TOTAL_SHOTS` | `3` | Telegram albümündeki fotoğraf sayısı |
| `MAX_ALBUMS_PER_WINDOW` | `5` | 1 dakikada gönderilebilecek maks. otomatik albüm |
| `COOLDOWN_MS` | `5000UL` | Gönderim sonrası soğuma süresi (ms) |
| `FLASH_BRIGHTNESS` | `90` | Çekim sırasındaki dahili LED parlaklığı (0–255) |
