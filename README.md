# APTEEN-LoRa — Monitoring Kekeruhan Air Tambak

Firmware ESP32 + LoRa 915 MHz untuk monitoring kekeruhan air tambak ikan, membandingkan pengiriman periodik dan protokol APTEEN berbasis threshold.

## Struktur

- [`periodik1/`](periodik1/) — baseline periodik: gateway/sink + Node 1 + Node 2.
- [`apteen-probalistik/`](apteen-probalistik/) — APTEEN: base station/sink + Node 1 + Node 2.

Node membaca kekeruhan air (NTU), memakai RTC DS3231 untuk timestamp, dan INA219 untuk pengukuran arus. Gateway/sink meneruskan data ke Blynk dan endpoint hosting.

## Konfigurasi

Kredensial di repo ini sudah diganti placeholder (`YOUR_BLYNK_AUTH_TOKEN`, `YOUR_WIFI_SSID`, `YOUR_WIFI_PASSWORD`, `YOUR_HOSTING_ENDPOINT`, dan sejenisnya). Ganti dengan milikmu sendiri sebelum upload ke ESP32, dan jangan commit kredensial asli.

Detail tiap proyek ada di README folder masing-masing.
