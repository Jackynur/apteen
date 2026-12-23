# APTEEN-LoRa — Periodik

Firmware baseline periodik untuk monitoring kekeruhan air tambak ikan berbasis ESP32 dan LoRa 915 MHz.

## Isi

- `gateway_sink_final_powerbank/` — gateway/sink penerima data LoRa, meneruskan data ke Blynk dan endpoint hosting.
- `node1_periodik_final/` — firmware Node 1 periodik.
- `node2_periodik_final/` — firmware Node 2 periodik.

Node membaca kekeruhan air (NTU), memakai RTC DS3231 untuk timestamp, dan INA219 untuk pengukuran arus.

## Konfigurasi sebelum upload ke ESP32

Salinan di repo ini sudah dibersihkan dari kredensial. Di file gateway, ganti placeholder berikut dengan milikmu sendiri:

- `YOUR_BLYNK_TEMPLATE_ID`
- `YOUR_BLYNK_AUTH_TOKEN`
- `YOUR_WIFI_SSID`
- `YOUR_WIFI_PASSWORD`
- `YOUR_HOSTING_ENDPOINT`

Jangan commit kredensial asli ke GitHub.

## Library

LoRa, BlynkSimpleEsp32, Adafruit INA219, RTClib, serta library bawaan ESP32 (WiFi, HTTPClient, SPI, Wire).
