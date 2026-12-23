# APTEEN-LoRa — Probalistik

Firmware APTEEN untuk monitoring kekeruhan air tambak ikan berbasis ESP32 dan LoRa 915 MHz, dengan pengiriman berbasis threshold.

## Isi

- `sketch_sep23a_apteen_probalistik/` — base station/sink APTEEN, meneruskan data ke Blynk dan endpoint hosting, sekaligus otoritas waktu NTP.
- `sketch_sep23c_apteeen1/` — firmware Node 1 APTEEN.
- `sketch_sep23bapteen2/` — firmware Node 2 APTEEN.

Node membaca kekeruhan air (NTU), memakai RTC DS3231 untuk timestamp, dan INA219 untuk pengukuran arus.

## Konfigurasi sebelum upload ke ESP32

Salinan di repo ini sudah dibersihkan dari kredensial. Di file sink, ganti placeholder berikut dengan milikmu sendiri:

- `YOUR_BLYNK_TEMPLATE_ID`
- `YOUR_BLYNK_AUTH_TOKEN`
- `YOUR_WIFI_SSID`
- `YOUR_WIFI_PASSWORD`
- `YOUR_HOSTING_ENDPOINT`

Jangan commit kredensial asli ke GitHub.

## Library

LoRa, BlynkSimpleEsp32, Adafruit INA219, RTClib, Preferences, serta library bawaan ESP32 (WiFi, HTTPClient, SPI, Wire).
