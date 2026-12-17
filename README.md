# esp32-tracker

Basic camera web server for an ESP32-S3 camera board (ESP32-S3-EYE / Freenove ESP32-S3 WROOM CAM pinout).

Tested on an ESP32-S3 (8 MB flash, 8 MB octal PSRAM, CH343 USB-serial) with a **GC0308** sensor. The GC0308 has no hardware JPEG, so frames are captured as RGB565 at 320x240 and JPEG-encoded in software (~5-6 fps). Sensors with hardware JPEG (OV2640/OV3660) stream at 640x480 automatically.

- `http://<ip>/` – viewer page
- `http://<ip>/capture` – single JPEG snapshot
- `http://<ip>:81/stream` – MJPEG stream
- Also advertised as `http://esp32-tracker.local/` via mDNS; the serial monitor prints the IP on boot

## Setup

```sh
brew install arduino-cli
arduino-cli config add board_manager.additional_urls https://espressif.github.io/arduino-esp32/package_esp32_index.json
arduino-cli core update-index && arduino-cli core install esp32:esp32

cp esp32-tracker/secrets.h.example esp32-tracker/secrets.h   # add Wi-Fi name/password
./flash.sh            # build, upload, open serial monitor (prints the IP)
```

If the camera fails to init, your board likely uses a different pinout; edit `esp32-tracker/camera_pins.h`.
