# esp32-tracker

Basic camera web server for an ESP32-S3 camera board (ESP32-S3-EYE / Freenove ESP32-S3 WROOM CAM pinout, OV2640/OV3660).

- `http://<ip>/` – viewer page
- `http://<ip>/capture` – single JPEG snapshot
- `http://<ip>:81/stream` – MJPEG stream
- Also reachable as `http://esp32-tracker.local/`

## Setup

```sh
brew install arduino-cli
arduino-cli config add board_manager.additional_urls https://espressif.github.io/arduino-esp32/package_esp32_index.json
arduino-cli core update-index && arduino-cli core install esp32:esp32

cp esp32-tracker/secrets.h.example esp32-tracker/secrets.h   # add Wi-Fi name/password
./flash.sh            # build, upload, open serial monitor (prints the IP)
```

If the camera fails to init, your board likely uses a different pinout; edit `esp32-tracker/camera_pins.h`.
