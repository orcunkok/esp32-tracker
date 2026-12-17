# esp32-tracker

ESP32-S3 camera web server with a simple tennis-ball color tracker.

- `http://<ip>/` – viewer: live stream, camera/stream fps, per-stage timings, ball position, tracker sliders, mask toggle
- `http://<ip>:81/stream` – MJPEG stream (ball box drawn in green)
- `http://<ip>/status` – JSON: fps, timings, ball `{found,x,y,w,h,pixels}`, current config
- `http://<ip>/config?hmin=40&hmax=85&smin=90&vmin=70&minpix=15&quality=60&mask=0` – tune live
- `http://<ip>/capture` – latest JPEG
- `http://<ip>/reg?addr=0x01[&val=..]` – debug: read/write sensor registers

The serial monitor prints the IP at boot and a stats line every 5 s.

## Hardware

ESP32-S3 (8 MB flash, 8 MB octal PSRAM, CH343 USB-serial) with a **GC0308** sensor, ESP32-S3-EYE / Freenove pinout (`esp32-tracker/camera_pins.h`).

## Pipeline

A camera task pinned to core 1 does: capture RGB565 QVGA → track ball → draw box → JPEG encode → publish.
HTTP handlers only copy the latest JPEG, so a slow client never stalls capture.

| stage | time per frame |
|---|---|
| sensor (GC0308 @ 20 MHz XCLK, tuned HB) | 40 ms → **25 fps** |
| tracker (HSV threshold on 160×120 grid + largest round blob) | ~7.5 ms |
| JPEG encode (`esp_new_jpeg`, q60, 4:2:0, ~7.5 KB) | ~22 ms |

Processing (~30 ms) runs alongside the next capture (3 frame buffers, `CAMERA_GRAB_LATEST`), so the sensor is the limit.

## Performance notes (what was changed and why)

Started at ~5.5 fps; now 25 fps camera, ~24.5 fps stream.

1. **JPEG encoder.** The GC0308 has no hardware JPEG, so frames are encoded in software. `frame2jpg()` was the bottleneck;
   Espressif's SIMD-optimized `esp_new_jpeg` (bundled with arduino-esp32 4.x) is several times faster.
2. **Decoupled capture from HTTP.** Capture/track/encode in its own task; streaming copies out the newest frame.
3. **Sensor blanking.** GC0308 reads a full 640×488 window and subsamples to QVGA, so frame time ≈ 500 rows × row time.
   The driver's default horizontal blanking (`HB=0x132`) gives ~100 µs rows → 20 fps. `HB=0x6a` → ~80 µs rows → 25 fps.
   Measured: 0x132 → 20.0, 0xc0 → 22.6, 0x6a → 25.0, 0x40 → 26.4 (faint edge artifact), 0x20 → 27.6 (broken left columns).
   The anti-banding step (rows) is scaled to match.
4. **XCLK stays at 20 MHz**: Espressif lists it as the max stable XCLK for GC0308.
5. `WiFi.setSleep(false)`, `fb_count=3`, `CAMERA_GRAB_LATEST`, JPEG quality 60.

## "Jello" (rolling shutter)

The GC0308 is a rolling-shutter sensor: rows are exposed one after another, so the top and bottom of a frame
are captured ~40 ms apart (was ~48 ms before the HB change). Fast motion or a shaking camera skews/wobbles the image.
It can be reduced, not removed, in firmware:

- shorter row time (done above), more light (shorter exposure = less blur), and a rigid mount;
- the real fix is hardware: a global-shutter sensor (e.g. SC031GS, SC035HGS, OV9281 are supported by Espressif),
  or a faster sensor with hardware JPEG (OV2640/OV5640) for higher fps.

## Tennis-ball tracker

Each frame is sampled on a 160×120 grid; a pixel matches if hue ∈ [hmin,hmax] (default 40–85°, optic yellow),
saturation ≥ smin, brightness ≥ vmin. Connected matching cells form blobs; the largest blob that is roughly round
(fills ≥45 % of its box, aspect ≤ 2:1) and ≥ `minpix` cells is the ball. Use the **show color mask** toggle and sliders
in the viewer to tune for your lighting (white balance shifts the ball's hue).

## Setup

```sh
brew install arduino-cli
arduino-cli config add board_manager.additional_urls https://espressif.github.io/arduino-esp32/package_esp32_index.json
arduino-cli core update-index && arduino-cli core install esp32:esp32   # tested with 4.0.0

cp esp32-tracker/secrets.h.example esp32-tracker/secrets.h   # add Wi-Fi name/password
./flash.sh            # build, upload, open serial monitor
```

## References

- [Espressif ESP-New-JPEG](https://docs.espressif.com/projects/esp-techpedia/en/latest/esp-friends/solution-introduction/multimedia/component-description/esp-new-jpeg.html) – encoder benchmarks on ESP32-S3
- [Espressif camera FAQ](https://docs.espressif.com/projects/esp-faq/en/latest/application-solution/camera-application.html) – GC0308 max XCLK, global-shutter sensors
- [Espressif DVP camera solution](https://docs.espressif.com/projects/esp-techpedia/en/latest/esp-friends/solution-introduction/camera/dvp-camera-solution.html) – fb_count, frame-rate factors
