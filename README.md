# esp32-tracker

ESP32-S3 camera web server with a simple tennis-ball color tracker.

- `http://<ip>/` – viewer: left = delay, stream/camera fps, stage timings, Wi-Fi; middle = stream (+ debug rotate button, not saved); right = ball box, diameter, distance, zone, calibration; bottom = resolution and aspect ratio. **All drawing happens in the browser** (canvas): the ESP32 sends only clean JPEG frames plus telemetry
- `http://<ip>:81/stream` – MJPEG stream of clean frames; every part carries that frame's detection:
  `X-Ball: found x y w h diam_px dist_mm cells`
- `http://<ip>:81/feed` – same bytes as `application/octet-stream`; the viewer reads this with `fetch` and parses the parts itself
  so overlays stay in sync. (Safari buffers `multipart/x-mixed-replace` responses in `fetch` and never delivers frames,
  so the viewer must not use `/stream`.)
- `http://<ip>/status` – JSON: fps, timings, delay, throughput, RSSI, ball `{found,x,y,w,h,pixels,diam_px,dist_mm,zone}`, focal length
- `http://<ip>/calibrate?mm=500` – hold the ball at a known distance; sets the focal length (saved in NVS)
- `http://<ip>/bench?kb=1024` – debug: raw TCP throughput test (`?pause=1/0` pauses camera, `?ps=0` sets Wi-Fi power save)
- `http://<ip>/config?amin=-40&amax=20&cmin=20&ymin=60&minpix=12&quality=80` – debug: tune tracker live
- `http://<ip>/capture` – latest JPEG
- `http://<ip>/reg?addr=0x01[&val=..]` – debug: read/write sensor registers

The serial monitor prints the IP at boot and a stats line every 5 s.

## Hardware

ESP32-S3 (8 MB flash, 8 MB octal PSRAM, CH343 USB-serial) with a **GC0308** sensor, ESP32-S3-EYE / Freenove pinout (`esp32-tracker/camera_pins.h`).

## Pipeline

A camera task pinned to core 1 does: capture YUV422 QVGA → track ball → draw box → JPEG encode → publish.
HTTP handlers only copy the latest JPEG, so a slow client never stalls capture.

| stage | time per frame |
|---|---|
| sensor (GC0308 @ 20 MHz XCLK, tuned HB) | 40 ms → **25 fps** |
| tracker (UV chroma threshold on 160×120 grid, erosion, roundest blob) | ~6 ms |
| JPEG encode (`esp_new_jpeg`, YUYV input, q80, 4:2:0, ~25 KB outdoors) | ~33 ms |

Processing (~40 ms) runs alongside the next capture (3 frame buffers, `CAMERA_GRAB_LATEST`), so the sensor is the limit.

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
5. `WiFi.setSleep(false)`, `fb_count=3`, `CAMERA_GRAB_LATEST`.

## "Jello" (rolling shutter)

The GC0308 is a rolling-shutter sensor: rows are exposed one after another, so the top and bottom of a frame
are captured ~40 ms apart (was ~48 ms before the HB change). Fast motion or a shaking camera skews/wobbles the image.
It can be reduced, not removed, in firmware:

- shorter row time (done above), more light (shorter exposure = less blur), and a rigid mount;
- the real fix is hardware: a global-shutter sensor (e.g. SC031GS, SC035HGS, OV9281 are supported by Espressif),
  or a faster sensor with hardware JPEG (OV2640/OV5640) for higher fps.

## Image quality

- **YUV422 instead of RGB565.** RGB565 keeps only 5/6/5 bits per channel, which looked banded and muddy;
  YUV422 keeps 8-bit luma and chroma and is also the JPEG encoder's native input. JPEG quality raised 60 → 80.
- **Sensor ISP tuning** (GC0308 datasheet, page-0 registers), measured on outdoor frames:

  | preset | clipped highlights | crushed shadows | notes |
  |---|---|---|---|
  | default (AE target `0xd3=0x48`) | 4.3 % | 0.4 % | |
  | **AE target `0x38` (used)** | **3.0 %** | 0.6 % | window/sunlit floor keep detail |
  | + contrast `0xb3=0x4c` | 6.0 % | 5.1 % | worse in a high-dynamic-range scene |
  | + edge enhance `0x77=0x55` | 6.1 % | 4.6 % | no sharpness gain |
  | + lower saturation `0xb1/b2=0x34` | 6.3 % | 4.7 % | duller colors |

  Other useful registers: `0xb1/0xb2` Cb/Cr saturation (0x20 = 1.0, driver sets 0x40), `0xb3` contrast,
  `0xb5` luma offset, `0x77/0x78` edge enhancement, `0xd4` current average luma (read-only).
- If the image is soft everywhere, the lens may be out of focus: these modules focus by rotating the lens barrel.

## Overlay

Drawn by the browser, not the ESP32: a thin red guide box 10 % of the width/height in from every side, the green ball box and
crosshair from the frame's `X-Ball` data. The viewer also computes `zone` (`inside`, or the edge(s) the ball center is past),
the drawn fps, rotation (debug only, not saved) and the resolution/aspect footer.

## Ball distance

Pinhole model: `distance = focal_px × 65.5 mm / diameter_px`. The diameter is re-measured at full resolution
around the blob (span of columns/rows with ≥ 2 ball-colored pixels; `max(width, height)` so a partly covered ball
still measures right) and the distance is smoothed (EMA 0.4).
The focal length defaults to 307 px (typical 66° diagonal lens at QVGA). **Calibrate once**: hold the ball at e.g. 50 cm,
press *set* in the viewer (or `/calibrate?mm=500`). Resolution limits accuracy at range: at 3 m the ball is only ~7 px wide.

## Steady tracker rate (for motor control)

The tracker must never miss frames, whatever the web stream does. Measured with sensor timestamps (`fb->timestamp`):

| build | idle | `/status` at 4 Hz | + stream |
|---|---|---|---|
| track + encode in one loop | drops every ~5 s, 120 ms gaps | — | 15.8–23.7 fps, gaps up to 240 ms |
| tracker (core 1) / encoder (core 0) split | 13 drops/min | 48 drops/min | 158 drops/min |
| **+ camera PSRAM DMA mode** | **0** | **0** | **0** (25.0 fps, max interval 40.6 ms) |

1. **Split tasks.** The tracker task owns core 1 (priority 10) and runs capture → find ball → publish on every frame (~7 ms).
   The JPEG encoder runs on core 0 at low priority and only gets a frame when idle; it never makes the tracker wait.
2. **`esp_camera_set_psram_mode(true)`.** This core builds the camera driver task on core 0 (`CONFIG_CAMERA_CORE0`).
   Without PSRAM DMA, that task copies every frame out of small internal DMA buffers and lost frames whenever Wi-Fi
   was busy. With it, DMA writes straight into the PSRAM frame buffers.
3. 4 frame buffers (DMA + tracker + encoder + spare); no Wi-Fi calls in the periodic serial log.

`/status` reports `cam_fps` (tracker), `iv_avg_ms` / `iv_max_ms` (frame interval), `drops_win` / `drops_total`, `enc_fps`,
`psram_dma`. The viewer shows them on the left and has a **stop/start stream** button (bottom) to compare with no stream load.

## Stream throughput (why stream fps < camera fps)

Measured: the camera produces 20–25 fps, but the stream reaches ~5–10 fps at ~120–230 KB/s.
- The Arduino core's lwIP is compiled with `CONFIG_LWIP_TCP_SND_BUF_DEFAULT=5744` (4 segments); `SO_SNDBUF` is unimplemented,
  so a socket can never have more than 5.7 KB unacknowledged → throughput ≈ 5.7 KB / RTT.
- RTT to the board over 2.4 GHz is 5–70 ms (router: ~2.8 ms; the Mac is on 5 GHz). RSSI is fine (−48 dBm), power save is off,
  and pausing the camera doesn't change it → it's the radio link + tiny TCP window, not CPU.
- Raw TCP test (`/bench`) with no camera involved: ~120–145 KB/s.
- Mitigations done: one socket write per frame, `TCP_NODELAY`, one task per viewer (multiple viewers no longer block each other).
- Frame size vs fps (single viewer): q80 23 KB, q70 19 KB, q60 16 KB, q50 14 KB — only modest gains, link is noisy.
- Real fix: rebuild the framework with a larger TCP send buffer/window (e.g. PlatformIO + pioarduino `custom_sdkconfig`).

## Tennis-ball tracker

Each frame is sampled on a 160×120 grid directly in the sensor's YUV data. With `yel = 128 − U` and `red = V − 128`,
a cell matches when luma ≥ 60, chroma `√(yel² + red²)` ≥ 20, and the chroma angle `atan2(red, yel)` is between −40° and +20°.
Measured on real frames: the ball sits at about 7° (yellow, little red), skin at about 56° (strongly red), background near gray.
On a labelled frame this keeps 91 % of ball pixels, 3.8 % of skin pixels (scattered) and 0 % of background.

Then:
1. **Erosion**: a cell survives only if ≥ 3 of its 4 neighbours match. Removes speckle and cuts thin bridges
   (e.g. ball touching a hand).
2. **Blobs**: connected components; a blob must be ≥ `minpix` cells, fill ≥ 50 % of its box and have aspect ≤ 1.6.
3. **Scoring**: `cells × fill%` — the biggest *round* blob wins, not just the biggest.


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
