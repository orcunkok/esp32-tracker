// ESP32-S3 camera web server with a simple tennis-ball color tracker.
//   http://<ip>/          viewer page (live fps, timings, tracker tuning)
//   http://<ip>/status    JSON stats + ball position
//   http://<ip>/config    set tracker/encoder params via query string
//   http://<ip>/capture   latest JPEG
//   http://<ip>:81/stream MJPEG stream
//
// Pipeline (camera task, core 1): capture RGB565 -> track ball -> draw overlay -> JPEG (esp_new_jpeg)
// -> publish. HTTP handlers only copy out the latest JPEG, so streaming never stalls capture.

#include <WiFi.h>
#include <ESPmDNS.h>
#include "esp_camera.h"
#include "esp_http_server.h"
#include "esp_timer.h"
#include "esp_jpeg_enc.h"
#include "camera_pins.h"
#include "secrets.h"

static const char *HOSTNAME = "esp32-tracker";
static const int W = 320, H = 240;   // QVGA
static const int STEP = 2;           // tracker samples every 2nd pixel -> 160x120 grid
static const int GW = W / STEP, GH = H / STEP;
static const size_t JPG_MAX = 64 * 1024;

// ---- tunables (changed live via /config) ----
struct Config {
  volatile int hmin = 40, hmax = 85;  // hue in degrees (optic yellow ~ 55-75)
  volatile int smin = 90;             // saturation 0-255
  volatile int vmin = 70;             // value/brightness 0-255
  volatile int minpix = 15;           // min blob size in grid cells (each cell = 2x2 px)
  volatile int quality = 60;          // JPEG quality
  volatile bool mask = false;         // paint matched pixels magenta
} cfg;

// ---- shared state ----
struct Ball { bool found; int x, y, w, h, pixels; };
struct Stats {
  float cam_fps, stream_fps;
  float capture_ms, track_ms, encode_ms;
  int jpg_len;
  Ball ball;
} stats;

static SemaphoreHandle_t frame_lock;
static uint8_t *latest_jpg;      // PSRAM
static size_t latest_len = 0;
static volatile uint32_t frame_id = 0;
static uint16_t sensor_pid = 0;

static httpd_handle_t web_httpd = NULL, stream_httpd = NULL;

// ======================= tracker =======================
static uint8_t *mask_buf;    // GW*GH, 0=no 1=match 2=visited
static uint16_t *bfs_stack;  // GW*GH

static inline void rgb565be(const uint8_t *p, int &r, int &g, int &b) {
  uint16_t v = (p[0] << 8) | p[1];
  r = (v >> 8) & 0xF8; g = (v >> 3) & 0xFC; b = (v << 3) & 0xF8;
}

static inline bool is_ball_color(int r, int g, int b) {
  int mx = max(r, max(g, b)), mn = min(r, min(g, b)), d = mx - mn;
  if (mx < cfg.vmin || d == 0) return false;
  if (d * 255 / mx < cfg.smin) return false;
  int h;
  if (mx == r)      h = 60 * (g - b) / d;
  else if (mx == g) h = 120 + 60 * (b - r) / d;
  else              h = 240 + 60 * (r - g) / d;
  if (h < 0) h += 360;
  return h >= cfg.hmin && h <= cfg.hmax;
}

static inline void put_px(uint8_t *buf, int x, int y, uint16_t c) {
  if (x < 0 || y < 0 || x >= W || y >= H) return;
  uint8_t *p = buf + (y * W + x) * 2;
  p[0] = c >> 8; p[1] = c & 0xFF;
}

// Largest connected blob of ball-colored pixels on a 160x120 grid.
static Ball track(uint8_t *img) {
  const bool paint = cfg.mask;
  for (int gy = 0; gy < GH; gy++) {
    const uint8_t *row = img + (gy * STEP * W) * 2;
    for (int gx = 0; gx < GW; gx++) {
      int r, g, b;
      rgb565be(row + gx * STEP * 2, r, g, b);
      bool m = is_ball_color(r, g, b);
      mask_buf[gy * GW + gx] = m;
      if (m && paint) {
        put_px(img, gx * STEP, gy * STEP, 0xF81F); put_px(img, gx * STEP + 1, gy * STEP, 0xF81F);
        put_px(img, gx * STEP, gy * STEP + 1, 0xF81F); put_px(img, gx * STEP + 1, gy * STEP + 1, 0xF81F);
      }
    }
  }

  Ball best = {false, 0, 0, 0, 0, 0};
  for (int start = 0; start < GW * GH; start++) {
    if (mask_buf[start] != 1) continue;
    int sp = 0, n = 0, x0 = GW, x1 = 0, y0 = GH, y1 = 0;
    bfs_stack[sp++] = start; mask_buf[start] = 2;
    while (sp) {
      int i = bfs_stack[--sp], x = i % GW, y = i / GW;
      n++;
      if (x < x0) x0 = x; if (x > x1) x1 = x; if (y < y0) y0 = y; if (y > y1) y1 = y;
      if (x > 0      && mask_buf[i - 1] == 1)  { mask_buf[i - 1] = 2;  bfs_stack[sp++] = i - 1; }
      if (x < GW - 1 && mask_buf[i + 1] == 1)  { mask_buf[i + 1] = 2;  bfs_stack[sp++] = i + 1; }
      if (y > 0      && mask_buf[i - GW] == 1) { mask_buf[i - GW] = 2; bfs_stack[sp++] = i - GW; }
      if (y < GH - 1 && mask_buf[i + GW] == 1) { mask_buf[i + GW] = 2; bfs_stack[sp++] = i + GW; }
    }
    int bw = x1 - x0 + 1, bh = y1 - y0 + 1;
    bool roundish = n * 100 >= bw * bh * 45 && bw <= 2 * bh && bh <= 2 * bw;  // disc fills ~78% of its box
    if (roundish && n >= cfg.minpix && n > best.pixels) {
      best = {true, (x0 + x1 + 1) * STEP / 2, (y0 + y1 + 1) * STEP / 2,
              (x1 - x0 + 1) * STEP, (y1 - y0 + 1) * STEP, n};
    }
  }
  return best;
}

static void draw_ball(uint8_t *img, const Ball &b) {
  if (!b.found) return;
  const uint16_t c = 0x07E0;  // green
  int x0 = b.x - b.w / 2, x1 = b.x + b.w / 2, y0 = b.y - b.h / 2, y1 = b.y + b.h / 2;
  for (int t = 0; t < 2; t++) {
    for (int x = x0; x <= x1; x++) { put_px(img, x, y0 - t, c); put_px(img, x, y1 + t, c); }
    for (int y = y0; y <= y1; y++) { put_px(img, x0 - t, y, c); put_px(img, x1 + t, y, c); }
  }
  for (int d = -4; d <= 4; d++) { put_px(img, b.x + d, b.y, c); put_px(img, b.x, b.y + d, c); }
}

// ======================= camera task =======================
static void camera_task(void *) {
  jpeg_enc_config_t ec = DEFAULT_JPEG_ENC_CONFIG();
  ec.width = W; ec.height = H;
  ec.src_type = JPEG_PIXEL_FORMAT_RGB565_BE;  // esp32-camera delivers RGB565 big-endian
  ec.subsampling = JPEG_SUBSAMPLE_420;
  ec.quality = cfg.quality;
  ec.task_enable = true;      // Huffman stage runs on the other core
  ec.hfm_task_core = 0;
  ec.hfm_task_priority = 5;
  jpeg_enc_handle_t enc;
  if (jpeg_enc_open(&ec, &enc) != JPEG_ERR_OK) {
    Serial.println("jpeg_enc_open failed");
    vTaskDelete(NULL);
  }
  int cur_q = cfg.quality;
  uint8_t *out = (uint8_t *)heap_caps_malloc(JPG_MAX, MALLOC_CAP_SPIRAM);

  uint32_t win_start = millis(), win_frames = 0;
  float cap_acc = 0, trk_acc = 0, enc_acc = 0;
  int64_t last = esp_timer_get_time();

  while (true) {
    camera_fb_t *fb = esp_camera_fb_get();
    int64_t t0 = esp_timer_get_time();
    if (!fb) { delay(5); continue; }
    if (fb->width != W || fb->height != H || fb->format != PIXFORMAT_RGB565) {
      esp_camera_fb_return(fb);
      continue;
    }

    Ball b = track(fb->buf);
    draw_ball(fb->buf, b);
    int64_t t1 = esp_timer_get_time();

    if (cfg.quality != cur_q) { cur_q = cfg.quality; jpeg_enc_set_quality(enc, cur_q); }
    int out_len = 0;
    jpeg_error_t err = jpeg_enc_process(enc, fb->buf, fb->len, out, JPG_MAX, &out_len);
    esp_camera_fb_return(fb);
    int64_t t2 = esp_timer_get_time();

    if (err == JPEG_ERR_OK) {
      xSemaphoreTake(frame_lock, portMAX_DELAY);
      memcpy(latest_jpg, out, out_len);
      latest_len = out_len;
      frame_id++;
      stats.ball = b;
      stats.jpg_len = out_len;
      xSemaphoreGive(frame_lock);
    }

    cap_acc += (t0 - last) / 1000.0f; trk_acc += (t1 - t0) / 1000.0f; enc_acc += (t2 - t1) / 1000.0f;
    last = t2;
    win_frames++;
    uint32_t now = millis();
    if (now - win_start >= 1000) {
      stats.cam_fps = win_frames * 1000.0f / (now - win_start);
      stats.capture_ms = cap_acc / win_frames;  // time spent waiting for the sensor
      stats.track_ms = trk_acc / win_frames;
      stats.encode_ms = enc_acc / win_frames;
      win_frames = 0; cap_acc = trk_acc = enc_acc = 0; win_start = now;
    }
  }
}

// ======================= HTTP =======================
static const char INDEX_HTML[] = R"HTML(<!doctype html>
<html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>esp32-tracker</title>
<style>
  body{margin:0;background:#111;color:#ddd;font:14px system-ui,sans-serif;display:flex;flex-direction:column;align-items:center}
  h1{font-size:1rem;font-weight:500;margin:12px}
  img{width:min(100vw,640px);image-rendering:pixelated;background:#000}
  #stats{font:13px ui-monospace,monospace;margin:8px;white-space:pre;text-align:center}
  #ball{font-weight:600}
  .ctl{display:grid;grid-template-columns:auto 200px 3em;gap:4px 10px;align-items:center;margin:8px}
  a{color:#8cf}
</style></head>
<body><h1>esp32-tracker &middot; <a href="/capture" target="_blank">snapshot</a></h1>
<img id="s" alt="stream">
<div id="stats">connecting…</div>
<div id="ball">ball: –</div>
<div class="ctl" id="ctl"></div>
<label><input type="checkbox" id="mask"> show color mask</label>
<script>
const host = location.hostname;
document.getElementById('s').src = location.protocol + '//' + host + ':81/stream';
const sliders = [['hmin','hue min',0,360],['hmax','hue max',0,360],['smin','sat min',0,255],
                 ['vmin','bright min',0,255],['minpix','min size',1,200],['quality','jpeg q',10,95]];
const ctl = document.getElementById('ctl');
let timer;
function send(){
  clearTimeout(timer);
  timer = setTimeout(()=>{
    const q = sliders.map(([k])=>k+'='+document.getElementById(k).value);
    q.push('mask='+(document.getElementById('mask').checked?1:0));
    fetch('/config?'+q.join('&'));
  },100);
}
for (const [k,label,min,max] of sliders){
  ctl.insertAdjacentHTML('beforeend',`<span>${label}</span><input type=range id=${k} min=${min} max=${max}><span id=${k}v></span>`);
  const el = document.getElementById(k);
  el.oninput = ()=>{ document.getElementById(k+'v').textContent = el.value; send(); };
}
document.getElementById('mask').onchange = send;
let inited = false;
async function poll(){
  try{
    const s = await (await fetch('/status')).json();
    document.getElementById('stats').textContent =
      `camera ${s.cam_fps.toFixed(1)} fps · stream ${s.stream_fps.toFixed(1)} fps\n`+
      `sensor wait ${s.capture_ms.toFixed(1)} ms · track ${s.track_ms.toFixed(1)} ms · encode ${s.encode_ms.toFixed(1)} ms · ${(s.jpg_len/1024).toFixed(1)} KB`;
    const b = s.ball;
    document.getElementById('ball').textContent = b.found ? `ball: x=${b.x} y=${b.y} size=${b.w}×${b.h}` : 'ball: not found';
    if (!inited){
      for (const [k] of sliders){ const el=document.getElementById(k); el.value=s.cfg[k]; document.getElementById(k+'v').textContent=s.cfg[k]; }
      document.getElementById('mask').checked = !!s.cfg.mask;
      inited = true;
    }
  }catch(e){ document.getElementById('stats').textContent = 'status error'; }
  setTimeout(poll, 300);
}
poll();
</script>
</body></html>)HTML";

static esp_err_t index_handler(httpd_req_t *req) {
  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, INDEX_HTML, sizeof(INDEX_HTML) - 1);
}

static esp_err_t status_handler(httpd_req_t *req) {
  char buf[512];
  xSemaphoreTake(frame_lock, portMAX_DELAY);
  Stats s = stats;
  xSemaphoreGive(frame_lock);
  snprintf(buf, sizeof(buf),
           "{\"cam_fps\":%.2f,\"stream_fps\":%.2f,\"capture_ms\":%.2f,\"track_ms\":%.2f,\"encode_ms\":%.2f,"
           "\"jpg_len\":%d,\"width\":%d,\"height\":%d,\"sensor_pid\":%u,"
           "\"ball\":{\"found\":%s,\"x\":%d,\"y\":%d,\"w\":%d,\"h\":%d,\"pixels\":%d},"
           "\"cfg\":{\"hmin\":%d,\"hmax\":%d,\"smin\":%d,\"vmin\":%d,\"minpix\":%d,\"quality\":%d,\"mask\":%d}}",
           s.cam_fps, s.stream_fps, s.capture_ms, s.track_ms, s.encode_ms, s.jpg_len, W, H, sensor_pid,
           s.ball.found ? "true" : "false", s.ball.x, s.ball.y, s.ball.w, s.ball.h, s.ball.pixels,
           cfg.hmin, cfg.hmax, cfg.smin, cfg.vmin, cfg.minpix, cfg.quality, cfg.mask ? 1 : 0);
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_sendstr(req, buf);
}

static void cfg_int(const char *q, const char *key, volatile int &dst, int lo, int hi) {
  char v[12];
  if (httpd_query_key_value(q, key, v, sizeof(v)) == ESP_OK) dst = constrain(atoi(v), lo, hi);
}

static esp_err_t config_handler(httpd_req_t *req) {
  char q[256];
  if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK) {
    cfg_int(q, "hmin", cfg.hmin, 0, 360);
    cfg_int(q, "hmax", cfg.hmax, 0, 360);
    cfg_int(q, "smin", cfg.smin, 0, 255);
    cfg_int(q, "vmin", cfg.vmin, 0, 255);
    cfg_int(q, "minpix", cfg.minpix, 1, GW * GH);
    cfg_int(q, "quality", cfg.quality, 10, 95);
    char v[4];
    if (httpd_query_key_value(q, "mask", v, sizeof(v)) == ESP_OK) cfg.mask = atoi(v) != 0;
  }
  return status_handler(req);
}

// Debug: /reg?addr=0x01[&val=0x20][&page=0]  read/write a sensor register (GC0308 page select is 0xfe).
static esp_err_t reg_handler(httpd_req_t *req) {
  char q[96], v[12];
  sensor_t *s = esp_camera_sensor_get();
  if (httpd_req_get_url_query_str(req, q, sizeof(q)) != ESP_OK ||
      httpd_query_key_value(q, "addr", v, sizeof(v)) != ESP_OK) {
    return httpd_resp_sendstr(req, "usage: /reg?addr=0x01[&val=0x20][&page=0]");
  }
  int addr = strtol(v, NULL, 0);
  if (httpd_query_key_value(q, "page", v, sizeof(v)) == ESP_OK) s->set_reg(s, 0xfe, 0xff, strtol(v, NULL, 0));
  if (httpd_query_key_value(q, "val", v, sizeof(v)) == ESP_OK) s->set_reg(s, addr, 0xff, strtol(v, NULL, 0));
  char out[48];
  snprintf(out, sizeof(out), "{\"addr\":%d,\"val\":%d}", addr, s->get_reg(s, addr, 0xff));
  httpd_resp_set_type(req, "application/json");
  return httpd_resp_sendstr(req, out);
}

// Copies the newest JPEG (waiting for one newer than `seen`) into buf.
static size_t copy_latest(uint8_t *buf, uint32_t &seen) {
  while (frame_id == seen) vTaskDelay(pdMS_TO_TICKS(2));
  xSemaphoreTake(frame_lock, portMAX_DELAY);
  size_t len = latest_len;
  memcpy(buf, latest_jpg, len);
  seen = frame_id;
  xSemaphoreGive(frame_lock);
  return len;
}

static esp_err_t capture_handler(httpd_req_t *req) {
  uint8_t *buf = (uint8_t *)heap_caps_malloc(JPG_MAX, MALLOC_CAP_SPIRAM);
  if (!buf) { httpd_resp_send_500(req); return ESP_FAIL; }
  uint32_t seen = frame_id - 1;  // take whatever is current
  if (frame_id == 0) seen = 0;   // no frame yet: wait for the first
  size_t len = copy_latest(buf, seen);
  httpd_resp_set_type(req, "image/jpeg");
  httpd_resp_set_hdr(req, "Content-Disposition", "inline; filename=capture.jpg");
  esp_err_t res = httpd_resp_send(req, (const char *)buf, len);
  free(buf);
  return res;
}

#define PART_BOUNDARY "frame"
static const char *STREAM_CONTENT_TYPE = "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char *STREAM_BOUNDARY = "\r\n--" PART_BOUNDARY "\r\n";
static const char *STREAM_PART = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

static esp_err_t stream_handler(httpd_req_t *req) {
  uint8_t *buf = (uint8_t *)heap_caps_malloc(JPG_MAX, MALLOC_CAP_SPIRAM);
  if (!buf) { httpd_resp_send_500(req); return ESP_FAIL; }
  httpd_resp_set_type(req, STREAM_CONTENT_TYPE);
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

  char part[64];
  uint32_t seen = 0, win_frames = 0, win_start = millis();
  esp_err_t res = ESP_OK;
  while (res == ESP_OK) {
    size_t len = copy_latest(buf, seen);
    size_t hlen = snprintf(part, sizeof(part), STREAM_PART, (unsigned)len);
    res = httpd_resp_send_chunk(req, STREAM_BOUNDARY, strlen(STREAM_BOUNDARY));
    if (res == ESP_OK) res = httpd_resp_send_chunk(req, part, hlen);
    if (res == ESP_OK) res = httpd_resp_send_chunk(req, (const char *)buf, len);
    win_frames++;
    uint32_t now = millis();
    if (now - win_start >= 1000) {
      stats.stream_fps = win_frames * 1000.0f / (now - win_start);
      win_frames = 0; win_start = now;
    }
  }
  stats.stream_fps = 0;
  free(buf);
  return res;
}

static void start_servers() {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.server_port = 80;
  config.ctrl_port = 32768;
  httpd_uri_t uris[] = {
    {.uri = "/", .method = HTTP_GET, .handler = index_handler, .user_ctx = NULL},
    {.uri = "/status", .method = HTTP_GET, .handler = status_handler, .user_ctx = NULL},
    {.uri = "/config", .method = HTTP_GET, .handler = config_handler, .user_ctx = NULL},
    {.uri = "/capture", .method = HTTP_GET, .handler = capture_handler, .user_ctx = NULL},
    {.uri = "/reg", .method = HTTP_GET, .handler = reg_handler, .user_ctx = NULL},
  };
  if (httpd_start(&web_httpd, &config) == ESP_OK)
    for (auto &u : uris) httpd_register_uri_handler(web_httpd, &u);

  // Stream on its own server so a long-lived stream doesn't block the page.
  config.server_port = 81;
  config.ctrl_port = 32769;
  httpd_uri_t stream_uri = {.uri = "/stream", .method = HTTP_GET, .handler = stream_handler, .user_ctx = NULL};
  if (httpd_start(&stream_httpd, &config) == ESP_OK) httpd_register_uri_handler(stream_httpd, &stream_uri);
}

// ======================= setup =======================
// GC0308 reads a full 640x488 window and subsamples to QVGA, so frame time = ~500 rows x row time.
// The driver default horizontal blanking (HB=0x132) makes rows ~100us -> ~20 fps and a ~48 ms
// rolling-shutter scan (the "jello"). HB=0x6a (datasheet typical) gives ~80us rows -> ~25 fps and
// ~20% less skew. Below ~0x40 the S3's capture breaks (black/colored columns on the left edge).
static void tune_gc0308(sensor_t *s) {
  const int hb = 0x6a;
  s->set_reg(s, 0xfe, 0xff, 0x00);               // register page 0
  s->set_reg(s, 0x0f, 0x0f, (hb >> 8) & 0x0f);   // HB[11:8] (VB[11:8] in the high nibble untouched)
  s->set_reg(s, 0x01, 0xff, hb & 0xff);          // HB[7:0]
  // Anti-banding step is counted in rows; scale it with the shorter row (120 * 1000/800).
  s->set_reg(s, 0xe2, 0xff, 0x00);
  s->set_reg(s, 0xe3, 0xff, 150);
}

static bool init_camera() {
  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_0;
  c.ledc_timer = LEDC_TIMER_0;
  c.pin_d0 = Y2_GPIO_NUM; c.pin_d1 = Y3_GPIO_NUM; c.pin_d2 = Y4_GPIO_NUM; c.pin_d3 = Y5_GPIO_NUM;
  c.pin_d4 = Y6_GPIO_NUM; c.pin_d5 = Y7_GPIO_NUM; c.pin_d6 = Y8_GPIO_NUM; c.pin_d7 = Y9_GPIO_NUM;
  c.pin_xclk = XCLK_GPIO_NUM; c.pin_pclk = PCLK_GPIO_NUM;
  c.pin_vsync = VSYNC_GPIO_NUM; c.pin_href = HREF_GPIO_NUM;
  c.pin_sccb_sda = SIOD_GPIO_NUM; c.pin_sccb_scl = SIOC_GPIO_NUM;
  c.pin_pwdn = PWDN_GPIO_NUM; c.pin_reset = RESET_GPIO_NUM;
  c.xclk_freq_hz = 20000000;            // GC0308 max stable XCLK per Espressif FAQ
  c.pixel_format = PIXFORMAT_RGB565;    // GC0308 has no hardware JPEG; raw frames also feed the tracker
  c.frame_size = FRAMESIZE_QVGA;
  c.fb_count = 3;                       // >=2 keeps DMA running while we process the previous frame
  c.fb_location = CAMERA_FB_IN_PSRAM;
  c.grab_mode = CAMERA_GRAB_LATEST;     // always hand out the newest frame, drop stale ones

  esp_err_t err = esp_camera_init(&c);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed: 0x%x\n", err);
    return false;
  }
  sensor_t *s = esp_camera_sensor_get();
  sensor_pid = s->id.PID;
  if (sensor_pid == 0x9b) tune_gc0308(s);
  Serial.printf("Camera OK, sensor PID 0x%x, PSRAM %s\n", sensor_pid, psramFound() ? "yes" : "no");
  return true;
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\nesp32-tracker starting");

  frame_lock = xSemaphoreCreateMutex();
  latest_jpg = (uint8_t *)heap_caps_malloc(JPG_MAX, MALLOC_CAP_SPIRAM);
  mask_buf = (uint8_t *)heap_caps_malloc(GW * GH, MALLOC_CAP_INTERNAL);
  bfs_stack = (uint16_t *)heap_caps_malloc(GW * GH * sizeof(uint16_t), MALLOC_CAP_INTERNAL);
  if (!latest_jpg || !mask_buf || !bfs_stack || !init_camera()) {
    Serial.println("Halting: init failed");
    while (true) delay(1000);
  }

  WiFi.mode(WIFI_STA);
  WiFi.setHostname(HOSTNAME);
  WiFi.setSleep(false);  // modem sleep adds large latency/jitter to streaming
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.printf("Connecting to Wi-Fi \"%s\"", WIFI_SSID);
  while (WiFi.status() != WL_CONNECTED) { delay(500); Serial.print("."); }
  Serial.println();

  xTaskCreatePinnedToCore(camera_task, "camera", 8192, NULL, 5, NULL, 1);
  if (MDNS.begin(HOSTNAME)) MDNS.addService("http", "tcp", 80);
  start_servers();
  Serial.printf("Ready: http://%s/  (or http://%s.local/)\n", WiFi.localIP().toString().c_str(), HOSTNAME);
}

void loop() {
  delay(5000);
  Serial.printf("cam %.1f fps | stream %.1f fps | wait %.1f track %.1f enc %.1f ms | %d B | ball %s %d,%d\n",
                stats.cam_fps, stats.stream_fps, stats.capture_ms, stats.track_ms, stats.encode_ms, stats.jpg_len,
                stats.ball.found ? "yes" : "no", stats.ball.x, stats.ball.y);
}
