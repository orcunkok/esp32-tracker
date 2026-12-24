// ESP32-S3 camera web server with a simple tennis-ball color tracker.
//   http://<ip>/          viewer page (static; all drawing/overlays happen in the browser)
//   http://<ip>/status    JSON stats + ball position/distance
//   http://<ip>/config    debug: set tracker/encoder params via query string
//   http://<ip>/calibrate?mm=500  hold the ball at 500 mm, sets focal length for distance
//   http://<ip>/capture   latest JPEG
//   http://<ip>:81/stream MJPEG stream (multipart, for <img>/VLC); each part has an "X-Ball:" detection header
//   http://<ip>:81/feed   same bytes as application/octet-stream, for the viewer's fetch() parser (Safari buffers
//                         multipart/x-mixed-replace responses in fetch, so the viewer must not use /stream)
//
// Two tasks so ball tracking never waits on the web stream:
//   tracker task (core 1, high priority): capture YUV422 -> find ball -> publish telemetry, EVERY sensor frame.
//     Core 1 runs nothing else, so its rate is the sensor's (25 fps) regardless of Wi-Fi/stream load.
//   encoder task (core 0, low priority, with Wi-Fi/HTTP): takes a frame only when idle -> JPEG -> stream.
//     It is best effort: if it's busy, the tracker returns the frame and moves on.

#include <WiFi.h>
#include <WiFiMulti.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include "lwip/sockets.h"
#include "esp_wifi.h"
#include "esp_camera.h"
#include "esp_http_server.h"
#include "esp_timer.h"
#include "esp_jpeg_enc.h"
#include "camera_pins.h"
#include "tracker_types.h"
#include "secrets.h"

static WiFiMulti wifi_multi;  // joins whichever known network (secrets.h) it finds

static const char *HOSTNAME = "esp32-tracker";
static const int W = 320, H = 240;   // QVGA
static const int STEP = 2;           // tracker samples every 2nd pixel -> 160x120 grid
static const int GW = W / STEP, GH = H / STEP;
static const size_t JPG_MAX = 64 * 1024;
static const float BALL_MM = 65.5f;   // tennis ball diameter
static const int MAX_STREAMS = 3;
static const int XCLK_HZ = 20000000;
static const int FB_COUNT = 4;  // DMA + tracker + encoder + 1 spare
static const int GC0308_HB = 0x6a;

// Focal length in QVGA pixels. Default assumes a typical ~66 deg diagonal lens; /calibrate replaces it
// with a measured value (stored in NVS).
static Preferences prefs;
static float focal_px = 307.0f;
static bool focal_calibrated = false;

// ---- tunables (changed live via /config) ----
// Ball color is tested in the sensor's own YUV chroma plane: yel = 128-U (yellowness), red = V-128.
// Measured on real frames: tennis ball sits at angle atan2(red, yel) ~ -4..28 deg (median 7) with
// chroma 27..54+; skin sits at 28..63 deg (median 56). Background is near gray (chroma < 15).
struct Config {
  volatile int amin = -40, amax = 20;  // allowed chroma angle, degrees
  volatile int cmin = 20;              // min chroma magnitude
  volatile int ymin = 60;              // min luma
  volatile int minpix = 12;            // min blob size in grid cells (after erosion)
  volatile int quality = 80;           // JPEG quality
} cfg;

// ---- shared state ----
struct Stats {
  float cam_fps, stream_fps, enc_fps;    // cam_fps = tracker rate (every frame it processed)
  float capture_ms, track_ms, encode_ms;
  float send_ms, delay_ms, stream_kbps;  // per frame on the stream: socket write time, capture->sent delay
  int jpg_len;
  uint32_t enc_errors;
  float iv_avg_ms, iv_max_ms;            // tracker frame interval (sensor timestamps), last 1 s window
  uint32_t drops_win, drops_total;       // sensor frames skipped by the tracker
  Ball ball;
} stats;

// Frame-interval jitter from the sensor's own timestamps. A gap > 1.5x the nominal period = skipped frame(s).
struct Jitter {
  int64_t last_ts = 0;
  float nominal_ms = 40.0f, acc = 0, mx = 0;
  uint32_t n = 0, drops = 0;
  void add(const camera_fb_t *fb) {
    int64_t ts = (int64_t)fb->timestamp.tv_sec * 1000000 + fb->timestamp.tv_usec;
    if (last_ts) {
      float iv = (ts - last_ts) / 1000.0f;
      acc += iv; n++;
      if (iv > mx) mx = iv;
      if (iv > nominal_ms * 1.5f) drops += (uint32_t)(iv / nominal_ms + 0.5f) - 1;
      else nominal_ms = nominal_ms * 0.95f + iv * 0.05f;  // track the sensor's real period
    }
    last_ts = ts;
  }
  void publish() {
    stats.iv_avg_ms = n ? acc / n : 0; stats.iv_max_ms = mx;
    stats.drops_win = drops; stats.drops_total += drops;
    acc = mx = 0; n = drops = 0;
  }
};

static SemaphoreHandle_t frame_lock;
static uint8_t *latest_jpg;      // PSRAM
static size_t latest_len = 0;
static int64_t latest_t0 = 0;    // capture time of latest frame (us)
static Ball latest_ball = {};    // detection for the latest frame
static volatile int stream_clients = 0;
static volatile bool cam_paused = false;  // debug: /bench?pause=1
static int sndbuf_result = 0;    // setsockopt(SO_SNDBUF) result, for diagnostics
static volatile uint32_t frame_id = 0;
static uint16_t sensor_pid = 0;

static httpd_handle_t web_httpd = NULL, stream_httpd = NULL;

// ======================= tracker =======================
static uint8_t *mask_buf;    // GW*GH: 1 = color match
static uint8_t *ero_buf;     // GW*GH: 1 = match after erosion, 2 = visited
static uint16_t *bfs_stack;  // GW*GH
static int tan_amin, tan_amax;  // tan(angle) * 1000, cached from cfg

static void update_angle_cache() {
  tan_amin = (int)(tanf(cfg.amin * (float)M_PI / 180) * 1000);
  tan_amax = (int)(tanf(cfg.amax * (float)M_PI / 180) * 1000);
}

static inline YuvLayout layout() { return YuvLayout{0, 1, 2, 3}; }  // GC0308 here delivers YUYV (verified)

static inline bool is_ball_color(int y, int u, int v) {
  int yel = 128 - u, red = v - 128;
  if (y < cfg.ymin || yel <= 0) return false;
  if (yel * yel + red * red < cfg.cmin * cfg.cmin) return false;
  return red * 1000 >= yel * tan_amin && red * 1000 <= yel * tan_amax;
}

static Ball track(const uint8_t *img) {
  YuvLayout L = layout();
  update_angle_cache();
  // 1. color mask on a 160x120 grid (one macropixel per cell, every 2nd row)
  for (int gy = 0; gy < GH; gy++) {
    const uint8_t *row = img + (gy * STEP * W) * 2;
    for (int gx = 0; gx < GW; gx++) {
      const uint8_t *m = row + gx * 4;
      mask_buf[gy * GW + gx] = is_ball_color((m[L.y0] + m[L.y1]) >> 1, m[L.u], m[L.v]);
    }
  }
  // 2. erosion: keep a cell only if >= 3 of its 4 neighbours also match.
  //    Removes speckle (stray skin/foliage pixels) and cuts thin bridges between the ball and a hand.
  memset(ero_buf, 0, GW * GH);
  for (int gy = 1; gy < GH - 1; gy++)
    for (int gx = 1; gx < GW - 1; gx++) {
      int i = gy * GW + gx;
      if (mask_buf[i] && mask_buf[i - 1] + mask_buf[i + 1] + mask_buf[i - GW] + mask_buf[i + GW] >= 3) ero_buf[i] = 1;
    }

  // 3. connected blobs; keep the most ball-like one
  Ball best = {false, 0, 0, 0, 0, 0};
  int best_score = 0;
  for (int start = 0; start < GW * GH; start++) {
    if (ero_buf[start] != 1) continue;
    int sp = 0, n = 0, x0 = GW, x1 = 0, y0 = GH, y1 = 0;
    bfs_stack[sp++] = start; ero_buf[start] = 2;
    while (sp) {
      int i = bfs_stack[--sp], x = i % GW, y = i / GW;
      n++;
      if (x < x0) x0 = x; if (x > x1) x1 = x; if (y < y0) y0 = y; if (y > y1) y1 = y;
      if (x > 0      && ero_buf[i - 1] == 1)  { ero_buf[i - 1] = 2;  bfs_stack[sp++] = i - 1; }
      if (x < GW - 1 && ero_buf[i + 1] == 1)  { ero_buf[i + 1] = 2;  bfs_stack[sp++] = i + 1; }
      if (y > 0      && ero_buf[i - GW] == 1) { ero_buf[i - GW] = 2; bfs_stack[sp++] = i - GW; }
      if (y < GH - 1 && ero_buf[i + GW] == 1) { ero_buf[i + GW] = 2; bfs_stack[sp++] = i + GW; }
    }
    if (n < cfg.minpix) continue;
    int bw = x1 - x0 + 1, bh = y1 - y0 + 1;
    int fill = n * 100 / (bw * bh);                           // a disc fills ~78% of its box
    bool round = fill >= 50 && bw * 10 <= bh * 16 && bh * 10 <= bw * 16;  // aspect <= 1.6
    if (!round) continue;
    int score = n * fill;                                     // big and round wins
    if (score > best_score) {
      best_score = score;
      // +1 cell each side compensates for the erosion
      best = {true, (x0 + x1 + 1) * STEP / 2, (y0 + y1 + 1) * STEP / 2, (bw + 2) * STEP, (bh + 2) * STEP, n};
    }
  }
  return best;
}

// Re-measure the ball's diameter at full resolution around the coarse blob: count matching pixels per
// column/row and take the span of columns/rows with >= 2 hits (ignores single-pixel noise).
// max(width, height) is robust to a hand covering part of the ball or a bright specular spot.
static float refine_diameter(const uint8_t *img, const Ball &b) {
  static uint8_t colc[W], rowc[H];
  memset(colc, 0, sizeof(colc)); memset(rowc, 0, sizeof(rowc));
  int x0 = max(0, b.x - b.w / 2 - 4) & ~1, x1 = min(W - 1, b.x + b.w / 2 + 4);
  int y0 = max(0, b.y - b.h / 2 - 4), y1 = min(H - 1, b.y + b.h / 2 + 4);
  for (int y = y0; y <= y1; y++) {
    const uint8_t *row = img + y * W * 2;
    for (int x = x0; x <= x1; x++) {
      const uint8_t *m = row + (x & ~1) * 2;
      if (is_ball_color((x & 1) ? m[2] : m[0], m[1], m[3])) {
        if (colc[x] < 255) colc[x]++;
        if (rowc[y] < 255) rowc[y]++;
      }
    }
  }
  int cx0 = -1, cx1 = -1, ry0 = -1, ry1 = -1;
  for (int x = x0; x <= x1; x++) if (colc[x] >= 2) { if (cx0 < 0) cx0 = x; cx1 = x; }
  for (int y = y0; y <= y1; y++) if (rowc[y] >= 2) { if (ry0 < 0) ry0 = y; ry1 = y; }
  if (cx0 < 0 || ry0 < 0) return max(b.w, b.h);
  return max(cx1 - cx0 + 1, ry1 - ry0 + 1);
}

// ======================= tracker + encoder tasks =======================
struct EncJob { camera_fb_t *fb; Ball ball; int64_t t0; };
static QueueHandle_t enc_q;          // length 1: tracker -> encoder
static volatile bool enc_busy = false;

static void tracker_task(void *) {
  uint32_t win_start = millis(), win_frames = 0;
  float cap_acc = 0, trk_acc = 0;
  int64_t last = esp_timer_get_time();
  Jitter jit;
  float dist_ema = 0;

  while (true) {
    if (cam_paused) { delay(20); continue; }
    camera_fb_t *fb = esp_camera_fb_get();
    int64_t t0 = esp_timer_get_time();
    if (!fb) { delay(2); continue; }
    if (fb->width != W || fb->height != H || fb->format != PIXFORMAT_YUV422) {
      esp_camera_fb_return(fb);
      continue;
    }
    jit.add(fb);

    Ball b = track(fb->buf);
    if (b.found) {
      b.diam_px = refine_diameter(fb->buf, b);
      float d = focal_px * BALL_MM / b.diam_px;  // pinhole model
      dist_ema = dist_ema == 0 ? d : dist_ema * 0.6f + d * 0.4f;
      b.dist_mm = dist_ema;
    } else {
      dist_ema = 0;
    }
    int64_t t1 = esp_timer_get_time();

    xSemaphoreTake(frame_lock, portMAX_DELAY);
    stats.ball = b;                  // latest telemetry: this is what a motor controller would read
    xSemaphoreGive(frame_lock);

    // Hand the frame to the encoder only if it is idle; never wait for it.
    EncJob job = {fb, b, t0};
    if (enc_busy || xQueueSend(enc_q, &job, 0) != pdTRUE) esp_camera_fb_return(fb);

    cap_acc += (t0 - last) / 1000.0f; trk_acc += (t1 - t0) / 1000.0f;
    last = esp_timer_get_time();
    win_frames++;
    uint32_t now = millis();
    if (now - win_start >= 1000) {
      stats.cam_fps = win_frames * 1000.0f / (now - win_start);
      stats.capture_ms = cap_acc / win_frames;  // time spent waiting for the sensor
      stats.track_ms = trk_acc / win_frames;
      jit.publish();
      win_frames = 0; cap_acc = trk_acc = 0; win_start = now;
    }
  }
}

static void encoder_task(void *) {
  jpeg_enc_config_t ec = DEFAULT_JPEG_ENC_CONFIG();
  ec.width = W; ec.height = H;
  ec.src_type = JPEG_PIXEL_FORMAT_YCbYCr;  // YUYV: the encoder's native input, no color conversion
  ec.subsampling = JPEG_SUBSAMPLE_420;
  ec.quality = cfg.quality;
  ec.task_enable = false;                  // stay on core 0; core 1 belongs to the tracker
  jpeg_enc_handle_t enc;
  if (jpeg_enc_open(&ec, &enc) != JPEG_ERR_OK) {
    Serial.println("jpeg_enc_open failed");
    vTaskDelete(NULL);
  }
  int cur_q = cfg.quality;
  uint8_t *out = (uint8_t *)heap_caps_malloc(JPG_MAX, MALLOC_CAP_SPIRAM);
  uint32_t win_start = millis(), win_frames = 0;
  float enc_acc = 0;

  while (true) {
    EncJob job;
    if (xQueueReceive(enc_q, &job, portMAX_DELAY) != pdTRUE) continue;
    enc_busy = true;
    int64_t ts = esp_timer_get_time();
    if (cfg.quality != cur_q) { cur_q = cfg.quality; jpeg_enc_set_quality(enc, cur_q); }
    int out_len = 0;
    jpeg_error_t err = jpeg_enc_process(enc, job.fb->buf, job.fb->len, out, JPG_MAX, &out_len);
    esp_camera_fb_return(job.fb);
    enc_acc += (esp_timer_get_time() - ts) / 1000.0f;

    if (err == JPEG_ERR_OK) {
      xSemaphoreTake(frame_lock, portMAX_DELAY);
      memcpy(latest_jpg, out, out_len);
      latest_len = out_len;
      latest_t0 = job.t0;
      latest_ball = job.ball;        // detection that belongs to exactly this JPEG
      frame_id++;
      stats.jpg_len = out_len;
      xSemaphoreGive(frame_lock);
    } else {
      stats.enc_errors++;
    }
    enc_busy = false;

    win_frames++;
    uint32_t now = millis();
    if (now - win_start >= 1000) {
      stats.enc_fps = win_frames * 1000.0f / (now - win_start);
      stats.encode_ms = enc_acc / win_frames;
      win_frames = 0; enc_acc = 0; win_start = now;
    }
  }
}

// ======================= HTTP =======================
static const char INDEX_HTML[] = R"HTML(<!doctype html>
<html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>tracker/object distance estimator</title>
<style>
  :root{--w:min(560px,92vw)}
  body{margin:0;background:#111;color:#ddd;font:14px system-ui,sans-serif}
  header{display:flex;gap:14px;align-items:center;justify-content:center;margin:10px}
  h1{font-size:1rem;font-weight:500;margin:0}
  a{color:#8cf}
  button{background:#2a2a2a;color:#ddd;border:1px solid #444;border-radius:4px;padding:3px 10px;cursor:pointer}
  main{display:flex;flex-wrap:wrap;gap:18px;justify-content:center;align-items:flex-start;padding:0 10px}
  .panel{width:210px;font:13px ui-monospace,monospace}
  .big{display:grid;grid-template-columns:auto 1fr;gap:2px 10px;margin-bottom:12px}
  .big span:nth-child(odd){color:#999;align-self:end}
  .big b{font-size:22px;font-weight:600;color:#fff}
  #dist{color:#f33}
  .small{display:grid;grid-template-columns:auto 1fr;gap:3px 10px}
  .small span:nth-child(odd){color:#999}
  .small span:nth-child(even){text-align:right}
  #view{position:relative;width:var(--w);height:calc(var(--w)*0.75);background:#000;overflow:hidden}
  #c{position:absolute;left:50%;top:50%;width:var(--w);transform:translate(-50%,-50%)}
  #found{font-weight:600;margin-bottom:8px}
  .cal{margin-top:14px;color:#999}
  .cal input{width:4em;background:#222;color:#ddd;border:1px solid #444}
  footer{text-align:center;color:#ccc;font:13px ui-monospace,monospace;margin:14px}
</style></head>
<body>
<header><h1>tracker/object distance estimator</h1><a href="/capture" target="_blank">snapshot</a><button id="rot">rotate 0°</button></header>
<main>
  <section class="panel">
    <div class="big">
      <span>delay</span><b id="delay">–</b>
      <span>stream</span><b id="sfps">–</b>
      <span>tracker</span><b id="cfps">–</b>
    </div>
    <div class="small">
      <span>frame interval</span><span id="iv">–</span>
      <span>dropped</span><span id="drops">–</span>
      <span>encoder</span><span id="efps">–</span>
      <span>sensor wait</span><span id="wait">–</span>
      <span>track</span><span id="track">–</span>
      <span>encode</span><span id="enc">–</span>
      <span>send</span><span id="send">–</span>
      <span>frame</span><span id="kb">–</span>
      <span>throughput</span><span id="kbps">–</span>
      <span>wifi rssi</span><span id="rssi">–</span>
      <span>viewers</span><span id="clients">–</span>
    </div>
  </section>
  <div id="view"><canvas id="c"></canvas></div>
  <section class="panel">
    <div id="found">ball: –</div>
    <div class="big"><span>distance</span><b id="dist">–</b></div>
    <div class="small">
      <span>bbox</span><span id="bbox">–</span>
      <span>diameter</span><span id="diam">–</span>
      <span>center</span><span id="center">–</span>
      <span>zone</span><span id="zone">–</span>
      <span>blob cells</span><span id="cells">–</span>
      <span>focal</span><span id="focal">–</span>
    </div>
    <div class="cal">calibrate: hold ball at <input id="calmm" type="number" value="500"> mm
      <button id="calbtn">set</button><div id="calmsg"></div></div>
  </section>
</main>
<footer><span id="res">–</span> &nbsp; <button id="toggle">stop stream</button></footer>
<script>
// Everything visual happens here in the browser. The ESP32 only sends JPEG frames (each with an X-Ball header)
// and a small /status JSON.
const $ = id => document.getElementById(id);
const canvas = $('c'), ctx = canvas.getContext('2d'), view = $('view');
const host = location.protocol + '//' + location.hostname;
const BOX = 0.10;  // guide box inset: 10% of width / height

let rot = 0;  // debug rotation, not saved
$('rot').onclick = () => {
  rot = (rot + 90) % 360;
  $('rot').textContent = `rotate ${rot}°`;
  const side = rot % 180 !== 0;
  view.style.width = side ? 'calc(var(--w)*0.75)' : '';
  view.style.height = side ? 'var(--w)' : '';
  canvas.style.transform = `translate(-50%,-50%) rotate(${rot}deg)`;
};
$('calbtn').onclick = async () => {
  const r = await (await fetch('/calibrate?mm=' + $('calmm').value)).json();
  $('calmsg').textContent = r.ok ? `focal = ${r.focal_px.toFixed(1)} px (saved)` : 'no ball in view';
};

const gcd = (a, b) => b ? gcd(b, a % b) : a;
function zoneOf(b, W, H) {
  const col = b.x < W*BOX ? 0 : b.x > W*(1-BOX) ? 2 : 1, row = b.y < H*BOX ? 0 : b.y > H*(1-BOX) ? 2 : 1;
  return [['top-left','top','top-right'],['left','inside','right'],['bottom-left','bottom','bottom-right']][row][col];
}

let drawn = 0, resText = '';
function draw(bmp, ball) {
  const W = bmp.width, H = bmp.height;
  if (canvas.width !== W || canvas.height !== H) { canvas.width = W; canvas.height = H; }
  const r = `${W} × ${H} px · aspect ${W/gcd(W,H)}:${H/gcd(W,H)}`;
  if (r !== resText) { resText = r; $('res').textContent = r; }
  ctx.drawImage(bmp, 0, 0);
  bmp.close();
  ctx.lineWidth = 1; ctx.strokeStyle = '#f00';
  ctx.strokeRect(Math.round(W*BOX) + .5, Math.round(H*BOX) + .5, Math.round(W*(1-2*BOX)), Math.round(H*(1-2*BOX)));
  if (ball.found) {
    ctx.lineWidth = 2; ctx.strokeStyle = '#0f0';
    ctx.strokeRect(ball.x - ball.w/2, ball.y - ball.h/2, ball.w, ball.h);
    ctx.beginPath(); ctx.moveTo(ball.x-5, ball.y); ctx.lineTo(ball.x+5, ball.y); ctx.moveTo(ball.x, ball.y-5); ctx.lineTo(ball.x, ball.y+5); ctx.stroke();
  }
  $('found').textContent = ball.found ? 'ball: tracking' : 'ball: not found';
  $('dist').textContent = ball.found ? `${(ball.dist/10).toFixed(1)} cm` : '–';
  $('bbox').textContent = ball.found ? `${ball.w}×${ball.h} px` : '–';
  $('diam').textContent = ball.found ? `${ball.diam.toFixed(1)} px` : '–';
  $('center').textContent = ball.found ? `${ball.x}, ${ball.y}` : '–';
  $('zone').textContent = ball.found ? zoneOf(ball, W, H) : '–';
  $('cells').textContent = ball.found ? ball.cells : '–';
  drawn++;
}

// MJPEG over fetch: parse multipart parts ourselves so each frame's X-Ball data stays in sync with it.
const CRLF2 = [13, 10, 13, 10];
function findHeaderEnd(buf) {
  for (let i = 0; i + 3 < buf.length; i++)
    if (buf[i] === 13 && buf[i+1] === 10 && buf[i+2] === 13 && buf[i+3] === 10) return i;
  return -1;
}
let pending = null, decoding = false;
async function decodeLoop() {
  if (decoding) return;
  decoding = true;
  while (pending) {
    const { jpg, ball } = pending; pending = null;  // newest frame wins; older ones are skipped
    try { draw(await createImageBitmap(new Blob([jpg], { type: 'image/jpeg' })), ball); } catch (e) {}
  }
  decoding = false;
}
// Start/stop the video (telemetry keeps updating), e.g. to check tracker fps with no stream load.
let running = true, abort = null, wake = null;
$('toggle').onclick = () => {
  running = !running;
  $('toggle').textContent = running ? 'stop stream' : 'start stream';
  if (running) { if (wake) wake(); } else if (abort) abort.abort();
};
async function stream() {
  const dec = new TextDecoder();
  for (;;) {
    if (!running) { await new Promise(r => wake = r); wake = null; }
    try {
      abort = new AbortController();
      const resp = await fetch(host + ':81/feed', { cache: 'no-store', signal: abort.signal });
      if (!resp.ok) throw new Error('feed HTTP ' + resp.status);
      const reader = resp.body.getReader();
      let buf = new Uint8Array(0);
      for (;;) {
        for (;;) {
          const he = findHeaderEnd(buf);
          if (he < 0) break;
          const head = dec.decode(buf.subarray(0, he));
          const m = /Content-Length:\s*(\d+)/i.exec(head);
          const start = he + 4;
          if (!m) { buf = buf.subarray(start); continue; }
          const len = +m[1];
          if (buf.length < start + len) break;
          const v = (/X-Ball:\s*([^\r\n]*)/i.exec(head) || [, '0'])[1].trim().split(/\s+/).map(Number);
          const ball = { found: v[0] === 1, x: v[1], y: v[2], w: v[3], h: v[4], diam: v[5], dist: v[6], cells: v[7] };
          pending = { jpg: buf.slice(start, start + len), ball };
          buf = buf.subarray(start + len);
          decodeLoop();
        }
        const { value, done } = await reader.read();
        if (done) break;
        const n = new Uint8Array(buf.length + value.length); n.set(buf); n.set(value, buf.length); buf = n;
      }
    } catch (e) { if (running) showMsg('stream error: ' + e.message + ' (retrying)'); }
    if (running) await new Promise(r => setTimeout(r, 1000));
  }
}
function showMsg(t) {
  if (drawn) return;  // only before the first frame
  canvas.width = 320; canvas.height = 240;
  ctx.fillStyle = '#000'; ctx.fillRect(0, 0, 320, 240);
  ctx.fillStyle = '#aaa'; ctx.font = '12px system-ui'; ctx.fillText(t, 10, 120);
}
showMsg('connecting to stream…');
stream();

// Live telemetry (small JSON) + fps actually drawn by this browser.
const f1 = v => v.toFixed(1);
let lastDrawn = 0, lastT = performance.now();
async function poll() {
  try {
    const s = await (await fetch('/status')).json();
    const now = performance.now();
    const fps = (drawn - lastDrawn) * 1000 / (now - lastT); lastDrawn = drawn; lastT = now;
    const streaming = s.clients > 0;
    $('delay').textContent = streaming ? `${s.delay_ms.toFixed(0)} ms` : '–';
    $('sfps').textContent = `${f1(fps)} fps`;
    $('cfps').textContent = `${f1(s.cam_fps)} fps`;
    $('iv').textContent = `${f1(s.iv_avg_ms)} / max ${s.iv_max_ms.toFixed(0)} ms`;
    $('drops').textContent = `${s.drops_win}/s · total ${s.drops_total}`;
    $('efps').textContent = `${f1(s.enc_fps)} fps`;
    $('wait').textContent = `${f1(s.capture_ms)} ms`;
    $('track').textContent = `${f1(s.track_ms)} ms`;
    $('enc').textContent = `${f1(s.encode_ms)} ms`;
    $('send').textContent = streaming ? `${f1(s.send_ms)} ms` : '–';
    $('kb').textContent = `${f1(s.jpg_len/1024)} KB`;
    $('kbps').textContent = streaming ? `${s.stream_kbps.toFixed(0)} KB/s` : '–';
    $('rssi').textContent = `${s.rssi} dBm`;
    $('clients').textContent = s.clients;
    $('focal').textContent = `${f1(s.focal_px)} px${s.focal_calibrated ? '' : ' (default)'}`;
  } catch (e) {}
  setTimeout(poll, 500);
}
poll();
</script>
</body></html>)HTML";

static esp_err_t index_handler(httpd_req_t *req) {
  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, INDEX_HTML, sizeof(INDEX_HTML) - 1);
}

static esp_err_t status_handler(httpd_req_t *req) {
  char buf[900];
  xSemaphoreTake(frame_lock, portMAX_DELAY);
  Stats s = stats;
  xSemaphoreGive(frame_lock);
  snprintf(buf, sizeof(buf),
           "{\"psram_dma\":%s,\"cam_fps\":%.2f,\"enc_fps\":%.2f,\"stream_fps\":%.2f,\"capture_ms\":%.2f,\"track_ms\":%.2f,\"encode_ms\":%.2f,"
           "\"iv_avg_ms\":%.1f,\"iv_max_ms\":%.1f,\"drops_win\":%u,\"drops_total\":%u,"
           "\"send_ms\":%.2f,\"delay_ms\":%.1f,\"stream_kbps\":%.1f,\"clients\":%d,\"rssi\":%d,\"sndbuf\":%d,"
           "\"jpg_len\":%d,\"frame\":%u,\"enc_errors\":%u,\"width\":%d,\"height\":%d,\"sensor_pid\":%u,"
           "\"focal_px\":%.2f,\"focal_calibrated\":%s,"
           "\"ball\":{\"found\":%s,\"x\":%d,\"y\":%d,\"w\":%d,\"h\":%d,\"pixels\":%d,\"diam_px\":%.1f,\"dist_mm\":%.0f},"
           "\"cfg\":{\"amin\":%d,\"amax\":%d,\"cmin\":%d,\"ymin\":%d,\"minpix\":%d,\"quality\":%d}}",
           esp_camera_get_psram_mode() ? "true" : "false", s.cam_fps, s.enc_fps, s.stream_fps, s.capture_ms, s.track_ms, s.encode_ms,
           s.iv_avg_ms, s.iv_max_ms, (unsigned)s.drops_win, (unsigned)s.drops_total,
           s.send_ms, s.delay_ms, s.stream_kbps, stream_clients, (int)WiFi.RSSI(), sndbuf_result,
           s.jpg_len, (unsigned)frame_id, (unsigned)s.enc_errors, W, H, sensor_pid,
           focal_px, focal_calibrated ? "true" : "false",
           s.ball.found ? "true" : "false", s.ball.x, s.ball.y, s.ball.w, s.ball.h, s.ball.pixels,
           s.ball.diam_px, s.ball.dist_mm,
           cfg.amin, cfg.amax, cfg.cmin, cfg.ymin, cfg.minpix, cfg.quality);
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_sendstr(req, buf);
}

// Debug: /bench?kb=1024 streams kb of static RAM data, to measure raw TCP throughput without the camera path.
static esp_err_t bench_handler(httpd_req_t *req) {
  static uint8_t blk[4096];
  char q[24], v[8];
  int kb = 1024;
  if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK && httpd_query_key_value(q, "kb", v, sizeof(v)) == ESP_OK)
    kb = constrain(atoi(v), 1, 8192);
  if (httpd_query_key_value(q, "pause", v, sizeof(v)) == ESP_OK) { cam_paused = atoi(v) != 0; kb = 0; }
  if (httpd_query_key_value(q, "ps", v, sizeof(v)) == ESP_OK) { esp_wifi_set_ps((wifi_ps_type_t)atoi(v)); kb = 0; }
  if (kb == 0) {
    wifi_ps_type_t ps; esp_wifi_get_ps(&ps);
    char out[64]; snprintf(out, sizeof(out), "{\"paused\":%d,\"ps\":%d}", cam_paused, (int)ps);
    return httpd_resp_sendstr(req, out);
  }
  int one = 1;
  setsockopt(httpd_req_to_sockfd(req), IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
  httpd_resp_set_type(req, "application/octet-stream");
  int64_t t = esp_timer_get_time();
  for (int i = 0; i < kb / 4; i++)
    if (httpd_resp_send_chunk(req, (const char *)blk, sizeof(blk)) != ESP_OK) return ESP_FAIL;
  httpd_resp_send_chunk(req, NULL, 0);
  Serial.printf("bench: %d KB in %.0f ms\n", kb, (esp_timer_get_time() - t) / 1000.0);
  return ESP_OK;
}

// /calibrate?mm=500 : with the ball held at a known distance, focal = diameter_px * distance / ball_size.
static esp_err_t calibrate_handler(httpd_req_t *req) {
  char q[32], v[12], out[96];
  int mm = 0;
  if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK && httpd_query_key_value(q, "mm", v, sizeof(v)) == ESP_OK)
    mm = atoi(v);
  xSemaphoreTake(frame_lock, portMAX_DELAY);
  Ball b = stats.ball;
  xSemaphoreGive(frame_lock);
  bool ok = b.found && b.diam_px > 2 && mm >= 50 && mm <= 10000;
  if (ok) {
    focal_px = b.diam_px * mm / BALL_MM;
    focal_calibrated = true;
    prefs.putFloat("focal_px", focal_px);
  }
  snprintf(out, sizeof(out), "{\"ok\":%s,\"focal_px\":%.2f,\"diam_px\":%.1f}", ok ? "true" : "false", focal_px, b.diam_px);
  httpd_resp_set_type(req, "application/json");
  return httpd_resp_sendstr(req, out);
}

static void cfg_int(const char *q, const char *key, volatile int &dst, int lo, int hi) {
  char v[12];
  if (httpd_query_key_value(q, key, v, sizeof(v)) == ESP_OK) dst = constrain(atoi(v), lo, hi);
}

static esp_err_t config_handler(httpd_req_t *req) {
  char q[256];
  if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK) {
    cfg_int(q, "amin", cfg.amin, -89, 89);
    cfg_int(q, "amax", cfg.amax, -89, 89);
    cfg_int(q, "cmin", cfg.cmin, 0, 128);
    cfg_int(q, "ymin", cfg.ymin, 0, 255);
    cfg_int(q, "minpix", cfg.minpix, 1, GW * GH);
    cfg_int(q, "quality", cfg.quality, 10, 95);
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
static size_t copy_latest(uint8_t *buf, uint32_t &seen, int64_t *t0 = NULL, Ball *ball = NULL) {
  while (frame_id == seen) vTaskDelay(pdMS_TO_TICKS(1));
  xSemaphoreTake(frame_lock, portMAX_DELAY);
  size_t len = latest_len;
  memcpy(buf, latest_jpg, len);
  if (t0) *t0 = latest_t0;
  if (ball) *ball = latest_ball;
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

// ---- MJPEG stream ----
// The Arduino core's lwIP is built with a 5.7 KB TCP send buffer (4 segments), so throughput is roughly
// 5.7 KB / round-trip time. To keep RTT low each frame goes out in ONE write (part header + JPEG + CRLF)
// with TCP_NODELAY, instead of three small chunked writes that can stall on Nagle / delayed ACK.
// Each viewer gets its own task (async request), so one open stream no longer blocks other clients.
static const char *STREAM_HDR_FMT =
  "HTTP/1.1 200 OK\r\n"
  "Content-Type: %s\r\n"
  "Access-Control-Allow-Origin: *\r\n"
  "Cache-Control: no-cache, no-store\r\n"
  "X-Content-Type-Options: nosniff\r\n"
  "Connection: close\r\n\r\n";
static const int PART_RESERVE = 192;

static bool send_all(httpd_req_t *req, const uint8_t *p, size_t len) {
  while (len) {
    int n = httpd_send(req, (const char *)p, len);
    if (n <= 0) return false;
    p += n; len -= n;
  }
  return true;
}

static void stream_task(void *arg) {
  httpd_req_t *req = (httpd_req_t *)arg;
  int fd = httpd_req_to_sockfd(req);
  int one = 1;
  setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
  int sb = 32 * 1024;
  sndbuf_result = setsockopt(fd, SOL_SOCKET, SO_SNDBUF, &sb, sizeof(sb));

  uint8_t *buf = (uint8_t *)heap_caps_malloc(PART_RESERVE + JPG_MAX + 2, MALLOC_CAP_SPIRAM);
  char hdr[256];
  bool feed = strncmp(req->uri, "/feed", 5) == 0;
  int hl = snprintf(hdr, sizeof(hdr), STREAM_HDR_FMT,
                    feed ? "application/octet-stream" : "multipart/x-mixed-replace;boundary=frame");
  bool ok = buf && send_all(req, (const uint8_t *)hdr, hl);
  uint32_t seen = 0, win_frames = 0, win_bytes = 0, win_start = millis();
  float send_acc = 0, delay_acc = 0;
  while (ok) {
    int64_t t0;
    Ball b;
    uint8_t *jpg = buf + PART_RESERVE;
    size_t len = copy_latest(jpg, seen, &t0, &b);
    char part[PART_RESERVE];
    // X-Ball: found x y w h diam_px dist_mm cells  (overlays are drawn by the browser)
    int hlen = snprintf(part, sizeof(part),
                        "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\nX-Frame: %u\r\n"
                        "X-Ball: %d %d %d %d %d %.1f %.0f %d\r\n\r\n",
                        (unsigned)len, (unsigned)seen, b.found, b.x, b.y, b.w, b.h, b.diam_px, b.dist_mm, b.pixels);
    memcpy(jpg - hlen, part, hlen);
    jpg[len] = '\r'; jpg[len + 1] = '\n';
    int64_t ts = esp_timer_get_time();
    ok = send_all(req, jpg - hlen, hlen + len + 2);
    int64_t te = esp_timer_get_time();
    send_acc += (te - ts) / 1000.0f;
    delay_acc += (te - t0) / 1000.0f;
    win_frames++; win_bytes += len;
    uint32_t now = millis();
    if (now - win_start >= 1000) {
      stats.stream_fps = win_frames * 1000.0f / (now - win_start);
      stats.stream_kbps = win_bytes / 1.024f / (now - win_start);
      stats.send_ms = send_acc / win_frames;
      stats.delay_ms = delay_acc / win_frames;
      win_frames = win_bytes = 0; send_acc = delay_acc = 0; win_start = now;
    }
  }
  free(buf);
  stream_clients--;
  if (stream_clients == 0) stats.stream_fps = 0;
  httpd_handle_t hd = req->handle;
  httpd_req_async_handler_complete(req);
  httpd_sess_trigger_close(hd, fd);
  vTaskDelete(NULL);
}

static esp_err_t stream_handler(httpd_req_t *req) {
  if (stream_clients >= MAX_STREAMS) {
    httpd_resp_set_status(req, "503 Service Unavailable");
    return httpd_resp_sendstr(req, "too many viewers");
  }
  httpd_req_t *copy;
  if (httpd_req_async_handler_begin(req, &copy) != ESP_OK) return ESP_FAIL;
  stream_clients++;
  if (xTaskCreatePinnedToCore(stream_task, "stream", 4096, copy, 4, NULL, 0) != pdPASS) {
    stream_clients--;
    httpd_req_async_handler_complete(copy);
    return ESP_FAIL;
  }
  return ESP_OK;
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
    {.uri = "/calibrate", .method = HTTP_GET, .handler = calibrate_handler, .user_ctx = NULL},
    {.uri = "/bench", .method = HTTP_GET, .handler = bench_handler, .user_ctx = NULL},
  };
  if (httpd_start(&web_httpd, &config) == ESP_OK)
    for (auto &u : uris) httpd_register_uri_handler(web_httpd, &u);

  // Stream on its own server so a long-lived stream doesn't block the page.
  config.server_port = 81;
  config.ctrl_port = 32769;
  config.lru_purge_enable = true;
  httpd_uri_t stream_uri = {.uri = "/stream", .method = HTTP_GET, .handler = stream_handler, .user_ctx = NULL};
  httpd_uri_t feed_uri = {.uri = "/feed", .method = HTTP_GET, .handler = stream_handler, .user_ctx = NULL};
  if (httpd_start(&stream_httpd, &config) == ESP_OK) {
    httpd_register_uri_handler(stream_httpd, &stream_uri);
    httpd_register_uri_handler(stream_httpd, &feed_uri);
  }
}

// ======================= setup =======================
// GC0308 reads a full 640x488 window and subsamples to QVGA, so frame time = ~500 rows x row time.
// The driver default horizontal blanking (HB=0x132) makes rows ~100us -> ~20 fps and a ~48 ms
// rolling-shutter scan (the "jello"). HB=0x6a (datasheet typical) gives ~80us rows -> ~25 fps and
// ~20% less skew. Below ~0x40 the S3's capture breaks (black/colored columns on the left edge).
static void tune_gc0308(sensor_t *s) {
  const int hb = GC0308_HB;
  s->set_reg(s, 0xfe, 0xff, 0x00);               // register page 0
  s->set_reg(s, 0x0f, 0x0f, (hb >> 8) & 0x0f);   // HB[11:8] (VB[11:8] in the high nibble untouched)
  s->set_reg(s, 0x01, 0xff, hb & 0xff);          // HB[7:0]
  // Anti-banding step is counted in rows; scale it with the shorter row (120 * 1000/800).
  s->set_reg(s, 0xe2, 0xff, 0x00);
  s->set_reg(s, 0xe3, 0xff, 150);
  // Image quality, chosen by sweeping presets on outdoor frames (see README):
  // AEC target 0x48 -> 0x38 cut clipped highlights 4.3% -> 3.0% with no loss elsewhere.
  // Higher contrast (0xb3) clipped and crushed more; extra edge enhancement (0x77) gave nothing.
  s->set_reg(s, 0xd3, 0xff, 0x38);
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
  c.xclk_freq_hz = XCLK_HZ;            // GC0308 max stable XCLK per Espressif FAQ
  c.pixel_format = PIXFORMAT_YUV422;    // GC0308 has no HW JPEG. YUV keeps 8-bit luma/chroma (RGB565 is 5-6 bit,
                                        // looks banded/muddy), is the JPEG encoder's native input, and the
                                        // tracker works directly on its chroma.
  c.frame_size = FRAMESIZE_QVGA;
  c.fb_count = FB_COUNT;                       // >=2 keeps DMA running while we process the previous frame
  c.fb_location = CAMERA_FB_IN_PSRAM;
  c.grab_mode = CAMERA_GRAB_LATEST;     // always hand out the newest frame, drop stale ones

  esp_err_t err = esp_camera_init(&c);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed: 0x%x\n", err);
    return false;
  }
  // PSRAM DMA mode: the camera DMA writes frames straight into PSRAM. Without it, a driver task on core 0
  // (shared with Wi-Fi) copies every frame out of small internal DMA buffers, and Wi-Fi activity made it
  // lose frames (13 / 48 / 158 drops per minute idle / polled / streaming). Re-inits the camera, so it runs
  // before the sensor tuning below.
  if (esp_camera_set_psram_mode(true) != ESP_OK) Serial.println("PSRAM DMA mode not available");
  Serial.printf("Camera PSRAM DMA mode: %s\n", esp_camera_get_psram_mode() ? "on" : "off");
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

  prefs.begin("tracker", false);
  if (prefs.isKey("focal_px")) { focal_px = prefs.getFloat("focal_px", focal_px); focal_calibrated = true; }
  Serial.printf("Focal length %.1f px (%s)\n", focal_px, focal_calibrated ? "calibrated" : "default");

  frame_lock = xSemaphoreCreateMutex();
  latest_jpg = (uint8_t *)heap_caps_malloc(JPG_MAX, MALLOC_CAP_SPIRAM);
  mask_buf = (uint8_t *)heap_caps_malloc(GW * GH, MALLOC_CAP_INTERNAL);
  ero_buf = (uint8_t *)heap_caps_malloc(GW * GH, MALLOC_CAP_INTERNAL);
  bfs_stack = (uint16_t *)heap_caps_malloc(GW * GH * sizeof(uint16_t), MALLOC_CAP_INTERNAL);
  if (!latest_jpg || !mask_buf || !ero_buf || !bfs_stack || !init_camera()) {
    Serial.println("Halting: init failed");
    while (true) delay(1000);
  }

  WiFi.mode(WIFI_STA);
  WiFi.setHostname(HOSTNAME);
  WiFi.setSleep(false);  // modem sleep adds large latency/jitter to streaming
  wifi_multi.addAP(WIFI_SSID, WIFI_PASS);
#ifdef WIFI_SSID2
  wifi_multi.addAP(WIFI_SSID2, WIFI_PASS2);
#endif
  Serial.print("Connecting to Wi-Fi");
  while (wifi_multi.run() != WL_CONNECTED) { delay(500); Serial.print("."); }
  Serial.printf("\nConnected to \"%s\"\n", WiFi.SSID().c_str());
  WiFi.setTxPower(WIFI_POWER_19_5dBm);
  Serial.printf("Wi-Fi RSSI %d dBm, channel %d\n", WiFi.RSSI(), WiFi.channel());

  enc_q = xQueueCreate(1, sizeof(EncJob));
  xTaskCreatePinnedToCore(tracker_task, "tracker", 8192, NULL, 10, NULL, 1);  // core 1: tracking only
  xTaskCreatePinnedToCore(encoder_task, "encoder", 8192, NULL, 3, NULL, 0);   // core 0: best-effort JPEG
  if (MDNS.begin(HOSTNAME)) MDNS.addService("http", "tcp", 80);
  start_servers();
  Serial.printf("Ready: http://%s/  (or http://%s.local/)\n", WiFi.localIP().toString().c_str(), HOSTNAME);
}

void loop() {
  delay(5000);
  if (WiFi.status() != WL_CONNECTED && wifi_multi.run() == WL_CONNECTED)  // lost Wi-Fi: rejoin any known network
    Serial.printf("Reconnected to \"%s\": http://%s/\n", WiFi.SSID().c_str(), WiFi.localIP().toString().c_str());
  Serial.printf("track %.1f fps (max iv %.0f ms, drops %u) | enc %.1f fps %.1f ms | stream %.1f fps (%d) | ball %s %.0f mm\n",
                stats.cam_fps, stats.iv_max_ms, (unsigned)stats.drops_total, stats.enc_fps, stats.encode_ms,
                stats.stream_fps, stream_clients, stats.ball.found ? "yes" : "no", stats.ball.dist_mm);
}
