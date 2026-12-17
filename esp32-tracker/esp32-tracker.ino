// Basic ESP32-S3 camera web server.
//   http://<ip>/          viewer page
//   http://<ip>/capture   single JPEG
//   http://<ip>:81/stream MJPEG stream

#include <WiFi.h>
#include <ESPmDNS.h>
#include "esp_camera.h"
#include "img_converters.h"
#include "esp_http_server.h"
#include "camera_pins.h"
#include "secrets.h"

static const char *HOSTNAME = "esp32-tracker";
static httpd_handle_t web_httpd = NULL;
static httpd_handle_t stream_httpd = NULL;

#define PART_BOUNDARY "frame"
static const char *STREAM_CONTENT_TYPE = "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char *STREAM_BOUNDARY = "\r\n--" PART_BOUNDARY "\r\n";
static const char *STREAM_PART = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

static const char INDEX_HTML[] = R"HTML(<!doctype html>
<html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>esp32-tracker</title>
<style>
  body{margin:0;background:#111;color:#ddd;font-family:system-ui,sans-serif;display:flex;flex-direction:column;align-items:center}
  h1{font-size:1rem;font-weight:500;margin:12px}
  img{max-width:100vw;max-height:85vh;background:#000}
  a{color:#8cf}
</style></head>
<body><h1>esp32-tracker &middot; <a href="/capture" target="_blank">snapshot</a></h1>
<img id="s" alt="stream">
<script>document.getElementById('s').src = location.protocol + '//' + location.hostname + ':81/stream';</script>
</body></html>)HTML";

// Returns a JPEG for this frame. If the sensor has no hardware JPEG, encodes in software
// and sets *owned so the caller frees the buffer.
static bool frame_to_jpeg(camera_fb_t *fb, uint8_t **buf, size_t *len, bool *owned) {
  if (fb->format == PIXFORMAT_JPEG) {
    *buf = fb->buf;
    *len = fb->len;
    *owned = false;
    return true;
  }
  *owned = true;
  return frame2jpg(fb, 80, buf, len);
}

static esp_err_t index_handler(httpd_req_t *req) {
  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, INDEX_HTML, sizeof(INDEX_HTML) - 1);
}

static esp_err_t capture_handler(httpd_req_t *req) {
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }
  uint8_t *jpg;
  size_t len;
  bool owned;
  bool ok = frame_to_jpeg(fb, &jpg, &len, &owned);
  if (owned || !ok) {  // raw frame no longer needed once encoded
    esp_camera_fb_return(fb);
    fb = NULL;
  }
  if (!ok) {
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }
  httpd_resp_set_type(req, "image/jpeg");
  httpd_resp_set_hdr(req, "Content-Disposition", "inline; filename=capture.jpg");
  esp_err_t res = httpd_resp_send(req, (const char *)jpg, len);
  if (owned) free(jpg);
  else esp_camera_fb_return(fb);
  return res;
}

static esp_err_t stream_handler(httpd_req_t *req) {
  char part[64];
  esp_err_t res = httpd_resp_set_type(req, STREAM_CONTENT_TYPE);
  if (res != ESP_OK) return res;
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

  while (true) {
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) {
      Serial.println("Frame capture failed");
      res = ESP_FAIL;
      break;
    }
    uint8_t *jpg;
    size_t len;
    bool owned;
    bool ok = frame_to_jpeg(fb, &jpg, &len, &owned);
    if (owned || !ok) {
      esp_camera_fb_return(fb);
      fb = NULL;
    }
    if (!ok) {
      Serial.println("JPEG encode failed");
      res = ESP_FAIL;
      break;
    }
    size_t hlen = snprintf(part, sizeof(part), STREAM_PART, len);
    res = httpd_resp_send_chunk(req, STREAM_BOUNDARY, strlen(STREAM_BOUNDARY));
    if (res == ESP_OK) res = httpd_resp_send_chunk(req, part, hlen);
    if (res == ESP_OK) res = httpd_resp_send_chunk(req, (const char *)jpg, len);
    if (owned) free(jpg);
    else esp_camera_fb_return(fb);
    if (res != ESP_OK) break;  // client disconnected
  }
  return res;
}

static void start_servers() {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.server_port = 80;
  config.ctrl_port = 32768;

  httpd_uri_t index_uri = {.uri = "/", .method = HTTP_GET, .handler = index_handler, .user_ctx = NULL};
  httpd_uri_t capture_uri = {.uri = "/capture", .method = HTTP_GET, .handler = capture_handler, .user_ctx = NULL};
  httpd_uri_t stream_uri = {.uri = "/stream", .method = HTTP_GET, .handler = stream_handler, .user_ctx = NULL};

  if (httpd_start(&web_httpd, &config) == ESP_OK) {
    httpd_register_uri_handler(web_httpd, &index_uri);
    httpd_register_uri_handler(web_httpd, &capture_uri);
  }

  // Stream on its own server so a long-lived stream doesn't block the page.
  config.server_port = 81;
  config.ctrl_port = 32769;
  if (httpd_start(&stream_httpd, &config) == ESP_OK) {
    httpd_register_uri_handler(stream_httpd, &stream_uri);
  }
}

static bool init_camera() {
  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_0;
  c.ledc_timer = LEDC_TIMER_0;
  c.pin_d0 = Y2_GPIO_NUM;
  c.pin_d1 = Y3_GPIO_NUM;
  c.pin_d2 = Y4_GPIO_NUM;
  c.pin_d3 = Y5_GPIO_NUM;
  c.pin_d4 = Y6_GPIO_NUM;
  c.pin_d5 = Y7_GPIO_NUM;
  c.pin_d6 = Y8_GPIO_NUM;
  c.pin_d7 = Y9_GPIO_NUM;
  c.pin_xclk = XCLK_GPIO_NUM;
  c.pin_pclk = PCLK_GPIO_NUM;
  c.pin_vsync = VSYNC_GPIO_NUM;
  c.pin_href = HREF_GPIO_NUM;
  c.pin_sccb_sda = SIOD_GPIO_NUM;
  c.pin_sccb_scl = SIOC_GPIO_NUM;
  c.pin_pwdn = PWDN_GPIO_NUM;
  c.pin_reset = RESET_GPIO_NUM;
  c.xclk_freq_hz = 20000000;
  c.pixel_format = PIXFORMAT_JPEG;
  c.grab_mode = CAMERA_GRAB_LATEST;

  if (psramFound()) {
    c.frame_size = FRAMESIZE_VGA;  // 640x480
    c.jpeg_quality = 12;
    c.fb_count = 2;
    c.fb_location = CAMERA_FB_IN_PSRAM;
  } else {
    c.frame_size = FRAMESIZE_QVGA;  // 320x240
    c.jpeg_quality = 15;
    c.fb_count = 1;
    c.fb_location = CAMERA_FB_IN_DRAM;
  }

  esp_err_t err = esp_camera_init(&c);
  if (err == ESP_ERR_NOT_SUPPORTED) {
    // Sensor without hardware JPEG (e.g. GC0308/GC032A/OV7670): grab RGB565, encode in software.
    Serial.println("No hardware JPEG on this sensor, using RGB565 + software JPEG");
    esp_camera_deinit();
    c.pixel_format = PIXFORMAT_RGB565;
    c.frame_size = FRAMESIZE_QVGA;
    c.fb_count = psramFound() ? 2 : 1;
    err = esp_camera_init(&c);
  }
  if (err != ESP_OK) {
    Serial.printf("Camera init failed: 0x%x\n", err);
    return false;
  }
  sensor_t *s = esp_camera_sensor_get();
  Serial.printf("Camera OK, sensor PID 0x%x, PSRAM %s\n", s->id.PID, psramFound() ? "yes" : "no");
  return true;
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\nesp32-tracker starting");

  if (!init_camera()) {
    Serial.println("Halting: camera not available");
    while (true) delay(1000);
  }

  WiFi.mode(WIFI_STA);
  WiFi.setHostname(HOSTNAME);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.printf("Connecting to Wi-Fi \"%s\"", WIFI_SSID);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println();

  if (MDNS.begin(HOSTNAME)) MDNS.addService("http", "tcp", 80);
  start_servers();

  Serial.printf("Ready: http://%s/  (or http://%s.local/)\n", WiFi.localIP().toString().c_str(), HOSTNAME);
}

void loop() {
  delay(10000);
}
