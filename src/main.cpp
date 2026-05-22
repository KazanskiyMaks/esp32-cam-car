#include <Arduino.h>
#include <WiFi.h>
#include <ArduinoJson.h>
#include <ArduinoOTA.h>
#include <ESPmDNS.h>
#include "esp_camera.h"
#include "esp_http_server.h"

#if __has_include("secrets.h")
#include "secrets.h"
#else
#define WIFI_SSID ""
#define WIFI_PASSWORD ""
#endif

// ============================================================
// User config
// ============================================================

// Leave empty to boot into AP fallback mode.
// AP fallback if STA does not connect.
static const char* AP_SSID = "ESP32-CAM-ROBOT";
static const char* AP_PASS = "12345678";

// OTA
static const char* OTA_HOSTNAME = "esp32-cam-robot";
static const char* OTA_PASSWORD = ""; // optional, leave empty to disable password

// Project
static const char* FW_VERSION = "1.0.0";
static const uint16_t API_PORT = 80;
static const uint16_t STREAM_PORT = 81;

// Camera tuning
static const framesize_t CAMERA_FRAME_SIZE = FRAMESIZE_QVGA; // QVGA is a sane start
static const int CAMERA_JPEG_QUALITY = 12;                   // lower = better quality / bigger frames

// Motor control pins.
// Default is 4-pin H-bridge mode.
// Works with TB6612/L9110 and with many L298N setups if ENA/ENB are tied HIGH.
// On ESP32-CAM pin budget is tight, so this is the least bad default.
#define MOTOR_LEFT_A   12
#define MOTOR_LEFT_B   13
#define MOTOR_RIGHT_A  14
#define MOTOR_RIGHT_B  15

// PWM
static constexpr uint32_t PWM_FREQ_HZ = 20000;
static constexpr uint8_t   PWM_BITS    = 8;
static constexpr int       PWM_MAX     = 255;

// ============================================================
// AI Thinker ESP32-CAM camera pins
// ============================================================

#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27

#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5

#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22

// ============================================================
// HTTP servers
// ============================================================

static httpd_handle_t api_server = nullptr;
static httpd_handle_t stream_server = nullptr;

// ============================================================
// Robot state
// ============================================================

struct RobotState {
  String motion = "stop";
  int left = 0;
  int right = 0;
  uint32_t autoStopAtMs = 0;
  uint32_t lastCommandAtMs = 0;
  String lastSource = "boot";
  String lastError = "";
};

static RobotState g_state;

// ============================================================
// Helpers
// ============================================================

static String urlFromActiveIp(uint16_t port) {
  IPAddress ip = (WiFi.status() == WL_CONNECTED) ? WiFi.localIP() : WiFi.softAPIP();
  return String("http://") + ip.toString() + ":" + String(port);
}

static String wifiModeString() {
  wifi_mode_t mode = WiFi.getMode();
  if (mode == WIFI_AP) return "ap";
  if (mode == WIFI_STA) return (WiFi.status() == WL_CONNECTED) ? "sta" : "sta-disconnected";
  if (mode == WIFI_AP_STA) return "ap+sta";
  return "off";
}

static String activeIpString() {
  return (WiFi.status() == WL_CONNECTED) ? WiFi.localIP().toString() : WiFi.softAPIP().toString();
}

static String motionToString(int left, int right) {
  if (left == 0 && right == 0) return "stop";
  if (left > 0 && right > 0 && left == right) return "forward";
  if (left < 0 && right < 0 && abs(left) == abs(right)) return "backward";
  if (left < 0 && right > 0) return "pivot_left";
  if (left > 0 && right < 0) return "pivot_right";
  return "drive";
}

static void setCorsHeaders(httpd_req_t* req) {
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Methods", "GET,POST,OPTIONS");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Headers", "Content-Type");
}

static esp_err_t sendJson(httpd_req_t* req, const String& json, int statusCode = 200) {
  char statusLine[32];
  snprintf(statusLine, sizeof(statusLine), "%d OK", statusCode);
  httpd_resp_set_status(req, statusLine);
  httpd_resp_set_type(req, "application/json; charset=utf-8");
  setCorsHeaders(req);
  return httpd_resp_send(req, json.c_str(), json.length());
}

static esp_err_t sendText(httpd_req_t* req, const String& text, int statusCode = 200) {
  char statusLine[32];
  snprintf(statusLine, sizeof(statusLine), "%d OK", statusCode);
  httpd_resp_set_status(req, statusLine);
  httpd_resp_set_type(req, "text/plain; charset=utf-8");
  setCorsHeaders(req);
  return httpd_resp_send(req, text.c_str(), text.length());
}

static String buildStatusJson() {
  DynamicJsonDocument doc(768);

  doc["ok"] = true;
  doc["device"] = OTA_HOSTNAME;
  doc["fw"] = FW_VERSION;
  doc["uptime_ms"] = millis();
  doc["free_heap"] = ESP.getFreeHeap();
  doc["psram"] = psramFound();
  doc["mode"] = wifiModeString();

  JsonObject net = doc["network"].to<JsonObject>();
  net["ip"] = activeIpString();
  net["ssid"] = (WiFi.getMode() == WIFI_STA && WiFi.status() == WL_CONNECTED) ? WiFi.SSID() : AP_SSID;
  net["rssi"] = (WiFi.status() == WL_CONNECTED) ? WiFi.RSSI() : 0;
  net["api"] = urlFromActiveIp(API_PORT);
  net["stream"] = urlFromActiveIp(STREAM_PORT) + "/stream";

  JsonObject drive = doc["drive"].to<JsonObject>();
  drive["motion"] = g_state.motion;
  drive["left"] = g_state.left;
  drive["right"] = g_state.right;
  drive["last_source"] = g_state.lastSource;
  drive["last_command_ms"] = g_state.lastCommandAtMs;
  drive["auto_stop_remaining_ms"] = (g_state.autoStopAtMs == 0) ? 0 : (int32_t)(g_state.autoStopAtMs - millis());

  JsonObject cam = doc["camera"].to<JsonObject>();
  cam["frame_size"] = "QVGA";
  cam["jpeg_quality"] = CAMERA_JPEG_QUALITY;
  cam["stream_url"] = urlFromActiveIp(STREAM_PORT) + "/stream";

  String out;
  serializeJson(doc, out);
  return out;
}

static void stopMotors(const char* source = "stop") {
  ledcWrite(0, 0);
  ledcWrite(1, 0);
  ledcWrite(2, 0);
  ledcWrite(3, 0);

  g_state.motion = "stop";
  g_state.left = 0;
  g_state.right = 0;
  g_state.autoStopAtMs = 0;
  g_state.lastCommandAtMs = millis();
  g_state.lastSource = source;
}

static void driveMotorsRaw(int left, int right, uint32_t durationMs, const char* source) {
  left = constrain(left, -PWM_MAX, PWM_MAX);
  right = constrain(right, -PWM_MAX, PWM_MAX);

  if (left > 0) {
    ledcWrite(0, left);
    ledcWrite(1, 0);
  } else if (left < 0) {
    ledcWrite(0, 0);
    ledcWrite(1, -left);
  } else {
    ledcWrite(0, 0);
    ledcWrite(1, 0);
  }

  if (right > 0) {
    ledcWrite(2, right);
    ledcWrite(3, 0);
  } else if (right < 0) {
    ledcWrite(2, 0);
    ledcWrite(3, -right);
  } else {
    ledcWrite(2, 0);
    ledcWrite(3, 0);
  }

  g_state.motion = motionToString(left, right);
  g_state.left = left;
  g_state.right = right;
  g_state.lastCommandAtMs = millis();
  g_state.lastSource = source;
  g_state.autoStopAtMs = (durationMs > 0) ? (millis() + durationMs) : 0;
}

static bool readRequestBody(httpd_req_t* req, String& body) {
  const int total = req->content_len;
  if (total <= 0 || total > 1024) {
    return false;
  }

  body.reserve(total + 1);
  char buf[256];
  int received = 0;

  while (received < total) {
    const int toRead = min((int)sizeof(buf), total - received);
    const int r = httpd_req_recv(req, buf, toRead);
    if (r <= 0) {
      return false;
    }
    body.concat(String(buf, r));
    received += r;
  }

  return true;
}

static bool applyCommandJson(JsonVariantConst root, String& replyOut, const char* source) {
  String cmd = root["cmd"] | "";
  cmd.toLowerCase();

  int left = 0;
  int right = 0;
  uint32_t durationMs = root["duration_ms"] | 0;
  int speed = constrain((int)(root["speed"] | 180), 0, PWM_MAX);

  if (root.containsKey("left") || root.containsKey("right")) {
    left = constrain((int)(root["left"] | 0), -PWM_MAX, PWM_MAX);
    right = constrain((int)(root["right"] | 0), -PWM_MAX, PWM_MAX);
  } else if (cmd == "stop") {
    left = 0;
    right = 0;
  } else if (cmd == "forward") {
    left = speed;
    right = speed;
  } else if (cmd == "backward" || cmd == "reverse") {
    left = -speed;
    right = -speed;
  } else if (cmd == "left" || cmd == "pivot_left") {
    left = -speed;
    right = speed;
  } else if (cmd == "right" || cmd == "pivot_right") {
    left = speed;
    right = -speed;
  } else if (cmd == "forward_left") {
    left = speed / 2;
    right = speed;
  } else if (cmd == "forward_right") {
    left = speed;
    right = speed / 2;
  } else {
    replyOut = R"({"ok":false,"error":"unknown_command"})";
    return false;
  }

  if (left == 0 && right == 0) {
    stopMotors(source);
  } else {
    driveMotorsRaw(left, right, durationMs, source);
  }

  DynamicJsonDocument doc(768);
  doc["ok"] = true;
  doc["source"] = source;
  doc["applied"]["cmd"] = cmd;
  doc["applied"]["left"] = g_state.left;
  doc["applied"]["right"] = g_state.right;
  doc["applied"]["duration_ms"] = durationMs;
  doc["state"] = serialized(buildStatusJson());

  serializeJson(doc, replyOut);
  return true;
}

// ============================================================
// Motor init
// ============================================================

static void motorInit() {
  pinMode(MOTOR_LEFT_A, OUTPUT);
  pinMode(MOTOR_LEFT_B, OUTPUT);
  pinMode(MOTOR_RIGHT_A, OUTPUT);
  pinMode(MOTOR_RIGHT_B, OUTPUT);

  ledcSetup(0, PWM_FREQ_HZ, PWM_BITS);
  ledcSetup(1, PWM_FREQ_HZ, PWM_BITS);
  ledcSetup(2, PWM_FREQ_HZ, PWM_BITS);
  ledcSetup(3, PWM_FREQ_HZ, PWM_BITS);

  ledcAttachPin(MOTOR_LEFT_A, 0);
  ledcAttachPin(MOTOR_LEFT_B, 1);
  ledcAttachPin(MOTOR_RIGHT_A, 2);
  ledcAttachPin(MOTOR_RIGHT_B, 3);

  stopMotors("motor_init");
}

// ============================================================
// Camera init
// ============================================================

static bool cameraInit() {
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sscb_sda = SIOD_GPIO_NUM;
  config.pin_sscb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;
  config.frame_size = CAMERA_FRAME_SIZE;
  config.jpeg_quality = CAMERA_JPEG_QUALITY;
  config.fb_count = psramFound() ? 2 : 1;

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed: 0x%x\n", err);
    return false;
  }

  sensor_t* s = esp_camera_sensor_get();
  if (s) {
    s->set_framesize(s, CAMERA_FRAME_SIZE);
    s->set_quality(s, CAMERA_JPEG_QUALITY);
    s->set_vflip(s, 1);
    s->set_hmirror(s, 0);
  }

  return true;
}

// ============================================================
// Wi-Fi / OTA
// ============================================================

static bool startStationMode() {
  if (strlen(WIFI_SSID) == 0) {
    return false;
  }

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  WiFi.persistent(false);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  const uint32_t timeoutMs = 15000;
  uint32_t start = millis();

  while (millis() - start < timeoutMs) {
    if (WiFi.status() == WL_CONNECTED) {
      Serial.print("WiFi STA connected, IP: ");
      Serial.println(WiFi.localIP());
      return true;
    }
    delay(250);
  }

  Serial.println("WiFi STA failed");
  return false;
}

static void startFallbackAP() {
  WiFi.disconnect(true, true);
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.print("AP started, IP: ");
  Serial.println(WiFi.softAPIP());
}

static void setupOTA() {
  ArduinoOTA.setHostname(OTA_HOSTNAME);

  if (strlen(OTA_PASSWORD) > 0) {
    ArduinoOTA.setPassword(OTA_PASSWORD);
  }

  ArduinoOTA
    .onStart([]() {
      Serial.println("OTA start");
      stopMotors("ota_start");
    })
    .onEnd([]() {
      Serial.println("OTA end");
    })
    .onProgress([](unsigned int progress, unsigned int total) {
      Serial.printf("OTA: %u%%\r", (progress * 100U) / total);
    })
    .onError([](ota_error_t error) {
      Serial.printf("OTA error[%u]\n", error);
    });

  ArduinoOTA.begin();
}

static void setupWiFi() {
  if (!startStationMode()) {
    startFallbackAP();
  }

  if (MDNS.begin(OTA_HOSTNAME)) {
    MDNS.addService("http", "tcp", API_PORT);
    Serial.println("mDNS started");
  } else {
    Serial.println("mDNS failed");
  }

  setupOTA();
}

// ============================================================
// API server
// ============================================================

static esp_err_t options_handler(httpd_req_t* req) {
  setCorsHeaders(req);
  httpd_resp_set_status(req, "204 No Content");
  return httpd_resp_send(req, nullptr, 0);
}

static esp_err_t root_handler(httpd_req_t* req) {
  DynamicJsonDocument doc(512);
  doc["ok"] = true;
  doc["name"] = OTA_HOSTNAME;
  doc["fw"] = FW_VERSION;
  doc["api"] = "/api/v1/status";
  doc["control"] = "/api/v1/control";
  doc["ws"] = "/api/v1/ws";
  doc["stream"] = String("http://") + activeIpString() + ":" + String(STREAM_PORT) + "/stream";

  String out;
  serializeJson(doc, out);
  return sendJson(req, out);
}

static esp_err_t status_handler(httpd_req_t* req) {
  return sendJson(req, buildStatusJson());
}

static esp_err_t control_handler(httpd_req_t* req) {
  if (req->method == HTTP_OPTIONS) {
    return options_handler(req);
  }

  if (req->method != HTTP_POST) {
    return sendText(req, "Method Not Allowed", 405);
  }

  String body;
  if (!readRequestBody(req, body)) {
    return sendJson(req, R"({"ok":false,"error":"bad_request_body"})", 400);
  }

  StaticJsonDocument<768> doc;
  DeserializationError err = deserializeJson(doc, body);
  if (err) {
    return sendJson(req, String("{\"ok\":false,\"error\":\"invalid_json\",\"detail\":\"") + err.c_str() + "\"}", 400);
  }

  String reply;
  if (!applyCommandJson(doc.as<JsonVariantConst>(), reply, "http")) {
    return sendJson(req, reply, 400);
  }

  return sendJson(req, reply);
}

static esp_err_t ws_handler(httpd_req_t* req) {
  if (req->method == HTTP_GET) {
    return ESP_OK; // handshake completed
  }

  httpd_ws_frame_t ws_pkt;
  memset(&ws_pkt, 0, sizeof(ws_pkt));
  ws_pkt.type = HTTPD_WS_TYPE_TEXT;

  esp_err_t ret = httpd_ws_recv_frame(req, &ws_pkt, 0);
  if (ret != ESP_OK) {
    return ret;
  }

  if (ws_pkt.len == 0 || ws_pkt.len > 1024) {
    return ESP_FAIL;
  }

  uint8_t* buf = (uint8_t*)malloc(ws_pkt.len + 1);
  if (!buf) {
    return ESP_ERR_NO_MEM;
  }

  ws_pkt.payload = buf;
  ret = httpd_ws_recv_frame(req, &ws_pkt, ws_pkt.len);
  if (ret != ESP_OK) {
    free(buf);
    return ret;
  }
  buf[ws_pkt.len] = 0;

  String reply;
  bool ok = false;

  if (buf[0] == '{') {
    StaticJsonDocument<768> doc;
    DeserializationError err = deserializeJson(doc, (const char*)buf);
    if (!err) {
      ok = applyCommandJson(doc.as<JsonVariantConst>(), reply, "ws");
    } else {
      reply = String("{\"ok\":false,\"error\":\"invalid_json\",\"detail\":\"") + err.c_str() + "\"}";
    }
  } else {
    String cmd = (const char*)buf;
    cmd.trim();
    cmd.toLowerCase();

    StaticJsonDocument<256> doc;
    doc["cmd"] = cmd;
    ok = applyCommandJson(doc.as<JsonVariantConst>(), reply, "ws");
  }

  free(buf);

  if (!ok && reply.length() == 0) {
    reply = R"({"ok":false,"error":"command_failed"})";
  }

  httpd_ws_frame_t tx;
  memset(&tx, 0, sizeof(tx));
  tx.type = HTTPD_WS_TYPE_TEXT;
  tx.payload = (uint8_t*)reply.c_str();
  tx.len = reply.length();

  return httpd_ws_send_frame(req, &tx);
}

static void startApiServer() {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.server_port = API_PORT;
  config.ctrl_port = 32768;
  config.max_uri_handlers = 8;
  config.stack_size = 8192;
  config.lru_purge_enable = true;

  if (httpd_start(&api_server, &config) != ESP_OK) {
    Serial.println("Failed to start API server");
    return;
  }

  httpd_uri_t root_uri = {
    .uri = "/",
    .method = HTTP_GET,
    .handler = root_handler,
    .user_ctx = nullptr,
    .is_websocket = false
  };

  httpd_uri_t status_uri = {
    .uri = "/api/v1/status",
    .method = HTTP_GET,
    .handler = status_handler,
    .user_ctx = nullptr,
    .is_websocket = false
  };

  httpd_uri_t control_uri = {
    .uri = "/api/v1/control",
    .method = HTTP_POST,
    .handler = control_handler,
    .user_ctx = nullptr,
    .is_websocket = false
  };

  httpd_uri_t control_options_uri = {
    .uri = "/api/v1/control",
    .method = HTTP_OPTIONS,
    .handler = options_handler,
    .user_ctx = nullptr,
    .is_websocket = false
  };

  httpd_uri_t status_options_uri = {
    .uri = "/api/v1/status",
    .method = HTTP_OPTIONS,
    .handler = options_handler,
    .user_ctx = nullptr,
    .is_websocket = false
  };

  httpd_uri_t ws_uri = {
    .uri = "/api/v1/ws",
    .method = HTTP_GET,
    .handler = ws_handler,
    .user_ctx = nullptr,
    .is_websocket = true
  };

  httpd_register_uri_handler(api_server, &root_uri);
  httpd_register_uri_handler(api_server, &status_uri);
  httpd_register_uri_handler(api_server, &control_uri);
  httpd_register_uri_handler(api_server, &control_options_uri);
  httpd_register_uri_handler(api_server, &status_options_uri);
  httpd_register_uri_handler(api_server, &ws_uri);

  Serial.println("API server started");
}

// ============================================================
// Stream server
// ============================================================

static esp_err_t stream_handler(httpd_req_t* req) {
  static const char* _STREAM_CONTENT_TYPE = "multipart/x-mixed-replace; boundary=frame";
  static const char* _BOUNDARY = "\r\n--frame\r\n";
  static const char* _PART = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

  httpd_resp_set_type(req, _STREAM_CONTENT_TYPE);
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

  char part_buf[64];

  while (true) {
    camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) {
      Serial.println("Camera capture failed");
      continue;
    }

    if (fb->format != PIXFORMAT_JPEG) {
      esp_camera_fb_return(fb);
      Serial.println("Non-JPEG frame");
      continue;
    }

    size_t hlen = snprintf(part_buf, sizeof(part_buf), _PART, fb->len);

    esp_err_t err = httpd_resp_send_chunk(req, _BOUNDARY, strlen(_BOUNDARY));
    if (err == ESP_OK) err = httpd_resp_send_chunk(req, part_buf, hlen);
    if (err == ESP_OK) err = httpd_resp_send_chunk(req, (const char*)fb->buf, fb->len);

    esp_camera_fb_return(fb);

    if (err != ESP_OK) {
      break;
    }

    vTaskDelay(pdMS_TO_TICKS(1));
  }

  httpd_resp_send_chunk(req, nullptr, 0);
  return ESP_OK;
}

static void startStreamServer() {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.server_port = STREAM_PORT;
  config.ctrl_port = 32769;
  config.max_uri_handlers = 4;
  config.stack_size = 8192;
  config.lru_purge_enable = true;

  if (httpd_start(&stream_server, &config) != ESP_OK) {
    Serial.println("Failed to start stream server");
    return;
  }

  httpd_uri_t stream_uri = {
    .uri = "/stream",
    .method = HTTP_GET,
    .handler = stream_handler,
    .user_ctx = nullptr,
    .is_websocket = false
  };

  httpd_register_uri_handler(stream_server, &stream_uri);

  Serial.println("Stream server started");
}

// ============================================================
// Setup / loop
// ============================================================

void setup() {
  Serial.begin(115200);
  Serial.setDebugOutput(false);
  delay(300);

  setCpuFrequencyMhz(240);

  g_state.motion = "stop";
  g_state.left = 0;
  g_state.right = 0;
  g_state.lastSource = "boot";

  motorInit();

  if (!cameraInit()) {
    Serial.println("Camera init failed, halting");
    while (true) {
      delay(1000);
    }
  }

  setupWiFi();
  startApiServer();
  startStreamServer();

  Serial.println("Ready");
  Serial.print("Status: ");
  Serial.println(buildStatusJson());
}

void loop() {
  ArduinoOTA.handle();

  if (g_state.autoStopAtMs != 0 && (int32_t)(millis() - g_state.autoStopAtMs) >= 0) {
    stopMotors("timeout");
    Serial.println("Auto-stop");
  }

  static uint32_t lastReconnectTry = 0;
  if (WiFi.getMode() == WIFI_STA && WiFi.status() != WL_CONNECTED && strlen(WIFI_SSID) > 0) {
    if (millis() - lastReconnectTry > 15000) {
      lastReconnectTry = millis();
      WiFi.reconnect();
    }
  }

  delay(2);
}