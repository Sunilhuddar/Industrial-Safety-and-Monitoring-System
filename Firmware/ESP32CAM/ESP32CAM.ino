/*
  INDUSTRIAL SAFETY & MONITORING SYSTEM
  ESP32-CAM AI-Thinker + OV2640
  Dashboard based on user's industrial dashboard reference.

  Wi-Fi station first; emergency access point if hotspot unavailable.
  STM32 UART:
    ESP32-CAM GPIO13 RX <- STM32 PA9 TX
    ESP32-CAM GPIO14 TX -> STM32 PA10 RX
    Common GND

  Binary telemetry packet from STM32 is 13 bytes:
    0xAA, float T, float H, uint16 MQ2, uint8 flags, uint8 XOR checksum.
*/

#include "esp_camera.h"
#include <WiFi.h>
#include <WebServer.h>
#include "esp_http_server.h"

// -------------------- WIFI --------------------
const char* WIFI_SSID = "SSID Name";
const char* WIFI_PASSWORD = "SSID Password";

const char* AP_SSID = "NEXUS-ARM-Emergency";
const char* AP_PASSWORD = "123456789";

// -------------------- AI THINKER CAMERA PINS --------------------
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

// -------------------- UART --------------------
#define STM32_RX 13
#define STM32_TX 14
HardwareSerial STM32(1);

// -------------------- PACKET --------------------
struct __attribute__((packed)) SensorPacket {
  uint8_t startMarker;
  float temperature;
  float humidity;
  uint16_t mq2ADC;
  uint8_t flags;
  uint8_t checksum;
};

static_assert(sizeof(SensorPacket) == 13, "SensorPacket size mismatch");

// -------------------- SERVERS --------------------
WebServer server(80);
httpd_handle_t camera_httpd = NULL;

// -------------------- TELEMETRY --------------------
float temperature = 0.0f;
float humidity = 0.0f;
uint16_t mq2ADC = 0;

bool dhtValid = false;
bool gasDetected = false;
bool flameDetected = false;
bool moistureDetected = false;
bool relay1State = false;
bool relay2State = false;
bool buzzerState = false;
bool manualMode = false;

bool telemetryReceived = false;
bool isAPMode = false;

unsigned long bootMillis = 0;
unsigned long lastPacketMillis = 0;
unsigned long lastEventMillis = 0;

String eventLog = "";
String lastEventState = "";

// -------------------- CAMERA STREAM --------------------
static esp_err_t stream_handler(httpd_req_t *req) {
  camera_fb_t *fb = nullptr;
  esp_err_t res = ESP_OK;
  char part_buf[64];

  static const char* CONTENT_TYPE = "multipart/x-mixed-replace;boundary=frame";
  static const char* BOUNDARY = "\r\n--frame\r\n";
  static const char* PART = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

  res = httpd_resp_set_type(req, CONTENT_TYPE);
  if (res != ESP_OK) return res;

  while (true) {
    fb = esp_camera_fb_get();
    if (!fb) {
      res = ESP_FAIL;
      break;
    }

    res = httpd_resp_send_chunk(req, BOUNDARY, strlen(BOUNDARY));

    if (res == ESP_OK) {
      size_t hlen = snprintf(part_buf, sizeof(part_buf), PART, fb->len);
      res = httpd_resp_send_chunk(req, part_buf, hlen);
    }

    if (res == ESP_OK) {
      res = httpd_resp_send_chunk(req, (const char*)fb->buf, fb->len);
    }

    esp_camera_fb_return(fb);
    fb = nullptr;

    if (res != ESP_OK) break;
  }

  return res;
}

void startCameraServer() {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.server_port = 81;
  config.ctrl_port = 32769;

  httpd_uri_t streamUri = {};
  streamUri.uri = "/stream";
  streamUri.method = HTTP_GET;
  streamUri.handler = stream_handler;
  streamUri.user_ctx = nullptr;

  if (httpd_start(&camera_httpd, &config) == ESP_OK) {
    esp_err_t registerResult = httpd_register_uri_handler(camera_httpd, &streamUri);
    if (registerResult == ESP_OK) {
      Serial.println("CAMERA_STREAM_READY: http://<ESP32-IP>:81/stream");
    } else {
      Serial.printf("Camera stream route registration failed: 0x%x\n", registerResult);
    }
  } else {
    Serial.println("Camera stream server failed to start on port 81");
  }
}

bool initializeCamera() {
  camera_config_t config = {};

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

  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;

  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;

  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;

  if (psramFound()) {
    config.frame_size = FRAMESIZE_VGA;
    config.jpeg_quality = 12;
    config.fb_count = 2;
  } else {
    config.frame_size = FRAMESIZE_QVGA;
    config.jpeg_quality = 15;
    config.fb_count = 1;
  }

  return esp_camera_init(&config) == ESP_OK;
}

// -------------------- EVENT LOG --------------------
void addEvent(const String& message) {
  String line = "<div class='event-row'><span class='event-dot'></span><span>" +
                String(millis() / 1000) + "s</span><span>" +
                message + "</span></div>";

  eventLog = line + eventLog;

  if (eventLog.length() > 5000) {
    eventLog = eventLog.substring(0, 4000);
  }

  lastEventMillis = millis();
}

void updateEvents() {
  String state =
    String(gasDetected) + String(flameDetected) +
    String(moistureDetected) + String(relay1State) +
    String(relay2State) + String(manualMode);

  if (state != lastEventState) {
    if (flameDetected) addEvent("Flame detection active");
    if (gasDetected) addEvent("MQ-2 threshold exceeded");
    if (moistureDetected) addEvent("Surface moisture detected");
    if (state != lastEventState && !flameDetected &&
        !gasDetected && !moistureDetected) {
      addEvent("System status updated");
    }
    lastEventState = state;
  }
}

// -------------------- BINARY UART RECEIVER --------------------
void readSTM32Binary() {
  while (STM32.available() >= (int)sizeof(SensorPacket)) {
    if (STM32.peek() != 0xAA) {
      STM32.read();
      continue;
    }

    SensorPacket packet;
    size_t received = STM32.readBytes((uint8_t*)&packet, sizeof(SensorPacket));

    if (received != sizeof(SensorPacket)) return;

    uint8_t checksum = 0;
    const uint8_t* bytes = (const uint8_t*)&packet;

    for (size_t i = 0; i < sizeof(SensorPacket) - 1; i++) {
      checksum ^= bytes[i];
    }

    if (checksum != packet.checksum) {
      addEvent("UART packet checksum error");
      continue;
    }

    if (packet.startMarker != 0xAA) continue;

    temperature = packet.temperature;
    humidity = packet.humidity;
    mq2ADC = packet.mq2ADC;

    dhtValid = (temperature > -50.0f && humidity >= 0.0f);

    gasDetected = packet.flags & (1 << 0);
    flameDetected = packet.flags & (1 << 1);
    moistureDetected = packet.flags & (1 << 2);
    relay1State = packet.flags & (1 << 3);
    relay2State = packet.flags & (1 << 4);
    buzzerState = packet.flags & (1 << 5);
    manualMode = packet.flags & (1 << 6);

    telemetryReceived = true;
    lastPacketMillis = millis();

    updateEvents();
  }
}

// -------------------- COMMANDS --------------------
void sendSTM32Command(const String& command) {
  STM32.println(command);
  Serial.print("STM32 command: ");
  Serial.println(command);
}

void handleMode() {
  if (!server.hasArg("mode")) {
    server.send(400, "text/plain", "Missing mode");
    return;
  }

  String mode = server.arg("mode");
  mode.toUpperCase();

  if (mode != "AUTO" && mode != "MANUAL") {
    server.send(400, "text/plain", "Invalid mode");
    return;
  }

  sendSTM32Command("MODE=" + mode);
  server.send(200, "text/plain", "Mode command sent");
}

void handleRelay2() {
  if (!server.hasArg("state")) {
    server.send(400, "text/plain", "Missing state");
    return;
  }

  if (!manualMode) {
    server.send(409, "text/plain", "Select MANUAL mode first");
    return;
  }

  String state = server.arg("state");

  if (state != "0" && state != "1") {
    server.send(400, "text/plain", "Invalid state");
    return;
  }

  sendSTM32Command("R2=" + state);
  server.send(200, "text/plain", "Relay command sent");
}

// -------------------- JSON API --------------------
void handleData() {
  unsigned long seconds = (millis() - bootMillis) / 1000;
  char uptime[20];

  snprintf(
    uptime, sizeof(uptime), "%02lu:%02lu:%02lu",
    seconds / 3600, (seconds % 3600) / 60, seconds % 60
  );

  bool uartConnected = telemetryReceived && ((millis() - lastPacketMillis) < 3000);

  String json = "{";
  json += "\"temperature\":" + String(temperature, 1) + ",";
  json += "\"humidity\":" + String(humidity, 1) + ",";
  json += "\"dhtValid\":" + String(dhtValid ? "true" : "false") + ",";
  json += "\"mq2\":" + String(mq2ADC) + ",";
  json += "\"gas\":" + String(gasDetected ? "true" : "false") + ",";
  json += "\"flame\":" + String(flameDetected ? "true" : "false") + ",";
  json += "\"moisture\":" + String(moistureDetected ? "true" : "false") + ",";
  json += "\"relay1\":" + String(relay1State ? "true" : "false") + ",";
  json += "\"relay2\":" + String(relay2State ? "true" : "false") + ",";
  json += "\"buzzer\":" + String(buzzerState ? "true" : "false") + ",";
  json += "\"manual\":" + String(manualMode ? "true" : "false") + ",";
  json += "\"mode\":\"" + String(manualMode ? "MANUAL" : "AUTO") + "\",";
  json += "\"uart\":" + String(uartConnected ? "true" : "false") + ",";
  json += "\"uptime\":\"" + String(uptime) + "\",";
  json += "\"ip\":\"" + WiFi.localIP().toString() + "\",";
  json += "\"apMode\":" + String(isAPMode ? "true" : "false");
  json += "}";

  server.send(200, "application/json", json);
}

void handleEvents() {
  String html = "<div class='event-list'>";
  html += eventLog.length() ? eventLog : "<div>No events recorded yet</div>";
  html += "</div>";
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "text/html; charset=utf-8", html);
}

// -------------------- DASHBOARD HTML --------------------
const char MAIN_page[] PROGMEM = R"HTML(
<!DOCTYPE html>
<html>
<head>
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Industrial Monitoring System</title>
<style>
:root{
  --bg:#061326;--panel:#0b1d35;--panel2:#102947;--line:#17466b;
  --cyan:#00cfff;--blue:#087cff;--green:#27e45f;--red:#ff4657;
  --yellow:#ffbf27;--text:#eaf4ff;--muted:#91a9c5;
}
*{box-sizing:border-box}
body{margin:0;background:radial-gradient(circle at 60% 0%,#10294b 0,#061326 48%,#030b18 100%);
  color:var(--text);font-family:Arial,Helvetica,sans-serif;min-height:100vh}
.app{display:flex;min-height:100vh}
.sidebar{width:210px;flex-shrink:0;background:rgba(3,15,32,.96);border-right:1px solid #123b60;padding:14px 10px}
.brand{min-height:75px;display:flex;align-items:center;gap:10px;padding:6px;border-bottom:1px solid #173958;margin-bottom:18px}
.logo{width:42px;height:42px;flex-shrink:0;border:2px solid var(--cyan);border-radius:10px;display:grid;place-items:center;
  color:var(--cyan);font-size:15px;font-weight:bold;box-shadow:0 0 14px #00cfff55}
.brand-info{display:flex;flex-direction:column;min-width:0}
.brand-info strong{font-size:13px;letter-spacing:0.5px;white-space:nowrap;overflow:hidden;text-overflow:ellipsis}
.brand-info small{color:var(--cyan);font-size:9px;margin-top:2px;letter-spacing:0.5px}
.nav a{display:flex;gap:12px;align-items:center;padding:13px 11px;margin:7px 0;border-radius:9px;
  color:#b6c9df;text-decoration:none;font-size:13px;cursor:pointer;border:1px solid transparent}
.nav a .ico{font-size:19px;width:22px;text-align:center}
.nav a.active,.nav a:hover{background:linear-gradient(90deg,#087cff,#0752a9);color:white;
  box-shadow:0 0 16px #087cff77;border-color:#168cff}
.main{min-width:0;flex:1}
.topbar{height:82px;padding:13px 22px;display:flex;justify-content:space-between;align-items:center;
  background:rgba(4,17,36,.9);border-bottom:1px solid #17466b;gap:12px}
.top-title h1{font-size:23px;margin:0 0 5px;letter-spacing:.3px}
.top-title p{font-size:12px;color:#9eb5ce;margin:0}
.top-right{display:flex;align-items:center;gap:16px;color:#b8cce1;font-size:12px}
.online{padding:9px 13px;border-radius:22px;background:#0b382d;color:var(--green);border:1px solid #176a4a}
.dot{display:inline-block;width:9px;height:9px;border-radius:50%;background:var(--green);margin-right:7px}
.content{padding:16px 18px 24px;max-width:1700px;margin:auto}
.page{display:none}.page.active{display:block}
.metrics{display:grid;grid-template-columns:repeat(5,minmax(0,1fr));gap:12px;margin-bottom:13px}
.panel,.metric{background:linear-gradient(145deg,rgba(16,42,72,.96),rgba(7,24,45,.98));
  border:1px solid #16476d;border-radius:13px;box-shadow:0 5px 20px #0005}
.metric{padding:14px;min-height:105px;position:relative;overflow:hidden}
.metric:after{content:"";position:absolute;bottom:0;left:0;width:100%;height:3px;background:var(--accent,var(--cyan))}
.metric-label{font-size:12px;color:#b7cbe1;margin-bottom:10px}
.metric-row{display:flex;align-items:center;justify-content:space-between;gap:6px}
.metric-value{font-size:23px;font-weight:700;white-space:nowrap}
.pill{font-size:10px;font-weight:bold;border-radius:15px;padding:5px 8px;background:#123e31;color:var(--green);white-space:nowrap}
.pill.warn{background:#493918;color:var(--yellow)}.pill.bad{background:#4a1e2b;color:#ff6b7a}
.middle{display:grid;grid-template-columns:minmax(0,2.05fr) minmax(260px,.95fr);gap:13px;margin-bottom:13px}
.panel{padding:13px}
.panel-head{display:flex;justify-content:space-between;align-items:center;margin-bottom:10px;font-size:14px;font-weight:bold}
.live{color:#ff5b68;font-size:11px}.live:before{content:"";display:inline-block;width:9px;height:9px;background:#ff4657;border-radius:50%;margin-right:6px}
.camera{background:#02060b;border:1px solid #16466b;border-radius:9px;min-height:315px;display:flex;align-items:center;justify-content:center;overflow:hidden}
.camera img{display:block;width:100%;max-height:430px;object-fit:contain}
.camera-placeholder{color:#91a9c5;text-align:center;padding:35px}
.side-stack{display:flex;flex-direction:column;gap:13px}
.control-buttons{display:grid;grid-template-columns:1fr 1fr;gap:8px;margin:10px 0}
.btn{border:1px solid #23618d;border-radius:8px;padding:11px 8px;color:white;background:#12375c;font-weight:bold;cursor:pointer}
.btn.blue{background:linear-gradient(135deg,#087cff,#0753ad)}.btn.green{background:linear-gradient(135deg,#13a94c,#087d3c)}
.btn.red{background:#9f2835}.btn:disabled{opacity:.4;cursor:not-allowed}
.status-list{display:flex;flex-direction:column;gap:6px}
.status-row{display:flex;justify-content:space-between;gap:8px;padding:8px 9px;border-radius:6px;background:#07172a;
  border:1px solid #153452;font-size:12px;color:#c4d4e5}
.state{font-weight:bold;color:var(--green)}.state.off{color:#9eb2c8}.state.alert{color:var(--red)}
.bottom{display:grid;grid-template-columns:minmax(0,1.25fr) minmax(0,1fr) minmax(230px,.75fr);gap:13px}
.chart-wrap{height:220px;position:relative;width:100%;max-width:100%;overflow:hidden}.chart-wrap canvas{width:100%!important;height:100%!important;display:block}
.event-list{max-height:220px;overflow:auto}
.event-row{display:grid;grid-template-columns:12px 58px 1fr;gap:9px;padding:9px 2px;border-bottom:1px solid #17314d;
  font-size:11px;color:#c4d4e5}.event-dot{width:9px;height:9px;border-radius:50%;background:var(--green);margin-top:2px}
.sys-row{display:flex;justify-content:space-between;padding:9px 0;border-bottom:1px solid #17314d;font-size:12px;color:#b9cce0;gap:10px}
.sys-row b{color:#fff;text-align:right}
.page-title{font-size:18px;margin:4px 0 14px;color:#54d9ff}
.graph-grid{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:14px}
.graph-box{height:270px;min-height:270px;position:relative;width:100%;max-width:100%;overflow:hidden}
.graph-box canvas{width:100%!important;height:100%!important;display:block}
.log-box{max-height:65vh;overflow:auto}
.setting-note{color:#a9bfd6;font-size:13px;line-height:1.7}
.footer{text-align:center;color:#66819e;font-size:10px;padding:14px}
@media(max-width:1150px){.metrics{grid-template-columns:repeat(3,1fr)}.bottom{grid-template-columns:1fr 1fr}.bottom .panel:last-child{grid-column:1/-1}}
@media(max-width:1000px){.graph-grid{grid-template-columns:1fr 1fr}}
@media(max-width:800px){.graph-grid{grid-template-columns:1fr}.app{display:block}.sidebar{width:100%;padding:8px}.brand{height:60px;margin:0 0 5px}.nav{display:flex;overflow-x:auto}.nav a{white-space:nowrap;padding:10px}.topbar{height:auto;align-items:flex-start}.top-title h1{font-size:17px}.top-right{flex-direction:column;gap:5px}.middle{grid-template-columns:1fr}.metrics{grid-template-columns:repeat(2,1fr)}.bottom,.graph-grid{grid-template-columns:1fr}.content{padding:10px}}
</style>
</head>
<body>
<div class="app">
<aside class="sidebar">
  <div class="brand">
    <div class="logo">ARM</div>
    <div class="brand-info">
      <strong>NEXUS-ARM</strong>
      <small>INDUSTRIAL IOT</small>
    </div>
  </div>
  <nav class="nav">
    <a class="active" onclick="switchPage('dashboard',this)"><span class="ico">D</span>Dashboard</a>
    <a onclick="switchPage('graphs',this)"><span class="ico">G</span>Sensor Graphs</a>
    <a onclick="switchPage('logs',this)"><span class="ico">E</span>Event Log</a>
    <a onclick="switchPage('settings',this)"><span class="ico">S</span>Settings</a>
    <a onclick="switchPage('about',this)"><span class="ico">i</span>About</a>
  </nav>
</aside>

<main class="main">
<header class="topbar">
  <div class="top-title">
    <h1>Industrial Monitoring System</h1>
    <p>STM32F103C8T6 + ESP32-CAM | Real-Time Monitoring &amp; Control</p>
  </div>
  <div class="top-right">
    <div class="online" id="onlineBadge"><span class="dot"></span>System Online</div>
    <div>◉ Wi-Fi</div>
    <div id="clock">--:--:--</div>
  </div>
</header>

<div class="content">

<section id="page-dashboard" class="page active">
  <div class="metrics">
    <div class="metric" style="--accent:#ff5267"><div class="metric-label">Temperature</div><div class="metric-row"><div class="metric-value"><span id="temp">--</span> °C</div><span class="pill" id="tempPill">--</span></div></div>
    <div class="metric" style="--accent:#16bfff"><div class="metric-label">Humidity</div><div class="metric-row"><div class="metric-value"><span id="hum">--</span> %</div><span class="pill" id="humPill">--</span></div></div>
    <div class="metric" style="--accent:#ffbf27"><div class="metric-label">GAS LEVEL (MQ-2)</div><div class="metric-row"><div class="metric-value"><span id="mq2">--</span> ADC</div><span class="pill" id="gasPill">--</span></div></div>
    <div class="metric" style="--accent:#24df61"><div class="metric-label">Flame Status</div><div class="metric-row"><div class="metric-value" style="font-size:17px" id="flameText">--</div><span class="pill" id="flamePill">--</span></div></div>
    <div class="metric" style="--accent:#17cfff"><div class="metric-label">SURFACE MOISTURE</div><div class="metric-row"><div class="metric-value" style="font-size:16px" id="moistureText">--</div><span class="pill" id="moisturePill">--</span></div></div>
  </div>

  <div class="middle">
    <div class="panel">
      <div class="panel-head"><span>ESP32-CAM LIVE STREAM</span><span class="live">LIVE</span></div>
      <div class="camera"><img id="camStream" alt="Camera stream loading..."></div>
    </div>
    <div class="side-stack">
      <div class="panel">
        <div class="panel-head">Relay 2 Control</div>
        <div class="control-buttons">
          <button class="btn blue" id="manualBtn" onclick="setMode('MANUAL')">Manual Mode</button>
          <button class="btn green" id="autoBtn" onclick="setMode('AUTO')">Auto Mode</button>
        </div>
        <div class="status-list">
          <div class="status-row"><span>Operating Mode</span><b id="modeText">AUTO</b></div>
          <div class="status-row"><span>Relay 2 Status</span><b class="state" id="r2Text">OFF</b></div>
        </div>
        <div class="control-buttons">
          <button class="btn green" onclick="setRelay(1)">TURN ON</button>
          <button class="btn red" onclick="setRelay(0)">TURN OFF</button>
        </div>
        <small style="color:#91a9c5">Relay 2 manual control requires MANUAL mode.</small>
      </div>
      <div class="panel">
        <div class="panel-head">Output Status</div>
        <div class="status-list">
          <div class="status-row"><span>Relay 1 – Temperature</span><b class="state" id="r1Status">OFF</b></div>
          <div class="status-row"><span>Relay 2 – Flame Control</span><b class="state" id="r2Status">OFF</b></div>
          <div class="status-row"><span>Buzzer Alarm</span><b class="state" id="buzzerStatus">OFF</b></div>
          <div class="status-row"><span>UART Communication</span><b class="state" id="uartStatus">WAITING</b></div>
        </div>
      </div>
    </div>
  </div>

  <div class="bottom">
    <div class="panel">
      <div class="panel-head">Live Temperature Trend</div>
      <div class="chart-wrap"><canvas id="tempChart"></canvas></div>
    </div>
    <div class="panel">
      <div class="panel-head">Recent Event Log</div>
      <div id="recentEvents" class="event-list">Waiting for sensor events...</div>
    </div>
    <div class="panel">
      <div class="panel-head">System Information</div>
      <div class="sys-row"><span>Uptime</span><b id="uptime">00:00:00</b></div>
      <div class="sys-row"><span>Wi-Fi</span><b id="wifiState">Connected</b></div>
      <div class="sys-row"><span>Network IP</span><b id="ipAddress">--</b></div>
      <div class="sys-row"><span>Memory</span><b>ESP32-CAM</b></div>
      <div class="sys-row"><span>Controller</span><b>STM32F103C8T6</b></div>
    </div>
  </div>
</section>

<section id="page-graphs" class="page">
  <h2 class="page-title">Sensor Graphs – Live Telemetry</h2>
  <div class="graph-grid">
    <div class="panel"><div class="panel-head">Temperature (°C)</div><div class="graph-box"><canvas id="tempChartBig"></canvas></div></div>
    <div class="panel"><div class="panel-head">Humidity (%)</div><div class="graph-box"><canvas id="humChartBig"></canvas></div></div>
    <div class="panel"><div class="panel-head">MQ-2 ADC Reading</div><div class="graph-box"><canvas id="gasChartBig"></canvas></div></div>
  </div>
</section>

<section id="page-logs" class="page">
  <h2 class="page-title">System Event Log</h2>
  <div class="panel"><div class="panel-head">Runtime Events</div><div id="allEvents" class="event-list log-box">Waiting for events...</div></div>
</section>

<section id="page-settings" class="page">
  <h2 class="page-title">System Settings</h2>
  <div class="panel">
    <div class="panel-head">Network & Communication</div>
    <div class="sys-row"><span>Wi-Fi mode</span><b id="wifiMode">Station</b></div>
    <div class="sys-row"><span>Wi-Fi SSID</span><b id="ssid">ABC</b></div>
    <div class="sys-row"><span>UART baud rate</span><b>115200, 8N1</b></div>
    <div class="sys-row"><span>Telemetry format</span><b>13-byte binary + XOR checksum</b></div>
    <p class="setting-note">The STM32F103C8T6 performs sensor acquisition and output control. The ESP32-CAM provides Wi-Fi connectivity, camera streaming and the web dashboard.</p>
  </div>
</section>

<section id="page-about" class="page">
  <h2 class="page-title">About Industrial Monitoring System</h2>
  <div class="panel">
    <div class="panel-head">System Architecture</div>
    <p class="setting-note">NEXUS-ARM Industrial Safety &amp; Monitoring System uses an STM32F103C8T6 as the primary controller and an ESP32-CAM as the wireless dashboard and camera interface.</p>
    <div class="sys-row"><span>Main controller</span><b>STM32F103C8T6</b></div>
    <div class="sys-row"><span>Wireless controller</span><b>ESP32-CAM AI Thinker</b></div>
    <div class="sys-row"><span>Camera</span><b>OV2640</b></div>
    <div class="sys-row"><span>Sensors</span><b>DHT11, MQ-2, Flame, Surface Moisture</b></div>
    <div class="sys-row"><span>Communication</span><b>UART 115200 baud</b></div>
  </div>
</section>

<div class="footer">NEXUS-ARM | Industrial Safety and Monitoring System</div>
</div>
</main>
</div>

<script>
const $ = id => document.getElementById(id);
const history = {labels:[],temp:[],hum:[],gas:[]};
let lastEventSignature = "";

function loadCameraStream(imgId) {
  const img = $(imgId);
  if (!img) return;
  const streamUrl = 'http://' + location.hostname + ':81/stream?ts=' + Date.now();
  img.src = streamUrl;
  
  img.onerror = function() {
    setTimeout(() => {
      img.src = 'http://' + location.hostname + ':81/stream?ts=' + Date.now();
    }, 2000);
  };
}

function switchPage(id, el) {
  const target = $('page-' + id);
  if (!target) {
    console.error('Unknown dashboard page:', id);
    return;
  }

  document.querySelectorAll('.page').forEach(p => p.classList.remove('active'));
  document.querySelectorAll('.nav a').forEach(a => a.classList.remove('active'));
  target.classList.add('active');
  if (el) el.classList.add('active');

  requestAnimationFrame(() => {
    updateCharts();
    window.dispatchEvent(new Event('resize'));
  });

  if (id === 'dashboard') {
    loadCameraStream('camStream');
  } else if (id === 'logs') {
    fetchEventLog();
  }
}

function setPill(id, text, type) {
  const e = $(id);
  e.textContent = text;
  e.className = 'pill' + (type ? ' ' + type : '');
}

function setState(id, on, onText='ON', offText='OFF') {
  const e = $(id);
  e.textContent = on ? onText : offText;
  e.className = on ? 'state alert' : 'state off';
}

function drawChart(canvasId, values, color, minY=null, maxY=null) {
  const canvas = $(canvasId);
  if (!canvas) return;
  const ctx = canvas.getContext('2d');
  const w = canvas.clientWidth;
  const h = canvas.clientHeight;
  if (!w || !h) return;
  
  const dpr = window.devicePixelRatio || 1;
  canvas.width = Math.round(w * dpr);
  canvas.height = Math.round(h * dpr);
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, w, h);

  const padL = 35, padR = 10, padT = 12, padB = 25;
  const plotW = w - padL - padR, plotH = h - padT - padB;
  let vals = values.slice(-30);
  if (vals.length < 2) vals = [0, 0];
  let lo = minY !== null ? minY : Math.min(...vals);
  let hi = maxY !== null ? maxY : Math.max(...vals);
  if (hi === lo) { hi += 1; lo -= 1; }
  const y = (v) => padT + plotH - (v - lo) / (hi - lo) * plotH;

  ctx.strokeStyle = '#1a3857'; ctx.lineWidth = 1;
  for (let i = 0; i <= 4; i++) {
    let yy = padT + i * plotH / 4;
    ctx.beginPath(); ctx.moveTo(padL, yy); ctx.lineTo(w - padR, yy); ctx.stroke();
  }
  ctx.fillStyle = '#91a9c5'; ctx.font = '10px Arial';
  ctx.fillText(hi.toFixed(0), 3, padT + 4);
  ctx.fillText(lo.toFixed(0), 3, padT + plotH);

  ctx.strokeStyle = color; ctx.lineWidth = 2; ctx.beginPath();
  vals.forEach((v, i) => {
    let x = padL + i * plotW / (vals.length - 1);
    if (i === 0) ctx.moveTo(x, y(v)); else ctx.lineTo(x, y(v));
  });
  ctx.stroke();

  ctx.lineTo(padL + (vals.length - 1) * plotW / (vals.length - 1), padT + plotH);
  ctx.lineTo(padL, padT + plotH); ctx.closePath();
  ctx.fillStyle = color + '22'; ctx.fill();

  let last = vals[vals.length - 1];
  ctx.fillStyle = color; ctx.beginPath();
  ctx.arc(w - padR, y(last), 3, 0, Math.PI * 2); ctx.fill();
}

function updateCharts() {
  drawChart('tempChart', history.temp, '#ff5267');
  drawChart('tempChartBig', history.temp, '#ff5267');
  drawChart('humChartBig', history.hum, '#16bfff', 0, 100);
  drawChart('gasChartBig', history.gas, '#ffbf27', 0, 4095);
}

function addLocalEvent(message, danger=false) {
  const time = new Date().toLocaleTimeString();
  const row = document.createElement('div');
  row.className = 'event-row';
  row.innerHTML = '<span class="event-dot" style="background:' +
    (danger ? '#ff4657' : '#27e45f') + '"></span><span></span><span></span>';
  row.children[1].textContent = time;
  row.children[2].textContent = message;
  ['recentEvents', 'allEvents'].forEach(id => {
    const box = $(id);
    if (box.firstChild && box.firstChild.textContent === 'Waiting for events...') box.innerHTML = '';
    box.prepend(row.cloneNode(true));
    while (box.children.length > 30) box.removeChild(box.lastChild);
  });
}

function updateDashboard(d) {
  $('temp').textContent = d.dhtValid ? Number(d.temperature).toFixed(1) : '--';
  $('hum').textContent = d.dhtValid ? Number(d.humidity).toFixed(1) : '--';
  $('mq2').textContent = d.mq2;

  setPill('tempPill', d.dhtValid ? 'READING' : 'SENSOR ERROR', d.dhtValid ? '' : 'bad');
  setPill('humPill', d.dhtValid ? 'READING' : 'SENSOR ERROR', d.dhtValid ? '' : 'bad');
  setPill('gasPill', d.gas ? 'DETECTED' : 'SAFE', d.gas ? 'bad' : '');
  $('flameText').textContent = d.flame ? 'DETECTED' : 'Not Detected';
  setPill('flamePill', d.flame ? 'FIRE ALERT' : 'SAFE', d.flame ? 'bad' : '');
  $('moistureText').textContent = d.moisture ? 'MOISTURE DETECTED' : 'SURFACE DRY';
  setPill('moisturePill', d.moisture ? 'DETECTED' : 'DRY', d.moisture ? 'warn' : '');

  $('modeText').textContent = d.mode;
  $('r2Text').textContent = d.relay2 ? 'ON' : 'OFF';
  $('r1Status').textContent = d.relay1 ? 'ON' : 'OFF';
  $('r2Status').textContent = d.relay2 ? 'ON' : 'OFF';
  $('buzzerStatus').textContent = d.buzzer ? 'ACTIVE' : 'OFF';
  $('uartStatus').textContent = d.uart ? 'CONNECTED' : 'DISCONNECTED';
  $('uartStatus').className = d.uart ? 'state' : 'state alert';

  $('manualBtn').style.outline = d.manual ? '2px solid #00cfff' : 'none';
  $('autoBtn').style.outline = !d.manual ? '2px solid #27e45f' : 'none';
  $('uptime').textContent = d.uptime;
  $('ipAddress').textContent = d.ip;
  $('wifiState').textContent = d.apMode ? 'Emergency AP' : 'Connected';
  $('wifiMode').textContent = d.apMode ? 'Access Point' : 'Station';
  $('onlineBadge').innerHTML = d.uart ?
    '<span class="dot"></span>System Online' :
    '<span class="dot" style="background:#ffbf27"></span>Waiting for STM32';

  const label = new Date().toLocaleTimeString();
  history.labels.push(label);
  history.temp.push(d.dhtValid ? Number(d.temperature) : 0);
  history.hum.push(d.dhtValid ? Number(d.humidity) : 0);
  history.gas.push(Number(d.mq2));
  Object.keys(history).forEach(k => { if (history[k].length > 30) history[k].shift(); });
  updateCharts();

  const signature = [d.gas, d.flame, d.moisture, d.relay1, d.relay2, d.manual].join(',');
  if (signature !== lastEventSignature) {
    if (d.flame) addLocalEvent('Flame detection active', true);
    if (d.gas) addLocalEvent('MQ-2 gas threshold exceeded', true);
    if (d.moisture) addLocalEvent('Surface moisture detected', false);
    lastEventSignature = signature;
  }
}

async function fetchTelemetry() {
  try {
    const response = await fetch('/data', {cache:'no-store'});
    if (!response.ok) throw new Error('HTTP ' + response.status);
    const data = await response.json();
    updateDashboard(data);
  } catch(e) {
    $('onlineBadge').innerHTML = '<span class="dot" style="background:#ff4657"></span>Dashboard Data Error';
  }
}

async function fetchEventLog() {
  try {
    const response = await fetch('/events', {cache:'no-store'});
    if (!response.ok) throw new Error('HTTP ' + response.status);
    const html = await response.text();
    $('allEvents').innerHTML = html;
  } catch (e) {
    $('allEvents').textContent = 'Unable to load event history';
    console.error('Event log request failed:', e);
  }
}

async function setMode(mode) {
  try {
    const r = await fetch('/mode?mode=' + mode);
    if (!r.ok) alert(await r.text());
    setTimeout(fetchTelemetry, 250);
  } catch(e) { alert('Unable to send mode command'); }
}

async function setRelay(state) {
  try {
    const r = await fetch('/relay2?state=' + state);
    if (!r.ok) alert(await r.text());
    setTimeout(fetchTelemetry, 250);
  } catch(e) { alert('Unable to send relay command'); }
}

function updateClock() {
  $('clock').textContent = new Date().toLocaleString();
}

window.addEventListener('DOMContentLoaded', () => {
  loadCameraStream('camStream');
  setInterval(fetchTelemetry, 1000);
  setInterval(updateClock, 1000);
});
</script>
</body>
</html>
)HTML";

// -------------------- SETUP & LOOP --------------------
void setup() {
  Serial.begin(115200);
  bootMillis = millis();

  STM32.begin(115200, SERIAL_8N1, STM32_RX, STM32_TX);

  if (!initializeCamera()) {
    Serial.println("Camera initialization failed!");
  } else {
    Serial.println("Camera initialized successfully.");
  }

  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  unsigned long startAttemptTime = millis();

  while (WiFi.status() != WL_CONNECTED && millis() - startAttemptTime < 10000) {
    delay(500);
    Serial.print(".");
  }

  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("\nFailed to connect to Wi-Fi. Starting Emergency AP mode...");
    WiFi.softAP(AP_SSID, AP_PASSWORD);
    isAPMode = true;
    Serial.print("AP IP address: ");
    Serial.println(WiFi.softAPIP());
  } else {
    isAPMode = false;
    Serial.println("\nWi-Fi connected.");
    Serial.print("IP address: ");
    Serial.println(WiFi.localIP());
  }

  startCameraServer();

  server.on("/", HTTP_GET, []() {
    server.send_P(200, "text/html", MAIN_page);
  });
  server.on("/data", HTTP_GET, handleData);
  server.on("/events", HTTP_GET, handleEvents);
  server.on("/mode", HTTP_GET, handleMode);
  server.on("/relay2", HTTP_GET, handleRelay2);

  server.begin();
  Serial.println("HTTP web server started on port 80");
}

void loop() {
  server.handleClient();
  readSTM32Binary();
}