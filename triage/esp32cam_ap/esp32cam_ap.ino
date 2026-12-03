// ============================================================================
// esp32cam_ap.ino — WiFi replacement for the HC-05.
//
// THIS BRANCH HOLDS THE WORKING SKETCH, exactly as flashed when the UART link
// to the ATmega first came good over WiFi. It is the reference to fall back
// to: no survey state machine, no camera power cycling, no victim pausing -
// just the simple back-and-forth sweep and the UART bridge that works.
//
// The survey rework lives on the wireless-link branch. If that misbehaves,
// flash this.
//
// Wiring (matches the sketch):
//   ESP32 GPIO14 (TX) ──────────────────────► ATmega PD0 (pin 14, RXD)  direct
//   ATmega PD1 (pin 15, TXD) ──[5k/10k div]─► ESP32 GPIO15 (RX)
//   ESP32 GPIO13 ───────────────────────────► servo signal
//   ESP32 GND ────────────────────────────── ATmega GND
//
// Endpoints on the control server (port 82):
//   /uart?text=B90            write a line to the AVR (newline appended)
//   /uart?read=1              drain what the AVR has said since last read
//   /scan?cmd=hold|resume|home  laptop-driven sweep control
//   /scan?enable=0|1          manual sweep override (outranks cmd=hold)
//   /camera?on=0|1            deinit / reinit the sensor
//   /triage?level=0..5        record the level, do NOT forward (V is a
//                             firmware setting, not a triage command)
//   /status                   JSON: angle, holding, level, camera, clients, rssi
//
// Camera stream itself: port 81, served by app_httpd.cpp (untouched).
// ============================================================================

#include "esp_camera.h"
#include "esp_http_server.h"
#include <WiFi.h>
#include <ESP32Servo.h>
#include <ESPmDNS.h>

// ======================================================
// CAMERA MODEL PIN DEFINITIONS (AI THINKER ESP32-CAM)
// ======================================================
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
#define LED_GPIO_NUM       4

// ======================================================
// NETWORK MODE
// ======================================================
//   1 = the camera makes its OWN network. The laptop joins it, so the
//       dashboard's esp32Host is always 192.168.4.1:82.
//   0 = the camera joins your WiFi. Laptop keeps internet, but the
//       ESP32's address is whatever the router hands out.
#define USE_AP_MODE   1

const char *ap_ssid     = "ESP32-CAM-ROBOT";
const char *ap_password = "12345678password";   // >= 8 chars
const int   ap_channel  = 1;

const char *sta_ssid     = "X AE A-12";
const char *sta_password = "Password Nai";

#define USE_STATIC_IP 0
IPAddress staticIP(192, 168, 0, 50);
IPAddress gateway  (192, 168, 0, 1);
IPAddress subnet   (255, 255, 255, 0);
IPAddress dnsServer(192, 168, 0, 1);

const char *mdns_name = "esp32cam";

// ======================================================
// SERVO + UART BRIDGE
// ======================================================
#define SERVO_PIN          13
#define SERVO_CONTINUOUS    1

#define SERVO_MIN_US      500
#define SERVO_MAX_US     2400

#if SERVO_CONTINUOUS
  #define SERVO_STOP_US    1500
  #define SERVO_SWEEP_US    110
  #define SWEEP_HALF_MS    6000
#else
  #define SWEEP_MIN_DEG      10
  #define SWEEP_MAX_DEG     170
  #define SWEEP_DEG_PER_TICK  1
  #define SWEEP_TICK_MS      60
#endif
#define SERVO_HOME_DEG     90

#define AVR_TX_PIN         14     // ESP32 -> ATmega PD0, direct
#define AVR_RX_PIN         15     // ATmega PD1 -> ESP32, via divider
#define AVR_BAUD         9600
#define TRIAGE_PREFIX     'V'     // kept for the record; see triageHandler
#define CONTROL_PORT       82

HardwareSerial AvrLink(1);        // UART1 - UART0 stays free for flashing

#define AVR_RX_BUF 2048
static char     rxBuf[AVR_RX_BUF];
static size_t   rxHead = 0;
static bool     rxWrapped = false;
static Servo    panServo;
static int      currentAngle = SERVO_HOME_DEG;
static int      sweepDir     = 1;
static bool     holding      = false;
static bool     sweepEnabled = true;      // manual override for the laptop
static uint32_t lastTick     = 0;
static uint32_t sweepStarted = 0;
static char     lastLevel    = '0';
static httpd_handle_t controlServer = NULL;

// Camera state, so /camera?on= can be honoured without a reboot.
static camera_config_t camConfig;
static bool            camInitialised = false;

void startCameraServer();   // defined in app_httpd.cpp

// ---------------------------------------------------------------------------
// Servo helpers
// ---------------------------------------------------------------------------
static void servoStop() {
#if SERVO_CONTINUOUS
  panServo.writeMicroseconds(SERVO_STOP_US);
#else
  panServo.write(currentAngle);
#endif
}

static void servoSweep(int dir) {
#if SERVO_CONTINUOUS
  panServo.writeMicroseconds(SERVO_STOP_US + dir * SERVO_SWEEP_US);
#else
  panServo.write(currentAngle);
#endif
  (void)dir;
}

// ---------------------------------------------------------------------------
// URL decode (httpd_query_key_value does not)
// ---------------------------------------------------------------------------
static void urlDecode(char *t) {
  char *w = t;
  for (char *r = t; *r; ++r) {
    if (*r == '+') {
      *w++ = ' ';
    } else if (*r == '%' && isxdigit((unsigned char)r[1]) && isxdigit((unsigned char)r[2])) {
      char hex[3] = { r[1], r[2], 0 };
      *w++ = (char)strtol(hex, NULL, 16);
      r += 2;
    } else {
      *w++ = *r;
    }
  }
  *w = 0;
}

// ---------------------------------------------------------------------------
// CORS + small text helper. The dashboard is served from the laptop, so every
// response needs Access-Control-Allow-Origin or the browser drops the body.
// ---------------------------------------------------------------------------
static void setCors(httpd_req_t *req) {
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Methods", "GET, OPTIONS");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Headers", "Content-Type");
}

static esp_err_t sendText(httpd_req_t *req, const char *body) {
  setCors(req);
  return httpd_resp_send(req, body, strlen(body));
}

// Preflight. Today every call from the dashboard is a plain GET with no custom
// headers, so the browser does not actually preflight - but leaving this out
// means the first time anyone adds a POST, the 404 looks like a CORS bug.
static esp_err_t optionsHandler(httpd_req_t *req) {
  setCors(req);
  return httpd_resp_send(req, NULL, 0);
}

// ---------------------------------------------------------------------------
// /status
// ---------------------------------------------------------------------------
static esp_err_t statusHandler(httpd_req_t *req) {
  char json[256];
  snprintf(json, sizeof(json),
           "{\"angle\":%d,\"angle_is_estimate\":%s,\"holding\":%s,"
           "\"sweep_enabled\":%s,\"camera\":%s,\"level\":\"%c\","
           "\"clients\":%u,\"rssi\":%d}",
           currentAngle, SERVO_CONTINUOUS ? "true" : "false",
           holding ? "true" : "false",
           sweepEnabled ? "true" : "false",
           camInitialised ? "true" : "false",
           lastLevel, WiFi.softAPgetStationNum(), WiFi.RSSI());
  httpd_resp_set_type(req, "application/json");
  return sendText(req, json);
}

// ---------------------------------------------------------------------------
// /scan - sweep control.
//   ?cmd=hold|resume|home   the laptop drives this
//   ?enable=0|1             manual override, outranks cmd=hold
// ---------------------------------------------------------------------------
static esp_err_t scanHandler(httpd_req_t *req) {
  char query[80], value[16];
  const char *reply = "ok";
  if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
    if (httpd_query_key_value(query, "cmd", value, sizeof(value)) == ESP_OK) {
      if (!strcmp(value, "hold")) {
        holding = true;  servoStop();  reply = "holding";
      } else if (!strcmp(value, "resume")) {
        holding = false; sweepStarted = millis(); reply = "sweeping";
      } else if (!strcmp(value, "home")) {
        holding = true;
#if !SERVO_CONTINUOUS
        currentAngle = SERVO_HOME_DEG;
#endif
        servoStop();
        reply = "home";
      }
    } else if (httpd_query_key_value(query, "enable", value, sizeof(value)) == ESP_OK) {
      sweepEnabled = (value[0] == '1');
      if (!sweepEnabled) { holding = true; servoStop(); reply = "sweep disabled"; }
      else               { holding = false; sweepStarted = millis(); reply = "sweep enabled"; }
    } else if (httpd_query_key_value(query, "angle", value, sizeof(value)) == ESP_OK) {
#if SERVO_CONTINUOUS
      holding = true; servoStop();
      reply = "stopped (continuous servo has no angle to seek)";
#else
      holding = true;
      currentAngle = constrain(atoi(value), SWEEP_MIN_DEG, SWEEP_MAX_DEG);
      servoStop();
      reply = "moved";
#endif
    }
  }
  return sendText(req, reply);
}

// ---------------------------------------------------------------------------
// /triage - record the level, do NOT forward it.
//
// 'V' is the AVR's stall-quiet setting, so a level of 3 arriving as "V3"
// would silently retune the robot mid-run. Bare digits are single-key
// controls there too. So: record, report, drop. Nothing goes out on the UART,
// and nothing here touches the servo.
// ---------------------------------------------------------------------------
static esp_err_t triageHandler(httpd_req_t *req) {
  char query[48], value[8];
  if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK &&
      httpd_query_key_value(query, "level", value, sizeof(value)) == ESP_OK &&
      value[0] >= '0' && value[0] <= '5' && value[1] == 0) {
    lastLevel = value[0];
    return sendText(req, "recorded (not forwarded - V is a firmware setting)");
  }
  setCors(req);
  httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "level must be 0-5");
  return ESP_FAIL;
}

// ---------------------------------------------------------------------------
// /uart - the bridge itself.
//
//   ?text=B90    write "B90\n" to the AVR. Trailing newlines are stripped
//                first so a client that already appends one does not send two.
//   ?read=1      hand back whatever the AVR has said since the last read.
//
// The ring buffer is the whole reason this works: HTTP only exists while a
// request is being served, and the AVR talks continuously. A page that is not
// polling must never be able to grow memory.
// ---------------------------------------------------------------------------
static esp_err_t uartHandler(httpd_req_t *req) {
  // Query buffers a bit larger than the original: the dashboard can send a
  // whole chain like "B95P200R85" and we do not want to silently truncate.
  char query[256];
  char value[192];

  if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK) {
    setCors(req);
    httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "need ?text= or ?read=1");
    return ESP_FAIL;
  }

  // --- read ---
  if (httpd_query_key_value(query, "read", value, sizeof(value)) == ESP_OK) {
    static char out[AVR_RX_BUF + 1];
    size_t n = 0;
    if (rxWrapped) {
      for (size_t i = rxHead; i < AVR_RX_BUF; ++i) out[n++] = rxBuf[i];
    }
    for (size_t i = 0; i < rxHead; ++i) out[n++] = rxBuf[i];
    out[n] = 0;
    rxHead = 0; rxWrapped = false;          // drained
    setCors(req);
    httpd_resp_set_type(req, "text/plain");
    return httpd_resp_send(req, out, n);
  }

  // --- write ---
  if (httpd_query_key_value(query, "text", value, sizeof(value)) == ESP_OK) {
    urlDecode(value);

    // Strip trailing CR/LF/space so the AVR gets exactly one newline. Clients
    // vary: some send "B90", some "B90\n", some "B90\r\n".
    size_t len = strlen(value);
    while (len > 0 && (value[len - 1] == '\n' || value[len - 1] == '\r' ||
                       value[len - 1] == ' '  || value[len - 1] == '\t')) {
      value[--len] = 0;
    }
    if (len > 0) {
      AvrLink.print(value);
      AvrLink.print('\n');
    }
    return sendText(req, "sent");
  }

  setCors(req);
  httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "need ?text= or ?read=1");
  return ESP_FAIL;
}

// ---------------------------------------------------------------------------
// /camera - really deinit / reinit the sensor.
//
// The dashboard's Camera toggle calls this before it stops the Python feed, so
// the order is: page stops the feed, then this deinits. Doing it the other way
// pulls the frame buffer out from under app_httpd.cpp's stream handler.
//
// The config block is stashed at setup() time so reinit does not have to
// re-derive every pin.
// ---------------------------------------------------------------------------
static esp_err_t cameraHandler(httpd_req_t *req) {
  char query[32], value[8];

  if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK ||
      httpd_query_key_value(query, "on", value, sizeof(value)) != ESP_OK) {
    return sendText(req, camInitialised ? "on" : "off");
  }

  bool want = (value[0] == '1');

  if (want && !camInitialised) {
    if (esp_camera_init(&camConfig) == ESP_OK) {
      sensor_t *s = esp_camera_sensor_get();
      if (s) {
        s->set_framesize(s, FRAMESIZE_VGA);
        s->set_brightness(s, 1);
        // s->set_vflip(s, 1);   // uncomment if the module is upside-down
      }
      camInitialised = true;
      return sendText(req, "camera on");
    }
    return sendText(req, "camera init failed");
  }

  if (!want && camInitialised) {
    esp_camera_deinit();
    camInitialised = false;
    return sendText(req, "camera off");
  }

  return sendText(req, camInitialised ? "already on" : "already off");
}

// ---------------------------------------------------------------------------
// /  - a tiny index so hitting the control port in a browser is not a 404.
// ---------------------------------------------------------------------------
static esp_err_t rootHandler(httpd_req_t *req) {
  static const char page[] =
    "LFR-316 control server\n"
    "\n"
    "  /uart?text=B90      send a line to the AVR\n"
    "  /uart?read=1        drain the AVR reply buffer\n"
    "  /scan?cmd=hold      stop the sweep (laptop-driven)\n"
    "  /scan?cmd=resume    resume the sweep\n"
    "  /scan?enable=0|1    manual sweep override\n"
    "  /camera?on=0|1      deinit / reinit the sensor\n"
    "  /triage?level=0..5  record the triage level (not forwarded)\n"
    "  /status             JSON state\n"
    "\n"
    "The video stream is on port 81: /stream\n";
  httpd_resp_set_type(req, "text/plain");
  return sendText(req, page);
}

// ---------------------------------------------------------------------------
// Server registration
// ---------------------------------------------------------------------------
static void startControlServer() {
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.server_port      = CONTROL_PORT;
  cfg.ctrl_port        = 32770;    // must differ from the camera servers'
  cfg.max_uri_handlers = 8;

  httpd_uri_t uRoot   = { "/",         HTTP_GET,     rootHandler,    NULL };
  httpd_uri_t uStatus = { "/status",   HTTP_GET,     statusHandler,  NULL };
  httpd_uri_t uScan   = { "/scan",     HTTP_GET,     scanHandler,    NULL };
  httpd_uri_t uTriage = { "/triage",   HTTP_GET,     triageHandler,  NULL };
  httpd_uri_t uUart   = { "/uart",     HTTP_GET,     uartHandler,    NULL };
  httpd_uri_t uCamera = { "/camera",   HTTP_GET,     cameraHandler,  NULL };
  httpd_uri_t uPre    = { "/uart",     HTTP_OPTIONS, optionsHandler, NULL };

  if (httpd_start(&controlServer, &cfg) == ESP_OK) {
    httpd_register_uri_handler(controlServer, &uRoot);
    httpd_register_uri_handler(controlServer, &uStatus);
    httpd_register_uri_handler(controlServer, &uScan);
    httpd_register_uri_handler(controlServer, &uTriage);
    httpd_register_uri_handler(controlServer, &uUart);
    httpd_register_uri_handler(controlServer, &uCamera);
    httpd_register_uri_handler(controlServer, &uPre);
    Serial.printf("control server on port %d\n", CONTROL_PORT);
  } else {
    Serial.println("control server FAILED to start");
  }
}

// ---------------------------------------------------------------------------
// setup
// ---------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  Serial.setDebugOutput(true);
  Serial.println();

  // ---- camera config, kept for /camera?on=1 --------------------------------
  camConfig.ledc_channel = LEDC_CHANNEL_0;
  camConfig.ledc_timer   = LEDC_TIMER_0;
  camConfig.pin_d0       = Y2_GPIO_NUM;
  camConfig.pin_d1       = Y3_GPIO_NUM;
  camConfig.pin_d2       = Y4_GPIO_NUM;
  camConfig.pin_d3       = Y5_GPIO_NUM;
  camConfig.pin_d4       = Y6_GPIO_NUM;
  camConfig.pin_d5       = Y7_GPIO_NUM;
  camConfig.pin_d6       = Y8_GPIO_NUM;
  camConfig.pin_d7       = Y9_GPIO_NUM;
  camConfig.pin_xclk     = XCLK_GPIO_NUM;
  camConfig.pin_pclk     = PCLK_GPIO_NUM;
  camConfig.pin_vsync    = VSYNC_GPIO_NUM;
  camConfig.pin_href     = HREF_GPIO_NUM;
  camConfig.pin_sccb_sda = SIOD_GPIO_NUM;
  camConfig.pin_sccb_scl = SIOC_GPIO_NUM;
  camConfig.pin_pwdn     = PWDN_GPIO_NUM;
  camConfig.pin_reset    = RESET_GPIO_NUM;
  camConfig.xclk_freq_hz = 20000000;
  camConfig.pixel_format = PIXFORMAT_JPEG;
  camConfig.frame_size   = FRAMESIZE_VGA;
  camConfig.grab_mode    = CAMERA_GRAB_WHEN_EMPTY;
  camConfig.fb_location  = CAMERA_FB_IN_PSRAM;
  camConfig.jpeg_quality = 12;
  camConfig.fb_count     = 1;

  if (psramFound()) {
    camConfig.jpeg_quality = 12;
    camConfig.fb_count     = 2;
    camConfig.grab_mode    = CAMERA_GRAB_LATEST;
  } else {
    Serial.println("WARNING: no PSRAM - falling back to a single DRAM buffer");
    camConfig.frame_size   = FRAMESIZE_QVGA;
    camConfig.fb_location  = CAMERA_FB_IN_DRAM;
  }

  esp_err_t err = esp_camera_init(&camConfig);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed with error 0x%x\n", err);
    Serial.println("0x106 = sensor answered but its ID was not recognised:");
    Serial.println("  reseat the ribbon cable, and check board_config.h");
    // Do NOT return - the UART bridge is still useful even without a camera.
  } else {
    camInitialised = true;
    sensor_t *s = esp_camera_sensor_get();
    if (s) {
      s->set_framesize(s, FRAMESIZE_QVGA);
      // s->set_vflip(s, 1);   // uncomment if the picture is upside-down
      s->set_brightness(s, 1);
    }
  }

  // ---- servo ---------------------------------------------------------------
  // The camera driver owns LEDC timer 0 for XCLK. ESP32Servo also uses LEDC;
  // handing it timer 0 reprograms the XCLK timer out from under the camera and
  // you get corrupt frames the moment the servo first moves. Timers 1-3.
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);
  panServo.setPeriodHertz(50);
  panServo.attach(SERVO_PIN, SERVO_MIN_US, SERVO_MAX_US);
  servoStop();
  sweepStarted = millis();
  Serial.printf("servo: %s\n",
                SERVO_CONTINUOUS ? "continuous rotation (speed control)"
                                 : "positional (angle control)");

  // ---- UART to the ATmega --------------------------------------------------
  // RX = GPIO15 (ATmega TX, via divider), TX = GPIO14 (ATmega RX, direct).
  AvrLink.begin(AVR_BAUD, SERIAL_8N1, AVR_RX_PIN, AVR_TX_PIN);
  Serial.printf("UART1 to the ATmega: TX=GPIO%d RX=GPIO%d at %d baud\n",
                AVR_TX_PIN, AVR_RX_PIN, AVR_BAUD);

  // ---- network -------------------------------------------------------------
  IPAddress IP;

#if USE_AP_MODE
  WiFi.mode(WIFI_AP);
  WiFi.softAP(ap_ssid, ap_password, ap_channel);
  IP = WiFi.softAPIP();
  Serial.printf("\nAP mode - join the network \"%s\"\n", ap_ssid);
#else
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);

  #if USE_STATIC_IP
  if (!WiFi.config(staticIP, gateway, subnet, dnsServer)) {
    Serial.println("static IP config rejected - falling back to DHCP");
  }
  #endif

  Serial.printf("\njoining \"%s\"", sta_ssid);
  WiFi.begin(sta_ssid, sta_password);

  uint32_t started = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - started < 20000) {
    delay(400);
    Serial.print(".");
  }
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("\n\nCould not join that network. Check, in this order:");
    Serial.println("  - the name and password, exactly, including capitals");
    Serial.println("  - that the SSID has a 2.4 GHz band (the ESP32 has no 5 GHz)");
    Serial.println("  - that you are close enough to the router");
    Serial.println("Restarting in 5 s...");
    delay(5000);
    ESP.restart();
  }
  IP = WiFi.localIP();
  Serial.printf("\njoined, signal %d dBm\n", WiFi.RSSI());
#endif

  // Without this the radio parks between beacons and frames arrive in bursts
  // separated by multi-second stalls. Must be after the network is up.
  WiFi.setSleep(false);

  if (MDNS.begin(mdns_name)) {
    MDNS.addService("http", "tcp", 80);
    MDNS.addService("http", "tcp", 81);
    MDNS.addService("http", "tcp", CONTROL_PORT);
  }

  Serial.println("\n----------------------------------");
  Serial.println("       ESP32-CAM is up            ");
  Serial.println("----------------------------------");
  Serial.print("Control page      : http://");
  Serial.println(IP);
  Serial.print("Stream (--source) : http://");
  Serial.print(IP);
  Serial.println(":81/stream");
  Serial.printf("By name           : http://%s.local:81/stream\n", mdns_name);
  Serial.print("Control (--esp32-host): ");
  Serial.print(IP);
  Serial.printf("  port %d\n", CONTROL_PORT);
  Serial.println("----------------------------------\n");

  startCameraServer();
  startControlServer();
}

// ---------------------------------------------------------------------------
// loop - sweep, and relay the AVR's UART to the ring buffer + USB console.
// ---------------------------------------------------------------------------
void loop() {
  uint32_t tick = millis();

  // Sweep unless the laptop (or the manual override) has said to hold.
#if SERVO_CONTINUOUS
  if (holding || !sweepEnabled) {
    servoStop();
  } else {
    if (tick - sweepStarted >= SWEEP_HALF_MS) {
      sweepStarted = tick;
      sweepDir = -sweepDir;
    }
    servoSweep(sweepDir);
    if (tick - lastTick >= 50) {
      lastTick = tick;
      currentAngle = constrain(currentAngle + sweepDir, 0, 180);
    }
  }
#else
  if (!holding && sweepEnabled && tick - lastTick >= SWEEP_TICK_MS) {
    lastTick = tick;
    currentAngle += sweepDir * SWEEP_DEG_PER_TICK;
    if (currentAngle >= SWEEP_MAX_DEG) { currentAngle = SWEEP_MAX_DEG; sweepDir = -1; }
    if (currentAngle <= SWEEP_MIN_DEG) { currentAngle = SWEEP_MIN_DEG; sweepDir =  1; }
    servoSweep(sweepDir);
  }
#endif

  // AVR bytes -> USB console AND ring buffer. UART0 stays free for flashing.
  while (AvrLink.available()) {
    char c = (char)AvrLink.read();
    Serial.write(c);
    rxBuf[rxHead++] = c;
    if (rxHead >= AVR_RX_BUF) { rxHead = 0; rxWrapped = true; }
  }

#if USE_AP_MODE
  static uint8_t last = 255;
  uint8_t now = WiFi.softAPgetStationNum();
  if (now != last) {
    Serial.printf("clients connected: %u%s\n", now,
                  now > 1 ? "  <- more than one: close the browser tab" : "");
    last = now;
  }
#else
  static bool wasUp = true;
  bool up = (WiFi.status() == WL_CONNECTED);
  if (up != wasUp) {
    Serial.println(up ? "WiFi back up" : "WiFi lost - reconnecting");
    if (up) Serial.printf("  address: %s  signal %d dBm\n",
                          WiFi.localIP().toString().c_str(), WiFi.RSSI());
    wasUp = up;
  }
#endif

  delay(2);
}
