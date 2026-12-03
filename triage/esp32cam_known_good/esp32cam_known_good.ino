/* ===========================================================================
 * REFERENCE BUILD - the sketch that streamed at 6-8 fps (commit 2f39aef).
 * ===========================================================================
 *
 * This is here for ONE purpose: to answer whether a broken stream is the
 * firmware's fault or the hardware's. It is not the sketch to develop on -
 * that is ../esp32cam_ap/.
 *
 * Flash this, then:
 *
 *     curl -s --max-time 30 http://192.168.4.1:81/stream -o /tmp/s.bin
 *     ls -l /tmp/s.bin
 *
 *   ~1 MB or more  -> the hardware is fine and something in the newer sketch
 *                     broke the stream. Bisect from here.
 *   ~2 kB          -> the newer sketch is not the cause. The board or its
 *                     environment changed, and no amount of code will fix it.
 *
 * It needs the same three companion files as the main sketch - app_httpd.cpp,
 * camera_index.h and board_config.h - copied in beside it.
 *
 * NOTE: this build has ap_channel = 6. If your laptop's own radio is on
 * channel 6 (check with: iw dev), edit it to 1 before judging the result, or
 * you are testing the RF problem instead of the one you meant to.
 * ========================================================================= */

/*
 * esp32cam_ap.ino - CameraWebServer in Access Point mode, tuned for streaming
 * to the triage pipeline.
 * ===========================================================================
 *
 * Does BOTH network modes from one switch - see USE_AP_MODE below. (The folder
 * name is historical; it is no longer AP-only.)
 *
 * This REPLACES CameraWebServer.ino inside the stock example folder. The other
 * files of that example (app_httpd.cpp, camera_index.h, camera_pins.h,
 * board_config.h) are still needed and are not changed - copy this file over
 * the example's .ino and leave the rest alone.
 *
 * Board:            AI Thinker ESP32-CAM
 * Partition Scheme: Huge APP (3MB No OTA/1MB SPIFFS)
 * PSRAM:            Enabled
 *
 * Flashing with no BOOT button: jumper IO0 to the adjacent GND, press RST,
 * upload, REMOVE the jumper, press RST again. Leaving the jumper on makes the
 * board boot into the bootloader forever ("waiting for download").
 *
 * The laptop joins the AP this creates, so the stream is always at
 * http://192.168.4.1:81/stream - which is this project's default --source.
 * Remember the laptop has no internet while joined here: fetch the model
 * weights first.
 */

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
//   1 = the camera makes its OWN network. Rock solid, one hop, nothing else
//       on the channel - but the laptop has no internet while joined to it.
//   0 = the camera JOINS your WiFi. Everything stays on one network and the
//       laptop keeps internet, at the cost of depending on the router.
#define USE_AP_MODE   0

// -- mode 1: the camera's own network ---------------------------------------
const char *ap_ssid     = "ESP32-CAM-ROBOT";
const char *ap_password = "12345678password";  // must be at least 8 characters
const int   ap_channel  = 1;                   // CHANGED from 6 for this reference
                                               // build: the laptop was on ch6.

// -- mode 0: your network ----------------------------------------------------
// The ESP32 is 2.4 GHz ONLY. If your router advertises 5 GHz under the same
// name, it still works, but a 5 GHz-only SSID will never connect.
const char *sta_ssid     = "YOUR-WIFI-NAME";
const char *sta_password = "YOUR-WIFI-PASSWORD";

// A DHCP address can change between boots, which means re-reading the Serial
// Monitor every time. Set this to 1 and the camera always answers on the same
// address. Pick one OUTSIDE your router's DHCP range but on its subnet.
#define USE_STATIC_IP 0
IPAddress staticIP(192, 168, 0, 50);
IPAddress gateway  (192, 168, 0, 1);    // your router
IPAddress subnet   (255, 255, 255, 0);
IPAddress dnsServer(192, 168, 0, 1);

// Also answers to http://esp32cam.local - works out of the box on Linux and
// macOS, and on Windows if Bonjour is installed. Use it and the IP stops
// mattering at all.
const char *mdns_name = "esp32cam";

// ======================================================
// SERVO + UART BRIDGE
// ======================================================
#define SERVO_PIN          13     // SD-card pin, free with no card; NOT IO12

/* ---------------------------------------------------------------------------
 * WHICH SERVO DO YOU HAVE? Set this and nothing else changes.
 *
 *   0 = POSITIONAL (a standard SG90, ~180 degrees). write(angle) commands a
 *       POSITION and the servo holds it.
 *   1 = CONTINUOUS ROTATION (sold as "SG90 360"). write() commands a SPEED and
 *       a direction; there is no position feedback and no angle to hold.
 *
 * Getting this wrong is not cosmetic. On a continuous servo the positional
 * sweep below would ramp the SPEED from slow to fast as the "angle" climbed,
 * and holding would freeze it at whatever speed it had reached - the camera
 * would spin forever and never once be still. Levels 4 and 5 need a stationary
 * camera, so that failure takes the triage with it.
 *
 * TO TELL THEM APART, thirty seconds: command 0, then 90, then 180.
 *   positional -> moves to three distinct places and STOPS at each
 *   continuous -> spins one way, stops near 90, spins the other way
 * ------------------------------------------------------------------------ */
#define SERVO_CONTINUOUS    1     // <<< 1 for a 360 servo, 0 for a normal SG90

#define SERVO_MIN_US      500
#define SERVO_MAX_US     2400

#if SERVO_CONTINUOUS
  /* A continuous servo is driven in microseconds, not degrees, because the
   * stop point has to be trimmed exactly. 1500 us is nominal neutral, but few
   * of them actually stop there - if the camera creeps while "held", nudge
   * this by a few microseconds until it sits dead still. A creeping camera
   * never confirms a level 5. */
  #define SERVO_STOP_US    1500
  #define SERVO_SWEEP_US    110   // offset from stop: bigger = faster sweep
  #define SWEEP_HALF_MS    6000   // travel this long, then reverse. With no
                                  // position feedback, time is the only way to
                                  // bound the sweep.
#else
  #define SWEEP_MIN_DEG      10
  #define SWEEP_MAX_DEG     170
  #define SWEEP_DEG_PER_TICK  1   // slow enough that the laptop gets many
  #define SWEEP_TICK_MS      60   // frames of a victim before the servo passes
#endif
#define SERVO_HOME_DEG     90

#define AVR_TX_PIN         14     // ESP32 -> ATmega pin 14 (PD0/RXD), direct
#define AVR_RX_PIN         15     // ATmega pin 15 (PD1/TXD) -> here, VIA DIVIDER
#define AVR_BAUD         9600     // matches the firmware in this repo
#define TRIAGE_PREFIX     'V'     // 'T' is already a tuning-console command

#define CONTROL_PORT       82     // the camera owns 80 and 81

HardwareSerial AvrLink(1);        // UART1 - UART0 stays free for flashing

/* Everything the AVR sends back is kept here so a browser can read it over
 * HTTP. Without this the WiFi link would only replace HALF of what the HC-05
 * did - commands out, but no telemetry back - and the tuning console would be
 * flying blind. A ring buffer, because a page that is not polling must never
 * be able to fill memory. */
#define AVR_RX_BUF 2048
static char     rxBuf[AVR_RX_BUF];
static size_t   rxHead = 0;       // next write position
static bool     rxWrapped = false;
static Servo    panServo;
static int      currentAngle = SERVO_HOME_DEG;
static int      sweepDir     = 1;
static bool     holding      = false;
static uint32_t lastTick     = 0;
static uint32_t sweepStarted = 0;   // continuous mode: when this leg began
static char     lastLevel    = '0';
static httpd_handle_t controlServer = NULL;

void startCameraServer();   // defined in app_httpd.cpp

/* Every servo command in this sketch goes through here, so the positional and
 * continuous cases differ in exactly one place. */
static void servoStop() {
#if SERVO_CONTINUOUS
  panServo.writeMicroseconds(SERVO_STOP_US);
#else
  panServo.write(currentAngle);      /* positional: holding IS its position */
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

/* httpd_query_key_value does not decode %XX or '+', so tuning commands sent
 * through /uart would arrive mangled. Decode in place. */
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

static esp_err_t sendText(httpd_req_t *req, const char *body) {
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, body, strlen(body));
}

static esp_err_t statusHandler(httpd_req_t *req) {
  char json[200];
  snprintf(json, sizeof(json),
           "{\"angle\":%d,\"angle_is_estimate\":%s,\"holding\":%s,\"steady\":%s,\"level\":\"%c\","
           "\"clients\":%u,\"rssi\":%d}",
           currentAngle, SERVO_CONTINUOUS ? "true" : "false",
           holding ? "true" : "false", holding ? "true" : "false",
           lastLevel, WiFi.softAPgetStationNum(), WiFi.RSSI());
  httpd_resp_set_type(req, "application/json");
  return sendText(req, json);
}

/* The laptop calls this the instant it sees a victim, so the sweep stops and
 * the camera holds still for as long as the stillness timer needs. Holding is
 * what makes levels 4 and 5 reachable at all - nothing can escalate while the
 * servo is moving. */
static esp_err_t scanHandler(httpd_req_t *req) {
  char query[64], value[16];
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
    } else if (httpd_query_key_value(query, "angle", value, sizeof(value)) == ESP_OK) {
#if SERVO_CONTINUOUS
      /* A continuous servo has no angle to go to. Say so rather than pretend:
       * silently stopping would look like the command worked. */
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

/* The HC-05's job, over WiFi. The AVR receives exactly the bytes it always
 * did - it cannot tell the last hop stopped being Bluetooth. */
static esp_err_t triageHandler(httpd_req_t *req) {
  char query[48], value[8];
  if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK &&
      httpd_query_key_value(query, "level", value, sizeof(value)) == ESP_OK &&
      value[0] >= '0' && value[0] <= '5' && value[1] == 0) {
    lastLevel = value[0];
    AvrLink.print(TRIAGE_PREFIX);
    AvrLink.print(lastLevel);
    AvrLink.print('\n');
    return sendText(req, "sent");
  }
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "level must be 0-5");
  return ESP_FAIL;
}

/* Arbitrary text to the AVR, and the telemetry coming back - together these
 * are what let the tuning console work over WiFi instead of the HC-05.
 *   /uart?text=B90   sends a command
 *   /uart?read=1     drains whatever the AVR has said since the last read
 */
static esp_err_t uartHandler(httpd_req_t *req) {
  char query[160], value[96];
  if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {

    if (httpd_query_key_value(query, "read", value, sizeof(value)) == ESP_OK) {
      static char out[AVR_RX_BUF + 1];
      size_t n = 0;
      if (rxWrapped) {                       /* oldest bytes first */
        for (size_t i = rxHead; i < AVR_RX_BUF; ++i) out[n++] = rxBuf[i];
      }
      for (size_t i = 0; i < rxHead; ++i) out[n++] = rxBuf[i];
      out[n] = 0;
      rxHead = 0; rxWrapped = false;         /* drained */
      httpd_resp_set_type(req, "text/plain");
      httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
      return httpd_resp_send(req, out, n);
    }

    if (httpd_query_key_value(query, "text", value, sizeof(value)) == ESP_OK) {
      urlDecode(value);
      AvrLink.print(value);
      AvrLink.print('\n');
      return sendText(req, "sent");
    }
  }
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "need ?text=");
  return ESP_FAIL;
}

static void startControlServer() {
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.server_port     = CONTROL_PORT;
  cfg.ctrl_port       = 32770;      // must differ from the camera servers'
  cfg.max_uri_handlers = 5;

  httpd_uri_t s1 = { "/status", HTTP_GET, statusHandler, NULL };
  httpd_uri_t s2 = { "/scan",   HTTP_GET, scanHandler,   NULL };
  httpd_uri_t s3 = { "/triage", HTTP_GET, triageHandler, NULL };
  httpd_uri_t s4 = { "/uart",   HTTP_GET, uartHandler,   NULL };

  if (httpd_start(&controlServer, &cfg) == ESP_OK) {
    httpd_register_uri_handler(controlServer, &s1);
    httpd_register_uri_handler(controlServer, &s2);
    httpd_register_uri_handler(controlServer, &s3);
    httpd_register_uri_handler(controlServer, &s4);
    Serial.printf("control server on port %d\n", CONTROL_PORT);
  } else {
    Serial.println("control server FAILED to start");
  }
}

void setup() {
  Serial.begin(115200);
  Serial.setDebugOutput(true);
  Serial.println();

  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer   = LEDC_TIMER_0;
  config.pin_d0       = Y2_GPIO_NUM;
  config.pin_d1       = Y3_GPIO_NUM;
  config.pin_d2       = Y4_GPIO_NUM;
  config.pin_d3       = Y5_GPIO_NUM;
  config.pin_d4       = Y6_GPIO_NUM;
  config.pin_d5       = Y7_GPIO_NUM;
  config.pin_d6       = Y8_GPIO_NUM;
  config.pin_d7       = Y9_GPIO_NUM;
  config.pin_xclk     = XCLK_GPIO_NUM;
  config.pin_pclk     = PCLK_GPIO_NUM;
  config.pin_vsync    = VSYNC_GPIO_NUM;
  config.pin_href     = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn     = PWDN_GPIO_NUM;
  config.pin_reset    = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;

  /* CHANGED from UXGA. The buffer is allocated once at this size, and the web
   * UI cannot then select anything larger. That is deliberate: picking P_HD or
   * UXGA from the UI is what produced the 500 Internal Server Error - the
   * allocation fails and the handler returns no frame. Capping here makes that
   * mistake impossible, and VGA is already more than the triage model needs. */
  config.frame_size   = FRAMESIZE_VGA;

  config.grab_mode    = CAMERA_GRAB_WHEN_EMPTY;
  config.fb_location  = CAMERA_FB_IN_PSRAM;
  config.jpeg_quality = 12;
  config.fb_count     = 1;

  if (psramFound()) {
    /* CHANGED from 10. Higher number = more compression = smaller frames, and
     * frame SIZE is what your WiFi link is struggling with. 12 is visually fine
     * for detection; push to 15-18 if the stream still stutters. */
    config.jpeg_quality = 12;
    config.fb_count     = 2;
    /* Two buffers plus GRAB_LATEST means the server always sends the newest
     * frame instead of working through a backlog - lower latency, which matters
     * more than throughput when a stillness timer is watching. */
    config.grab_mode    = CAMERA_GRAB_LATEST;
  } else {
    Serial.println("WARNING: no PSRAM found - falling back to a single DRAM buffer");
    config.frame_size  = FRAMESIZE_QVGA;
    config.fb_location = CAMERA_FB_IN_DRAM;
  }

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed with error 0x%x\n", err);
    Serial.println("0x106 = sensor answered but its ID was not recognised:");
    Serial.println("  reseat the ribbon cable, and check board_config.h");
    return;
  }

  sensor_t *s = esp_camera_sensor_get();

  /* Start small. QVGA keeps the frame rate up, and the triage model resizes to
   * 416 or 320 internally anyway, so the extra pixels buy nothing. */
  s->set_framesize(s, FRAMESIZE_QVGA);

  /* Many ESP32-CAM modules have the sensor mounted upside down. An inverted
   * feed is NOT cosmetic here: it turns a standing victim into a pose the
   * model has never seen, and the torso-angle test reads backwards. If the
   * picture is upside down in the browser, uncomment this. */
  // s->set_vflip(s, 1);

  s->set_brightness(s, 1);   // disaster scenes tend to be underlit

  // ======================================================
  // SERVO + UART TO THE ATmega
  // ======================================================
  /* The camera driver owns LEDC timer 0 for its XCLK. ESP32Servo also uses
   * LEDC, and handing it timer 0 reprograms that timer out from under the
   * camera - which looks like a camera that initialises fine and then returns
   * corrupt frames the moment the servo first moves. Give it 1-3 instead. */
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);
  panServo.setPeriodHertz(50);
  panServo.attach(SERVO_PIN, SERVO_MIN_US, SERVO_MAX_US);
  servoStop();                     /* start still, whichever servo this is */
  sweepStarted = millis();
  Serial.printf("servo: %s\n",
                SERVO_CONTINUOUS ? "continuous rotation (speed control)"
                                 : "positional (angle control)");

  AvrLink.begin(AVR_BAUD, SERIAL_8N1, AVR_RX_PIN, AVR_TX_PIN);
  Serial.printf("UART1 to the ATmega: TX=GPIO%d RX=GPIO%d at %d baud\n",
                AVR_TX_PIN, AVR_RX_PIN, AVR_BAUD);

  // ======================================================
  // NETWORK
  // ======================================================
  IPAddress IP;

#if USE_AP_MODE
  WiFi.mode(WIFI_AP);
  WiFi.softAP(ap_ssid, ap_password, ap_channel);
  IP = WiFi.softAPIP();
  Serial.printf("\nAP mode - join the network \"%s\"\n", ap_ssid);
#else
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);     // survive a brief router hiccup by itself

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

  /* Without this the radio parks itself between beacons and frames arrive in
   * bursts separated by multi-second stalls - the "fast frame, then 2-3 s of
   * nothing" pattern. Must be called AFTER the network is up. */
  WiFi.setSleep(false);

  if (MDNS.begin(mdns_name)) {
    MDNS.addService("http", "tcp", 80);
    MDNS.addService("http", "tcp", 81);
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

void loop() {
  /* Sweep continuously unless the laptop has told us to hold. There is no dwell
   * schedule here on purpose: the laptop is the thing that knows when it has
   * found somebody, and it says so - which spends the observation time on
   * victims instead of on empty wall. */
  uint32_t tick = millis();
#if SERVO_CONTINUOUS
  /* No position feedback, so the sweep is bounded by TIME: run one way for
   * SWEEP_HALF_MS, then the other. currentAngle is dead reckoning for the
   * status page only - it drifts, and nothing depends on it. */
  if (holding) {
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
  if (!holding && tick - lastTick >= SWEEP_TICK_MS) {
    lastTick = tick;
    currentAngle += sweepDir * SWEEP_DEG_PER_TICK;
    if (currentAngle >= SWEEP_MAX_DEG) { currentAngle = SWEEP_MAX_DEG; sweepDir = -1; }
    if (currentAngle <= SWEEP_MIN_DEG) { currentAngle = SWEEP_MIN_DEG; sweepDir =  1; }
    servoSweep(sweepDir);
  }
#endif

  /* Anything the AVR sends back goes to the USB console, so the link can be
   * watched live while it runs - UART0 is free precisely because the AVR is on
   * UART1. */
  while (AvrLink.available()) {
    char c = (char)AvrLink.read();
    Serial.write(c);                 /* still visible on the USB console */
    rxBuf[rxHead++] = c;             /* and readable over HTTP */
    if (rxHead >= AVR_RX_BUF) { rxHead = 0; rxWrapped = true; }
  }

  /* Report how many clients are attached. The camera's stream handler serves
   * ONE at a time, so a browser tab left open will fight the Python script for
   * frames and both will stutter. */
#if USE_AP_MODE
  static uint8_t last = 255;
  uint8_t now = WiFi.softAPgetStationNum();
  if (now != last) {
    Serial.printf("clients connected: %u%s\n", now,
                  now > 1 ? "  <- more than one: close the browser tab" : "");
    last = now;
  }
#else
  /* On someone else's network the link can drop without the camera noticing.
   * Report it, and let the auto-reconnect do the work. */
  static bool wasUp = true;
  bool up = (WiFi.status() == WL_CONNECTED);
  if (up != wasUp) {
    Serial.println(up ? "WiFi back up" : "WiFi lost - reconnecting");
    if (up) Serial.printf("  address: %s  signal %d dBm\n",
                          WiFi.localIP().toString().c_str(), WiFi.RSSI());
    wasUp = up;
  }
#endif
  delay(2);          /* was 2000 - the sweep now lives in this loop */
}
