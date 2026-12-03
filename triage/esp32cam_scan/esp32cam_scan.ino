/*
 * ⚠ DO NOT PASTE THIS FILE INTO THE CameraWebServer EXAMPLE.
 *
 * This sketch is SELF-CONTAINED: it brings its own stream/capture/status
 * handlers and its own startServers(). The CameraWebServer example folder also
 * compiles app_httpd.cpp, which brings ITS own handlers - you end up with two
 * HTTP servers fighting over ports 80 and 81, on top of duplicate symbols.
 *
 * For the CameraWebServer example, use ../esp32cam_ap/esp32cam_ap.ino instead.
 * That one calls the example's own startCameraServer() and adds a control
 * server on port 82 beside it, which is what the triage pipeline talks to.
 *
 * Use THIS file only as a standalone sketch in its own folder.
 */

/*
 * esp32cam_scan.ino - ESP32-CAM: MJPEG stream + servo step-and-dwell scan.
 * =========================================================================
 *
 * The camera sits on a servo and sweeps the scene looking for victims, while
 * streaming MJPEG over WiFi to the laptop running triage_inference_server.py.
 *
 * THE SCAN IS STEP-AND-DWELL, NOT A CONTINUOUS SWEEP. THIS IS THE WHOLE POINT.
 * ---------------------------------------------------------------------------
 * Severity levels 1-4 are postures and can be read from a single frame. Level 5
 * - "no movement at all over an extended observation window" - is a property of
 * TIME. The laptop confirms it by watching one victim hold still for
 * --critical-seconds (5 s by default).
 *
 * A camera that pans continuously can never satisfy that. Every victim's
 * bounding box slides across the frame while the servo turns, so the laptop's
 * stillness timers freeze, and no level 5 is ever confirmed. That is not a bug
 * in either program: you genuinely cannot judge "this person has not moved in
 * five seconds" during a half-second glance.
 *
 * So the servo moves in discrete steps and STOPS at each one for DWELL_MS,
 * which must be longer than the laptop's --critical-seconds. The camera is
 * mechanically still for the whole observation window, exactly as the temporal
 * logic needs.
 *
 *     DWELL_MS (here) > --critical-seconds * 1000 (laptop)
 *     6500 ms         > 5000 ms                             <- keep this true
 *
 * If you change one, change the other.
 *
 *
 * ABOUT "360 DEGREES"
 * -------------------
 * A standard hobby servo (SG90, MG90S, MG996R) is a POSITIONAL servo with a
 * ~180 degree range. It physically cannot do 360. With a ~60 degree camera
 * field of view, a 180 degree sweep still observes roughly 240 degrees of
 * scene, which covers most of a room. For true 360 you have three options:
 *
 *   1. Let the chassis do the other half. Sweep 180, have the ATmega32A turn
 *      the robot 180, sweep again. Costs nothing, uses hardware you have.
 *   2. A continuous-rotation servo. It has no position feedback - you command
 *      speed, not angle - so step-and-dwell becomes timed guesswork that drifts
 *      over a run. Set SERVO_CONTINUOUS to 1 if you go this way, but expect the
 *      angles reported over HTTP to be estimates.
 *   3. A stepper with a driver, which is what you actually want for repeatable
 *      360 positioning, at the cost of another driver board and more current.
 *
 * Option 1 is recommended: it is the least new hardware and the most reliable.
 *
 *
 * WIRING - READ THE POWER PARAGRAPH, IT IS THE ONE THAT BITES
 * -----------------------------------------------------------
 *   Servo signal (orange/white) -> GPIO 13
 *   Servo V+     (red)          -> SEPARATE 5 V SUPPLY, *not* the ESP32-CAM
 *   Servo GND    (brown/black)  -> supply GND *and* ESP32-CAM GND (common ground)
 *
 * An SG90 draws ~700 mA stalled; an MG996R over 2 A. The ESP32-CAM's regulator
 * cannot supply that, and the voltage dip when the servo starts moving browns
 * out the ESP32 - which shows up as random reboots, "Brownout detector was
 * triggered", or a camera that fails to initialise after the first move. Give
 * the servo its own 5 V rail, tie the grounds together, and put a 470-1000 uF
 * electrolytic across the servo's supply right at the servo.
 *
 * You will find advice online to disable the brownout detector
 * (WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0)). Do not. It does not fix the
 * power problem, it just stops the chip telling you about it, and you get
 * silent camera corruption instead of an honest reboot.
 *
 * WHY GPIO 13: the camera occupies most of the ESP32's pins. GPIO 12-15 are the
 * SD-card pins and are free whenever you are not using the SD slot, which we
 * are not. Of those, 13 and 14 are the safe ones:
 *   GPIO 12 is a strapping pin (MTDI) and must be LOW at boot - a servo lead
 *           with a pull-up on it will stop the board booting at all.
 *   GPIO 15 is a strapping pin too (MTDO), and 0 and 2 control flash mode.
 * GPIO 14 is the drop-in alternative if 13 is awkward on your board.
 *
 * Servo signal is 3.3 V logic from the ESP32. Most servos accept that happily
 * on a 5 V supply; if yours twitches or ignores it, put the signal through the
 * level shifter you already have for the ATmega link.
 *
 *
 * HTTP API
 * --------
 *   port 81  GET /stream          MJPEG - point the laptop here
 *   port 80  GET /capture         one JPEG
 *   port 80  GET /status          JSON: angle, state, whether the camera is steady
 *   port 80  GET /scan?cmd=pause  freeze the sweep where it is
 *   port 80  GET /scan?cmd=resume resume sweeping
 *   port 80  GET /scan?cmd=home   go to the middle and hold
 *   port 80  GET /scan?angle=90   go to one angle and hold (manual aiming)
 *
 * /status is worth knowing about: it reports `steady` - true only while the
 * servo is stopped and settled. The laptop currently infers camera motion from
 * the image itself (phase correlation), which works, but this endpoint is
 * ground truth and is there if you want to use it later.
 *
 *
 * BUILD
 * -----
 *   Board:            "AI Thinker ESP32-CAM"
 *   Partition scheme: "Huge APP (3MB No OTA/1MB SPIFFS)"
 *   PSRAM:            Enabled
 *   Libraries:        ESP32Servo (Library Manager)
 *
 * Flashing needs GPIO 0 pulled to GND, then released and the board reset.
 */

#include "esp_camera.h"
#include "esp_http_server.h"
#include "esp_timer.h"
#include <WiFi.h>
#include <ESP32Servo.h>

// ===========================================================================
// CONFIGURATION
// ===========================================================================

// ---- WiFi -----------------------------------------------------------------
// AP mode by default: the robot makes its own network, so the demo does not
// depend on the venue's WiFi, a captive portal, or the router being in range of
// a robot that has driven into a maze. Connect the laptop to this SSID and
// point it at http://192.168.4.1:81/stream - which is already the default in
// triage_inference_server.py.
#define USE_AP_MODE      1
#define AP_SSID          "RescueBot-CAM"
#define AP_PASSWORD      "rescue1234"      // >= 8 characters, or the AP won't start

// Set USE_AP_MODE to 0 and fill these in to join an existing network instead.
// The IP is printed to the serial monitor at boot; pass it to --source.
#define STA_SSID         "your-network"
#define STA_PASSWORD     "your-password"

// ---- Servo ----------------------------------------------------------------
#define SERVO_PIN            13
#define SERVO_CONTINUOUS     0      // 1 for a 360 continuous-rotation servo
#define SERVO_MIN_PULSE_US   500    // calibrate: some servos want 544-2400
#define SERVO_MAX_PULSE_US   2400

#define SCAN_MIN_DEG         10     // stay off the mechanical end stops: driving
#define SCAN_MAX_DEG         170    // a servo into its limit makes it buzz and
                                    // draw stall current all dwell long
#define SCAN_STEP_DEG        30     // < camera FOV (~60) so views overlap and no
                                    // victim can hide in a seam between steps
#define SCAN_HOME_DEG        90

// ---- Timing ---------------------------------------------------------------
// DWELL_MS must exceed the laptop's --critical-seconds. See the header.
#define DWELL_MS             6500   // observation window at each step
#define SETTLE_MS            500    // let the gearbox stop oscillating first
#define SLEW_DEG_PER_TICK    2      // move gently: a snapped 30 degree step
#define SLEW_TICK_MS         20     // rocks the whole chassis and the next
                                    // second of video is useless motion blur

// ---- Optional: UART trigger from the ATmega32A ----------------------------
// The proposal has the ATmega trigger the camera on arrival at the destination.
// With this enabled the ESP32 parks at home until it receives TRIGGER_CHAR,
// sweeps once, then sends DONE_CHAR back and parks again.
//
// This shares UART0 with the USB programming port, so turn DEBUG_SERIAL off
// when the AVR is wired in - otherwise boot logs and debug prints go down the
// same wire and the AVR sees them as garbage triage codes.
#define ENABLE_AVR_TRIGGER   0
#define AVR_BAUD             9600   // matches the firmware in this repo
#define TRIGGER_CHAR         'T'
#define DONE_CHAR            'D'
#define DEBUG_SERIAL         1

// ---- AI-Thinker ESP32-CAM pin map -----------------------------------------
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

#define PART_BOUNDARY "123456789000000000000987654321"

#if DEBUG_SERIAL
#  define LOG(...)   Serial.printf(__VA_ARGS__)
#else
#  define LOG(...)   do {} while (0)
#endif

// ===========================================================================
// SCAN STATE MACHINE
// ===========================================================================
enum ScanState {
  STATE_SLEWING,   // servo is travelling to the next angle
  STATE_SETTLING,  // arrived, waiting for the mechanics to stop ringing
  STATE_DWELL,     // stopped and steady - this is when triage actually happens
  STATE_HOLDING,   // parked at one angle under manual/HTTP control
};

static Servo      panServo;
static ScanState  scanState      = STATE_SLEWING;
static int        currentAngle   = SCAN_HOME_DEG;
static int        targetAngle    = SCAN_MIN_DEG;
static int        scanDirection  = +1;          // +1 sweeping up, -1 sweeping down
static uint32_t   stateSince     = 0;
static uint32_t   lastSlewTick   = 0;
static uint32_t   sweepCount     = 0;
static bool       scanPaused     = false;

static httpd_handle_t streamServer  = NULL;
static httpd_handle_t controlServer = NULL;

static const char *stateName(ScanState s) {
  switch (s) {
    case STATE_SLEWING:  return "slewing";
    case STATE_SETTLING: return "settling";
    case STATE_DWELL:    return "dwell";
    case STATE_HOLDING:  return "holding";
  }
  return "unknown";
}

/* True only when the camera is mechanically still. The laptop's stillness
 * timers are only meaningful during this window. */
static bool cameraSteady() {
  return scanState == STATE_DWELL || scanState == STATE_HOLDING;
}

static void writeServo(int angle) {
#if SERVO_CONTINUOUS
  /* A continuous-rotation servo takes a SPEED, not a position: 90 is stop,
   * above is one direction, below is the other. We approximate a position by
   * driving toward the target and stopping when our dead-reckoned angle gets
   * there. It drifts - there is no feedback to correct it - so re-home often. */
  if (angle > currentAngle + 1)      panServo.write(90 + 25);
  else if (angle < currentAngle - 1) panServo.write(90 - 25);
  else                               panServo.write(90);   // stop
#else
  panServo.write(constrain(angle, 0, 180));
#endif
}

static void enterState(ScanState next) {
  scanState  = next;
  stateSince = millis();
}

static void beginMoveTo(int angle) {
  targetAngle = constrain(angle, SCAN_MIN_DEG, SCAN_MAX_DEG);
  enterState(STATE_SLEWING);
}

/* Pick the next dwell position, ping-ponging between the two limits. */
static void advanceScan() {
  int next = targetAngle + scanDirection * SCAN_STEP_DEG;

  /* When the next full step would overshoot a limit, stop ON the limit first
   * and only turn around on the step after. Otherwise the sweep silently never
   * looks at its own end angles - with 10..170 in 30 degree steps it would
   * dwell at 160 and never at 170, leaving a blind wedge at each end. */
  if (next > SCAN_MAX_DEG) {
    if (targetAngle < SCAN_MAX_DEG) {
      next = SCAN_MAX_DEG;
    } else {
      scanDirection = -1;
      next = targetAngle - SCAN_STEP_DEG;
      sweepCount++;
    }
  } else if (next < SCAN_MIN_DEG) {
    if (targetAngle > SCAN_MIN_DEG) {
      next = SCAN_MIN_DEG;
    } else {
      scanDirection = +1;
      next = targetAngle + SCAN_STEP_DEG;
      sweepCount++;
    }
  }
  beginMoveTo(next);
}

static void updateScan() {
  const uint32_t now = millis();

  /* Pausing must not abandon a move that is already under way. /scan?angle=45
   * and cmd=home both set scanPaused *and* start a slew; if a pause dropped
   * straight into HOLDING the servo would stop wherever it happened to be and
   * the commanded angle would never be reached. Let the slew finish, then hold. */
  if (scanPaused && scanState != STATE_HOLDING && scanState != STATE_SLEWING) {
    enterState(STATE_HOLDING);
    writeServo(currentAngle);
    return;
  }

  switch (scanState) {
    case STATE_SLEWING:
      if (now - lastSlewTick < SLEW_TICK_MS) break;
      lastSlewTick = now;

      if (currentAngle < targetAngle) {
        currentAngle = min(currentAngle + SLEW_DEG_PER_TICK, targetAngle);
      } else if (currentAngle > targetAngle) {
        currentAngle = max(currentAngle - SLEW_DEG_PER_TICK, targetAngle);
      }
      writeServo(currentAngle);

      if (currentAngle == targetAngle) {
#if SERVO_CONTINUOUS
        panServo.write(90);            // command a stop
#endif
        enterState(scanPaused ? STATE_HOLDING : STATE_SETTLING);
      }
      break;

    case STATE_SETTLING:
      if (now - stateSince >= SETTLE_MS) {
        enterState(STATE_DWELL);
        LOG("[scan] dwelling at %d deg for %d ms\n", currentAngle, DWELL_MS);
      }
      break;

    case STATE_DWELL:
      if (now - stateSince >= DWELL_MS) {
#if ENABLE_AVR_TRIGGER
        /* One sweep per trigger: park and report back when we turn around. */
        if (sweepCount > 0) {
          Serial.write(DONE_CHAR);
          sweepCount = 0;
          scanPaused = true;
          beginMoveTo(SCAN_HOME_DEG);
          break;
        }
#endif
        advanceScan();
      }
      break;

    case STATE_HOLDING:
      break;
  }
}

// ===========================================================================
// HTTP HANDLERS
// ===========================================================================
static esp_err_t streamHandler(httpd_req_t *req) {
  static const char *STREAM_CONTENT_TYPE =
      "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
  static const char *STREAM_BOUNDARY = "\r\n--" PART_BOUNDARY "\r\n";
  static const char *STREAM_PART = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

  esp_err_t res = httpd_resp_set_type(req, STREAM_CONTENT_TYPE);
  if (res != ESP_OK) return res;
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

  char partBuf[64];
  while (true) {
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) {
      LOG("[cam] frame grab failed\n");
      res = ESP_FAIL;
      break;
    }

    /* The sensor is configured for JPEG, but convert defensively: a
     * non-JPEG frame written into an MJPEG stream desynchronises every
     * client until it reconnects. */
    uint8_t *jpegBuf = fb->buf;
    size_t   jpegLen = fb->len;
    bool     converted = false;
    if (fb->format != PIXFORMAT_JPEG) {
      converted = frame2jpg(fb, 80, &jpegBuf, &jpegLen);
      esp_camera_fb_return(fb);
      fb = NULL;
      if (!converted) {
        LOG("[cam] JPEG conversion failed\n");
        res = ESP_FAIL;
        break;
      }
    }

    res = httpd_resp_send_chunk(req, STREAM_BOUNDARY, strlen(STREAM_BOUNDARY));
    if (res == ESP_OK) {
      size_t hlen = snprintf(partBuf, sizeof(partBuf), STREAM_PART, (unsigned)jpegLen);
      res = httpd_resp_send_chunk(req, partBuf, hlen);
    }
    if (res == ESP_OK) {
      res = httpd_resp_send_chunk(req, (const char *)jpegBuf, jpegLen);
    }

    if (fb) esp_camera_fb_return(fb);
    else if (converted) free(jpegBuf);

    /* Client disconnected (laptop closed the stream, WiFi dropped). Leave the
     * loop so the handler returns and the socket is freed - otherwise the
     * server runs out of connections after a few reconnects. */
    if (res != ESP_OK) break;

    /* Yield. Without this the stream task starves the servo state machine in
     * loop(), and the sweep stutters whenever a client is connected. */
    vTaskDelay(1 / portTICK_PERIOD_MS);
  }
  return res;
}

static esp_err_t captureHandler(httpd_req_t *req) {
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }
  httpd_resp_set_type(req, "image/jpeg");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  esp_err_t res = httpd_resp_send(req, (const char *)fb->buf, fb->len);
  esp_camera_fb_return(fb);
  return res;
}

static esp_err_t statusHandler(httpd_req_t *req) {
  char json[224];
  snprintf(json, sizeof(json),
           "{\"angle\":%d,\"target\":%d,\"state\":\"%s\",\"steady\":%s,"
           "\"paused\":%s,\"sweeps\":%lu,\"dwell_ms\":%d,\"rssi\":%d}",
           currentAngle, targetAngle, stateName(scanState),
           cameraSteady() ? "true" : "false",
           scanPaused ? "true" : "false",
           (unsigned long)sweepCount, DWELL_MS, WiFi.RSSI());
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, json, strlen(json));
}

static esp_err_t scanHandler(httpd_req_t *req) {
  char query[64];
  char value[16];
  const char *reply = "ok";

  if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
    if (httpd_query_key_value(query, "cmd", value, sizeof(value)) == ESP_OK) {
      if (!strcmp(value, "pause")) {
        scanPaused = true;
        reply = "paused";
      } else if (!strcmp(value, "resume")) {
        scanPaused = false;
        enterState(STATE_DWELL);          // dwell here first, then carry on
        reply = "resumed";
      } else if (!strcmp(value, "home")) {
        scanPaused = true;
        beginMoveTo(SCAN_HOME_DEG);
        reply = "homing";
      } else {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "unknown cmd");
        return ESP_FAIL;
      }
    } else if (httpd_query_key_value(query, "angle", value, sizeof(value)) == ESP_OK) {
      scanPaused = true;
      beginMoveTo(atoi(value));
      reply = "moving";
    }
  }
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, reply, strlen(reply));
}

static void startServers() {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.server_port    = 80;
  config.ctrl_port      = 32768;
  config.max_uri_handlers = 4;

  httpd_uri_t capture = { "/capture", HTTP_GET, captureHandler, NULL };
  httpd_uri_t status  = { "/status",  HTTP_GET, statusHandler,  NULL };
  httpd_uri_t scan    = { "/scan",    HTTP_GET, scanHandler,    NULL };

  if (httpd_start(&controlServer, &config) == ESP_OK) {
    httpd_register_uri_handler(controlServer, &capture);
    httpd_register_uri_handler(controlServer, &status);
    httpd_register_uri_handler(controlServer, &scan);
  }

  /* The stream lives on its own server and port. A long-lived MJPEG response
   * occupies its socket for as long as the laptop is watching, so sharing a
   * server with /status would make the control API unreachable during a run. */
  config.server_port = 81;
  config.ctrl_port   = 32769;
  httpd_uri_t stream = { "/stream", HTTP_GET, streamHandler, NULL };
  if (httpd_start(&streamServer, &config) == ESP_OK) {
    httpd_register_uri_handler(streamServer, &stream);
  }
}

// ===========================================================================
// SETUP
// ===========================================================================
static bool startCamera() {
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
  /* esp32-camera renamed these between Arduino-ESP32 2.x and 3.x. Using the
   * wrong spelling is a compile error, not a warning, so pick by core version. */
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
#else
  config.pin_sscb_sda = SIOD_GPIO_NUM;
  config.pin_sscb_scl = SIOC_GPIO_NUM;
#endif
  config.pin_pwdn     = PWDN_GPIO_NUM;
  config.pin_reset    = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;
  config.grab_mode    = CAMERA_GRAB_LATEST;   // freshest frame, not the oldest
  config.fb_location  = CAMERA_FB_IN_PSRAM;

  if (psramFound()) {
    config.frame_size   = FRAMESIZE_VGA;      // 640x480, what the model expects
    config.jpeg_quality = 12;                 // lower number = better = bigger
    config.fb_count     = 2;
  } else {
    /* No PSRAM: VGA will not fit, and asking for it fails camera init outright.
     * QVGA still works for triage, the victims are just smaller in frame. */
    config.frame_size   = FRAMESIZE_QVGA;
    config.jpeg_quality = 15;
    config.fb_count     = 1;
    config.fb_location  = CAMERA_FB_IN_DRAM;
  }

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    LOG("[cam] init failed: 0x%x\n", err);
    return false;
  }

  sensor_t *s = esp_camera_sensor_get();
  if (s) {
    /* The OV2640 ships mounted upside-down on most ESP32-CAM boards. If your
     * victims appear inverted, flip these - and note that an upside-down feed
     * turns "standing" into something the model has never seen, so this is a
     * correctness setting, not a cosmetic one. */
    s->set_vflip(s, 1);
    s->set_hmirror(s, 0);
    s->set_brightness(s, 1);   // disaster scenes are usually underlit
    s->set_saturation(s, -1);  // slightly flatter colour compresses better
  }
  return true;
}

void setup() {
#if DEBUG_SERIAL || ENABLE_AVR_TRIGGER
  Serial.begin(ENABLE_AVR_TRIGGER ? AVR_BAUD : 115200);
#endif
  LOG("\n[boot] ESP32-CAM triage scanner\n");

  if (!startCamera()) {
    LOG("[boot] camera failed - halting. Check the ribbon cable seating.\n");
    while (true) delay(1000);
  }

  // ---- servo -----------------------------------------------------------
  // The camera driver owns LEDC timer 0 for its XCLK. ESP32Servo also uses
  // LEDC, and if it is handed timer 0 it reprograms the timer out from under
  // the camera: the symptom is a camera that initialises fine and then returns
  // corrupt or no frames as soon as the first servo command runs. Handing it
  // timers 1-3 keeps the two apart.
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);
  panServo.setPeriodHertz(50);                       // standard hobby servo
  panServo.attach(SERVO_PIN, SERVO_MIN_PULSE_US, SERVO_MAX_PULSE_US);
  currentAngle = SCAN_HOME_DEG;
  writeServo(currentAngle);
  delay(500);                                        // let it reach home

  // ---- WiFi ------------------------------------------------------------
#if USE_AP_MODE
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASSWORD);
  LOG("[wifi] AP \"%s\" up\n", AP_SSID);
  LOG("[wifi] stream: http://%s:81/stream\n", WiFi.softAPIP().toString().c_str());
#else
  WiFi.mode(WIFI_STA);
  WiFi.begin(STA_SSID, STA_PASSWORD);
  uint32_t started = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - started < 20000) {
    delay(250);
    LOG(".");
  }
  if (WiFi.status() != WL_CONNECTED) {
    LOG("\n[wifi] could not join \"%s\" - restarting\n", STA_SSID);
    ESP.restart();
  }
  LOG("\n[wifi] stream: http://%s:81/stream\n", WiFi.localIP().toString().c_str());
#endif

  // Power saving parks the radio between beacons, which shows up as periodic
  // multi-hundred-millisecond stalls in the video. Not acceptable for a stream
  // that a stillness timer is watching.
  WiFi.setSleep(false);

  startServers();

#if ENABLE_AVR_TRIGGER
  scanPaused = true;                      // wait for the ATmega to say "arrived"
  LOG("[scan] waiting for '%c' from the ATmega32A\n", TRIGGER_CHAR);
#else
  beginMoveTo(SCAN_MIN_DEG);              // free-running sweep
#endif
  LOG("[scan] step %d deg, dwell %d ms - keep the laptop's "
      "--critical-seconds below %.1f\n",
      SCAN_STEP_DEG, DWELL_MS, DWELL_MS / 1000.0);
}

void loop() {
#if ENABLE_AVR_TRIGGER
  while (Serial.available()) {
    if (Serial.read() == TRIGGER_CHAR) {
      LOG("[scan] triggered\n");
      sweepCount = 0;
      scanPaused = false;
      beginMoveTo(SCAN_MIN_DEG);
    }
  }
#endif

  updateScan();
  delay(5);        // the HTTP server tasks need the CPU more than this loop does
}
