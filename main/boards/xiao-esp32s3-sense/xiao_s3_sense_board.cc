#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SH110X.h>
#include <ArduinoJson.h>
#include "esp_camera.h"
#include "img_converters.h"
#include "ESP_I2S.h"
#include "driver/i2s_std.h"
#include "driver/i2s_pdm.h"
#include "mbedtls/base64.h"
#include <math.h>

// ================= WIFIKONFIGURATION (AUTO-FALLBACK) =================
const char* WIFI_SSID        = "1. FC Union Berlin";
const char* WIFI_PASSWORD    = "4825794708509740";

const char* WIFI_SSID_2      = "S26 von Christian";
const char* WIFI_PASSWORD_2  = "PA TY 320";

// WICHTIG: Trage hier deine App-URL oder den lokalen Relay-Server ein.
const char* BOT_SERVER_BASE  = "https://jarvis-wzki.onrender.com";

// Sprachausgabe-Einstellungen:
const char* GEMINI_TTS_MODEL = "gemini-3.8-flash-tts";
const char* TTS_VOICE        = "Kore";
const char* TTS_STYLE        = "";

// Kamera-Ausrichtung (0 = normal, 1 = gedreht/gespiegelt)
#define CAM_VFLIP    0     
#define CAM_HMIRROR  1     
#define CAM_MIRROR_X true  

// ================= PIN-DEFINITIONEN XIAO ESP32-S3 SENSE =================
#define PWDN_GPIO_NUM     -1
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM     10
#define SIOD_GPIO_NUM     40
#define SIOC_GPIO_NUM     39
#define Y9_GPIO_NUM       48
#define Y8_GPIO_NUM       11
#define Y7_GPIO_NUM       12
#define Y6_GPIO_NUM       14
#define Y5_GPIO_NUM       16
#define Y4_GPIO_NUM       18
#define Y3_GPIO_NUM       17
#define Y2_GPIO_NUM       15
#define VSYNC_GPIO_NUM    38
#define HREF_GPIO_NUM     47
#define PCLK_GPIO_NUM     13

// Onboard PDM-Mikrofon (I2S0)
#define MIC_CLK_PIN       42
#define MIC_DATA_PIN      41

// MAX98357A I2S-Verstaerker (I2S1)
#define AMP_BCLK_PIN      7   // D8
#define AMP_LRC_PIN       4   // D3
#define AMP_DIN_PIN       2   // D1

// OLED 1.5" 128x128 I2C (Hailege SH1107)
#define OLED_SDA_PIN      5   // D4
#define OLED_SCL_PIN      6   // D5
#define OLED_RESET        -1

// Optionaler Taster (gegen GND)
#define BUTTON_PIN        3   // D2

// ================= AUDIO, VAD & BLICKVERFOLGUNG =================
#define MIC_SAMPLE_RATE      16000
#define MAX_REC_SECONDS      5
#define MIC_GAIN_SHIFT       3     
#define VAD_CHUNK_BYTES      1024
#define PREROLL_CHUNKS       15
#define VAD_START_THRESHOLD  180   
#define VAD_STOP_THRESHOLD   90
#define VAD_TRIGGER_HITS     1     
#define VAD_SILENCE_MS       600   

#define TTS_SAMPLE_RATE      24000
#define SPK_VOLUME           0.50f 
#define BLINK_INTERVAL_MS    3800
#define TRACK_INTERVAL_MS    120   
#define FACE_LOST_CENTER_MS  2500
#define TRACK_W              320
#define TRACK_H              240

enum FaceMood : uint8_t {
  FACE_IDLE = 0,
  FACE_BLINK,
  FACE_LISTEN,
  FACE_THINK,
  FACE_SPEAK,
  FACE_ERROR
};

// ================= GLOBALE OBJEKTE =================
Adafruit_SH1107 display = Adafruit_SH1107(128, 128, &Wire, OLED_RESET, 400000, 100000);
i2s_chan_handle_t i2sMicChan = NULL;
i2s_chan_handle_t i2sSpkChan = NULL;
bool i2sSpkEnabled = false;

bool initMicI2S() {
  i2s_chan_config_t chanCfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
  chanCfg.auto_clear = true;
  esp_err_t err = i2s_new_channel(&chanCfg, NULL, &i2sMicChan);
  if (err != ESP_OK) return false;

  i2s_pdm_rx_config_t pdmCfg = {};
  pdmCfg.clk_cfg = I2S_PDM_RX_CLK_DEFAULT_CONFIG(MIC_SAMPLE_RATE);
  pdmCfg.slot_cfg = I2S_PDM_RX_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO);
  pdmCfg.gpio_cfg.clk = (gpio_num_t)MIC_CLK_PIN;
  pdmCfg.gpio_cfg.din = (gpio_num_t)MIC_DATA_PIN;

  err = i2s_channel_init_pdm_rx_mode(i2sMicChan, &pdmCfg);
  if (err != ESP_OK) return false;

  err = i2s_channel_enable(i2sMicChan);
  return (err == ESP_OK);
}

unsigned long lastBlinkMs    = 0;
unsigned long lastTrackMs    = 0;
unsigned long lastFaceSeenMs = 0;
unsigned long lastVadLogMs   = 0;
bool isBlinking              = false;
bool isJarvisActive          = true;
uint8_t currentMood          = FACE_IDLE;

float gazeTargetX = 0.0f, gazeTargetY = 0.0f;
float eyeX = 0.0f, eyeY = 0.0f;
float drawnEyeX = 99.0f, drawnEyeY = 99.0f;
float mouthOpen = 0.0f;

uint8_t* preRollBuf       = nullptr;
uint8_t* rgbTrackBuf      = nullptr;
size_t preRollWriteIdx    = 0;
size_t preRollFilledCount = 0;
uint8_t vadHitCount       = 0;

// ================= PSRAM-STREAM FUER HTTP-ANTWORTEN =================
class PSRAMStream : public Stream {
public:
  explicit PSRAMStream(size_t maxBytes) : cap(maxBytes) {
    buf = (uint8_t*)ps_malloc(cap + 1);
    if (buf) buf[0] = '\0';
  }
  ~PSRAMStream() {
    if (buf) free(buf);
  }
  bool valid() const { return buf != nullptr; }
  int available() override { return 0; }
  int read() override { return -1; }
  int peek() override { return -1; }
  size_t write(uint8_t b) override { return write(&b, 1); }
  size_t write(const uint8_t* data, size_t size) override {
    if (!buf || !data || size == 0) return 0;
    size_t space = cap - len;
    size_t toCopy = (size < space) ? size : space;
    if (toCopy > 0) {
      memcpy(buf + len, data, toCopy);
      len += toCopy;
      buf[len] = '\0';
    }
    return size;
  }
  uint8_t* buf = nullptr;
  size_t len   = 0;
  size_t cap   = 0;
};

// ================= HILFSFUNKTION: HTTP/HTTPS VERBINDUNG =================
bool beginHttpRequest(HTTPClient& http, WiFiClient& plainClient, WiFiClientSecure& secClient, const String& url) {
  if (url.startsWith("https://")) {
    secClient.setInsecure();
    return http.begin(secClient, url);
  }
  return http.begin(plainClient, url);
}

// ================= HILFSFUNKTION: DICKE LINIE & RUNDE KURVE =================
void drawThickLine(int x0, int y0, int x1, int y1, int thickness, uint16_t color) {
  for (int dy = -(thickness / 2); dy <= thickness / 2; dy++) {
    display.drawLine(x0, y0 + dy, x1, y1 + dy, color);
  }
}

void drawThickCurve(int x0, int y0, int cx, int cy, int x1, int y1, uint16_t color) {
  const int steps = 20;
  for (int i = 0; i <= steps; i++) {
    float t = (float)i / (float)steps;
    float u = 1.0f - t;
    int x = (int)roundf(u * u * x0 + 2.0f * u * t * cx + t * t * x1);
    int y = (int)roundf(u * u * y0 + 2.0f * u * t * cy + t * t * y1);
    display.fillCircle(x, y, 1, color);
  }
}

// ================= NUR AUGEN, AUGENBRAUEN & MUND =================
void drawEyebrows(uint8_t mood, int browLift) {
  switch (mood) {
    case FACE_LISTEN:
      drawThickCurve(21, 19 + browLift, 38, 10 + browLift, 55, 19 + browLift, SH110X_WHITE);
      drawThickCurve(73, 19 + browLift, 90, 10 + browLift, 107, 19 + browLift, SH110X_WHITE);
      break;

    case FACE_THINK:
      drawThickCurve(22, 26, 38, 27, 54, 29, SH110X_WHITE);
      drawThickCurve(74, 20 + browLift, 90, 11 + browLift, 106, 19 + browLift, SH110X_WHITE);
      break;

    case FACE_ERROR:
      drawThickCurve(22, 21, 38, 24, 54, 29, SH110X_WHITE);
      drawThickCurve(74, 29, 90, 24, 106, 21, SH110X_WHITE);
      break;

    default: {
      int speakLift = (mood == FACE_SPEAK) ? (int)(mouthOpen * 3.0f) : 0;
      int ySide = 24 + browLift - speakLift;
      int yCtrl = 14 + browLift - speakLift; 
      drawThickCurve(22, ySide, 38, yCtrl, 54, ySide, SH110X_WHITE);
      drawThickCurve(74, ySide, 90, yCtrl, 106, ySide, SH110X_WHITE);
      break;
    }
  }
}

void drawSingleEye(int cx, int cy, int px, int py, bool blink, bool halfClosed) {
  if (blink) {
    display.fillRoundRect(cx - 16, cy - 2, 32, 4, 2, SH110X_WHITE);
    return;
  }
  int w = 30;
  int h = 30;
  int top = cy - h / 2;
  display.fillRoundRect(cx - w / 2, top, w, h, 9, SH110X_WHITE);

  int clampedPy = halfClosed ? constrain(py, -2, 2) : py;
  display.fillCircle(cx + px, cy + clampedPy, 6, SH110X_BLACK);
  display.fillCircle(cx + px - 2, cy + clampedPy - 2, 2, SH110X_WHITE);
}

void drawMouth(uint8_t mood) {
  switch (mood) {
    case FACE_IDLE:
    case FACE_BLINK:
      drawThickCurve(46, 88, 64, 98, 82, 88, SH110X_WHITE);
      break;

    case FACE_LISTEN:
      display.drawCircle(64, 94, 7, SH110X_WHITE);
      display.drawCircle(64, 94, 6, SH110X_WHITE);
      break;

    case FACE_THINK:
      drawThickLine(50, 95, 78, 92, 3, SH110X_WHITE);
      break;

    case FACE_SPEAK: {
      int mh = 6 + (int)(mouthOpen * 16.0f);
      int mw = 22 + (int)(mouthOpen * 10.0f);
      int r = min(7, mh / 2);
      display.fillRoundRect(64 - mw / 2, 94 - mh / 2, mw, mh, r, SH110X_WHITE);
      if (mh > 9) {
        display.fillRoundRect(64 - (mw - 6) / 2, 94 - (mh - 6) / 2, mw - 6, mh - 6, max(2, r - 2), SH110X_BLACK);
      }
      break;
    }

    case FACE_ERROR:
      display.fillCircle(64, 102, 14, SH110X_WHITE);
      display.fillCircle(64, 106, 14, SH110X_BLACK);
      break;
  }
}

void renderFace(uint8_t mood) {
  if (!isJarvisActive) {
    mood = FACE_IDLE;
  }
  currentMood = mood;
  display.clearDisplay();

  if (!isJarvisActive && mood == FACE_IDLE) {
    display.fillRoundRect(22, 54, 32, 4, 2, SH110X_WHITE);
    display.fillRoundRect(74, 54, 32, 4, 2, SH110X_WHITE);
    drawThickCurve(52, 90, 64, 93, 76, 90, SH110X_WHITE);
    display.display();
    drawnEyeX = eyeX;
    drawnEyeY = eyeY;
    return;
  }

  int px = (int)roundf(constrain(eyeX, -1.0f, 1.0f) * 7.0f);
  int py = (int)roundf(constrain(eyeY, -1.0f, 1.0f) * 6.0f);
  int browLift = (int)roundf(constrain(eyeY, -1.0f, 1.0f) * 3.0f);

  float breath = (mood == FACE_IDLE) ? sinf(millis() * 0.003f) * 1.5f : 0.0f;
  int offsetY = (int)roundf(breath);

  drawEyebrows(mood, browLift + offsetY);
  drawSingleEye(38, 50 + offsetY, px, py, mood == FACE_BLINK, mood == FACE_THINK);
  drawSingleEye(90, 50 + offsetY, px, py, mood == FACE_BLINK, false);
  drawMouth(mood);

  display.display();
  drawnEyeX = eyeX;
  drawnEyeY = eyeY;
}

// ================= KAMERA (OV5640) =================
bool initCamera() {
  camera_config_t config = {};
  config.ledc_channel  = LEDC_CHANNEL_0;
  config.ledc_timer    = LEDC_TIMER_0;
  config.pin_d0        = Y2_GPIO_NUM;
  config.pin_d1        = Y3_GPIO_NUM;
  config.pin_d2        = Y4_GPIO_NUM;
  config.pin_d3        = Y5_GPIO_NUM;
  config.pin_d4        = Y6_GPIO_NUM;
  config.pin_d5        = Y7_GPIO_NUM;
  config.pin_d6        = Y8_GPIO_NUM;
  config.pin_d7        = Y9_GPIO_NUM;
  config.pin_xclk      = XCLK_GPIO_NUM;
  config.pin_pclk      = PCLK_GPIO_NUM;
  config.pin_vsync     = VSYNC_GPIO_NUM;
  config.pin_href      = HREF_GPIO_NUM;
  config.pin_sccb_sda  = SIOD_GPIO_NUM;
  config.pin_sccb_scl  = SIOC_GPIO_NUM;
  config.pin_pwdn      = PWDN_GPIO_NUM;
  config.pin_reset     = RESET_GPIO_NUM;
  config.sccb_i2c_port = 1;

  config.xclk_freq_hz  = 10000000;
  config.frame_size    = FRAMESIZE_SVGA;  
  config.pixel_format  = PIXFORMAT_JPEG;
  config.grab_mode     = CAMERA_GRAB_LATEST;
  config.fb_location   = CAMERA_FB_IN_PSRAM;
  config.jpeg_quality  = 8;               
  config.fb_count      = 2;

  if (esp_camera_init(&config) != ESP_OK) return false;

  sensor_t* s = esp_camera_sensor_get();
  if (s) {
    s->set_vflip(s, CAM_VFLIP);
    s->set_hmirror(s, CAM_HMIRROR);
    if (s->set_sharpness)     s->set_sharpness(s, 2);   
    if (s->set_contrast)      s->set_contrast(s, 1);
    if (s->set_denoise)       s->set_denoise(s, 0);     
    if (s->set_whitebal)      s->set_whitebal(s, 1);
    if (s->set_awb_gain)      s->set_awb_gain(s, 1);
    if (s->set_exposure_ctrl) s->set_exposure_ctrl(s, 1);
    if (s->set_aec2)          s->set_aec2(s, 1);
    if (s->set_gain_ctrl)     s->set_gain_ctrl(s, 1);
    if (s->set_lenc)          s->set_lenc(s, 1);
    s->set_framesize(s, FRAMESIZE_QVGA);
    s->set_quality(s, 14);
  }
  return true;
}

camera_fb_t* captureSharpPhoto() {
  sensor_t* s = esp_camera_sensor_get();
  if (s) {
    s->set_framesize(s, FRAMESIZE_SVGA);
    s->set_quality(s, 8);
    delay(120);
    for (int i = 0; i < 2; i++) {
      camera_fb_t* oldFb = esp_camera_fb_get();
      if (oldFb) esp_camera_fb_return(oldFb);
      delay(40);
    }
  }
  return esp_camera_fb_get();
}

void restoreTrackingCamera() {
  sensor_t* s = esp_camera_sensor_get();
  if (s) {
    s->set_framesize(s, FRAMESIZE_QVGA);
    s->set_quality(s, 14);
    camera_fb_t* oldFb = esp_camera_fb_get();
    if (oldFb) esp_camera_fb_return(oldFb);
  }
}

// ================= GESICHTSVERFOLGUNG =================
void trackFaceWithCamera() {
  if (!rgbTrackBuf) return;

  camera_fb_t* fb = esp_camera_fb_get();
  if (!fb) return;

  if (fb->width != TRACK_W || fb->height != TRACK_H) {
    esp_camera_fb_return(fb);
    return;
  }

  bool converted = fmt2rgb888(fb->buf, fb->len, PIXFORMAT_JPEG, rgbTrackBuf);
  esp_camera_fb_return(fb);
  if (!converted) return;

  uint16_t gridCount[8][6] = {};
  uint32_t gridSumX[8][6]  = {};
  uint32_t gridSumY[8][6]  = {};

  const int step = 4;
  for (int y = 0; y < TRACK_H; y += step) {
    int gy = min(5, (y * 6) / TRACK_H);
    for (int x = 0; x < TRACK_W; x += step) {
      int idx = (y * TRACK_W + x) * 3;
      int r = rgbTrackBuf[idx];
      int g = rgbTrackBuf[idx + 1];
      int b = rgbTrackBuf[idx + 2];

      int Y  = (77 * r + 150 * g + 29 * b) >> 8;
      int Cb = 128 + ((-43 * r - 85 * g + 128 * b) >> 8);
      int Cr = 128 + ((128 * r - 107 * g - 21 * b) >> 8);

      if (Y > 45 && Y < 245 && Cb >= 77 && Cb <= 127 && Cr >= 133 && Cr <= 176) {
        int gx = min(7, (x * 8) / TRACK_W);
        gridCount[gx][gy]++;
        gridSumX[gx][gy] += x;
        gridSumY[gx][gy] += y;
      }
    }
  }

  uint32_t bestScore = 0;
  int bestBx = 0, bestBy = 0;
  for (int bx = 0; bx < 7; bx++) {
    for (int by = 0; by < 5; by++) {
      uint32_t score = gridCount[bx][by] + gridCount[bx + 1][by]
                     + gridCount[bx][by + 1] + gridCount[bx + 1][by + 1];
      if (score > bestScore) {
        bestScore = score;
        bestBx = bx;
        bestBy = by;
      }
    }
  }

  if (bestScore >= 18) {
    uint32_t totalPts = 0, sumX = 0, sumY = 0;
    for (int dx = 0; dx <= 1; dx++) {
      for (int dy = 0; dy <= 1; dy++) {
        totalPts += gridCount[bestBx + dx][bestBy + dy];
        sumX     += gridSumX[bestBx + dx][bestBy + dy];
        sumY     += gridSumY[bestBx + dx][bestBy + dy];
      }
    }
    if (totalPts > 0) {
      float cx = (float)sumX / (float)totalPts;
      float cy = (float)sumY / (float)totalPts;
      float nx = (cx / (float)TRACK_W) * 2.0f - 1.0f;
      float ny = (cy / (float)TRACK_H) * 2.0f - 1.0f;
      if (CAM_MIRROR_X) nx = -nx;

      gazeTargetX = constrain(nx * 1.25f, -1.0f, 1.0f);
      gazeTargetY = constrain(ny * 1.15f, -1.0f, 1.0f);
      lastFaceSeenMs = millis();
    }
  } else if (millis() - lastFaceSeenMs > FACE_LOST_CENTER_MS) {
    gazeTargetX = 0.0f;
    gazeTargetY = 0.0f;
  }

  eyeX += (gazeTargetX - eyeX) * 0.28f;
  eyeY += (gazeTargetY - eyeY) * 0.28f;

  if (fabsf(eyeX - drawnEyeX) > 0.08f || fabsf(eyeY - drawnEyeY) > 0.08f) {
    renderFace(isBlinking ? FACE_BLINK : FACE_IDLE);
  }
}

// ================= WAV & AUDIO VAD =================
void writeWavHeader(uint8_t* header, uint32_t pcmDataBytes, uint32_t sampleRate) {
  uint32_t fileSize = pcmDataBytes + 36;
  uint32_t byteRate = sampleRate * 2;
  memcpy(header, "RIFF", 4);
  header[4] = (uint8_t)(fileSize & 0xFF);
  header[5] = (uint8_t)((fileSize >> 8) & 0xFF);
  header[6] = (uint8_t)((fileSize >> 16) & 0xFF);
  header[7] = (uint8_t)((fileSize >> 24) & 0xFF);
  memcpy(header + 8, "WAVEfmt ", 8);
  header[16] = 16; header[17] = 0; header[18] = 0; header[19] = 0;
  header[20] = 1;  header[21] = 0;
  header[22] = 1;  header[23] = 0;
  header[24] = (uint8_t)(sampleRate & 0xFF);
  header[25] = (uint8_t)((sampleRate >> 8) & 0xFF);
  header[26] = (uint8_t)((sampleRate >> 16) & 0xFF);
  header[27] = (uint8_t)((sampleRate >> 24) & 0xFF);
  header[28] = (uint8_t)(byteRate & 0xFF);
  header[29] = (uint8_t)((byteRate >> 8) & 0xFF);
  header[30] = (uint8_t)((byteRate >> 16) & 0xFF);
  header[31] = (uint8_t)((byteRate >> 24) & 0xFF);
  header[32] = 2;  header[33] = 0;
  header[34] = 16; header[35] = 0;
  memcpy(header + 36, "data", 4);
  header[40] = (uint8_t)(pcmDataBytes & 0xFF);
  header[41] = (uint8_t)((pcmDataBytes >> 8) & 0xFF);
  header[42] = (uint8_t)((pcmDataBytes >> 16) & 0xFF);
  header[43] = (uint8_t)((pcmDataBytes >> 24) & 0xFF);
}

uint32_t processMicChunk(uint8_t* chunk, size_t bytesRead) {
  size_t sampleCount = bytesRead / 2;
  if (sampleCount == 0) return 0;
  int16_t* samples = (int16_t*)chunk;
  int64_t sum = 0;
  for (size_t i = 0; i < sampleCount; i++) sum += samples[i];
  int32_t dcOffset = (int32_t)(sum / (int64_t)sampleCount);

  uint64_t ampSum = 0;
  for (size_t i = 0; i < sampleCount; i++) {
    int32_t val = ((int32_t)samples[i] - dcOffset) << MIC_GAIN_SHIFT;
    if (val > 32767)  val = 32767;
    if (val < -32768) val = -32768;
    samples[i] = (int16_t)val;
    ampSum += (uint32_t)(val < 0 ? -val : val);
  }
  return (uint32_t)(ampSum / sampleCount);
}

void pushPreRollChunk(const uint8_t* chunk) {
  if (!preRollBuf) return;
  memcpy(preRollBuf + (preRollWriteIdx * VAD_CHUNK_BYTES), chunk, VAD_CHUNK_BYTES);
  preRollWriteIdx = (preRollWriteIdx + 1) % PREROLL_CHUNKS;
  if (preRollFilledCount < PREROLL_CHUNKS) preRollFilledCount++;
}

void flushMicBuffer() {
  uint8_t dump[VAD_CHUNK_BYTES];
  size_t bytesRead = 0;
  for (int i = 0; i < 10; i++) i2s_channel_read(i2sMicChan, dump, VAD_CHUNK_BYTES, &bytesRead, 10);
  preRollWriteIdx = 0;
  preRollFilledCount = 0;
  vadHitCount = 0;
}

uint8_t* recordAudioWithVAD(size_t* outTotalLen) {
  const size_t maxPcmBytes = MIC_SAMPLE_RATE * 2 * MAX_REC_SECONDS;
  const size_t minPcmBytes = MIC_SAMPLE_RATE * 2 * 6 / 10;
  uint8_t* wavBuf = (uint8_t*)ps_malloc(44 + maxPcmBytes);
  if (!wavBuf) return nullptr;

  size_t pcmBytes = 0;
  if (preRollBuf && preRollFilledCount > 0) {
    size_t startIdx = (preRollFilledCount == PREROLL_CHUNKS) ? preRollWriteIdx : 0;
    for (size_t i = 0; i < preRollFilledCount; i++) {
      size_t idx = (startIdx + i) % PREROLL_CHUNKS;
      if (pcmBytes + VAD_CHUNK_BYTES <= maxPcmBytes) {
        memcpy(wavBuf + 44 + pcmBytes, preRollBuf + (idx * VAD_CHUNK_BYTES), VAD_CHUNK_BYTES);
        pcmBytes += VAD_CHUNK_BYTES;
      }
    }
  }

  uint8_t chunk[VAD_CHUNK_BYTES];
  unsigned long lastSpeechMs = millis();

  while (pcmBytes < maxPcmBytes) {
    size_t toRead = min((size_t)VAD_CHUNK_BYTES, maxPcmBytes - pcmBytes);
    size_t bytesRead = 0;
    i2s_channel_read(i2sMicChan, chunk, toRead, &bytesRead, portMAX_DELAY);
    if (bytesRead > 0) {
      uint32_t avgAmp = processMicChunk(chunk, bytesRead);
      memcpy(wavBuf + 44 + pcmBytes, chunk, bytesRead);
      pcmBytes += bytesRead;
      if (avgAmp >= VAD_STOP_THRESHOLD || digitalRead(BUTTON_PIN) == LOW) {
        lastSpeechMs = millis();
      }
    }
    if ((millis() - lastSpeechMs > VAD_SILENCE_MS) && (pcmBytes >= minPcmBytes)) break;
  }

  if (pcmBytes < 3200) {
    free(wavBuf);
    return nullptr;
  }

  writeWavHeader(wavBuf, pcmBytes, MIC_SAMPLE_RATE);
  *outTotalLen = 44 + pcmBytes;
  return wavBuf;
}

// ================= I2S LAUTSPRECHER (MAX98357A) =================
bool initSpeakerI2S() {
  i2s_chan_config_t chanCfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_1, I2S_ROLE_MASTER);
  chanCfg.auto_clear = true;
  esp_err_t err = i2s_new_channel(&chanCfg, &i2sSpkChan, NULL);
  if (err != ESP_OK || !i2sSpkChan) return false;

  i2s_std_config_t stdCfg = {};
  stdCfg.clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(TTS_SAMPLE_RATE);
  stdCfg.slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO);
  stdCfg.gpio_cfg.mclk = I2S_GPIO_UNUSED;
  stdCfg.gpio_cfg.bclk = (gpio_num_t)AMP_BCLK_PIN;
  stdCfg.gpio_cfg.ws   = (gpio_num_t)AMP_LRC_PIN;
  stdCfg.gpio_cfg.dout = (gpio_num_t)AMP_DIN_PIN;
  stdCfg.gpio_cfg.din  = I2S_GPIO_UNUSED;

  err = i2s_channel_init_std_mode(i2sSpkChan, &stdCfg);
  return (err == ESP_OK);
}

size_t writeSpeakerFrames(const int16_t* stereoBuf, size_t frameCount) {
  if (!i2sSpkChan || !i2sSpkEnabled || frameCount == 0) return 0;
  size_t written = 0;
  size_t bytesToWrite = frameCount * 2 * sizeof(int16_t);
  i2s_channel_write(i2sSpkChan, stereoBuf, bytesToWrite, &written, portMAX_DELAY);
  return written;
}

void writeI2SSilence(int frames = 6) {
  int16_t zeros[256 * 2] = {0};
  for (int i = 0; i < frames; i++) {
    writeSpeakerFrames(zeros, 256);
  }
}

void startSpeakerOutput() {
  if (!i2sSpkChan) return;
  if (!i2sSpkEnabled) {
    if (i2s_channel_enable(i2sSpkChan) == ESP_OK) {
      i2sSpkEnabled = true;
      writeI2SSilence(3); 
    }
  }
}

void stopSpeakerOutput() {
  if (!i2sSpkChan || !i2sSpkEnabled) return;
  writeI2SSilence(6); 
  delay(35);
  i2s_channel_disable(i2sSpkChan); 
  i2sSpkEnabled = false;
}

void playDecodedWav(const uint8_t* wavBuf, size_t wavLen) {
  if (wavLen < 44 || memcmp(wavBuf, "RIFF", 4) != 0) {
    renderFace(FACE_ERROR);
    delay(1000);
    return;
  }

  size_t pcmOffset = 44;
  size_t dataChunkBytes = (wavLen > 44) ? (wavLen - 44) : 0;
  size_t pos = 12;
  while (pos + 8 <= wavLen) {
    uint32_t chunkSize = (uint32_t)wavBuf[pos + 4]
                       | ((uint32_t)wavBuf[pos + 5] << 8)
                       | ((uint32_t)wavBuf[pos + 6] << 16)
                       | ((uint32_t)wavBuf[pos + 7] << 24);
    if (memcmp(wavBuf + pos, "data", 4) == 0) {
      pcmOffset = pos + 8;
      dataChunkBytes = (size_t)chunkSize;
      break;
    }
    pos += 8 + chunkSize + (chunkSize & 1);
  }

  if (wavLen > pcmOffset) {
    size_t availBytes = wavLen - pcmOffset;
    size_t pcmLen = min(availBytes, dataChunkBytes) & ~((size_t)1);
    const uint8_t* pcmPtr = wavBuf + pcmOffset;
    const size_t fadeOutBytes = min((size_t)(360 * 2), pcmLen);
    const size_t fadeStart = pcmLen - fadeOutBytes;

    int16_t outBuf[256 * 2];
    size_t i = 0;
    unsigned long lastMouthDraw = 0;

    startSpeakerOutput();
    while (i + 1 < pcmLen) {
      size_t count = 0;
      uint64_t ampSum = 0;
      while (count < 256 && (i + 1 < pcmLen)) {
        int16_t sample = (int16_t)((uint16_t)pcmPtr[i] | ((uint16_t)pcmPtr[i + 1] << 8));
        float gain = SPK_VOLUME;
        if (i >= fadeStart && fadeOutBytes > 0) {
          float remain = (float)(pcmLen - i) / (float)fadeOutBytes;
          gain *= constrain(remain, 0.0f, 1.0f);
        }
        int16_t scaled = (int16_t)constrain((long)(sample * gain), -32768L, 32767L);
        outBuf[count * 2]     = scaled;
        outBuf[count * 2 + 1] = scaled;
        ampSum += (uint32_t)(sample < 0 ? -sample : sample);
        count++;
        i += 2;
      }
      if (count > 0) {
        writeSpeakerFrames(outBuf, count);
        float normAmp = constrain((float)(ampSum / count) / 7000.0f, 0.0f, 1.0f);
        mouthOpen = mouthOpen * 0.45f + normAmp * 0.55f;

        if (millis() - lastMouthDraw > 55) {
          renderFace(FACE_SPEAK);
          lastMouthDraw = millis();
        }
      }
    }
    stopSpeakerOutput();
  }
  mouthOpen = 0.0f;
}

void speakWithChosenVoice(const String& text) {
  if (text.length() == 0) return;
  if (WiFi.status() != WL_CONNECTED) {
    WiFi.reconnect();
    delay(800);
    if (WiFi.status() != WL_CONNECTED) return;
  }

  JsonDocument reqDoc;
  reqDoc["model"]     = GEMINI_TTS_MODEL;
  reqDoc["voiceName"] = TTS_VOICE;
  if (strlen(TTS_STYLE) > 0) {
    reqDoc["style"] = TTS_STYLE;
  }
  reqDoc["text"] = text;

  String jsonBody;
  serializeJson(reqDoc, jsonBody);

  WiFiClient plainClient;
  WiFiClientSecure secClient;
  HTTPClient http;
  String url = String(BOT_SERVER_BASE) + "/api/tts-wav";

  if (!beginHttpRequest(http, plainClient, secClient, url)) return;

  http.addHeader("Content-Type", "application/json");
  http.setTimeout(30000);

  int code = http.POST(jsonBody);
  if (code == HTTP_CODE_OK) {
    PSRAMStream wavStream(1500000);
    if (wavStream.valid()) {
      http.writeToStream(&wavStream);
      playDecodedWav(wavStream.buf, wavStream.len);
    }
  } else {
    renderFace(FACE_ERROR);
    delay(1000);
  }
  http.end();
}

void askAndSpeakWithChosenVoice(const uint8_t* jpegBuf, size_t jpegLen,
                                const uint8_t* wavBuf, size_t wavLen) {
  if (WiFi.status() != WL_CONNECTED) {
    WiFi.reconnect();
    delay(800);
    if (WiFi.status() != WL_CONNECTED) return;
  }

  size_t b64WavMax = ((wavLen + 2) / 3) * 4 + 4;
  char* b64Wav = (char*)ps_malloc(b64WavMax);
  if (!b64Wav) return;

  size_t b64WavLen = 0;
  mbedtls_base64_encode((unsigned char*)b64Wav, b64WavMax, &b64WavLen, wavBuf, wavLen);
  b64Wav[b64WavLen] = '\0';

  JsonDocument reqDoc;
  reqDoc["imageBase64"] = "";
  reqDoc["audioBase64"] = b64Wav;
  free(b64Wav);

  String jsonBody;
  serializeJson(reqDoc, jsonBody);

  WiFiClient plainClient;
  WiFiClientSecure secClient;
  HTTPClient http;
  String url = String(BOT_SERVER_BASE) + "/api/bot-action";

  if (beginHttpRequest(http, plainClient, secClient, url)) {
    http.addHeader("Content-Type", "application/json");
    http.setTimeout(35000);
    int code = http.POST(jsonBody);

    if (code == HTTP_CODE_OK) {
      String respStr = http.getString();
      http.end();

      JsonDocument respDoc;
      if (!deserializeJson(respDoc, respStr)) {
        const char* action = respDoc["action"];
        const char* actStr = action ? action : "NORMAL";
        if (strcmp(actStr, "DEACTIVATE") == 0) {
          isJarvisActive = false;
        } else if (strcmp(actStr, "ACTIVATE") == 0) {
          isJarvisActive = true;
        }

        const char* replyText = respDoc["reply"];
        if (replyText && strlen(replyText) > 0) {
          speakWithChosenVoice(String(replyText));
        }
      }
    } else {
      renderFace(FACE_ERROR);
      delay(1000);
      http.end();
    }
  }
}

// ================= SETUP =================
void setup() {
  Serial.begin(115200);
  delay(800);
  pinMode(BUTTON_PIN, INPUT_PULLUP);

  Wire.begin(OLED_SDA_PIN, OLED_SCL_PIN);
  if (!display.begin(0x3C, true)) {
    display.begin(0x3D, true);
  }
  renderFace(FACE_THINK);

  if (!initSpeakerI2S() || !psramFound() || !initCamera() || !initMicI2S()) {
    renderFace(FACE_ERROR);
    while (true) delay(1000);
  }

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  unsigned long startAttempt = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - startAttempt < 10000) {
    delay(300);
  }

  if (WiFi.status() != WL_CONNECTED) {
    WiFi.begin(WIFI_SSID_2, WIFI_PASSWORD_2);
    startAttempt = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - startAttempt < 12000) {
      delay(300);
    }
  }

  if (WiFi.status() != WL_CONNECTED) {
    delay(2000);
    ESP.restart();
  }

  renderFace(FACE_IDLE);
  lastBlinkMs = millis();

  isJarvisActive = true;
  renderFace(FACE_SPEAK);
  speakWithChosenVoice("Hallo, ich bin dein KI-Bot.");
  renderFace(FACE_IDLE);
}

// ================= HAUPTSCHLEIFE =================
void loop() {
  if (!isBlinking && (millis() - lastBlinkMs > BLINK_INTERVAL_MS)) {
    isBlinking = true;
    renderFace(FACE_BLINK);
    lastBlinkMs = millis();
  } else if (isBlinking && (millis() - lastBlinkMs > 140)) {
    isBlinking = false;
    renderFace(FACE_IDLE);
    lastBlinkMs = millis();
  }

  if (!isBlinking && (millis() - lastTrackMs > TRACK_INTERVAL_MS)) {
    lastTrackMs = millis();
    trackFaceWithCamera();
  }

  uint8_t chunk[VAD_CHUNK_BYTES];
  size_t bytesRead = 0;
  i2s_channel_read(i2sMicChan, chunk, VAD_CHUNK_BYTES, &bytesRead, portMAX_DELAY);
  bool voiceTriggered = false;

  if (bytesRead == VAD_CHUNK_BYTES) {
    uint32_t avgAmp = processMicChunk(chunk, bytesRead);
    pushPreRollChunk(chunk);

    if (avgAmp >= VAD_START_THRESHOLD) {
      if (++vadHitCount >= VAD_TRIGGER_HITS) voiceTriggered = true;
    } else {
      vadHitCount = 0;
    }
  }

  if (voiceTriggered || (digitalRead(BUTTON_PIN) == LOW)) {
    if (digitalRead(BUTTON_PIN) == LOW) {
      isJarvisActive = true;
    }
    if (isJarvisActive) {
      renderFace(FACE_LISTEN);
    }
    size_t wavLen = 0;
    uint8_t* wavBuf = recordAudioWithVAD(&wavLen);
    if (!wavBuf) {
      flushMicBuffer();
      renderFace(FACE_IDLE);
      return;
    }

    if (isJarvisActive) {
      renderFace(FACE_THINK);
    }
    camera_fb_t* fb = captureSharpPhoto();
    if (!fb) {
      restoreTrackingCamera();
      free(wavBuf);
      renderFace(FACE_ERROR);
      delay(1200);
      flushMicBuffer();
      renderFace(FACE_IDLE);
      return;
    }

    askAndSpeakWithChosenVoice(fb->buf, fb->len, wavBuf, wavLen);
    esp_camera_fb_return(fb);
    restoreTrackingCamera();
    free(wavBuf);

    delay(350);
    flushMicBuffer();
    renderFace(FACE_IDLE);
    lastBlinkMs = millis();
    isBlinking = false;
  }
}
