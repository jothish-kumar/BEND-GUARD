#include <Logeshwaran28-project-1_inferencing.h>
#include "edge-impulse-sdk/dsp/image/image.hpp"
#include "esp_camera.h"
#include <SPI.h>
#include <RF24.h>

// Camera pins (AI Thinker)
#define PWDN_GPIO_NUM 32
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM 0
#define SIOD_GPIO_NUM 26
#define SIOC_GPIO_NUM 27
#define Y9_GPIO_NUM 35
#define Y8_GPIO_NUM 34
#define Y7_GPIO_NUM 39
#define Y6_GPIO_NUM 36
#define Y5_GPIO_NUM 21
#define Y4_GPIO_NUM 19
#define Y3_GPIO_NUM 18
#define Y2_GPIO_NUM 5
#define VSYNC_GPIO_NUM 25
#define HREF_GPIO_NUM 23
#define PCLK_GPIO_NUM 22

// NRF
#define CE_PIN 2
#define CSN_PIN 13
#define SCK_PIN 14
#define MISO_PIN 15
#define MOSI_PIN 12

RF24 radio(CE_PIN, CSN_PIN);
const byte address[6] = "00001";

// Buffer (moved here to avoid crash)
uint8_t *snapshot_buf;

// Camera config (FASTER)
static camera_config_t config = {
  .pin_pwdn = PWDN_GPIO_NUM,
  .pin_reset = RESET_GPIO_NUM,
  .pin_xclk = XCLK_GPIO_NUM,
  .pin_sscb_sda = SIOD_GPIO_NUM,
  .pin_sscb_scl = SIOC_GPIO_NUM,
  .pin_d7 = Y9_GPIO_NUM,
  .pin_d6 = Y8_GPIO_NUM,
  .pin_d5 = Y7_GPIO_NUM,
  .pin_d4 = Y6_GPIO_NUM,
  .pin_d3 = Y5_GPIO_NUM,
  .pin_d2 = Y4_GPIO_NUM,
  .pin_d1 = Y3_GPIO_NUM,
  .pin_d0 = Y2_GPIO_NUM,
  .pin_vsync = VSYNC_GPIO_NUM,
  .pin_href = HREF_GPIO_NUM,
  .pin_pclk = PCLK_GPIO_NUM,
  .xclk_freq_hz = 20000000,
  .pixel_format = PIXFORMAT_JPEG,
  .frame_size = FRAMESIZE_QQVGA,   // 🔥 smaller = faster
  .jpeg_quality = 12,
  .fb_count = 1
};

void setup() {
  Serial.begin(115200);

  // Allocate memory ONCE
  snapshot_buf = (uint8_t*)malloc(160 * 120 * 3);

  // NRF init
  SPI.begin(SCK_PIN, MISO_PIN, MOSI_PIN, CSN_PIN);
  radio.begin();
  radio.setPALevel(RF24_PA_LOW);
  radio.openWritingPipe(address);
  radio.stopListening();

  // Camera init
  if (esp_camera_init(&config) != ESP_OK) {
    Serial.println("Camera failed!");
    return;
  }

  Serial.println("System Ready");
}

unsigned long lastSend = 0;

void loop() {

  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    Serial.println("Camera error");
    return;
  }

  // ✅ FIXED BUFFER
  fmt2rgb888(fb->buf, fb->len, PIXFORMAT_JPEG, snapshot_buf);
  esp_camera_fb_return(fb);

  ei::signal_t signal;
  signal.total_length = EI_CLASSIFIER_INPUT_WIDTH * EI_CLASSIFIER_INPUT_HEIGHT;
  signal.get_data = &ei_camera_get_data;

  ei_impulse_result_t result = {0};

  if (run_classifier(&signal, &result, false) != EI_IMPULSE_OK) {
    Serial.println("AI error");
    return;
  }

  bool detected = false;

  for (int i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++) {

    // ✅ Only detect vehicle class
    if (strcmp(ei_classifier_inferencing_categories[i], "car") == 0 &&
        result.classification[i].value > 0.6) {

      Serial.println("Vehicle Detected");

      detected = true;

      // ✅ Send only once per second
      if (millis() - lastSend > 1000) {
        radio.write("222", 3);
        lastSend = millis();
      }
    }
  }

  if (!detected) {
    Serial.println("No Vehicle");
  }

  delay(200);
}

// Data converter
static int ei_camera_get_data(size_t offset, size_t length, float *out_ptr) {
  size_t pixel_ix = offset * 3;
  for (size_t i = 0; i < length; i++) {
    out_ptr[i] = (snapshot_buf[pixel_ix] << 16) +
                 (snapshot_buf[pixel_ix + 1] << 8) +
                 snapshot_buf[pixel_ix + 2];
    pixel_ix += 3;
  }
  return 0;
}
