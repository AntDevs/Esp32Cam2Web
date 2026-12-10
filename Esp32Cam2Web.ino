#include <Arduino.h>
#include "esp_camera.h"
#include <WiFi.h>
#include <ESPmDNS.h>
#include "CamConfig.h"
#include "esp_log.h" // для управления системными логами драйвера

// ===========================
// Select camera model in board_config.h
// ===========================
#include "board_config.h"

// ===========================
// Enter your default WiFi credentials
// http://esp32-pigeon-cam.local
// ===========================
const char *ssid = "MyHome_555";
const char *password = "anton123";
const char *dns_cam = "esp32-pigeon-cam";

const char *ap_ssid = "Door-Setup";
const char *ap_pass = "12345678";

// Таймауты сторожа Wi-Fi (см. loop)
const uint32_t AP_FALLBACK_RETRY_MS = 5UL * 60UL * 1000UL;  // в режиме AP без клиентов — перезагрузка и повторная попытка подключиться к роутеру
const uint32_t STA_LOST_RESTART_MS = 5UL * 60UL * 1000UL;   // связь с роутером потеряна дольше этого времени — перезагрузка

bool apFallbackMode = false;
uint32_t apModeSince = 0;
bool staLost = false;
uint32_t staLostSince = 0;

void startCameraServer();
void setupLedFlash();

static void restartAfterDelay(const char *reason, uint32_t delay_ms) {
  Serial.printf("[EXIT ERROR] %s | restarting in %lu ms\n", reason, (unsigned long)delay_ms);
  delay(delay_ms);
  ESP.restart();
}

// Подключение к сети в режиме STA с ожиданием до 15 секунд
static bool connectWiFi(const String &net_ssid, const String &net_pass) {
  WiFi.disconnect(false, true);  // сбросить прошлую попытку и её сохранённую конфигурацию
  delay(100);
  WiFi.begin(net_ssid.c_str(), net_pass.c_str());
  WiFi.setTxPower(WIFI_POWER_19_5dBm);
  WiFi.setSleep(false);

  int attempts = 0;
  // Используем классический надежный delay
  while (WiFi.status() != WL_CONNECTED && attempts < 30) {
    delay(500);
    Serial.print(".");
    attempts++;
  }
  Serial.println("");
  return WiFi.status() == WL_CONNECTED;
}

void setup() {
  Serial.begin(115200);
  Serial.setDebugOutput(true);
  Serial.println();

  // [ENTER TRACE]
  Serial.println("[ENTER] setup | params: none");

  // =========================================================
  // 1. ИНИЦИАЛИЗАЦИЯ КАМЕРЫ
  // =========================================================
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
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.frame_size = FRAMESIZE_UXGA;
  config.pixel_format = PIXFORMAT_JPEG;
  config.grab_mode = CAMERA_GRAB_LATEST;
  config.fb_location = CAMERA_FB_IN_PSRAM;
  config.jpeg_quality = 12;
  config.fb_count = 1;

  if (config.pixel_format == PIXFORMAT_JPEG) {
    if (psramFound()) {
      config.frame_size = FRAMESIZE_SVGA;
      config.jpeg_quality = 10;
      config.fb_count = 2;
      config.grab_mode = CAMERA_GRAB_LATEST;
    } else {
      config.frame_size = FRAMESIZE_VGA;
      config.fb_location = CAMERA_FB_IN_DRAM;
      // С одним буфером в DRAM режим LATEST бесполезен — берём штатный режим драйвера
      config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
    }
  } else {
    config.frame_size = FRAMESIZE_UXGA;
#if CONFIG_IDF_TARGET_ESP32S3
    config.fb_count = 2;
#endif
  }

#if defined(CAMERA_MODEL_ESP_EYE)
  pinMode(13, INPUT_PULLUP);
  pinMode(14, INPUT_PULLUP);
#endif

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    // Без камеры устройство бесполезно, а Wi-Fi ещё не поднят — до него не достучаться.
    // Сбои инициализации на ESP32-CAM обычно временные (просадка питания, шлейф),
    // поэтому перезагружаемся и пробуем снова, а не висим молча.
    Serial.printf("Camera init failed with error 0x%x\n", err);
    restartAfterDelay("esp_camera_init failed", 5000);
  }

  sensor_t *s = esp_camera_sensor_get();
  camConfig.loadCameraSettings(s);
  Serial.println("[TRACE] CamConfig loadCameraSettings completed");

  if (s->id.PID == OV3660_PID) {
    s->set_vflip(s, 1);
    s->set_brightness(s, 1);
    s->set_saturation(s, -2);
  }

#if defined(CAMERA_MODEL_M5STACK_WIDE) || defined(CAMERA_MODEL_M5STACK_ESP32CAM)
  s->set_vflip(s, 1);
  s->set_hmirror(s, 1);
#endif

#if defined(CAMERA_MODEL_ESP32S3_EYE)
  s->set_vflip(s, 1);
#endif

#if defined(LED_GPIO_NUM)
  setupLedFlash();
#endif

  // =========================================================
  // 2. ОТКЛЮЧЕНИЕ СИСТЕМНОГО СПАМА (Аппаратная маскировка)
  // =========================================================
  // Глушим логи драйвера камеры, чтобы переполнение буфера
  // обрабатывалось в фоне тихо и не вешало систему.
  esp_log_level_set("cam_hal", ESP_LOG_ERROR);

  // =========================================================
  // 3. ИНИЦИАЛИЗАЦИЯ WI-FI С ТАЙМАУТОМ И ТОЧКОЙ ДОСТУПА
  // =========================================================
  String current_ssid = camConfig.getWiFiSSID(ssid);
  String current_pass = camConfig.getWiFiPassword(password);

  // Пароль в лог не выводим
  Serial.printf("[TRACE] WiFi connecting | target_ssid: %s\n", current_ssid.c_str());

  WiFi.setHostname(dns_cam);
  // Начинаем только с WIFI_STA (как в вашем рабочем коде)
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);

  bool connected = connectWiFi(current_ssid, current_pass);

  // Сохранённая через /set_wifi сеть недоступна — пробуем сеть по умолчанию из кода
  if (!connected && current_ssid != ssid) {
    Serial.printf("[TRACE] WiFi failed for %s, trying default | target_ssid: %s\n", current_ssid.c_str(), ssid);
    connected = connectWiFi(ssid, password);
  }

  IPAddress activeIP;

  if (WiFi.status() == WL_CONNECTED) {
    activeIP = WiFi.localIP();
    Serial.printf("[TRACE] WiFi connected | connected_ssid: %s, IP: %s\n", WiFi.SSID().c_str(), activeIP.toString().c_str());
  } else {
    Serial.println("[TRACE] WiFi connection failed! Starting Access Point...");
    // Включаем точку доступа только если не удалось подключиться.
    // Через AP_FALLBACK_RETRY_MS без клиентов устройство перезагрузится и
    // снова попробует подключиться к роутеру (см. loop).
    WiFi.mode(WIFI_AP);
    WiFi.softAP(ap_ssid, ap_pass);
    activeIP = WiFi.softAPIP();
    apFallbackMode = true;
    apModeSince = millis();
    Serial.printf("[TRACE] AP Started | connected_ssid: %s (AP Mode), IP: %s\n", ap_ssid, activeIP.toString().c_str());
  }

  // Возвращаем штатные логи камеры (если нужно видеть другие предупреждения)
  esp_log_level_set("cam_hal", ESP_LOG_WARN);

  // =========================================================
  // 4. ЗАПУСК СЕРВЕРОВ
  // =========================================================
  if (MDNS.begin(dns_cam)) {
    MDNS.addService("http", "tcp", 80);
    Serial.printf("[TRACE] mDNS responder started: http://%s.local\n", dns_cam);
  } else {
    Serial.println("[TRACE] Error setting up MDNS responder!");
  }

  startCameraServer();

  Serial.println("==================================================");
  Serial.printf("[TRACE] Admin Panel Link: http://%s/\n", activeIP.toString().c_str());
  Serial.printf("[TRACE] Admin Panel mDNS: http://%s.local/\n", dns_cam);
  Serial.printf("[TRACE] Streaming Link:   http://%s:81/stream\n", activeIP.toString().c_str());
  Serial.printf("[TRACE] Streaming mDNS:   http://%s.local:81/stream\n", dns_cam);
  Serial.println("==================================================");

  // [EXIT TRACE]
  Serial.println("[EXIT] setup | return: void");
}

void loop() {
  // Сторож Wi-Fi: камера обычно стоит без присмотра, поэтому
  // она должна сама восстанавливаться после пропадания роутера.
  uint32_t now = millis();

  if (apFallbackMode) {
    // Типичный сценарий: после отключения света ESP32 загружается быстрее роутера
    // и навсегда остаётся в режиме точки доступа. Если к AP никто не подключён —
    // периодически перезагружаемся и пробуем роутер снова.
    if (WiFi.softAPgetStationNum() > 0) {
      apModeSince = now;
    } else if (now - apModeSince > AP_FALLBACK_RETRY_MS) {
      restartAfterDelay("AP fallback timeout, retrying STA", 100);
    }
  } else if (WiFi.status() == WL_CONNECTED) {
    staLost = false;
  } else if (!staLost) {
    staLost = true;
    staLostSince = now;
    Serial.println("[TRACE] WiFi connection lost, waiting for auto-reconnect...");
  } else if (now - staLostSince > STA_LOST_RESTART_MS) {
    restartAfterDelay("WiFi lost for too long", 100);
  }

  delay(1000);
}
