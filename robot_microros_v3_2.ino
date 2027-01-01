#include <WiFi.h>
#include <ArduinoOTA.h>
#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <geometry_msgs/msg/twist.h>
#include <std_msgs/msg/int32_multi_array.h>
#include <std_msgs/msg/float32_multi_array.h>
#include "soc/gpio_reg.h"
#include "esp_ota_ops.h"
#include <robot_secrets.h>

char WIFI_SSID[] = ROBOT_WIFI_SSID;
char WIFI_PASS[] = ROBOT_WIFI_PASS;
char AGENT_IP[] = "10.1.1.113";
const uint32_t AGENT_PORT = 8888;
const uint16_t LIDAR_PORT = 20108;
const char* OTA_NAME = "lidarbot";

const int LIDAR_RX = 16;
const int LIDAR_TX = 17;

const int PWMA = 25;
const int AIN1 = 26;
const int AIN2 = 27;
const int STBY = 4;
const int BIN1 = 32;
const int BIN2 = 33;
const int PWMB = 13;

const int ENC_LA = 34;
const int ENC_LB = 35;
const int ENC_RA = 18;
const int ENC_RB = 19;

const float WHEEL_SEP = 0.159f;
const float WHEEL_R = 0.0325f;
const float TPR_L = 3840.0f;
const float TPR_R = 3840.0f;
const float M_PER_TICK_L = 2.0f * PI * WHEEL_R / TPR_L;
const float M_PER_TICK_R = 2.0f * PI * WHEEL_R / TPR_R;

const float V_MAX = 0.40f;
const int DUTY_MIN = 50;
const int DUTY_MAX = 178;
const bool INV_L = true;
const bool INV_R = false;
const bool ENC_INV_L = false;
const bool ENC_INV_R = true;

const float KP = 1.5f;
const float KI = 6.0f;
const float I_MAX = 0.5f / KI;
const float SPEED_ALPHA = 0.4f;
const uint32_t CTRL_MS = 20;

const uint32_t CMD_TIMEOUT = 1000;
const uint32_t PUB_PERIOD = 50;
const uint32_t VALID_AFTER_MS = 15000;
const uint32_t WIFI_TIMEOUT_MS = 20000;

WiFiServer server(LIDAR_PORT);

rcl_subscription_t sub;
rcl_publisher_t pubTicks;
rcl_publisher_t pubDebug;
rcl_publisher_t pubDiag;
geometry_msgs__msg__Twist msg;
std_msgs__msg__Int32MultiArray ticksMsg;
std_msgs__msg__Float32MultiArray debugMsg;
std_msgs__msg__Int32MultiArray diagMsg;
int32_t ticksBuf[2];
float debugBuf[4];
int32_t diagBuf[2];
rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;

enum State { WAITING_AGENT, AGENT_AVAILABLE, AGENT_CONNECTED, AGENT_DISCONNECTED };
State state = WAITING_AGENT;

volatile float cmdV = 0;
volatile float cmdW = 0;
volatile uint32_t lastCmd = 0;
volatile bool rosOk = false;
volatile bool otaActive = false;
volatile uint32_t otaRestartAt = 0;
volatile int32_t ticksL = 0;
volatile int32_t ticksR = 0;
volatile int32_t errL = 0;
volatile int32_t errR = 0;
volatile uint8_t stL = 0;
volatile uint8_t stR = 0;
volatile float tgtL = 0, tgtR = 0, measL = 0, measR = 0;

const uint8_t CMD_STOP[] = {0xA5, 0x25};
const uint8_t CMD_RESET[] = {0xA5, 0x40};

extern "C" bool verifyRollbackLater() { return true; }

static inline int IRAM_ATTR pinLevel(int pin) {
  if (pin < 32) return (REG_READ(GPIO_IN_REG) >> pin) & 1;
  return (REG_READ(GPIO_IN1_REG) >> (pin - 32)) & 1;
}

static const int8_t DRAM_ATTR QDEC[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};

void IRAM_ATTR isrL() {
  uint8_t s = (pinLevel(ENC_LA) << 1) | pinLevel(ENC_LB);
  if (s == stL) return;
  int8_t d = QDEC[(stL << 2) | s];
  if (d == 0) errL++;
  ticksL += d;
  stL = s;
}

void IRAM_ATTR isrR() {
  uint8_t s = (pinLevel(ENC_RA) << 1) | pinLevel(ENC_RB);
  if (s == stR) return;
  int8_t d = QDEC[(stR << 2) | s];
  if (d == 0) errR++;
  ticksR += d;
  stR = s;
}

int32_t encL() {
  int32_t t = ticksL;
  return ENC_INV_L ? -t : t;
}

int32_t encR() {
  int32_t t = ticksR;
  return ENC_INV_R ? -t : t;
}

void pwmInit() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PWMA, 20000, 8);
  ledcAttach(PWMB, 20000, 8);
#else
  ledcSetup(0, 20000, 8);
  ledcAttachPin(PWMA, 0);
  ledcSetup(1, 20000, 8);
  ledcAttachPin(PWMB, 1);
#endif
}

void pwmOut(int pin, int ch, int duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pin, duty);
#else
  ledcWrite(ch, duty);
#endif
}

void motor(int in1, int in2, int pwmPin, int ch, float u, bool inv) {
  if (inv) u = -u;
  if (u > 1.0f) u = 1.0f;
  if (u < -1.0f) u = -1.0f;
  int duty = 0;
  if (fabsf(u) > 0.02f) duty = DUTY_MIN + (int)(fabsf(u) * (DUTY_MAX - DUTY_MIN));
  digitalWrite(in1, u > 0.02f ? HIGH : LOW);
  digitalWrite(in2, u < -0.02f ? HIGH : LOW);
  pwmOut(pwmPin, ch, duty);
}

void output(float uL, float uR) {
  bool on = fabsf(uL) > 0.02f || fabsf(uR) > 0.02f;
  digitalWrite(STBY, on ? HIGH : LOW);
  motor(AIN1, AIN2, PWMA, 0, uL, INV_L);
  motor(BIN1, BIN2, PWMB, 1, uR, INV_R);
}

float piCtrl(float target, float meas, float& integ, float dt) {
  if (fabsf(target) < 0.005f) {
    integ = 0;
    return 0;
  }
  float err = target - meas;
  integ += err * dt;
  if (integ > I_MAX) integ = I_MAX;
  if (integ < -I_MAX) integ = -I_MAX;
  return target / V_MAX + KP * err + KI * integ;
}

void controlTask(void*) {
  TickType_t last = xTaskGetTickCount();
  int32_t prevL = encL();
  int32_t prevR = encR();
  float fL = 0, fR = 0, iL = 0, iR = 0;
  int badL = 0, badR = 0;
  bool fault = false;
  const float dt = CTRL_MS / 1000.0f;
  for (;;) {
    vTaskDelayUntil(&last, pdMS_TO_TICKS(CTRL_MS));
    if (otaActive) {
      output(0, 0);
      iL = 0;
      iR = 0;
      continue;
    }
    int32_t l = encL();
    int32_t r = encR();
    float mL = (l - prevL) * M_PER_TICK_L / dt;
    float mR = (r - prevR) * M_PER_TICK_R / dt;
    prevL = l;
    prevR = r;
    fL = (1.0f - SPEED_ALPHA) * fL + SPEED_ALPHA * mL;
    fR = (1.0f - SPEED_ALPHA) * fR + SPEED_ALPHA * mR;

    float v = 0;
    float w = 0;
    if (rosOk && millis() - lastCmd < CMD_TIMEOUT) {
      v = cmdV;
      w = cmdW;
    }
    float tL = v - w * WHEEL_SEP / 2.0f;
    float tR = v + w * WHEEL_SEP / 2.0f;

    if (fabsf(tL) < 0.005f && fabsf(tR) < 0.005f) {
      fault = false;
      badL = 0;
      badR = 0;
    }
    if (tL * fL < 0 && fabsf(fL) > 0.05f) badL++;
    else badL = 0;
    if (tR * fR < 0 && fabsf(fR) > 0.05f) badR++;
    else badR = 0;
    if (badL > 15 || badR > 15) {
      if (!fault) Serial.println("Blad kierunku kola - stop");
      fault = true;
    }

    if (fault) {
      output(0, 0);
      iL = 0;
      iR = 0;
    } else {
      output(piCtrl(tL, fL, iL, dt), piCtrl(tR, fR, iR, dt));
    }
    tgtL = tL;
    tgtR = tR;
    measL = fL;
    measR = fR;
  }
}

void cmdCallback(const void* m) {
  const geometry_msgs__msg__Twist* t = (const geometry_msgs__msg__Twist*)m;
  cmdV = t->linear.x;
  cmdW = t->angular.z;
  lastCmd = millis();
}

bool createEntities() {
  allocator = rcl_get_default_allocator();
  if (rclc_support_init(&support, 0, NULL, &allocator) != RCL_RET_OK) return false;
  if (rclc_node_init_default(&node, "esp32_robot", "", &support) != RCL_RET_OK) return false;
  if (rclc_subscription_init_default(&sub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "cmd_vel") != RCL_RET_OK) return false;
  if (rclc_publisher_init_best_effort(&pubTicks, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32MultiArray), "wheel_ticks") != RCL_RET_OK) return false;
  if (rclc_publisher_init_best_effort(&pubDebug, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray), "wheel_debug") != RCL_RET_OK) return false;
  if (rclc_publisher_init_best_effort(&pubDiag, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32MultiArray), "enc_diag") != RCL_RET_OK) return false;
  executor = rclc_executor_get_zero_initialized_executor();
  if (rclc_executor_init(&executor, &support.context, 1, &allocator) != RCL_RET_OK) return false;
  if (rclc_executor_add_subscription(&executor, &sub, &msg, &cmdCallback, ON_NEW_DATA) != RCL_RET_OK) return false;
  return true;
}

void destroyEntities() {
  rmw_context_t* ctx = rcl_context_get_rmw_context(&support.context);
  (void)rmw_uros_set_context_entity_destroy_session_timeout(ctx, 0);
  (void)rcl_publisher_fini(&pubDiag, &node);
  (void)rcl_publisher_fini(&pubDebug, &node);
  (void)rcl_publisher_fini(&pubTicks, &node);
  (void)rcl_subscription_fini(&sub, &node);
  (void)rclc_executor_fini(&executor);
  (void)rcl_node_fini(&node);
  (void)rclc_support_fini(&support);
}

void lidarTask(void*) {
  WiFiClient client;
  static uint8_t buf[1024];
  for (;;) {
    if (otaActive) {
      if (client) client.stop();
      vTaskDelay(pdMS_TO_TICKS(100));
      continue;
    }
    if (server.hasClient()) {
      if (client && client.connected()) client.stop();
#if ESP_ARDUINO_VERSION_MAJOR >= 3
      client = server.accept();
#else
      client = server.available();
#endif
      client.setNoDelay(true);
      Serial2.write(CMD_STOP, sizeof(CMD_STOP));
      vTaskDelay(pdMS_TO_TICKS(50));
      while (Serial2.available()) Serial2.read();
      Serial.println("Laptop polaczony z lidarem");
    }
    if (client && client.connected()) {
      while (client.available()) {
        int n = client.read(buf, sizeof(buf));
        if (n > 0) Serial2.write(buf, n);
      }
      size_t n = Serial2.available();
      if (n > 0) {
        if (n > sizeof(buf)) n = sizeof(buf);
        n = Serial2.readBytes(buf, n);
        client.write(buf, n);
      }
    } else {
      while (Serial2.available()) Serial2.read();
    }
    vTaskDelay(1);
  }
}

void otaInit() {
  ArduinoOTA.setHostname(OTA_NAME);
  ArduinoOTA.onStart([]() {
    otaActive = true;
    delay(50);
    digitalWrite(STBY, LOW);
    detachInterrupt(digitalPinToInterrupt(ENC_LA));
    detachInterrupt(digitalPinToInterrupt(ENC_LB));
    detachInterrupt(digitalPinToInterrupt(ENC_RA));
    detachInterrupt(digitalPinToInterrupt(ENC_RB));
    Serial2.write(CMD_STOP, sizeof(CMD_STOP));
    Serial.println("OTA start");
  });
  ArduinoOTA.onEnd([]() {
    Serial.println("OTA koniec");
  });
  ArduinoOTA.onError([](ota_error_t e) {
    Serial.printf("OTA blad %u\n", e);
    otaRestartAt = millis() + 2000;
  });
  ArduinoOTA.begin();
}

void setup() {
  Serial.begin(115200);
  Serial2.setRxBufferSize(8192);
  Serial2.begin(460800, SERIAL_8N1, LIDAR_RX, LIDAR_TX);

  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, LOW);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pwmInit();
  output(0, 0);

  pinMode(ENC_LA, INPUT);
  pinMode(ENC_LB, INPUT);
  pinMode(ENC_RA, INPUT_PULLUP);
  pinMode(ENC_RB, INPUT_PULLUP);
  stL = (pinLevel(ENC_LA) << 1) | pinLevel(ENC_LB);
  stR = (pinLevel(ENC_RA) << 1) | pinLevel(ENC_RB);
  attachInterrupt(digitalPinToInterrupt(ENC_LA), isrL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_LB), isrL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_RA), isrR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_RB), isrR, CHANGE);

  ticksMsg.data.data = ticksBuf;
  ticksMsg.data.size = 2;
  ticksMsg.data.capacity = 2;
  ticksMsg.layout.dim.data = NULL;
  ticksMsg.layout.dim.size = 0;
  ticksMsg.layout.dim.capacity = 0;
  ticksMsg.layout.data_offset = 0;

  debugMsg.data.data = debugBuf;
  debugMsg.data.size = 4;
  debugMsg.data.capacity = 4;
  debugMsg.layout.dim.data = NULL;
  debugMsg.layout.dim.size = 0;
  debugMsg.layout.dim.capacity = 0;
  debugMsg.layout.data_offset = 0;

  diagMsg.data.data = diagBuf;
  diagMsg.data.size = 2;
  diagMsg.data.capacity = 2;
  diagMsg.layout.dim.data = NULL;
  diagMsg.layout.dim.size = 0;
  diagMsg.layout.dim.capacity = 0;
  diagMsg.layout.data_offset = 0;

  Serial2.write(CMD_STOP, sizeof(CMD_STOP));
  delay(10);
  Serial2.write(CMD_RESET, sizeof(CMD_RESET));

  WiFi.mode(WIFI_STA);
  Serial.println("Lacze z WiFi...");
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED) {
    if (millis() - t0 > WIFI_TIMEOUT_MS) {
      Serial.println("Brak WiFi - restart");
      ESP.restart();
    }
    delay(250);
  }
  set_microros_wifi_transports(WIFI_SSID, WIFI_PASS, AGENT_IP, AGENT_PORT);
  WiFi.setSleep(false);
  Serial.printf("IP ESP32: %s\n", WiFi.localIP().toString().c_str());

  otaInit();
  server.begin();
  server.setNoDelay(true);
  xTaskCreatePinnedToCore(lidarTask, "lidar", 8192, NULL, 2, NULL, 1);
  xTaskCreatePinnedToCore(controlTask, "ctrl", 4096, NULL, 3, NULL, 1);
  Serial.println("Czekam na agenta micro-ROS");
}

void loop() {
  ArduinoOTA.handle();
  if (otaActive) {
    if (otaRestartAt && millis() > otaRestartAt) ESP.restart();
    return;
  }

  static bool marked = false;
  if (!marked && millis() > VALID_AFTER_MS) {
    esp_ota_mark_app_valid_cancel_rollback();
    marked = true;
    Serial.println("Program oznaczony jako dobry");
  }

  static uint32_t lastPing = 0;
  static uint32_t lastPub = 0;
  uint32_t now = millis();

  switch (state) {
    case WAITING_AGENT:
      if (now - lastPing > 500) {
        lastPing = now;
        if (rmw_uros_ping_agent(100, 1) == RMW_RET_OK) state = AGENT_AVAILABLE;
      }
      break;
    case AGENT_AVAILABLE:
      if (createEntities()) {
        state = AGENT_CONNECTED;
        rosOk = true;
        Serial.println("micro-ROS polaczony");
      } else {
        destroyEntities();
        state = WAITING_AGENT;
      }
      break;
    case AGENT_CONNECTED:
      if (now - lastPing > 1000) {
        lastPing = now;
        if (rmw_uros_ping_agent(100, 3) != RMW_RET_OK) {
          state = AGENT_DISCONNECTED;
          rosOk = false;
        }
      }
      if (state == AGENT_CONNECTED) {
        rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));
        if (now - lastPub >= PUB_PERIOD) {
          lastPub = now;
          ticksBuf[0] = encL();
          ticksBuf[1] = encR();
          (void)rcl_publish(&pubTicks, &ticksMsg, NULL);
          debugBuf[0] = tgtL;
          debugBuf[1] = measL;
          debugBuf[2] = tgtR;
          debugBuf[3] = measR;
          (void)rcl_publish(&pubDebug, &debugMsg, NULL);
          diagBuf[0] = errL;
          diagBuf[1] = errR;
          (void)rcl_publish(&pubDiag, &diagMsg, NULL);
        }
      }
      break;
    case AGENT_DISCONNECTED:
      destroyEntities();
      rosOk = false;
      cmdV = 0;
      cmdW = 0;
      state = WAITING_AGENT;
      Serial.println("micro-ROS rozlaczony");
      break;
  }
}
