
#include <WiFi.h>
#include <esp_now.h>

// REMOTE ESP32 MAC ADDRESS
uint8_t remoteMAC[] = {
  0xEC, 0xC9, 0xFF, 0x78, 0x38, 0xDC
};

// LEFT BTS7960
#define LEFT_RPWM 25
#define LEFT_LPWM 26
#define LEFT_REN  27
#define LEFT_LEN  14

// RIGHT BTS7960
#define RIGHT_RPWM 18
#define RIGHT_LPWM 19
#define RIGHT_REN  23
#define RIGHT_LEN  22

// PWM settings
#define PWM_FREQ 1000
#define PWM_RES 8

// PWM channels
#define LEFT_R_CH  0
#define LEFT_L_CH  1
#define RIGHT_R_CH 2
#define RIGHT_L_CH 3

// Data structure shared with remote
typedef struct __attribute__((packed)) {
  int16_t throttle;
  int16_t steering;
  uint8_t estop;
} ControlPacket;

ControlPacket receivedData;

portMUX_TYPE dataMux = portMUX_INITIALIZER_UNLOCKED;

unsigned long lastPacketTime = 0;
bool receivedFirstPacket = false;

// Stop motors and disable drivers
void stopMotors() {
  ledcWrite(LEFT_R_CH, 0);
  ledcWrite(LEFT_L_CH, 0);

  ledcWrite(RIGHT_R_CH, 0);
  ledcWrite(RIGHT_L_CH, 0);

  digitalWrite(LEFT_REN, LOW);
  digitalWrite(LEFT_LEN, LOW);

  digitalWrite(RIGHT_REN, LOW);
  digitalWrite(RIGHT_LEN, LOW);
}

// Control one motor group
void setMotor(int channelR, int channelL, int speed) {
  speed = constrain(speed, -255, 255);

  if (speed > 0) {
    ledcWrite(channelR, speed);
    ledcWrite(channelL, 0);
  }
  else if (speed < 0) {
    ledcWrite(channelR, 0);
    ledcWrite(channelL, -speed);
  }
  else {
    ledcWrite(channelR, 0);
    ledcWrite(channelL, 0);
  }
}

// ESP-NOW callback for ESP32 Core 2.0.11
void onDataReceived(
  const uint8_t *mac,
  const uint8_t *incomingData,
  int len
) {
  // Accept only our remote
  if (memcmp(mac, remoteMAC, 6) != 0) {
    return;
  }

  // Check packet length
  if (len != sizeof(ControlPacket)) {
    return;
  }

  portENTER_CRITICAL(&dataMux);

  memcpy(&receivedData, incomingData, sizeof(receivedData));

  lastPacketTime = millis();
  receivedFirstPacket = true;

  portEXIT_CRITICAL(&dataMux);
}

void setup() {
  Serial.begin(115200);

  // Configure driver enable pins
  pinMode(LEFT_REN, OUTPUT);
  pinMode(LEFT_LEN, OUTPUT);

  pinMode(RIGHT_REN, OUTPUT);
  pinMode(RIGHT_LEN, OUTPUT);

  // Keep drivers disabled during startup
  digitalWrite(LEFT_REN, LOW);
  digitalWrite(LEFT_LEN, LOW);

  digitalWrite(RIGHT_REN, LOW);
  digitalWrite(RIGHT_LEN, LOW);

  // Configure PWM channels
  ledcSetup(LEFT_R_CH, PWM_FREQ, PWM_RES);
  ledcSetup(LEFT_L_CH, PWM_FREQ, PWM_RES);

  ledcSetup(RIGHT_R_CH, PWM_FREQ, PWM_RES);
  ledcSetup(RIGHT_L_CH, PWM_FREQ, PWM_RES);

  // Attach PWM pins
  ledcAttachPin(LEFT_RPWM, LEFT_R_CH);
  ledcAttachPin(LEFT_LPWM, LEFT_L_CH);

  ledcAttachPin(RIGHT_RPWM, RIGHT_R_CH);
  ledcAttachPin(RIGHT_LPWM, RIGHT_L_CH);

  stopMotors();

  // Initialize WiFi
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();

  Serial.print("CAR MAC: ");
  Serial.println(WiFi.macAddress());

  // Initialize ESP-NOW
  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW initialization failed!");

    while (true) {
      stopMotors();
      delay(1000);
    }
  }

  // Register receive callback
  esp_now_register_recv_cb(onDataReceived);

  Serial.println("CAR RECEIVER READY!");
}

void loop() {
  ControlPacket localData;

  unsigned long packetTime;
  bool packetReceived;

  // Safely copy received data
  portENTER_CRITICAL(&dataMux);

  localData = receivedData;
  packetTime = lastPacketTime;
  packetReceived = receivedFirstPacket;

  portEXIT_CRITICAL(&dataMux);

  // Failsafe: stop if remote signal is lost
  if (!packetReceived || millis() - packetTime > 500) {
    stopMotors();
    return;
  }

  // Emergency stop
  if (localData.estop == 1) {
    stopMotors();
    return;
  }

  // Enable drivers after valid remote command
  digitalWrite(LEFT_REN, HIGH);
  digitalWrite(LEFT_LEN, HIGH);

  digitalWrite(RIGHT_REN, HIGH);
  digitalWrite(RIGHT_LEN, HIGH);

  // Read joystick values
  int throttle = localData.throttle;
  int steering = localData.steering;

  // Differential steering
  int leftSpeed = throttle + steering;
  int rightSpeed = throttle - steering;

  leftSpeed = constrain(leftSpeed, -255, 255);
  rightSpeed = constrain(rightSpeed, -255, 255);

  // Control left and right motor groups
  setMotor(LEFT_R_CH, LEFT_L_CH, leftSpeed);
  setMotor(RIGHT_R_CH, RIGHT_L_CH, rightSpeed);
}
