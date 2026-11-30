#include <WiFi.h>
#include <esp_now.h>

// CAR ESP32 MAC ADDRESS

uint8_t carMAC[] = {
  0x20, 0x9B, 0xA9, 0x8F, 0xF2, 0x60
};


// Joystick pins
#define THROTTLE_PIN 35
#define STEERING_PIN 32

// Emergency stop push button
#define ESTOP_PIN 23

// Data structure shared with car
typedef struct __attribute__((packed)) {
  int16_t throttle;
  int16_t steering;
  uint8_t estop;
} ControlPacket;

ControlPacket data;

// Read joystick and convert to -255 to +255
int readJoystick(int pin, bool invert) {
  int raw = analogRead(pin);

  int value = map(raw, 0, 4095, -255, 255);

  if (abs(value) < 30) {
    value = 0;
  }

  if (invert) {
    value = -value;
  }

  return constrain(value, -255, 255);
}

void setup() {
  Serial.begin(115200);

  pinMode(ESTOP_PIN, INPUT_PULLUP);

  analogReadResolution(12);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();

  Serial.print("REMOTE MAC: ");
  Serial.println(WiFi.macAddress());

  // Initialize ESP-NOW
  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW initialization failed!");

    while (true) {
      delay(1000);
    }
  }

  // Add car as peer
  esp_now_peer_info_t peer = {};

  memcpy(peer.peer_addr, carMAC, 6);

  peer.channel = 0;
  peer.encrypt = false;

  if (esp_now_add_peer(&peer) != ESP_OK) {
    Serial.println("Failed to add car ESP32!");

    while (true) {
      delay(1000);
    }
  }

  Serial.println("REMOTE TRANSMITTER READY!");
}

void loop() {
  // Read throttle joystick
  data.throttle = readJoystick(THROTTLE_PIN, true);

  // Read steering joystick
  data.steering = readJoystick(STEERING_PIN, false);

  // Emergency button pressed = 1
  data.estop = (digitalRead(ESTOP_PIN) == LOW);

  // Send data to car
  esp_err_t result = esp_now_send(
    carMAC,
    (uint8_t *)&data,
    sizeof(data)
  );

  if (result != ESP_OK) {
    Serial.println("Transmission error!");
  }

  delay(20);
}
