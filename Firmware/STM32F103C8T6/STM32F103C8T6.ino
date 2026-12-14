/*
  INDUSTRIAL SAFETY & MONITORING SYSTEM
  Main controller: STM32F103C8T6 (Blue Pill)
  IDE: Arduino IDE
  Programmer: ST-LINK V2

  UART1 binary telemetry to ESP32-CAM:
    PA9  -> ESP32-CAM GPIO13 (RX)
    PA10 <- ESP32-CAM GPIO14 (TX)
    GND  -> GND

  Packet (packed, 13 bytes):
    0xAA | float temperature | float humidity | uint16 MQ2 ADC |
    uint8 flags | uint8 XOR checksum

  flags:
    bit 0 = gas detected
    bit 1 = flame detected
    bit 2 = surface moisture detected
    bit 3 = relay 1 ON
    bit 4 = relay 2 ON
    bit 5 = buzzer ON
    bit 6 = MANUAL mode (0=AUTO, 1=MANUAL)

  ESP32-CAM sends text commands to STM32:
    MODE=AUTO
    MODE=MANUAL
    R2=1
    R2=0
*/

#include <Arduino.h>
#include <DHT.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// -------------------- PIN CONFIGURATION --------------------
#define DHT_PIN             PA0
#define DHT_TYPE            DHT11

#define MQ2_PIN             PA1
#define FLAME_PIN           PA2

#define RELAY1_PIN          PA3
#define RELAY2_PIN          PA4
#define BUZZER_PIN          PA5

#define MOISTURE_PIN        PA7

#define GREEN_LED_PIN       PB0
#define RED_LED_PIN         PB1

#define OLED_SCL_PIN        PB6
#define OLED_SDA_PIN        PB7

// -------------------- MODULE LOGIC --------------------
// Verify these levels against your actual modules.
#define FLAME_ACTIVE_LEVEL      LOW
#define MOISTURE_ACTIVE_LEVEL   LOW
#define RELAY_ON_LEVEL          LOW
#define BUZZER_ON_LEVEL         HIGH

// -------------------- SETTINGS --------------------
const uint16_t MQ2_THRESHOLD = 2345;

const float RELAY1_ON_TEMP  = 29.4;
const float RELAY1_OFF_TEMP = 28.9;

const unsigned long DHT_INTERVAL       = 2000;
const unsigned long SENSOR_INTERVAL    = 100;
const unsigned long TELEMETRY_INTERVAL = 250;
const unsigned long OLED_INTERVAL      = 500;
const unsigned long LED_BLINK_INTERVAL = 500;

// -------------------- DEVICES --------------------
DHT dht(DHT_PIN, DHT_TYPE);
Adafruit_SSD1306 display(128, 64, &Wire, -1);

// -------------------- SENSOR / SYSTEM DATA --------------------
float temperature = 0.0f;
float humidity = 0.0f;

bool dhtValid = false;

uint16_t mq2ADC = 0;
bool gasDetected = false;
bool flameDetected = false;
bool moistureDetected = false;

bool relay1State = false;
bool relay2State = false;
bool buzzerState = false;

bool manualMode = false;

bool redBlinkState = false;

unsigned long lastDHTMillis = 0;
unsigned long lastSensorMillis = 0;
unsigned long lastTelemetryMillis = 0;
unsigned long lastOLEDMillis = 0;
unsigned long lastLEDBlinkMillis = 0;

// -------------------- BINARY PACKET --------------------
struct __attribute__((packed)) SensorPacket {
  uint8_t startMarker;
  float temperature;
  float humidity;
  uint16_t mq2ADC;
  uint8_t flags;
  uint8_t checksum;
};

static_assert(sizeof(SensorPacket) == 13,
              "Unexpected SensorPacket size");

// -------------------- OUTPUT HELPERS --------------------
void writeRelay(uint8_t pin, bool on) {
  digitalWrite(pin, on ? RELAY_ON_LEVEL : !RELAY_ON_LEVEL);
}

void updateOutputs() {
  // Relay 1: temperature control with hysteresis.
  if (dhtValid) {
    if (temperature >= RELAY1_ON_TEMP) {
      relay1State = true;
    } else if (temperature <= RELAY1_OFF_TEMP) {
      relay1State = false;
    }
  }

  // Relay 2: automatic flame response or manual dashboard command.
  if (!manualMode) {
    relay2State = flameDetected;
  }

  buzzerState = flameDetected;

  writeRelay(RELAY1_PIN, relay1State);
  writeRelay(RELAY2_PIN, relay2State);

  digitalWrite(BUZZER_PIN,
               buzzerState ? BUZZER_ON_LEVEL : !BUZZER_ON_LEVEL);
}

void updatePhysicalLEDs() {
  // Red LED blinks during flame detection.
  if (flameDetected) {
    if (millis() - lastLEDBlinkMillis >= LED_BLINK_INTERVAL) {
      lastLEDBlinkMillis = millis();
      redBlinkState = !redBlinkState;
    }

    digitalWrite(RED_LED_PIN, redBlinkState ? HIGH : LOW);
    digitalWrite(GREEN_LED_PIN, LOW);
  } else if (gasDetected) {
    digitalWrite(RED_LED_PIN, LOW);
    digitalWrite(GREEN_LED_PIN, LOW);
  } else {
    digitalWrite(RED_LED_PIN, LOW);
    digitalWrite(GREEN_LED_PIN, HIGH);
    redBlinkState = false;
  }
}

// -------------------- SENSOR READING --------------------
void readSensors() {
  unsigned long now = millis();

  if (now - lastDHTMillis >= DHT_INTERVAL) {
    lastDHTMillis = now;

    float newHumidity = dht.readHumidity();
    float newTemperature = dht.readTemperature();

    if (!isnan(newHumidity) && !isnan(newTemperature)) {
      humidity = newHumidity;
      temperature = newTemperature;
      dhtValid = true;
    } else {
      dhtValid = false;
      Serial.println("DHT11 read failed");
    }
  }

  if (now - lastSensorMillis >= SENSOR_INTERVAL) {
    lastSensorMillis = now;

    mq2ADC = (uint16_t)analogRead(MQ2_PIN);
    gasDetected = (mq2ADC > MQ2_THRESHOLD);

    flameDetected =
      (digitalRead(FLAME_PIN) == FLAME_ACTIVE_LEVEL);

    moistureDetected =
      (digitalRead(MOISTURE_PIN) == MOISTURE_ACTIVE_LEVEL);
  }
}

// -------------------- UART BINARY TELEMETRY --------------------
void sendTelemetry() {
  uint8_t flags = 0;

  if (gasDetected)      flags |= (1 << 0);
  if (flameDetected)    flags |= (1 << 1);
  if (moistureDetected) flags |= (1 << 2);
  if (relay1State)      flags |= (1 << 3);
  if (relay2State)      flags |= (1 << 4);
  if (buzzerState)      flags |= (1 << 5);
  if (manualMode)       flags |= (1 << 6);

  SensorPacket packet;

  packet.startMarker = 0xAA;
  packet.temperature = dhtValid ? temperature : -127.0f;
  packet.humidity = dhtValid ? humidity : -1.0f;
  packet.mq2ADC = mq2ADC;
  packet.flags = flags;

  packet.checksum = 0;
  const uint8_t *bytes = (const uint8_t *)&packet;

  for (size_t i = 0; i < sizeof(SensorPacket) - 1; i++) {
    packet.checksum ^= bytes[i];
  }

  Serial1.write((const uint8_t *)&packet, sizeof(packet));
}

// -------------------- RECEIVE DASHBOARD COMMANDS --------------------
String commandBuffer;

void processCommand(String command) {
  command.trim();
  command.toUpperCase();

  if (command == "MODE=AUTO") {
    manualMode = false;
    Serial.println("Dashboard command: AUTO mode");
  }
  else if (command == "MODE=MANUAL") {
    manualMode = true;
    Serial.println("Dashboard command: MANUAL mode");
  }
  else if (command == "R2=1") {
    if (manualMode) {
      relay2State = true;
      Serial.println("Dashboard command: Relay 2 ON");
    }
  }
  else if (command == "R2=0") {
    if (manualMode) {
      relay2State = false;
      Serial.println("Dashboard command: Relay 2 OFF");
    }
  }
}

void readDashboardCommands() {
  while (Serial1.available()) {
    char c = (char)Serial1.read();

    if (c == '\n') {
      if (commandBuffer.length() > 0) {
        processCommand(commandBuffer);
        commandBuffer = "";
      }
    }
    else if (c != '\r') {
      if (commandBuffer.length() < 40) {
        commandBuffer += c;
      } else {
        commandBuffer = "";
      }
    }
  }
}

// -------------------- OLED --------------------
void updateOLED() {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);

  display.setTextSize(1);
  display.setCursor(0, 0);
  display.println(F("INDUSTRIAL MONITOR"));

  display.drawLine(0, 10, 127, 10, SSD1306_WHITE);

  display.setCursor(0, 14);
  display.print(F("TEMP: "));
  if (dhtValid) {
    display.print(temperature, 1);
    display.println(F(" C"));
  } else {
    display.println(F("SENSOR ERROR"));
  }

  display.setCursor(0, 25);
  display.print(F("HUM : "));
  if (dhtValid) {
    display.print(humidity, 1);
    display.println(F(" %"));
  } else {
    display.println(F("--"));
  }

  display.setCursor(0, 36);
  display.print(F("GAS : "));
  display.println(gasDetected ? F("DETECTED") : F("NORMAL"));

  display.setCursor(0, 47);
  display.print(F("FLAME: "));
  display.println(flameDetected ? F("DETECTED") : F("CLEAR"));

  display.setCursor(0, 57);
  display.print(F("MOISTURE: "));
  display.print(moistureDetected ? F("DETECTED") : F("DRY"));

  display.display();
}

// -------------------- SETUP --------------------
void setup() {
  Serial.begin(115200);
  Serial1.begin(115200);

  pinMode(MQ2_PIN, INPUT_ANALOG);
  pinMode(FLAME_PIN, INPUT_PULLUP);
  pinMode(MOISTURE_PIN, INPUT_PULLUP);

  pinMode(RELAY1_PIN, OUTPUT);
  pinMode(RELAY2_PIN, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);

  pinMode(GREEN_LED_PIN, OUTPUT);
  pinMode(RED_LED_PIN, OUTPUT);

  writeRelay(RELAY1_PIN, false);
  writeRelay(RELAY2_PIN, false);
  digitalWrite(BUZZER_PIN, !BUZZER_ON_LEVEL);
  digitalWrite(GREEN_LED_PIN, LOW);
  digitalWrite(RED_LED_PIN, LOW);

  analogReadResolution(12);

  dht.begin();

  Wire.setSCL(OLED_SCL_PIN);
  Wire.setSDA(OLED_SDA_PIN);
  Wire.begin();

  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println("OLED initialization failed");
  } else {
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 0);
    display.println(F("INDUSTRIAL SYSTEM"));
    display.println(F("Starting..."));
    display.display();
  }

  // Take an initial DHT reading immediately.
  float h = dht.readHumidity();
  float t = dht.readTemperature();

  if (!isnan(h) && !isnan(t)) {
    humidity = h;
    temperature = t;
    dhtValid = true;
  }

  lastDHTMillis = millis();
  lastSensorMillis = millis();

  Serial.println("STM32 Industrial Monitoring System started");
}

void loop() {
  readDashboardCommands();
  readSensors();

  updateOutputs();
  updatePhysicalLEDs();

  unsigned long now = millis();

  if (now - lastTelemetryMillis >= TELEMETRY_INTERVAL) {
    lastTelemetryMillis = now;
    sendTelemetry();
  }

  if (now - lastOLEDMillis >= OLED_INTERVAL) {
    lastOLEDMillis = now;
    updateOLED();
  }
}
