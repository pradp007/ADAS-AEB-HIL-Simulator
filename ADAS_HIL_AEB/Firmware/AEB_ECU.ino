#include <SPI.h>
#include <Wire.h>
#include <mcp2515.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

#define LED_BUILTIN_PIN 2
#define LED_BRAKE       12
#define BUZZER          14

MCP2515 mcp2515(5); // CS = GPIO 5
struct can_frame rxMsg;
struct can_frame txMsg;

bool aebLatched = false;
unsigned long lastOledUpdate = 0;
unsigned long rxCount = 0;

void showStatus(const char* line1, const char* line2) {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 16);
  display.println(line1);
  display.setCursor(0, 36);
  display.println(line2);
  display.display();
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_BUILTIN_PIN, OUTPUT);
  pinMode(LED_BRAKE, OUTPUT);
  pinMode(BUZZER, OUTPUT);

  Wire.begin(21, 22);
  display.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  showStatus("1. OLED OK", "2. INIT CAN BUS...");

  SPI.begin(18, 19, 23, 5);
  mcp2515.reset();
  // Change MCP_8MHZ to MCP_16MHZ if your silver crystal says 16.000
  if (mcp2515.setBitrate(CAN_500KBPS, MCP_8MHZ) != MCP2515::ERROR_OK) {
    showStatus("ERROR: MCP2515 FAIL!", "Check 5V VIN & SPI");
    while (1) delay(100);
  }
  mcp2515.setNormalMode();
  showStatus("CAN BUS READY!", "Waiting Node 1...");
}

void updateOLED(float signedSpeedKmh, float dist, uint8_t state) {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);

  // Top Telemetry Row: Gear + Speed (Forward & Reverse) + Radar Distance
  char gearChar = (signedSpeedKmh < -0.5) ? 'R' : 'D';
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.printf("[%c] SPD: %.0f km/h", gearChar, fabs(signedSpeedKmh));
  display.setCursor(0, 12);
  display.printf("DIST: %.1f m", dist);
  display.drawLine(0, 23, 127, 23, SSD1306_WHITE);

  // Bottom Status Banner
  if (state == 2) {
    display.fillRect(0, 27, 128, 37, SSD1306_WHITE);
    display.setTextColor(SSD1306_BLACK);
    display.setTextSize(1);
    display.setCursor(14, 32);
    display.println("EMERGENCY BRAKE");
    display.setTextSize(2);
    display.setCursor(22, 44);
    display.println("APPLIED!");
  } 
  else if (state == 1) {
    display.setTextSize(2);
    display.setCursor(18, 30);
    display.println("WARNING!");
    display.setTextSize(1);
    display.setCursor(12, 50);
    display.printf("OBSTACLE AT %.1fm", dist);
  } 
  else {
    display.setTextSize(2);
    display.setCursor(16, 35);
    display.println("ADAS OK");
  }

  display.display();
}

void loop() {
  if (mcp2515.readMessage(&rxMsg) == MCP2515::ERROR_OK) {
    if (rxMsg.can_id == 0x101) {
      rxCount++;
      // Unpack signed 16-bit speed (+ = Forward, - = Reverse)
      float egoSpeed = ((int16_t)((rxMsg.data[0] << 8) | rxMsg.data[1])) / 100.0;
      float dist     = ((rxMsg.data[2] << 8) | rxMsg.data[3]) / 100.0;
      float relVel   = ((int16_t)((rxMsg.data[4] << 8) | rxMsg.data[5])) / 100.0;

      float ttc = (relVel > 0.2) ? (dist / relVel) : 99.0;
      float stoppingDist = (egoSpeed * egoSpeed) / (2.0 * 8.0);

      // Auto-release AEB latch if pedestrian clears road OR car comes to standstill
      if (aebLatched && (dist > stoppingDist + 12.0 || egoSpeed <= 0.1)) {
        aebLatched = false;
      }

      uint8_t brakePct = 0;
      uint8_t state = 0; // 0=Safe, 1=FCW Warning, 2=AEB Braking

      // Reverse (egoSpeed < 0) and slow crawl (<= 2.8 m/s) automatically skip AEB
      bool allowManeuver = !aebLatched && (egoSpeed <= 2.8);

      if (!allowManeuver && dist < 48.0) {
        if (aebLatched || ttc < 1.35 || dist <= stoppingDist + 4.0) {
          aebLatched = true;
          state = 2;
          brakePct = 100;
          digitalWrite(LED_BRAKE, HIGH);
          digitalWrite(LED_BUILTIN_PIN, HIGH);
          tone(BUZZER, 2800); // Continuous 2.8 kHz emergency alarm
        } 
        else if (ttc < 2.4 || dist <= stoppingDist + 10.0) {
          state = 1;
          brakePct = 25;
          bool flash = (millis() / 120) % 2;
          digitalWrite(LED_BRAKE, flash);
          digitalWrite(LED_BUILTIN_PIN, flash);
          if (flash) tone(BUZZER, 1800); // Rapid 1.8 kHz warning beep
          else noTone(BUZZER);
        }
      }

      if (state == 0) {
        digitalWrite(LED_BRAKE, LOW);
        digitalWrite(LED_BUILTIN_PIN, LOW);
        noTone(BUZZER);
      }

      // Broadcast Brake Command back over CAN Bus (ID 0x201)
      txMsg.can_id  = 0x201;
      txMsg.can_dlc = 2;
      txMsg.data[0] = brakePct;
      txMsg.data[1] = state;
      mcp2515.sendMessage(&txMsg);

      // Refresh OLED at 10 Hz (every 100 ms)
      if (millis() - lastOledUpdate >= 100) {
        lastOledUpdate = millis();
        updateOLED(egoSpeed * 3.6, dist, state);
      }
    }
  }
}
