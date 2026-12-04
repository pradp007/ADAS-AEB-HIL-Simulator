#include <SPI.h>
#include <mcp2515.h>

MCP2515 mcp2515(5); // CS = GPIO 5
struct can_frame txMsg;
struct can_frame rxMsg;

char serialBuf[64];
uint8_t bufIdx = 0;

void setup() {
  Serial.begin(115200);
  SPI.begin(18, 19, 23, 5);
  mcp2515.reset();
  // Change MCP_8MHZ to MCP_16MHZ if your silver crystal says 16.000
  mcp2515.setBitrate(CAN_500KBPS, MCP_8MHZ);
  mcp2515.setNormalMode();
}

void loop() {
  // 1. Non-blocking USB Serial Reader (Unity -> ESP32 #1 -> CAN 0x101)
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (bufIdx > 0) {
        serialBuf[bufIdx] = '\0';
        float speed = 0, dist = 0, relVel = 0;
        if (sscanf(serialBuf, "S:%f,D:%f,V:%f", &speed, &dist, &relVel) == 3) {
          int16_t  s_cm = (int16_t)(speed * 100);
          uint16_t d_cm = (uint16_t)(dist * 100);
          int16_t  v_cm = (int16_t)(relVel * 100);

          txMsg.can_id  = 0x101;
          txMsg.can_dlc = 6;
          txMsg.data[0] = (s_cm >> 8) & 0xFF;
          txMsg.data[1] = s_cm & 0xFF;
          txMsg.data[2] = (d_cm >> 8) & 0xFF;
          txMsg.data[3] = d_cm & 0xFF;
          txMsg.data[4] = (v_cm >> 8) & 0xFF;
          txMsg.data[5] = v_cm & 0xFF;
          mcp2515.sendMessage(&txMsg);
        }
        bufIdx = 0;
      }
    } else if (bufIdx < sizeof(serialBuf) - 1) {
      serialBuf[bufIdx++] = c;
    }
  }

  // 2. Instant Return CAN Reader (CAN 0x201 -> ESP32 #1 -> Unity USB)
  if (mcp2515.readMessage(&rxMsg) == MCP2515::ERROR_OK) {
    if (rxMsg.can_id == 0x201 && rxMsg.can_dlc >= 2) {
      uint8_t brakePct = rxMsg.data[0];
      uint8_t state    = rxMsg.data[1];
      Serial.printf("B:%.2f,ST:%d\n", brakePct / 100.0, state);
    }
  }
}
