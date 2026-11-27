// ---------------------------------------------------------------
//  Test heartbeat MAVLink : ESP32 <-> Pixhawk (TELEM2)
//  - Envoie un HEARTBEAT chaque seconde
//  - Affiche les octets recus et les heartbeats recus
// ---------------------------------------------------------------
#include <Arduino.h>
#include <HardwareSerial.h>
#include <MAVLink.h>

#define PIXHAWK_RX_PIN  21      // RX ESP32 <- TX Pixhawk
#define PIXHAWK_TX_PIN  22      // TX ESP32 -> RX Pixhawk
#define PIXHAWK_BAUD    57600

#define OUR_SYSID       200     // visible comme "Vehicle 200" dans Mission Planner
#define OUR_COMPID      MAV_COMP_ID_ONBOARD_COMPUTER   // 191

HardwareSerial& pix = Serial2;

static uint32_t lastTx = 0;
static uint32_t lastPrint = 0;
static uint32_t nbBytes = 0;
static uint32_t nbHeartbeatsRx = 0;

void sendHeartbeat() {
  mavlink_message_t msg;
  uint8_t buf[MAVLINK_MAX_PACKET_LEN];

  mavlink_msg_heartbeat_pack(OUR_SYSID, OUR_COMPID, &msg,
                             MAV_TYPE_ONBOARD_CONTROLLER,
                             MAV_AUTOPILOT_INVALID,
                             0, 0, MAV_STATE_ACTIVE);

  uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
  pix.write(buf, len);
  Serial.println("TX heartbeat");
}

void setup() {
  Serial.begin(115200);                 // logs USB
  delay(500);
  pix.setRxBufferSize(1024);            // AVANT begin()
  pix.begin(PIXHAWK_BAUD, SERIAL_8N1, PIXHAWK_RX_PIN, PIXHAWK_TX_PIN);
  Serial.println("Test heartbeat demarre");
}

void loop() {
  uint32_t now = millis();

  // 1) Emission du heartbeat a 1 Hz
  if (now - lastTx >= 1000) {
    lastTx = now;
    sendHeartbeat();
  }

  // 2) Reception et decodage
  mavlink_message_t msg;
  mavlink_status_t status;
  while (pix.available()) {
    uint8_t c = pix.read();
    nbBytes++;
    if (mavlink_parse_char(MAVLINK_COMM_0, c, &msg, &status)) {
      if (msg.msgid == MAVLINK_MSG_ID_HEARTBEAT) {
        mavlink_heartbeat_t hb;
        mavlink_msg_heartbeat_decode(&msg, &hb);
        nbHeartbeatsRx++;
        Serial.printf("RX HEARTBEAT sys=%u comp=%u autopilot=%u type=%u\n",
                      msg.sysid, msg.compid, hb.autopilot, hb.type);
      }
    }
  }

  // 3) Resume chaque seconde
  if (now - lastPrint >= 1000) {
    lastPrint = now;
    Serial.printf("-> octets recus: %lu | heartbeats recus: %lu\n",
                  nbBytes, nbHeartbeatsRx);
  }
}