// ================================================================
// Receiver/src/main.cpp
//
// Responsibilities:
//   1. Receive LoRa TelemetryPacket  → validate CRC → emit JSON on USB
//   2. Send ACK back over LoRa for every valid packet
//   3. Accept JSON command lines from USB (Python backend)
//         → encode as CommandPacket → transmit over LoRa
//   4. Emit periodic heartbeat JSON so backend knows receiver is alive
// ================================================================
#include <Arduino.h>
#include <SPI.h>
#include <LoRa.h>
#include <ArduinoJson.h>
#include "receiver_config.h"

// ---- Shared packet definitions (inline copy) -------------------
#pragma pack(push, 1)
struct TelemetryPacket {
    uint16_t magic; uint8_t version; uint8_t mission_id;
    uint8_t  state; uint8_t flags;
    uint32_t seq;   uint32_t uptime_ms;
    float gps_lat; float gps_lon; float gps_alt_m;
    float gps_speed_kmh; float gps_course_deg;
    uint8_t gps_sats; uint8_t gps_fix; uint16_t gps_hdop;
    float ekf_alt_m; float ekf_vel_v_ms; float ekf_vel_h_ms;
    float temperature_c; float pressure_hpa; float humidity_pct;
    float pitch_deg; float roll_deg; float yaw_deg;
    int16_t accel_x_mg; int16_t accel_y_mg; int16_t accel_z_mg;
    int16_t gyro_x_dps10; int16_t gyro_y_dps10; int16_t gyro_z_dps10;
    int8_t rssi; int8_t snr_x4; uint8_t pkt_loss_pct; uint8_t link_quality;
    uint16_t crc16;
};
struct CommandPacket {
    uint16_t magic; uint8_t version; uint8_t mission_id;
    uint32_t seq; uint8_t cmd_id; uint8_t param[3]; uint16_t crc16;
};
struct AckPacket {
    uint16_t magic; uint32_t ack_seq; uint8_t cmd_id;
    uint8_t result; uint16_t crc16;
};
#pragma pack(pop)

static const char* STATE_NAMES[] = {
    "IDLE","READY","ASCENT","APOGEE","DESCENT","LANDED"
};

// ---- CRC -------------------------------------------------------
static uint16_t crc16_ccitt(const uint8_t* d, size_t n) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < n; i++) {
        crc ^= (uint16_t)d[i] << 8;
        for (int b = 0; b < 8; b++)
            crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : (crc << 1);
    }
    return crc;
}

// ---- Stats -----------------------------------------------------
static uint32_t g_rx_total   = 0;
static uint32_t g_rx_crc_err = 0;
static uint32_t g_cmd_seq    = 0;
static int8_t   g_last_rssi  = 0;
static float    g_last_snr   = 0.0f;

// ================================================================
// Send ACK back to flight computer
// ================================================================
static void sendAck(uint32_t pkt_seq) {
    AckPacket ack;
    ack.magic   = 0xACED;
    ack.ack_seq = pkt_seq;
    ack.cmd_id  = 0;
    ack.result  = 0;
    ack.crc16   = crc16_ccitt((const uint8_t*)&ack, sizeof(AckPacket)-2);

    LoRa.beginPacket();
    LoRa.write((const uint8_t*)&ack, sizeof(AckPacket));
    LoRa.endPacket(false);
    LoRa.receive();
}

// ================================================================
// Process received LoRa telemetry packet
// ================================================================
static void processTelemetry(int pktLen) {
    if (pktLen < (int)sizeof(TelemetryPacket)) return;

    uint8_t buf[sizeof(TelemetryPacket)];
    int n = 0;
    while (LoRa.available() && n < (int)sizeof(buf))
        buf[n++] = LoRa.read();

    if (n < (int)sizeof(TelemetryPacket)) return;

    g_last_rssi = (int8_t)LoRa.packetRssi();
    g_last_snr  = LoRa.packetSnr();

    const TelemetryPacket* p = (const TelemetryPacket*)buf;

    // Validate magic
    if (p->magic != 0xCAFE) {
        Serial.println(F("{\"type\":\"err\",\"msg\":\"bad_magic\"}"));
        return;
    }

    // Validate CRC
    uint16_t calc = crc16_ccitt(buf, sizeof(TelemetryPacket) - 2);
    if (calc != p->crc16) {
        g_rx_crc_err++;
        StaticJsonDocument<128> edoc;
        edoc["type"] = "err";
        edoc["msg"]  = "crc_fail";
        edoc["seq"]  = p->seq;
        serializeJson(edoc, Serial);
        Serial.println();
        return;
    }

    // Send ACK
    sendAck(p->seq);
    g_rx_total++;

    // Emit telemetry JSON (newline-delimited)
    StaticJsonDocument<1024> doc;
    doc["type"]  = "telem";
    doc["seq"]   = p->seq;
    doc["ts"]    = p->uptime_ms;
    doc["state"] = (p->state <= 5) ? STATE_NAMES[p->state] : "UNKNOWN";
    doc["state_id"] = p->state;
    doc["flags"] = p->flags;

    JsonObject gps = doc.createNestedObject("gps");
    // Use String for 6dp float precision (ArduinoJson rounds floats)
    gps["lat"]    = serialized(String(p->gps_lat,   6));
    gps["lon"]    = serialized(String(p->gps_lon,   6));
    gps["alt"]    = serialized(String(p->gps_alt_m, 2));
    gps["spd"]    = serialized(String(p->gps_speed_kmh,  1));
    gps["crs"]    = serialized(String(p->gps_course_deg, 1));
    gps["sats"]   = p->gps_sats;
    gps["fix"]    = p->gps_fix;
    gps["hdop"]   = serialized(String(p->gps_hdop / 100.0f, 2));

    JsonObject ekf = doc.createNestedObject("ekf");
    ekf["alt"]  = serialized(String(p->ekf_alt_m,    2));
    ekf["vv"]   = serialized(String(p->ekf_vel_v_ms, 3));
    ekf["vh"]   = serialized(String(p->ekf_vel_h_ms, 3));

    JsonObject env = doc.createNestedObject("env");
    env["temp"] = serialized(String(p->temperature_c, 2));
    env["pres"] = serialized(String(p->pressure_hpa,  2));
    env["hum"]  = serialized(String(p->humidity_pct,  1));

    JsonObject imu = doc.createNestedObject("imu");
    imu["pitch"] = serialized(String(p->pitch_deg, 2));
    imu["roll"]  = serialized(String(p->roll_deg,  2));
    imu["yaw"]   = serialized(String(p->yaw_deg,   2));
    imu["ax"]    = p->accel_x_mg;
    imu["ay"]    = p->accel_y_mg;
    imu["az"]    = p->accel_z_mg;
    imu["gx"]    = serialized(String(p->gyro_x_dps10 / 10.0f, 1));
    imu["gy"]    = serialized(String(p->gyro_y_dps10 / 10.0f, 1));
    imu["gz"]    = serialized(String(p->gyro_z_dps10 / 10.0f, 1));

    JsonObject sig = doc.createNestedObject("sig");
    sig["rssi"]  = g_last_rssi;
    sig["snr"]   = serialized(String(g_last_snr, 1));
    sig["loss"]  = p->pkt_loss_pct;
    sig["lq"]    = p->link_quality;

    JsonObject stats = doc.createNestedObject("stats");
    stats["rx"]  = g_rx_total;
    stats["err"] = g_rx_crc_err;

    serializeJson(doc, Serial);
    Serial.println();
}

// ================================================================
// Process command JSON from Python backend (via USB serial)
// Input format: {"cmd":"START"}\n
// ================================================================
static void processSerialCommand(const String& line) {
    StaticJsonDocument<128> doc;
    if (deserializeJson(doc, line) != DeserializationError::Ok) {
        Serial.println(F("{\"type\":\"err\",\"msg\":\"json_parse\"}"));
        return;
    }

    const char* cmd_str = doc["cmd"] | "";

    struct CmdMap { const char* name; uint8_t id; };
    static const CmdMap MAP[] = {
        {"PING",          0x01},
        {"START",         0x02},
        {"STOP",          0x03},
        {"RESET",         0x04},
        {"CALIBRATE_IMU", 0x05},
        {"SET_HOME",      0x06},
        {"ENABLE_LOG",    0x07},
        {"DISABLE_LOG",   0x08},
    };

    uint8_t cmd_id = 0;
    for (const auto& m : MAP) {
        if (strcmp(cmd_str, m.name) == 0) { cmd_id = m.id; break; }
    }

    if (cmd_id == 0) {
        Serial.printf("{\"type\":\"err\",\"msg\":\"unknown_cmd\",\"cmd\":\"%s\"}\n", cmd_str);
        return;
    }

    CommandPacket cp{};
    cp.magic      = CMD_MAGIC;
    cp.version    = CMD_VERSION;
    cp.mission_id = CMD_MISSION_ID;
    cp.seq        = ++g_cmd_seq;
    cp.cmd_id     = cmd_id;
    cp.crc16      = crc16_ccitt((const uint8_t*)&cp, sizeof(CommandPacket)-2);

    LoRa.beginPacket();
    LoRa.write((const uint8_t*)&cp, sizeof(CommandPacket));
    LoRa.endPacket(false);
    LoRa.receive();

    Serial.printf("{\"type\":\"cmd_tx\",\"cmd\":\"%s\",\"seq\":%u}\n",
                  cmd_str, g_cmd_seq);
}

// ================================================================
void setup() {
    Serial.begin(SERIAL_BAUD);
    delay(400);

    SPI.begin(PIN_LORA_SCK, PIN_LORA_MISO, PIN_LORA_MOSI, PIN_LORA_NSS);
    LoRa.setPins(PIN_LORA_NSS, PIN_LORA_RST, PIN_LORA_DIO0);

    if (!LoRa.begin(LORA_FREQUENCY)) {
        Serial.println(F("{\"type\":\"err\",\"msg\":\"lora_init_fail\"}"));
        while (true) delay(1000);
    }

    LoRa.setSpreadingFactor(LORA_SF);
    LoRa.setSignalBandwidth(LORA_BW);
    LoRa.setCodingRate4(LORA_CR);
    LoRa.setSyncWord(LORA_SYNC_WORD);
    LoRa.setTxPower(LORA_TX_POWER);
    LoRa.enableCrc();
    LoRa.receive();

    Serial.println(F("{\"type\":\"status\",\"msg\":\"receiver_ready\",\"lora\":true}"));
}

// ================================================================
void loop() {
    // ---- RX: check for LoRa packet ----
    int pktLen = LoRa.parsePacket();
    if (pktLen > 0)
        processTelemetry(pktLen);

    // ---- TX: check for serial command from Python ----
    if (Serial.available()) {
        String line = Serial.readStringUntil('\n');
        line.trim();
        if (line.length() > 2)
            processSerialCommand(line);
    }

    // ---- Heartbeat every 5 s ----
    static uint32_t last_hb = 0;
    if (millis() - last_hb >= 5000) {
        last_hb = millis();
        Serial.printf(
            "{\"type\":\"hb\",\"up\":%u,\"rx\":%u,\"err\":%u,"
            "\"rssi\":%d,\"snr\":%.1f}\n",
            millis()/1000, g_rx_total, g_rx_crc_err,
            g_last_rssi, g_last_snr
        );
    }
}