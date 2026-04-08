#include <Arduino.h>
#include <string.h>

#define MAX_STR_LEN  32
#define PARAMS_COUNT 16

typedef enum {
    PACKET_TYPE_COMMAND  = 0,
    PACKET_TYPE_RESPONSE = 1,
    PACKET_TYPE_MESSAGE  = 2,
} TPacketType;

typedef enum {
    COMMAND_ESTOP = 0,
    COMMAND_COLOR = 1,
    COMMAND_STOP  = 16,
} TCommandType;

typedef enum {
    RESP_OK      = 0,
    RESP_STATUS  = 1,
    RESP_COLOR   = 4,
} TResponseType;

typedef enum {
    STATE_RUNNING = 0,
    STATE_STOPPED = 1,
} TState;

typedef struct {
    uint8_t  packetType;
    uint8_t  command;
    uint8_t  dummy[2];
    char     data[MAX_STR_LEN];
    uint32_t params[PARAMS_COUNT];
} TPacket;

#define MAGIC_HI     0xDE
#define MAGIC_LO     0xAD
#define TPACKET_SIZE ((uint8_t)sizeof(TPacket))
#define FRAME_SIZE   (2 + TPACKET_SIZE + 1)

static volatile TState g_state = STATE_RUNNING;

static uint8_t computeChecksum(const uint8_t *data, uint8_t len) {
    uint8_t cs = 0;
    for (uint8_t i = 0; i < len; i++) cs ^= data[i];
    return cs;
}

static void sendFrame(const TPacket *pkt) {
    uint8_t frame[FRAME_SIZE];
    frame[0] = MAGIC_HI; frame[1] = MAGIC_LO;
    memcpy(&frame[2], pkt, TPACKET_SIZE);
    frame[2 + TPACKET_SIZE] = computeChecksum((const uint8_t *)pkt, TPACKET_SIZE);
    Serial.write(frame, FRAME_SIZE);
}

static bool receiveFrame(TPacket *pkt) {
    static uint8_t frame[FRAME_SIZE];
    static uint8_t idx = 0;
    while (Serial.available() > 0) {
        uint8_t b = (uint8_t)Serial.read();
        if (idx == 0) { if (b != MAGIC_HI) continue; frame[idx++] = b; continue; }
        if (idx == 1) {
            if (b == MAGIC_LO) { frame[idx++] = b; }
            else { idx = (b == MAGIC_HI) ? 1 : 0; if (idx == 1) frame[0] = MAGIC_HI; }
            continue;
        }
        frame[idx++] = b;
        if (idx == FRAME_SIZE) {
            idx = 0;
            uint8_t expected = computeChecksum(&frame[2], TPACKET_SIZE);
            if (frame[FRAME_SIZE - 1] == expected) {
                memcpy(pkt, &frame[2], TPACKET_SIZE);
                return true;
            }
        }
    }
    return false;
}

static void sendResponse(TResponseType resp, uint32_t param, const char *msg) {
    TPacket pkt; memset(&pkt, 0, sizeof(pkt));
    pkt.packetType = PACKET_TYPE_RESPONSE;
    pkt.command    = resp;
    pkt.params[0]  = param;
    if (msg) { strncpy(pkt.data, msg, MAX_STR_LEN - 1); pkt.data[MAX_STR_LEN - 1] = '\0'; }
    sendFrame(&pkt);
}

static void sendStatus() {
    sendResponse(RESP_STATUS, (uint32_t)g_state, g_state ? "STOPPED" : "RUNNING");
}

#define COLOR_S0_BIT PA0
#define COLOR_S1_BIT PA1
#define COLOR_S2_BIT PA2
#define COLOR_S3_BIT PA3
#define COLOR_OUT_BIT PA4

static uint32_t measureChannel(bool s2High, bool s3High) {
    if (s2High) PORTA |= (1 << COLOR_S2_BIT); else PORTA &= ~(1 << COLOR_S2_BIT);
    if (s3High) PORTA |= (1 << COLOR_S3_BIT); else PORTA &= ~(1 << COLOR_S3_BIT);
    unsigned long settleStart = millis();
    while ((millis() - settleStart) < 3UL) {}
    const unsigned long windowMs = 100;
    unsigned long start = millis();
    uint32_t edgeCount = 0;
    bool prev = (PINA & (1 << COLOR_OUT_BIT));
    while ((millis() - start) < windowMs) {
        bool now = (PINA & (1 << COLOR_OUT_BIT));
        if (!prev && now) edgeCount++;
        prev = now;
    }
    return edgeCount * 10UL;
}

static void readColorChannels(uint32_t *r, uint32_t *g, uint32_t *b) {
    *r = measureChannel(false, false);
    *g = measureChannel(true, true);
    *b = measureChannel(false, true);
}

#define ESTOP_BIT PA6
static bool btnStable = false, btnLast = false;
static unsigned long btnChangeMs = 0;
static uint8_t releaseCount = 0;
#define DB_MS 80UL

static void pollButton() {
    bool raw = (PINA & (1 << ESTOP_BIT));
    if (raw != btnLast) { btnLast = raw; btnChangeMs = millis(); }
    if ((millis() - btnChangeMs) < DB_MS) return;
    if (raw == btnStable) return;
    bool wasPressed = btnStable; btnStable = raw;
    bool pressEdge = (!wasPressed && raw), releaseEdge = (wasPressed && !raw);
    if (g_state == STATE_RUNNING && pressEdge) {
        g_state = STATE_STOPPED; releaseCount = 0; sendStatus();
    } else if (g_state == STATE_STOPPED && releaseEdge) {
        releaseCount++;
        if (releaseCount >= 2) { g_state = STATE_RUNNING; releaseCount = 0; sendStatus(); }
    }
}

static void handleCommand(const TPacket *pkt) {
    switch (pkt->command) {
        case COMMAND_ESTOP:
            g_state = STATE_STOPPED; releaseCount = 0;
            sendResponse(RESP_OK, 0, "E-STOP"); sendStatus(); break;
        case COMMAND_STOP:
            g_state = STATE_RUNNING; releaseCount = 0; sendStatus(); break;
        case COMMAND_COLOR: {
            uint32_t rHz = 0, gHz = 0, bHz = 0;
            readColorChannels(&rHz, &gHz, &bHz);
            TPacket resp; memset(&resp, 0, sizeof(resp));
            resp.packetType = PACKET_TYPE_RESPONSE;
            resp.command = RESP_COLOR;
            resp.params[0] = rHz; resp.params[1] = gHz; resp.params[2] = bHz;
            strncpy(resp.data, "Color read done", MAX_STR_LEN - 1);
            sendFrame(&resp); break;
        }
    }
}

void setup() {
    Serial.begin(9600);
    DDRA |= (1 << COLOR_S0_BIT) | (1 << COLOR_S1_BIT) | (1 << COLOR_S2_BIT) | (1 << COLOR_S3_BIT);
    DDRA &= ~(1 << COLOR_OUT_BIT);
    PORTA |= (1 << COLOR_S0_BIT); PORTA &= ~(1 << COLOR_S1_BIT);
    DDRA &= ~(1 << ESTOP_BIT); PORTA &= ~(1 << ESTOP_BIT);
    btnLast = (PINA & (1 << ESTOP_BIT)); btnStable = btnLast; btnChangeMs = millis();
    sendResponse(RESP_OK, 0, "Ready"); sendStatus();
}

void loop() {
    pollButton();
    TPacket pkt;
    if (receiveFrame(&pkt) && pkt.packetType == PACKET_TYPE_COMMAND) {
        handleCommand(&pkt);
    }
}
