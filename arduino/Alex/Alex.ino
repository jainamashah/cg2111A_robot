/*
 * Alex.ino — Full Robot Firmware (Arduino Mega 2560)
 *
 * Handles: movement, color sensor, e-stop, arm servos
 * Protocol: TPacket over Serial at 9600 baud with 0xDEAD framing
 *
 * Pin mapping:
 *   Motors: L293D shield (M1=back left, M2=back right, M3=front right, M4=front left)
 *   Color:  S0=22(PA0) S1=23(PA1) S2=24(PA2) S3=25(PA3) OUT=26(PA4)
 *   E-Stop: Pin 28 (PA6), polled
 *   Arm:    Pin 30(PC7)=Base, Pin 31(PC6)=Shoulder, Pin 32(PC5)=Elbow, Pin 33(PC4)=Gripper
 *   Encoders: Pin 18(INT5)=front right, Pin 19(INT4)=front left
 */

#include <Arduino.h>
#include <string.h>
#include <avr/interrupt.h>

// =====================================================================
// TPacket Protocol
// =====================================================================

#define MAX_STR_LEN  32
#define PARAMS_COUNT 16

typedef enum {
    PACKET_TYPE_COMMAND = 0, PACKET_TYPE_RESPONSE = 1, PACKET_TYPE_MESSAGE = 2
} TPacketType;

typedef enum {
    COMMAND_ESTOP       = 0,
    COMMAND_COLOR       = 1,
    COMMAND_MOVE_FWD    = 10,
    COMMAND_MOVE_BACK   = 11,
    COMMAND_TURN_LEFT   = 12,
    COMMAND_TURN_RIGHT  = 13,
    COMMAND_SPEED_UP    = 14,
    COMMAND_SPEED_DOWN  = 15,
    COMMAND_STOP        = 16,
    COMMAND_ARM_BASE      = 20,
    COMMAND_ARM_SHOULDER  = 21,
    COMMAND_ARM_ELBOW     = 22,
    COMMAND_ARM_GRIPPER   = 23,
    COMMAND_ARM_HOME      = 24,
    COMMAND_ARM_SPEED     = 25
} TCommandType;

typedef enum {
    RESP_OK = 0, RESP_STATUS = 1, RESP_SPEED = 2, RESP_COLOR = 4
} TResponseType;

typedef enum { STATE_RUNNING = 0, STATE_STOPPED = 1 } TState;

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

// =====================================================================
// Motor API (implemented in robotlib.ino)
// =====================================================================

void robotInit();
void robotSetSpeed(uint8_t s);
uint8_t robotGetSpeed();
void robotStop();
void robotForward();
void robotBackward();
void robotTurnLeft();
void robotTurnRight();

// =====================================================================
// State
// =====================================================================

static volatile TState g_state = STATE_RUNNING;

// =====================================================================
// Framing
// =====================================================================

static uint8_t computeChecksum(const uint8_t *d, uint8_t len) {
    uint8_t cs = 0;
    for (uint8_t i = 0; i < len; i++) cs ^= d[i];
    return cs;
}

static void sendFrame(const TPacket *pkt) {
    uint8_t frame[FRAME_SIZE];
    frame[0] = MAGIC_HI;
    frame[1] = MAGIC_LO;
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
            else { idx = (b == MAGIC_HI) ? 1 : 0; if (idx) frame[0] = MAGIC_HI; }
            continue;
        }
        frame[idx++] = b;
        if (idx == FRAME_SIZE) {
            idx = 0;
            if (frame[FRAME_SIZE - 1] == computeChecksum(&frame[2], TPACKET_SIZE)) {
                memcpy(pkt, &frame[2], TPACKET_SIZE);
                return true;
            }
        }
    }
    return false;
}

static void sendResponse(TResponseType resp, uint32_t param, const char *msg) {
    TPacket pkt;
    memset(&pkt, 0, sizeof(pkt));
    pkt.packetType = PACKET_TYPE_RESPONSE;
    pkt.command = resp;
    pkt.params[0] = param;
    if (msg) { strncpy(pkt.data, msg, MAX_STR_LEN - 1); }
    sendFrame(&pkt);
}

static void sendStatus() {
    sendResponse(RESP_STATUS, (uint32_t)g_state, g_state ? "STOPPED" : "RUNNING");
}

// =====================================================================
// Color Sensor (TCS3200) — polled on PORTA
// =====================================================================

#define COLOR_S0_BIT PA0   // Pin 22
#define COLOR_S1_BIT PA1   // Pin 23
#define COLOR_S2_BIT PA2   // Pin 24
#define COLOR_S3_BIT PA3   // Pin 25
#define COLOR_OUT_BIT PA4  // Pin 26

static uint32_t measureChannel(bool s2, bool s3) {
    if (s2) PORTA |= (1 << COLOR_S2_BIT); else PORTA &= ~(1 << COLOR_S2_BIT);
    if (s3) PORTA |= (1 << COLOR_S3_BIT); else PORTA &= ~(1 << COLOR_S3_BIT);
    unsigned long t = millis();
    while ((millis() - t) < 3UL) {}
    unsigned long start = millis();
    uint32_t cnt = 0;
    bool prev = (PINA & (1 << COLOR_OUT_BIT));
    while ((millis() - start) < 100UL) {
        bool now = (PINA & (1 << COLOR_OUT_BIT));
        if (!prev && now) cnt++;
        prev = now;
    }
    return cnt * 10UL;
}

// =====================================================================
// E-Stop Button (Pin 28 = PA6) — polled
// =====================================================================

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
    bool was = btnStable;
    btnStable = raw;
    bool press = (was && !raw), release = (!was && raw);  // pull-up: press=HIGH→LOW, release=LOW→HIGH
    if (g_state == STATE_RUNNING && press) {
        g_state = STATE_STOPPED;
        releaseCount = 0;
        robotStop();
        sendStatus();
    } else if (g_state == STATE_STOPPED && release) {
        releaseCount++;
        if (releaseCount >= 2) {
            g_state = STATE_RUNNING;
            releaseCount = 0;
            sendStatus();
        }
    }
}

// =====================================================================
// Arm Servos — bare-metal Timer5 CTC (pins 30-33 = PC7-PC4)
// Timer5 is not used by AFMotor, so no conflict.
// Identical approach to Studio7_Arm.ino but using Timer5 instead of Timer3.
// =====================================================================

#define SERVO_FRAME_TICKS  40000U   // 20 ms at 0.5 µs/tick (prescaler 8, 16 MHz)
#define SERVO_MIN_TICKS     1000U   // 500 µs  → 0°
#define SERVO_MAX_TICKS     5000U   // 2500 µs → 180°

static const uint8_t servoBit[4] = { PC7, PC6, PC5, PC4 }; // pins 30,31,32,33

// angleToTicks: 0°=1000, 90°=3000, 180°=5000
// Base=80°→2778, Shoulder=100°→3222, Elbow=110°→3444, Gripper=70°→2556
volatile uint16_t servoTicks[4]  = {2778, 3222, 3444, 2556};
volatile uint8_t  servoChannel   = 0;

static int _armAngle[4] = {80, 100, 110, 70};
static int armMsPerDeg  = 10;

ISR(TIMER5_COMPA_vect) {
    // End pulse for previous channel
    if (servoChannel > 0 && servoChannel <= 4)
        PORTC &= ~(1 << servoBit[servoChannel - 1]);

    if (servoChannel < 4) {
        // Start pulse for this channel
        PORTC |= (1 << servoBit[servoChannel]);
        OCR5A = servoTicks[servoChannel];
        servoChannel++;
    } else {
        // All channels done — fill remainder of 20 ms frame
        uint16_t spent = servoTicks[0] + servoTicks[1] + servoTicks[2] + servoTicks[3];
        OCR5A = (SERVO_FRAME_TICKS > spent) ? (SERVO_FRAME_TICKS - spent) : 1000U;
        servoChannel = 0;
    }
}

static uint16_t angleToTicks(int angle) {
    if (angle < 0)   angle = 0;
    if (angle > 180) angle = 180;
    return (uint16_t)map(angle, 0, 180, SERVO_MIN_TICKS, SERVO_MAX_TICKS);
}

static void moveServoBlocking(int index, int targetAngle) {
    uint16_t targetTk = angleToTicks(targetAngle);
    _armAngle[index] = targetAngle;
    while (true) {
        uint16_t cur;
        cli(); cur = servoTicks[index]; sei();
        if (abs((int)cur - (int)targetTk) <= 22) {
            cli(); servoTicks[index] = targetTk; sei();
            break;
        }
        cur += (cur < targetTk) ? 22 : -22;
        cli(); servoTicks[index] = cur; sei();
        delay(armMsPerDeg);
    }
}

// =====================================================================
// Encoders — Pin 19=INT4(front left), Pin 18=INT5(front right)
// =====================================================================

volatile uint32_t encLeft = 0, encRight = 0;
ISR(INT4_vect) { encLeft++; }
ISR(INT5_vect) { encRight++; }

// =====================================================================
// Command Handler
// =====================================================================

static void handleCommand(const TPacket *pkt) {
    switch (pkt->command) {

        // ---- E-Stop ----
        case COMMAND_ESTOP:
            g_state = STATE_STOPPED;
            releaseCount = 0;
            robotStop();
            sendResponse(RESP_OK, 0, "E-STOP");
            sendStatus();
            break;

        case COMMAND_STOP:
            robotStop();
            if (g_state == STATE_STOPPED) {
                g_state = STATE_RUNNING;
                releaseCount = 0;
            }
            sendResponse(RESP_OK, 0, "STOP");
            sendStatus();
            break;

        // ---- Movement ----
        case COMMAND_MOVE_FWD:
            if (g_state == STATE_STOPPED) { sendResponse(RESP_OK, 0, "Refused"); break; }
            robotForward();
            sendResponse(RESP_OK, 0, "FWD");
            break;

        case COMMAND_MOVE_BACK:
            if (g_state == STATE_STOPPED) { sendResponse(RESP_OK, 0, "Refused"); break; }
            robotBackward();
            sendResponse(RESP_OK, 0, "BACK");
            break;

        case COMMAND_TURN_LEFT:
            if (g_state == STATE_STOPPED) { sendResponse(RESP_OK, 0, "Refused"); break; }
            robotTurnLeft();
            sendResponse(RESP_OK, 0, "LEFT");
            break;

        case COMMAND_TURN_RIGHT:
            if (g_state == STATE_STOPPED) { sendResponse(RESP_OK, 0, "Refused"); break; }
            robotTurnRight();
            sendResponse(RESP_OK, 0, "RIGHT");
            break;

        case COMMAND_SPEED_UP: {
            uint8_t s = robotGetSpeed();
            s = (s <= 235) ? s + 20 : 255;
            robotSetSpeed(s);
            sendResponse(RESP_SPEED, s, "SPEED");
            break;
        }

        case COMMAND_SPEED_DOWN: {
            uint8_t s = robotGetSpeed();
            s = (s >= 30) ? s - 20 : 10;
            robotSetSpeed(s);
            sendResponse(RESP_SPEED, s, "SPEED");
            break;
        }

        // ---- Color Sensor ----
        case COMMAND_COLOR: {
            uint32_t r = measureChannel(false, false);
            uint32_t g = measureChannel(true, true);
            uint32_t b = measureChannel(false, true);
            TPacket resp;
            memset(&resp, 0, sizeof(resp));
            resp.packetType = PACKET_TYPE_RESPONSE;
            resp.command = RESP_COLOR;
            resp.params[0] = r;
            resp.params[1] = g;
            resp.params[2] = b;
            strncpy(resp.data, "Color done", MAX_STR_LEN - 1);
            sendFrame(&resp);
            break;
        }

        // ---- Arm ----
        case COMMAND_ARM_BASE:
            moveServoBlocking(0, constrain((int)pkt->params[0], 0, 140));
            sendResponse(RESP_OK, 0, "Base done");
            break;

        case COMMAND_ARM_SHOULDER:
            moveServoBlocking(1, constrain((int)pkt->params[0], 60, 140));
            sendResponse(RESP_OK, 0, "Shoulder done");
            break;

        case COMMAND_ARM_ELBOW:
            moveServoBlocking(2, constrain((int)pkt->params[0], 110, 170));
            sendResponse(RESP_OK, 0, "Elbow done");
            break;

        case COMMAND_ARM_GRIPPER:
            moveServoBlocking(3, constrain((int)pkt->params[0], 70, 92));
            sendResponse(RESP_OK, 0, "Gripper done");
            break;

        case COMMAND_ARM_HOME:
            moveServoBlocking(0, 80);   // Base center
            moveServoBlocking(1, 100);  // Shoulder mid
            moveServoBlocking(2, 110);  // Elbow back (ideal)
            moveServoBlocking(3, 70);   // Gripper open
            sendResponse(RESP_OK, 0, "Home done");
            break;

        case COMMAND_ARM_SPEED:
            armMsPerDeg = constrain((int)pkt->params[0], 1, 100);
            sendResponse(RESP_OK, armMsPerDeg, "Arm speed set");
            break;
    }
}

// =====================================================================
// Setup & Loop
// =====================================================================

void setup() {
    Serial.begin(9600);
    robotInit();

    // Color sensor: S0-S3 output, OUT input, 20% scaling
    DDRA |= (1 << COLOR_S0_BIT) | (1 << COLOR_S1_BIT) |
            (1 << COLOR_S2_BIT) | (1 << COLOR_S3_BIT);
    DDRA &= ~(1 << COLOR_OUT_BIT);
    PORTA |= (1 << COLOR_S0_BIT);
    PORTA &= ~(1 << COLOR_S1_BIT);

    // E-Stop (Pin 28 = PA6 input, internal pull-up, button connects to GND)
    DDRA &= ~(1 << ESTOP_BIT);
    PORTA |= (1 << ESTOP_BIT);   // enable pull-up: pin is HIGH when idle
    btnLast = (PINA & (1 << ESTOP_BIT));
    btnStable = btnLast;
    btnChangeMs = millis();

    // Arm servos: PORTC PC4-PC7 as outputs, Timer5 CTC prescaler 8
    DDRC  |=  (1 << PC4) | (1 << PC5) | (1 << PC6) | (1 << PC7);
    PORTC &= ~((1 << PC4) | (1 << PC5) | (1 << PC6) | (1 << PC7));
    TCCR5A = 0;
    TCCR5B = (1 << CS51) | (1 << WGM52);  // CTC, prescaler 8 → 0.5 µs/tick
    TCNT5  = 0;
    OCR5A  = 1000;
    TIMSK5 |= (1 << OCIE5A);

    // Encoders: Pin 19=INT4, Pin 18=INT5, rising edge
    DDRD &= ~((1 << PD2) | (1 << PD3));
    EICRB |= (1 << ISC41) | (1 << ISC40) | (1 << ISC51) | (1 << ISC50);
    EIMSK |= (1 << INT4) | (1 << INT5);

    sei();
    sendResponse(RESP_OK, 0, "Alex ready");
    sendStatus();
}

void loop() {
    pollButton();

    TPacket pkt;
    if (receiveFrame(&pkt) && pkt.packetType == PACKET_TYPE_COMMAND) {
        handleCommand(&pkt);
    }
}
