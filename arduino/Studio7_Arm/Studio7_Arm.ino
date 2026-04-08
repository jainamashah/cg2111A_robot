/*
 * Studio 7: Robot Arm - Bare Metal (Mega 2560)
 * Timer3 CTC, servos on PORTC pins 30-33
 *
 * Pin 30 = PC7 = Base     (channel 0)
 * Pin 31 = PC6 = Shoulder (channel 1)
 * Pin 32 = PC5 = Elbow    (channel 2)
 * Pin 33 = PC4 = Gripper  (channel 3)
 *
 * Commands: B090 S120 E145 G030 V010 H
 */

#include <avr/io.h>
#include <avr/interrupt.h>

#define BASE_MIN      0
#define BASE_MAX    180
#define SHOULDER_MIN 60
#define SHOULDER_MAX 180
#define ELBOW_MIN    110
#define ELBOW_MAX    170
#define GRIPPER_MIN  90
#define GRIPPER_MAX  120

static const uint8_t servoBit[4] = { 7, 6, 5, 4 };

#define FRAME_TICKS       40000
#define MIN_PULSE_TICKS   1000
#define MAX_PULSE_TICKS   5000

volatile uint16_t servoTicks[4] = {3000, 3000, 3000, 3000};
volatile uint8_t  servoChannel = 0;
static int msPerDeg = 10;

ISR(TIMER3_COMPA_vect) {
    if (servoChannel > 0 && servoChannel <= 4)
        PORTC &= ~(1 << servoBit[servoChannel - 1]);
    if (servoChannel < 4) {
        PORTC |= (1 << servoBit[servoChannel]);
        OCR3A = servoTicks[servoChannel];
        servoChannel++;
    } else {
        uint16_t spent = servoTicks[0] + servoTicks[1] + servoTicks[2] + servoTicks[3];
        OCR3A = (FRAME_TICKS > spent) ? (FRAME_TICKS - spent) : 1000;
        servoChannel = 0;
    }
}

static uint16_t angleToTicks(int angle) {
    if (angle < 0) angle = 0;
    if (angle > 180) angle = 180;
    return (uint16_t)map(angle, 0, 180, MIN_PULSE_TICKS, MAX_PULSE_TICKS);
}

static void moveBlocking(int index, int targetAngle) {
    uint16_t targetTk = angleToTicks(targetAngle);
    while (true) {
        uint16_t current;
        cli(); current = servoTicks[index]; sei();
        if (abs((int)current - (int)targetTk) <= 22) {
            cli(); servoTicks[index] = targetTk; sei();
            break;
        }
        if (current < targetTk) current += 22; else current -= 22;
        cli(); servoTicks[index] = current; sei();
        delay(msPerDeg);
    }
}

static int parse3(const char *s) {
    if (s[0] < '0' || s[0] > '9') return -1;
    if (s[1] < '0' || s[1] > '9') return -1;
    if (s[2] < '0' || s[2] > '9') return -1;
    return (s[0]-'0')*100 + (s[1]-'0')*10 + (s[2]-'0');
}

void setup() {
    Serial.begin(9600);
    DDRC |= (1<<PC4)|(1<<PC5)|(1<<PC6)|(1<<PC7);
    PORTC &= ~((1<<PC4)|(1<<PC5)|(1<<PC6)|(1<<PC7));
    cli();
    TCCR3A = 0;
    TCCR3B = (1 << CS31) | (1 << WGM32);
    TIMSK3 |= (1 << OCIE3A);
    OCR3A = 1000;
    sei();
    Serial.println("Arm ready. B/S/E/G+3digits, V+3digits, H");
}

void loop() {
    if (Serial.available()) {
        String cmd = Serial.readStringUntil('\n');
        cmd.trim();
        if (cmd.length() == 0) return;
        char type = cmd.charAt(0);

        if (type == 'H') {
            Serial.println("Homing...");
            moveBlocking(0, 90); moveBlocking(1, 90);
            moveBlocking(2, 90); moveBlocking(3, 90);
            Serial.println("Home.");
        } else if (type == 'V' && cmd.length() >= 4) {
            int val = parse3(cmd.c_str()+1);
            if (val >= 0) { msPerDeg = val; Serial.print("Speed: "); Serial.println(msPerDeg); }
        } else if (cmd.length() >= 4) {
            int val = parse3(cmd.c_str()+1);
            if (val < 0) return;
            if (type == 'B') { val = constrain(val, BASE_MIN, BASE_MAX); moveBlocking(0, val); Serial.println("OK"); }
            else if (type == 'S') { val = constrain(val, SHOULDER_MIN, SHOULDER_MAX); moveBlocking(1, val); Serial.println("OK"); }
            else if (type == 'E') { val = constrain(val, ELBOW_MIN, ELBOW_MAX); moveBlocking(2, val); Serial.println("OK"); }
            else if (type == 'G') { val = constrain(val, GRIPPER_MIN, GRIPPER_MAX); moveBlocking(3, val); Serial.println("OK"); }
        }
    }
}
