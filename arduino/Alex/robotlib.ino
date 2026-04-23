/*
 * robotlib.ino — Motor control for L293D shield
 * M1=back left, M2=back right, M3=front right, M4=front left
 * Left side: M1+M4, Right side: M2+M3
 * Front right (M3) and back left (M1) are flipped
 */

#include <AFMotor.h>

static AF_DCMotor m1(1, MOTOR12_8KHZ);  // back left
static AF_DCMotor m2(2, MOTOR12_8KHZ);  // back right
static AF_DCMotor m3(3, MOTOR34_8KHZ);  // front right
static AF_DCMotor m4(4, MOTOR34_8KHZ);  // front left

static uint8_t g_speed = 170;

void robotInit() {
    m1.setSpeed(g_speed); m2.setSpeed(g_speed);
    m3.setSpeed(g_speed); m4.setSpeed(g_speed);
    robotStop();
}

void robotSetSpeed(uint8_t s) {
    g_speed = s;
    m1.setSpeed(s); m2.setSpeed(s);
    m3.setSpeed(s); m4.setSpeed(s);
}

uint8_t robotGetSpeed() { return g_speed; }

void robotStop() {
    m1.setSpeed(g_speed); m2.setSpeed(g_speed);
    m3.setSpeed(g_speed); m4.setSpeed(g_speed);
    m1.run(RELEASE); m2.run(RELEASE);
    m3.run(RELEASE); m4.run(RELEASE);
}

void robotForward() {
    m1.setSpeed(g_speed); m2.setSpeed(g_speed);
    m3.setSpeed(g_speed); m4.setSpeed(g_speed);
    m4.run(FORWARD);  m3.run(BACKWARD);  // FL fwd, FR back (flipped)
    m1.run(FORWARD);  m2.run(BACKWARD);  // BL fwd, BR back (flipped)
}

void robotBackward() {
    m1.setSpeed(g_speed); m2.setSpeed(g_speed);
    m3.setSpeed(g_speed); m4.setSpeed(g_speed);
    m4.run(BACKWARD); m3.run(FORWARD);   // FL back, FR fwd (flipped)
    m1.run(BACKWARD); m2.run(FORWARD);   // BL back, BR fwd (flipped)
}

void robotTurnLeft() {
    m1.setSpeed(g_speed); m2.setSpeed(g_speed);
    m3.setSpeed(g_speed); m4.setSpeed(g_speed);
    m4.run(BACKWARD); m3.run(BACKWARD);  // left side back, right side back (flipped = fwd)
    m1.run(BACKWARD); m2.run(BACKWARD);
}

void robotTurnRight() {
    m1.setSpeed(g_speed); m2.setSpeed(g_speed);
    m3.setSpeed(g_speed); m4.setSpeed(g_speed);
    m4.run(FORWARD);  m3.run(FORWARD);   // left side fwd, right side fwd (flipped = back)
    m1.run(FORWARD);  m2.run(FORWARD);
}
