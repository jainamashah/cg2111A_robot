#include <AFMotor.h>

// M1 = back left, M2 = back right, M3 = front right, M4 = front left
#define FRONT_LEFT   4
#define FRONT_RIGHT  3
#define BACK_LEFT    1
#define BACK_RIGHT   2

AF_DCMotor motorFL(FRONT_LEFT);
AF_DCMotor motorFR(FRONT_RIGHT);
AF_DCMotor motorBL(BACK_LEFT);
AF_DCMotor motorBR(BACK_RIGHT);

typedef enum { DIR_STOP, DIR_GO, DIR_BACK, DIR_CCW, DIR_CW } dir;

void move(int speed, int direction) {
    motorFL.setSpeed(speed);
    motorFR.setSpeed(speed);
    motorBL.setSpeed(speed);
    motorBR.setSpeed(speed);
    switch(direction) {
        case DIR_GO:
            motorFL.run(FORWARD);  motorFR.run(BACKWARD);   // FR flipped
            motorBL.run(FORWARD); motorBR.run(BACKWARD);    // BL flipped
            break;
        case DIR_BACK:
            motorFL.run(BACKWARD); motorFR.run(FORWARD);    // FR flipped
            motorBL.run(BACKWARD);  motorBR.run(FORWARD);   // BL flipped
            break;
        case DIR_CW:
            motorFL.run(FORWARD);  motorFR.run(FORWARD);    // FR flipped
            motorBL.run(FORWARD); motorBR.run(FORWARD);   // BL flipped
            break;
        case DIR_CCW:
            motorFL.run(BACKWARD); motorFR.run(BACKWARD);   // FR flipped
            motorBL.run(BACKWARD);  motorBR.run(BACKWARD);    // BL flipped
            break;
        case DIR_STOP: default:
            motorFL.run(RELEASE); motorFR.run(RELEASE);
            motorBL.run(RELEASE); motorBR.run(RELEASE); break;
    }
}

void forward(int speed)  { move(speed, DIR_GO); }
void backward(int speed) { move(speed, DIR_BACK); }
void ccw(int speed)      { move(speed, DIR_CCW); }
void cw(int speed)       { move(speed, DIR_CW); }
void stop()              { move(0, DIR_STOP); }
