/*
 * Simple test: toggle each servo pin with Servo.h
 * to verify elbow (pin 32) and gripper (pin 33) physically work.
 */
#include <Servo.h>

Servo base, shoulder, elbow, gripper;

void setup() {
    Serial.begin(9600);
    base.attach(30);
    shoulder.attach(31);
    elbow.attach(32);
    gripper.attach(33);

    // Move all to 90
    base.write(90);
    shoulder.write(90);
    elbow.write(90);
    gripper.write(90);

    Serial.println("Servo test. Send: b/s/e/g + angle (e.g. e140)");
}

void loop() {
    if (Serial.available()) {
        String cmd = Serial.readStringUntil('\n');
        cmd.trim();
        if (cmd.length() < 2) return;
        char c = cmd.charAt(0);
        int angle = cmd.substring(1).toInt();
        angle = constrain(angle, 0, 180);

        if (c == 'b') { base.write(angle); Serial.print("Base: "); }
        else if (c == 's') { shoulder.write(angle); Serial.print("Shoulder: "); }
        else if (c == 'e') { elbow.write(angle); Serial.print("Elbow: "); }
        else if (c == 'g') { gripper.write(angle); Serial.print("Gripper: "); }
        Serial.println(angle);
    }
}
