/*
 * Studio 15: Remote Movement Control
 * Serial commands: w=forward s=backward a=left d=right x=stop +=faster -=slower e=estop
 */

void forward(int speed);
void backward(int speed);
void ccw(int speed);
void cw(int speed);
void stop();

static int g_speed = 170;

void setup() {
    Serial.begin(9600);
    Serial.println("Studio15 Ready. w/s/a/d/x/+/-/e");
}

void loop() {
    if (Serial.available() > 0) {
        char ch = (char)Serial.read();
        switch (ch) {
            case 'w': forward(g_speed); Serial.println("FWD"); break;
            case 's': backward(g_speed); Serial.println("BACK"); break;
            case 'a': ccw(255); Serial.println("LEFT"); break;
            case 'd': cw(255); Serial.println("RIGHT"); break;
            case 'x': case ' ': stop(); Serial.println("STOP"); break;
            case 'e': stop(); Serial.println("E-STOP"); break;
            case '+': case '=':
                if (g_speed <= 235) g_speed += 20; else g_speed = 255;
                Serial.print("Speed: "); Serial.println(g_speed); break;
            case '-':
                if (g_speed >= 30) g_speed -= 20; else g_speed = 10;
                Serial.print("Speed: "); Serial.println(g_speed); break;
        }
    }
}
