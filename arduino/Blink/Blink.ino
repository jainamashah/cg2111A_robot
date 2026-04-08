void setup() {
    Serial.begin(9600);
    pinMode(13, OUTPUT);
    Serial.println("Blink test started");
}
void loop() {
    digitalWrite(13, HIGH);
    Serial.println("ON");
    delay(1000);
    digitalWrite(13, LOW);
    Serial.println("OFF");
    delay(1000);
}
