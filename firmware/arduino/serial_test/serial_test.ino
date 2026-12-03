// Echo test for test_arduino.py: replies "pong" to "ping", blinks the built-in LED.
void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  Serial.begin(9600);
  while (!Serial) {}
  Serial.println("Arduino ready");
}

void loop() {
  if (Serial.available()) {
    String line = Serial.readStringUntil('\n');
    line.trim();
    digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
    if (line == "ping") Serial.println("pong");
    else Serial.println("echo: " + line);
  }
}
