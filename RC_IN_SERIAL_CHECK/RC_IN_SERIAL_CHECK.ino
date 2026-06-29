void setup() {
  Serial.begin(115200);
  pinMode(10, INPUT);
}

void loop() {
  unsigned long pulse = pulseIn(10, HIGH, 100000);
  Serial.println(pulse);
}