#define ENC_A 32
#define ENC_B 34

volatile long count = 0;

void IRAM_ATTR readEncoder() {
  if (digitalRead(ENC_A) == digitalRead(ENC_B)) {
    count--;
  } else {
    count++;
  }
}

void setup() {
  Serial.begin(115200);

  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT);   // GPIO34 has no internal pull-up

  attachInterrupt(digitalPinToInterrupt(ENC_A), readEncoder, CHANGE);
}

void loop() {
  Serial.println(count);
  delay(200);
}