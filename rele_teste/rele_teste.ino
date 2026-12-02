#define GPIO_A 5
#define GPIO_B 1

void setup() {
  Serial.begin(115200);

  pinMode(GPIO_A, OUTPUT);
  pinMode(GPIO_B, OUTPUT);

  digitalWrite(GPIO_A, LOW);
  digitalWrite(GPIO_B, LOW);

  Serial.println("Digite A ou B:");
}

void loop() {
  if (Serial.available() > 0) {
    char comando = Serial.read();

    if (comando == 'A' || comando == 'a') {
      digitalWrite(GPIO_A, HIGH);
      Serial.println("GPIO 5 LIGADA");
    }

    else if (comando == 'B' || comando == 'b') {
      digitalWrite(GPIO_B, HIGH);
      Serial.println("GPIO 1 LIGADA");
    }
  }
}