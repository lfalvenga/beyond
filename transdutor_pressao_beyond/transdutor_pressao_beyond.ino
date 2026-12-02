#define PINO_PRESSAO 3

void setup() {
  Serial.begin(115200);
  pinMode(PINO_PRESSAO, INPUT);
  analogReadResolution(12);

}

void loop() {
  float pressao = ler_pressao_psi();

  Serial.print("Pressao: ");
  Serial.print(pressao);
  Serial.println(" PSI");

  delay(500);

}


float ler_pressao_psi() {
    int leitura = analogRead(PINO_PRESSAO);

    float tensao_adc = analogReadMilliVolts(PINO_PRESSAO) / 1000.0;

    // Reconstrói a tensão original do sensor.
    float tensao_sensor = tensao_adc * (1330.0 / 900.0);

    float pressao = (tensao_sensor - 0.5) * 250.0;

  Serial.print("Tensao ADC: ");
  Serial.print(tensao_adc, 3);

  Serial.print(" V | Tensao sensor: ");
  Serial.print(tensao_sensor, 3);

  Serial.print(" V | Pressao: ");
  Serial.println(pressao, 2);

    return constrain(pressao, 0.0, 1000.0);
}