#include <Wire.h>

#define I2C_2_SDA 4
#define I2C_2_SCL 5

void setup() {
  Serial.begin(115200);
  while (!Serial) delay(10);
  
  Wire1.begin(I2C_2_SDA, I2C_2_SCL);
  Serial.println("\nEscaneando barramento Wire1...");
}

void loop() {
  byte erro, endereco;
  int dispositivos = 0;

  for (endereco = 1; endereco < 127; endereco++) {
    Wire1.beginTransmission(endereco);
    erro = Wire1.endTransmission();

    if (erro == 0) {
      Serial.print("Dispositivo I2C encontrado no endereço: 0x");
      if (endereco < 16) Serial.print("0");
      Serial.println(endereco, HEX);
      dispositivos++;
    }
  }

  if (dispositivos == 0) {
    Serial.println("Nenhum dispositivo encontrado! Verifique fios ou pinos.");
  }
  Serial.println("-------------------------");
  delay(3000);
}
