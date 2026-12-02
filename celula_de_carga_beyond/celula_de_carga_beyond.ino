#include <Wire.h>
#include "SparkFun_Qwiic_Scale_NAU7802_Arduino_Library.h"

// Pinos I2C (ESP32-S3 / ESP32)
#define PINO_SDA 20
#define PINO_SCL 19

NAU7802 nau;

void setup() {
    Serial.begin(115200);
    Wire.begin(PINO_SDA, PINO_SCL, 100000);

    Serial.println("Inicializando NAU7802...");

    if (!nau.begin(Wire)) {
        Serial.println("ERRO: NAU7802 nao encontrado!");
        while (true) {
            delay(100);
        }
    }

    // 1. Configurações básicas
    nau.setLDO(NAU7802_LDO_3V0);       // 3.0V é ótimo se você alimenta o módulo com 3.3V
    nau.setGain(NAU7802_GAIN_128);     // Ganho máximo para células de carga
    nau.setSampleRate(NAU7802_SPS_320); // 80 SPS reduz bastante o ruído comparado a 320

    // Aguarda estabilização da tensão LDO
    delay(250);

    // 2. Calibração interna do chip (DEVE vir antes da tara e do peso)
    if (!nau.calibrateAFE()) {
        Serial.println("Erro na calibracao AFE!");
    }

    // 3. Tara (Zero)
    Serial.println("Nao encoste na balanca! Fazendo a tara em 3 segundos...");
    delay(3000);
    nau.calculateZeroOffset(32, 1000);
    Serial.println("Tara concluida!");

    // 4. Calibração com peso conhecido
    Serial.println("Coloque o objeto de 1000g (1kg) agora! Aguardando 10 segundos...");
    delay(10000);
    nau.calculateCalibrationFactor(1000.0, 32, 1000);

    Serial.println("Calibracao concluida! Iniciando leituras...");
}

void loop() {
    if (nau.available()) {
        // Lê a média de 8 amostras
        float peso = nau.getWeight(true, 1, 500);

        Serial.print("Peso: ");
        Serial.print(peso, 1); // Mostra com 1 casa decimal
        Serial.println(" g");
    }
}
