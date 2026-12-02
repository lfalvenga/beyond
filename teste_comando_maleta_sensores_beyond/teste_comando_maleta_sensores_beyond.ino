
#include "Arduino.h"
#include "LoRaWan_APP.h"

// LoRa configuration
#define RF_FREQUENCY                915000000
#define TX_OUTPUT_POWER             5
#define LORA_BANDWIDTH              0
#define LORA_SPREADING_FACTOR       7
#define LORA_CODINGRATE             1
#define LORA_PREAMBLE_LENGTH        8
#define LORA_FIX_LENGTH_PAYLOAD_ON  false
#define LORA_IQ_INVERSION_ON        false

static RadioEvents_t RadioEvents;

bool lora_idle = true;

void OnTxDone(void) {
    Serial.println("[LoRa] Transmissao concluida!");
    lora_idle = true;
}

void OnTxTimeout(void) {
    Serial.println("[LoRa] TX Timeout!");
    Radio.Sleep();
    lora_idle = true;
}

void initLoRa() {
    Mcu.begin(HELTEC_BOARD, SLOW_CLK_TPYE);

    RadioEvents.TxDone = OnTxDone;
    RadioEvents.TxTimeout = OnTxTimeout;

    Radio.Init(&RadioEvents);
    Radio.SetChannel(RF_FREQUENCY);

    Radio.SetTxConfig(
        MODEM_LORA,
        TX_OUTPUT_POWER,
        0,
        LORA_BANDWIDTH,
        LORA_SPREADING_FACTOR,
        LORA_CODINGRATE,
        LORA_PREAMBLE_LENGTH,
        LORA_FIX_LENGTH_PAYLOAD_ON,
        true,
        0,
        0,
        LORA_IQ_INVERSION_ON,
        3000
    );

    Serial.println("[LoRa] Inicializado!");
}

void sendCommand(const char* command) {
    if (!lora_idle) {
        Serial.println("[LoRa] Radio ocupado!");
        return;
    }

    lora_idle = false;

    Serial.print("[TX] Enviando comando: ");
    Serial.println(command);

    Radio.Send((uint8_t*)command, strlen(command));
}

void setup() {
    Serial.begin(115200);

    initLoRa();

    Serial.println("\n=== CONTROLE DE TELEMETRIA ===");
    Serial.println("A - INICIAR");
    Serial.println("B - PARAR");
}

void loop() {
    Radio.IrqProcess();

    if (Serial.available() > 0) {
        char command = Serial.read();

        if (command == 'A' || command == 'a') {
            sendCommand("INICIAR");
        }
        else if (command == 'B' || command == 'b') {
            sendCommand("PARAR");
        }
    }
}
