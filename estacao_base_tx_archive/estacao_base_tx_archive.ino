#include "Arduino.h"
#include "LoRaWan_APP.h"

// Têm que ser IGUAIS aos da placa de teste
#define RF_FREQUENCY                915000000
#define TX_OUTPUT_POWER             5
#define LORA_BANDWIDTH              0
#define LORA_SPREADING_FACTOR       7
#define LORA_CODINGRATE             1
#define LORA_PREAMBLE_LENGTH        8
#define LORA_FIX_LENGTH_PAYLOAD_ON  false
#define LORA_IQ_INVERSION_ON        false

#define CHUNK_SIZE           200
#define RESPONSE_TIMEOUT_MS  1500
#define MAX_RETRIES          10

static RadioEvents_t RadioEvents;
bool lora_idle = true;

uint8_t  rxBuffer[256];
uint16_t rxSize = 0;
bool     newPacket = false;

enum Estado { OCIOSO, PEDINDO_INFO, BAIXANDO };
Estado estado = OCIOSO;

uint32_t fileSize = 0, fileCrc = 0, calcCrc = 0;
uint16_t totalChunks = 0, nextChunk = 0;
uint32_t lastRequest = 0;
uint8_t  retries = 0;

uint32_t crc32_update(uint32_t crc, const uint8_t *data, size_t len) {
  crc = ~crc;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (int k = 0; k < 8; k++) crc = (crc >> 1) ^ (0xEDB88320 & -(crc & 1));
  }
  return ~crc;
}

void OnTxDone(void)    { lora_idle = true; }
void OnTxTimeout(void) { Radio.Sleep(); lora_idle = true; }

void OnRxDone(uint8_t *payload, uint16_t size, int16_t rssi, int8_t snr) {
  if (size > sizeof(rxBuffer)) size = sizeof(rxBuffer);
  memcpy(rxBuffer, payload, size);   // o ponteiro só vale dentro do callback
  rxSize = size;
  newPacket = true;
  lora_idle = true;
}

void initLoRa() {
  Mcu.begin(HELTEC_BOARD, SLOW_CLK_TPYE);
  RadioEvents.TxDone    = OnTxDone;
  RadioEvents.TxTimeout = OnTxTimeout;
  RadioEvents.RxDone    = OnRxDone;
  Radio.Init(&RadioEvents);
  Radio.SetChannel(RF_FREQUENCY);
  Radio.SetTxConfig(MODEM_LORA, TX_OUTPUT_POWER, 0, LORA_BANDWIDTH,
      LORA_SPREADING_FACTOR, LORA_CODINGRATE, LORA_PREAMBLE_LENGTH,
      LORA_FIX_LENGTH_PAYLOAD_ON, true, 0, 0, LORA_IQ_INVERSION_ON, 3000);
  Radio.SetRxConfig(MODEM_LORA, LORA_BANDWIDTH, LORA_SPREADING_FACTOR, LORA_CODINGRATE,
      0, LORA_PREAMBLE_LENGTH, 0, LORA_FIX_LENGTH_PAYLOAD_ON,
      0, true, 0, 0, LORA_IQ_INVERSION_ON, true);
}

void sendCommand(const char *cmd) {
  lora_idle = false;                 // impede o loop de religar a escuta durante o TX
  Radio.Send((uint8_t*)cmd, strlen(cmd));
  lastRequest = millis();            // o timeout começa a contar daqui
}

void requestChunk() {
  char cmd[16];
  snprintf(cmd, sizeof(cmd), "GET %u", nextChunk);
  sendCommand(cmd);
}

void finish() {
  Serial.println("---END---");
  Serial.printf("Tamanho: %lu bytes | CRC esperado: %08lX | calculado: %08lX -> %s\n",
                (unsigned long)fileSize, (unsigned long)fileCrc, (unsigned long)calcCrc,
                calcCrc == fileCrc ? "OK" : "DIFERENTE!");
  estado = OCIOSO;
}

void handlePacket() {
  if (rxSize < 1) return;

  if (rxBuffer[0] == 'I' && estado == PEDINDO_INFO && rxSize == 9) {
    memcpy(&fileSize, rxBuffer + 1, 4);
    memcpy(&fileCrc,  rxBuffer + 5, 4);
    totalChunks = (fileSize + CHUNK_SIZE - 1) / CHUNK_SIZE;
    nextChunk = 0; calcCrc = 0; retries = 0;
    Serial.printf("Arquivo: %lu bytes, %u pedacos\n", (unsigned long)fileSize, totalChunks);
    Serial.println("---BEGIN---");
    estado = BAIXANDO;
    requestChunk();
  }
  else if (rxBuffer[0] == 'D' && estado == BAIXANDO && rxSize >= 3) {
    uint16_t n;
    memcpy(&n, rxBuffer + 1, 2);
    if (n != nextChunk) return;                          // resposta repetida ou atrasada

    size_t len = rxSize - 3;
    size_t esperado = min((uint32_t)CHUNK_SIZE, fileSize - (uint32_t)n * CHUNK_SIZE);
    if (len != esperado) return;                         // tamanho estranho: ignora e deixa o timeout repetir

    Serial.write(rxBuffer + 3, len);                     // o arquivo sai cru na Serial
    calcCrc = crc32_update(calcCrc, rxBuffer + 3, len);
    nextChunk++; retries = 0;

    if (nextChunk >= totalChunks) finish();
    else requestChunk();
  } 
  else if (estado == OCIOSO) {   
    Serial.write(rxBuffer, rxSize);
    Serial.println();
  }
}

void handleSerial() {
  if (Serial.available() == 0) return;

  String c = Serial.readStringUntil('\n');
  c.trim();
  c.toUpperCase();

  if (estado != OCIOSO) return;          // durante o download, ignora

  if (c == "INICIAR" || c == "PARAR" || c == "ARMAR" || c == "DADOS" || c == "HEALTH") {
    sendCommand(c.c_str());
    Serial.printf("Enviado: %s\n", c.c_str());
  }
  else if (c == "BAIXAR") {
    retries = 0;
    estado = PEDINDO_INFO;
    sendCommand("INFO");
  }
  else if (c == "RETOMAR" && nextChunk > 0 && nextChunk < totalChunks) {
    retries = 0;
    estado = BAIXANDO;
    requestChunk();
  }
  else if (c.length() > 0) {
    Serial.println("Comandos: INICIAR, PARAR, ARMAR, BAIXAR, RETOMAR");
  }
}

void setup() {
  Serial.begin(115200);
  initLoRa();
  Serial.println("Base pronta. Envie 'b' para baixar o arquivo.");
}

void loop() {
  Radio.IrqProcess();

  if (lora_idle) {                   // terminou de enviar ou receber: volta a escutar
    lora_idle = false;
    Radio.Rx(0);
  }

  if (newPacket) {
    newPacket = false;
    handlePacket();
  }

  if (estado != OCIOSO && millis() - lastRequest >= RESPONSE_TIMEOUT_MS) {
    if (++retries > MAX_RETRIES) {
      Serial.printf("\nFalha: sem resposta (pedaco %u). Abortado.\n", nextChunk);
      estado = OCIOSO;
    } else if (estado == PEDINDO_INFO) {
      sendCommand("INFO");
    } else {
      requestChunk();                // repete o MESMO pedaço
    }
  }


  handleSerial();


}