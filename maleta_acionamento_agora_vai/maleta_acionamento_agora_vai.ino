#include "Arduino.h"
#include "LoRaWan_APP.h"

// Têm que ser IGUAIS aos da base
#define RF_FREQUENCY 915000000
#define TX_OUTPUT_POWER 5
#define LORA_BANDWIDTH 0
#define LORA_SPREADING_FACTOR 7
#define LORA_CODINGRATE 1
#define LORA_PREAMBLE_LENGTH 8
#define LORA_FIX_LENGTH_PAYLOAD_ON false
#define LORA_IQ_INVERSION_ON false

#define CMD_ESTAGIO1 "EST1"
#define CMD_ESTAGIO2 "EST2"
#define CMD_ESTAGIO3 "EST3"
#define CMD_RST "RST"

#define PINO_SWITCH_ESTAGIO_1 4
#define PINO_SWITCH_ESTAGIO_2 5
#define PINO_SWITCH_ESTAGIO_3 6
#define PINO_SWITCH_ATIVAR_DETONACAO 7
#define PINO_SWITCH_ATIVAR_LORA 3

#define PINO_LED_ON_OFF 47

#define PINO_CH1_RELE 39
#define PINO_CH2_RELE 41
#define PINO_CH3_RELE 42

typedef enum {
  ST_VERIFICANDO_SWITCHS = 0,
  ST_ESTAGIO1,
  ST_ESTAGIO2,
  ST_ESTAGIO3,
  ST_PREDETONACAO,
  ST_DETONACAO
} States;

States state = ST_VERIFICANDO_SWITCHS;
bool lora_anterior = false;
bool lora_ativado = false;
bool ler_est1 = false;
bool ler_est2 = false;
bool ler_est3 = false;
bool ler_predeto = false;
bool ler_deto = false;
bool det_autorizada = false;
bool det = false;
bool lora_det_aut = false;
unsigned static long int detTime = 0;
unsigned static long int now = 0;
unsigned static long int det_aut_Time = 0;
int ultimo_seg = -1;



static RadioEvents_t RadioEvents;
bool lora_idle = true;
uint8_t rxBuffer[16];
bool newCommand = false;

void OnTxDone(void) {
  lora_idle = true;
}
void OnTxTimeout(void) {
  Radio.Sleep();
  lora_idle = true;
}

void OnRxDone(uint8_t *payload, uint16_t size, int16_t rssi, int8_t snr) {
  if (size >= sizeof(rxBuffer)) size = sizeof(rxBuffer) - 1;
  memcpy(rxBuffer, payload, size);
  rxBuffer[size] = '\0';
  newCommand = true;
  lora_idle = true;
}

void configurePins() {
  pinMode(PINO_SWITCH_ESTAGIO_1, INPUT_PULLUP);
  pinMode(PINO_SWITCH_ESTAGIO_2, INPUT_PULLUP);
  pinMode(PINO_SWITCH_ESTAGIO_3, INPUT_PULLUP);
  pinMode(PINO_SWITCH_ATIVAR_DETONACAO, INPUT_PULLUP);
  pinMode(PINO_SWITCH_ATIVAR_LORA, INPUT_PULLUP);

  pinMode(PINO_LED_ON_OFF, OUTPUT);
  pinMode(PINO_CH1_RELE, OUTPUT);
  pinMode(PINO_CH2_RELE, OUTPUT);
  pinMode(PINO_CH3_RELE, OUTPUT);

  // Garante que tudo começa desligado (LOW)
  digitalWrite(PINO_CH1_RELE, LOW);
  digitalWrite(PINO_CH2_RELE, LOW);
  digitalWrite(PINO_CH3_RELE, LOW);
}

void initLoRa() {
  Mcu.begin(HELTEC_BOARD, SLOW_CLK_TPYE);
  RadioEvents.TxDone = OnTxDone;
  RadioEvents.TxTimeout = OnTxTimeout;
  RadioEvents.RxDone = OnRxDone;
  Radio.Init(&RadioEvents);
  Radio.SetChannel(RF_FREQUENCY);
  Radio.SetTxConfig(MODEM_LORA, TX_OUTPUT_POWER, 0, LORA_BANDWIDTH,
                    LORA_SPREADING_FACTOR, LORA_CODINGRATE, LORA_PREAMBLE_LENGTH,
                    LORA_FIX_LENGTH_PAYLOAD_ON, true, 0, 0, LORA_IQ_INVERSION_ON, 3000);
  Radio.SetRxConfig(MODEM_LORA, LORA_BANDWIDTH, LORA_SPREADING_FACTOR, LORA_CODINGRATE,
                    0, LORA_PREAMBLE_LENGTH, 0, LORA_FIX_LENGTH_PAYLOAD_ON,
                    0, true, 0, 0, LORA_IQ_INVERSION_ON, true);
}

void sendAck(const char *cmd) {
  char msg[32];
  int len = snprintf(msg, sizeof(msg), "ACK %s", cmd);
  lora_idle = false;
  Radio.Send((uint8_t *)msg, len);
}

void handleCommand() {
  const char *cmd = (const char *)rxBuffer;
  Serial.printf("RX: %s\n", cmd);

  if (!lora_ativado) return;
  if (strcmp(cmd, CMD_ESTAGIO1) == 0) {
    sendAck(cmd);
    digitalWrite(PINO_CH1_RELE, HIGH);
    Serial.println("ACK estágio 1 enviado");
  } else if (strcmp(cmd, CMD_ESTAGIO2) == 0) {
    sendAck(cmd);
    digitalWrite(PINO_CH2_RELE, HIGH);
    Serial.println("ACK estágio 2 enviado");
  } else if (strcmp(cmd, CMD_ESTAGIO3) == 0) {
    sendAck(cmd);
    det = false;
    det_aut_Time = millis();
    ultimo_seg = -1;
    lora_det_aut = true;
    Serial.println("ACK estágio 3 enviado");
  } else if (strcmp(cmd, CMD_RST) == 0) {
    sendAck(cmd);
    digitalWrite(PINO_CH1_RELE, LOW);
    digitalWrite(PINO_CH2_RELE, LOW);
    digitalWrite(PINO_CH3_RELE, LOW);
    lora_det_aut = false;
    det = false;
    Serial.println("ACK reset enviado");
  }
}

void setup() {
  Serial.begin(115200);
  configurePins();
  initLoRa();
  digitalWrite(PINO_LED_ON_OFF, HIGH);
}

void loop() {
  Radio.IrqProcess();

  lora_ativado = (digitalRead(PINO_SWITCH_ATIVAR_LORA) == LOW);
  ler_est1 = (digitalRead(PINO_SWITCH_ESTAGIO_1) == LOW);
  ler_est2 = (digitalRead(PINO_SWITCH_ESTAGIO_2) == LOW);
  ler_est3 = (digitalRead(PINO_SWITCH_ESTAGIO_3) == LOW);
  ler_deto = (digitalRead(PINO_SWITCH_ATIVAR_DETONACAO) == LOW);

  if (lora_idle) {
    lora_idle = false;
    Radio.Rx(0);
  }

  if (lora_anterior != lora_ativado) {  // garante que quando trocar o modo, os estados resetam
    lora_anterior = lora_ativado;
    state = ST_VERIFICANDO_SWITCHS;
    det = false;
    digitalWrite(PINO_CH1_RELE, LOW);
    digitalWrite(PINO_CH2_RELE, LOW);
    digitalWrite(PINO_CH3_RELE, LOW);
  }

  if (!lora_ativado) {
    switch (state) {
      case ST_VERIFICANDO_SWITCHS:
        digitalWrite(PINO_CH1_RELE, LOW);
        digitalWrite(PINO_CH2_RELE, LOW);
        digitalWrite(PINO_CH3_RELE, LOW);
        det_autorizada = false;
        delay(30);
        if (!ler_est1 && !ler_est2 && !ler_est3 && !ler_deto) {
          Serial.println("Acione o primeiro estágio quando quiser.");
          state = ST_ESTAGIO1;
        } else {
          Serial.println("Por segurança desligue todas as chaves.");
        }
        break;

      case ST_ESTAGIO1:
        delay(30);
        if (ler_est1 && !ler_est2 && !ler_est3 && !ler_deto) {
          Serial.println("Estágio 1 acionado, acione o segundo quando quiser.");
          digitalWrite(PINO_CH1_RELE, HIGH);
          state = ST_ESTAGIO2;
        } else if (ler_est2 || ler_est3 || ler_deto) {
          state = ST_VERIFICANDO_SWITCHS;
        }
        break;

      case ST_ESTAGIO2:
        delay(50);
        if (ler_est1 && ler_est2 && !ler_est3 && !ler_deto) {
          Serial.println("Estágio 2 acionado, acione o terceiro quando quiser.");
          digitalWrite(PINO_CH2_RELE, HIGH);
          state = ST_ESTAGIO3;
        } else if (!ler_est1 || ler_est3 || ler_deto) {
          state = ST_VERIFICANDO_SWITCHS;
        }
        break;

      case ST_ESTAGIO3:
        delay(50);
        if (ler_est1 && ler_est2 && ler_est3 && !ler_deto) {
          Serial.println("Estágio 3 acionado, detonação autorizada.");
          state = ST_DETONACAO;
        } else if (!ler_est1 || !ler_est2 || ler_deto) {
          state = ST_VERIFICANDO_SWITCHS;
        }
        break;


      case ST_DETONACAO:
        if (!(ler_est1 && ler_est2 && ler_est3 && ler_deto)) {
          if (det_autorizada && !det) Serial.println("Detonação ABORTADA.");
          det_autorizada = false;
          det = false;
          state = ST_VERIFICANDO_SWITCHS;
        } else {
          if (!det_autorizada) {
            det_autorizada = true;
            det_aut_Time = millis();
            ultimo_seg = -1;
            Serial.println("Detonação iniciada, a carga detonará em 10 segundos.");
          }

          unsigned long decorrido = millis() - det_aut_Time;

          if (decorrido >= 10000) {
            if (!det) {
              det = true;
              detTime = millis();
              Serial.println("DETONAÇÃO!");
              digitalWrite(PINO_CH3_RELE, HIGH);
            }
          } else {
            int restante = 10 - (decorrido / 1000);
            if (restante != ultimo_seg) {
              ultimo_seg = restante;
              Serial.printf("Detonação em %d...\n", restante);
            }
          }
        }
        break;
    }
  }

  if (lora_det_aut && lora_ativado) {
    unsigned long decorrido = millis() - det_aut_Time;
    if (decorrido >= 10000) {
      if (!det) {
        det = true;
        detTime = millis();
        Serial.println("DETONAÇÃO!");
        digitalWrite(PINO_CH3_RELE, HIGH);
      }
    } else {
      int restante = 10 - (decorrido / 1000);
      if (restante != ultimo_seg) {
        ultimo_seg = restante;
        Serial.printf("Detonação em %d...\n", restante);
      }
    }
  }


  if (Serial.available() > 0) {
    char command = Serial.read();

    if (command == 'q') {
      lora_ativado = true;
    } else if (command == 'w') {
      lora_ativado = false;
    } else if (command == 'e') {
      ler_est1 = true;
    } else if (command == 'r') {
      ler_est1 = false;
    } else if (command == 't') {
      ler_est2 = true;
    } else if (command == 'y') {
      ler_est2 = false;
    } else if (command == 'u') {
      ler_est3 = true;
    } else if (command == 'i') {
      ler_est3 = false;
    } else if (command == 'd') {
      ler_deto = true;
    } else if (command == 'f') {
      ler_deto = false;
    }
  }

  if (newCommand) {
    newCommand = false;
    handleCommand();
  }
}