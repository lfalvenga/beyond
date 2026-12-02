#include "Arduino.h"
#include "LoRaWan_APP.h"

// Têm que ser IGUAIS aos da base
#define RF_FREQUENCY                915000000
#define TX_OUTPUT_POWER             5
#define LORA_BANDWIDTH              0
#define LORA_SPREADING_FACTOR       7
#define LORA_CODINGRATE             1
#define LORA_PREAMBLE_LENGTH        8
#define LORA_FIX_LENGTH_PAYLOAD_ON  false
#define LORA_IQ_INVERSION_ON        false

#define CMD_ESTAGIO1 "EST1"
#define CMD_ESTAGIO2 "EST2"
#define CMD_ESTAGIO3 "EST3"
#define CMD_RST       "RST"

#define PINO_SWITCH_ESTAGIO_1          7
#define PINO_SWITCH_ESTAGIO_2          6
#define PINO_SWITCH_ESTAGIO_3          5
#define PINO_SWITCH_ATIVAR_DETONACAO   19 //confirmar
#define PINO_SWITCH_ATIVAR_LORA        20 //confirmar

#define PINO_LED_ESTAGIO_1             3
#define PINO_LED_ESTAGIO_2             2
#define PINO_LED_ESTAGIO_3             38
#define PINO_LED_LORA_ATIVADO          35 //confirmar 

typedef enum {
    ST_VERIFICANDO_SWITCHS = 0, ST_ESTAGIO1, ST_ESTAGIO2, ST_ESTAGIO3, ST_PREDETONACAO, ST_DETONACAO
} States;

States state = ST_VERIFICANDO_SWITCHS; 
bool lora_anterior = false,
bool lora_ativado = false,
bool ler_est1, ler_est2, ler_est3, ler_predeto, ler_deto;



static RadioEvents_t RadioEvents;
bool lora_idle = true;
uint8_t rxBuffer[16];
bool newCommand = false;

void OnTxDone(void)    { lora_idle = true; }
void OnTxTimeout(void) { Radio.Sleep(); lora_idle = true; }

void OnRxDone(uint8_t *payload, uint16_t size, int16_t rssi, int8_t snr) {
  if (size >= sizeof(rxBuffer)) size = sizeof(rxBuffer) - 1;
  memcpy(rxBuffer, payload, size);
  rxBuffer[size] = '\0';
  newCommand = true;
  lora_idle = true;
}

void configurePins(){
  pinMode(PINO_SWITCH_ESTAGIO_1, INPUT_PULLUP);
  pinMode(PINO_SWITCH_ESTAGIO_2, INPUT_PULLUP);
  pinMode(PINO_SWITCH_ESTAGIO_3, INPUT_PULLUP);
  pinMode(PINO_SWITCH_ATIVAR_DETONACAO, INPUT_PULLUP);
  pinMode(PINO_SWITCH_ATIVAR_LORA, INPUT_PULLUP);

  // Configurando os LEDs como saída
  pinMode(PINO_LED_ESTAGIO_1, OUTPUT);
  pinMode(PINO_LED_ESTAGIO_2, OUTPUT);
  pinMode(PINO_LED_ESTAGIO_3, OUTPUT);
  pinMode(PINO_LED_LORA_ATIVADO, OUTPUT);

  pinMode(PINO_LED_ALERTA, OUTPUT); // debug only

  
  // Garante que tudo começa desligado (LOW)
  digitalWrite(PINO_LED_ESTAGIO_1, LOW);  
  digitalWrite(PINO_LED_ESTAGIO_2, LOW);  
  digitalWrite(PINO_LED_ESTAGIO_3, LOW);
  digitalWrite(PINO_LED_LORA_ATIVADO, LOW);

  digitalWrite(PINO_LED_ALERTA, LOW); // debug only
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

void sendAck(const char *cmd) {
  char msg[32];
  int len = snprintf(msg, sizeof(msg), "ACK %s", cmd);
  lora_idle = false;
  Radio.Send((uint8_t*)msg, len);
}

void handleCommand() {
  const char *cmd = (const char*)rxBuffer;
  Serial.printf("RX: %s\n", cmd);

  if (strcmp(cmd, CMD_ESTAGIO1) == 0) {
    sendAck(cmd);
    Serial.println("ACK estágio 1 enviado");
  } 
  else if (strcmp(cmd, CMD_ESTAGIO2) == 0){
    sendAck(cmd);
    Serial.println("ACK estágio 2 enviado");
  }
  else if (strcmp(cmd, CMD_ESTAGIO3) == 0){
    sendAck(cmd);
    Serial.println("ACK estágio 3 enviado");
  } 
  else if(strcmp(cmd, CMD_RST) == 0){
    sendAcK(cmd);
    Serial.println("ACK reset enviado");
  }
}

void setup() {
  Serial.begin(115200);
  initLoRa();
  configurePins();
  Serial.println("Placa pronta, aguardando comando.");
}

void loop() {
  Radio.IrqProcess();

  lora_ativado = (digitalRead(PINO_SWITCH_ATIVAR_LORA) == LOW);
  ler_est1 = (digitalRead(PINO_SWITCH_ESTAGIO_1) == LOW);
  ler_est2 = (digitalRead(PINO_SWITCH_ESTAGIO_2) == LOW);
  ler_est3 = (digitalRead(PINO_SWITCH_ESTAGIO_3) == LOW);
  ler_deto = (digitalRead(PINO_SWITCH_ATIVAR_DETONACAO) == LOW);
  digitalWrite(PINO_LED_LORA_ATIVADO, lora_ativado);

  if (lora_idle) {
    lora_idle = false;
    Radio.Rx(0);
  }

  if(!lora_anterior != lora_ativado){ // garante que quando trocar o modo, os estados resetam
    lora_anterior = lora_ativado;
    state = ST_VERIFICANDO_SWITCHS;
  }

  if(!lora_ativado){
    switch (state) {
    case ST_VERIFICANDO_SWITCHS:
      delay(30);
      if(!ler_est1 && !ler_est2 && !ler_est3 && !ler_predeto && !ler_deto){
        digitalWrite(PINO_LED_ALERTA, LOW);
        Serial.println("Acione o primeiro estágio quando quiser.");
        state = ST_ESTAGIO1;
      } else{
        digitalWrite(PINO_LED_ALERTA, HIGH);
        Serial.println("Por segurança desligue todas as chaves.");
      }
      break;
 
    case ST_ESTAGIO1:
      delay(30);
      if(ler_est1 && !ler_est2 && !ler_est3){
        digitalWrite(PINO_LED_ALERTA, LOW);
        Serial.println("Estágio 1 acionado, acione o segundo quando quiser.");
        state =  ST_ESTAGIO2;
      } else if (ler_est2 || ler_est3){
        digitalWrite(PINO_LED_ALERTA, HIGH);
        state = ST_VERIFICANDO_SWITCHS;
      }
      break;
    
    case ST_ESTAGIO2:
      delay(50);
      if(ler_est1 && ler_est2 && !ler_est3){
        digitalWrite(PINO_LED_ALERTA, LOW);
        Serial.println("Estágio 2 acionado, acione o terceiro quando quiser.");
        state = ST_ESTAGIO3;
      } else if (!ler_est1 || ler_est3){
        digitalWrite(PINO_LED_ALERTA, HIGH);
        state = ST_VERIFICANDO_SWITCHS;
      }
      break;

    case ST_ESTAGIO3:
      delay(50);
      if(ler_est1 && ler_est2 && ler_est3){
        digitalWrite(PINO_LED_ALERTA,LOW);
        Serial.println("Estágio 3 acionado, pré-detonação autorizada.");
        state = ST_DETONACAO;
      } else if (!ler_est1 || !ler_est2){
        digitalWrite(PINO_LED_ALERTA, HIGH);
        state = ST_VERIFICANDO_SWITCHS;
      }
      break;

    case ST_PREDETONACAO:
      delay(50);
      break;
    }
  }





  if (newCommand) {
    newCommand = false;
    handleCommand();
  }
}