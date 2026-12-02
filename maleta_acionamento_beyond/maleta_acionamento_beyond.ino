#include "LoRaWan_APP.h"
#include "Arduino.h"

#define RF_FREQUENCY                                865000000 // Hz

#define TX_OUTPUT_POWER                             5        // dBm

#define LORA_BANDWIDTH                              0         // [0: 125 kHz,
                                                              //  1: 250 kHz,
                                                              //  2: 500 kHz,
                                                              //  3: Reserved]
#define LORA_SPREADING_FACTOR                       7         // [SF7..SF12]
#define LORA_CODINGRATE                             1         // [1: 4/5,
                                                              //  2: 4/6,
                                                              //  3: 4/7,
                                                              //  4: 4/8]
#define LORA_PREAMBLE_LENGTH                        8         // Same for Tx and Rx
#define LORA_SYMBOL_TIMEOUT                         0         // Symbols
#define LORA_FIX_LENGTH_PAYLOAD_ON                  false
#define LORA_IQ_INVERSION_ON                        false


#define RX_TIMEOUT_VALUE                            1000
#define BUFFER_SIZE                                 30 // Define the payload size here

#define PINO_SWITCH_ESTAGIO_1          7
#define PINO_SWITCH_ESTAGIO_2          6
#define PINO_SWITCH_ESTAGIO_3          5
#define PINO_SWITCH_ATIVAR_DETONACAO   19 //confirmar
#define PINO_SWITCH_ATIVAR_LORA        20 //confirmar

#define PINO_LED_ESTAGIO_1             3
#define PINO_LED_ESTAGIO_2             2
#define PINO_LED_ESTAGIO_3             38
#define PINO_LED_LORA_ATIVADO          35 //confirmar 

#define PINO_LED_ALERTA                33 //debug only

typedef enum {
    ST_VERIFICANDO_SWITCHS = 0, ST_ESTAGIO1, ST_ESTAGIO2, ST_ESTAGIO3, ST_DETONACAO
} States;

States state = ST_VERIFICANDO_SWITCHS; 

char txpacket[BUFFER_SIZE];
char rxpacket[BUFFER_SIZE];

static RadioEvents_t RadioEvents;
void OnTxDone( void );
void OnTxTimeout( void );
void OnRxDone( uint8_t *payload, uint16_t size, int16_t rssi, int8_t snr );

int16_t txNumber;
bool sleepMode = false;
int16_t Rssi,rxSize;

bool ler_est1, ler_est2, ler_est3, ler_deto;
bool lora_anterior = false, enviarAck = false;
volatile bool rxDone = false, txDone = false, txTimeout = false;


void OnTxDone(void)    { txDone = true; }
void OnTxTimeout(void) { txTimeout = true; Radio.Sleep(); }
void OnRxDone(uint8_t *payload, uint16_t size, int16_t rssi, int8_t snr) {
  if (size >= BUFFER_SIZE) size = BUFFER_SIZE - 1;   // evita estourar o buffer
  Rssi = rssi; rxSize = size;
  memcpy(rxpacket, payload, size);
  rxpacket[size] = '\0';
  Radio.Sleep();
  rxDone = true;
}


void setup() {
  Serial.begin(115200);
  Mcu.begin(HELTEC_BOARD,SLOW_CLK_TPYE);
  txNumber=0;
  Rssi=0;

  RadioEvents.TxDone = OnTxDone;
  RadioEvents.TxTimeout = OnTxTimeout;
  RadioEvents.RxDone = OnRxDone;

  Radio.Init( &RadioEvents );
  Radio.SetChannel( RF_FREQUENCY );
  Radio.SetTxConfig( MODEM_LORA, TX_OUTPUT_POWER, 0, LORA_BANDWIDTH,
                                   LORA_SPREADING_FACTOR, LORA_CODINGRATE,
                                   LORA_PREAMBLE_LENGTH, LORA_FIX_LENGTH_PAYLOAD_ON,
                                   true, 0, 0, LORA_IQ_INVERSION_ON, 3000 );

  Radio.SetRxConfig( MODEM_LORA, LORA_BANDWIDTH, LORA_SPREADING_FACTOR,
                                   LORA_CODINGRATE, 0, LORA_PREAMBLE_LENGTH,
                                   LORA_SYMBOL_TIMEOUT, LORA_FIX_LENGTH_PAYLOAD_ON,
                                   0, true, 0, 0, LORA_IQ_INVERSION_ON, true );
  // Configurando as entradas com Pull-Up interno (Ativa com GND)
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

void loop() {
  Radio.IrqProcess();

  //bool lora_ativado = (digitalRead(PINO_SWITCH_ATIVAR_LORA) == LOW);
  bool lora_ativado = true; // debug
  digitalWrite(PINO_LED_LORA_ATIVADO, lora_ativado);

  if (lora_ativado != lora_anterior) {
    lora_anterior = lora_ativado;
    state = ST_VERIFICANDO_SWITCHS;
    ler_est1 = ler_est2 = ler_est3 = false;
    if (lora_ativado) Radio.Rx(0);
  }

  if (!lora_ativado) {
    ler_est1 = (digitalRead(PINO_SWITCH_ESTAGIO_1) == LOW);
    ler_est2 = (digitalRead(PINO_SWITCH_ESTAGIO_2) == LOW);
    ler_est3 = (digitalRead(PINO_SWITCH_ESTAGIO_3) == LOW);
    ler_deto = (digitalRead(PINO_SWITCH_ATIVAR_DETONACAO) == LOW);
  } else {
    if (rxDone) {
      rxDone = false;
      if (strlen(rxpacket) == 4) {
        ler_est1 = rxpacket[0] == '1';
        ler_est2 = rxpacket[1] == '1';
        ler_est3 = rxpacket[2] == '1';
        ler_deto = rxpacket[3] == '1';
        enviarAck = true;
      } else Radio.Rx(0);
    }
    if (txDone || txTimeout) {
      txDone = txTimeout = false;
      Radio.Rx(0);
    }
  }

    digitalWrite(PINO_LED_ESTAGIO_1, ler_est1);
    digitalWrite(PINO_LED_ESTAGIO_2, ler_est2);
    digitalWrite(PINO_LED_ESTAGIO_3, ler_est3);

    if(ler_est1 && ler_est2 && ler_est3){    // debug only
      digitalWrite(PINO_LED_ALERTA, HIGH);
    } else{
      digitalWrite(PINO_LED_ALERTA, LOW);
    }

    switch (state) {
    case ST_VERIFICANDO_SWITCHS:
      delay(30);
      if(!ler_est1 && !ler_est2 && !ler_est3){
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
        Serial.println("Estágio 3 acionado, detonação autorizada.");
        state = ST_DETONACAO;
      } else if (!ler_est1 || !ler_est2){
        digitalWrite(PINO_LED_ALERTA, HIGH);
        state = ST_VERIFICANDO_SWITCHS;
      }
      break;

    case ST_DETONACAO:
      delay(50);
      break;
    }

    if (enviarAck) {                              // depois da máquina rodar
      enviarAck = false;
      snprintf(txpacket, sizeof(txpacket), "ACK:%d", state-1);
      Serial.printf("ACK:%d enviado com sucesso.\n", state-1);
      Radio.Send((uint8_t *)txpacket, strlen(txpacket));
}


}


