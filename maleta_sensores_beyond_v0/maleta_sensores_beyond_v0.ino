#include "Arduino.h"
#include "LoRaWan_APP.h"
#include "max6675.h"
#include "SparkFun_Qwiic_Scale_NAU7802_Arduino_Library.h"
#include <Wire.h>
#include <pb_encode.h>
#include <pb.h>
#include <pb_decode.h>
#include <pb_common.h>
#include "telemetria.pb.h"
#include <SPI.h>
#include <SD.h>
#include <FS.h>
#include <Preferences.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

#define RF_FREQUENCY 915000000
#define TX_OUTPUT_POWER 5
#define LORA_BANDWIDTH 0
#define LORA_SPREADING_FACTOR 7
#define LORA_CODINGRATE 1
#define LORA_PREAMBLE_LENGTH 8
#define LORA_FIX_LENGTH_PAYLOAD_ON false
#define LORA_IQ_INVERSION_ON false

#define TRANSDUTOR_PIN  3
#define THERMOCLK_PIN   4
#define THERMODO_PIN    6
#define THERMOCS1_PIN   7
#define THERMOCS2_PIN   36
#define THERMOCS3_PIN   19
#define NAU7802_SDA_PIN 1
#define NAU7802_SCL_PIN 2
#define SD_MOSI         20
#define SD_MISO         47
#define SD_SCK          26
#define SD_CS           48
#define MPU6050_SDA_PIN 38
#define MPU6050_SCL_PIN 39

#define SEND_PACKET_BY_LORA_INTERVAL 2000
#define THERMOPAR_READ_INTERVAL      250
#define TRANSDUTOR_READ_INTERVAL     250
#define NAU7802_READ_INTERVAL        12.5
#define MPU6050_READ_INTERVAL        10

#define LOG_HEADER "t_ms;sensor;valor\n"

#define CHUNK_SIZE 200


static unsigned long int lastThermoRead = 0;
static unsigned long int lastTransdutorRead = 0;
static unsigned long int lastNAU7802Read = 0;
static unsigned long int lastLoRaPacket = 0;
static unsigned long int lastMPU6050Read = 0;
int qttThermoReads = 0;
int qttTransdutorReads = 0;
int qttNAU7802Reads = 0;
int qttMPU6050Reads = 0;
int qttFlushLines = 0;
int qttNAU7802Losses = 0;

static unsigned long int now = 0;
static unsigned long int startTime;
static unsigned long int stopTime;

MAX6675 thermocouple1(THERMOCLK_PIN, THERMOCS1_PIN, THERMODO_PIN);
MAX6675 thermocouple2(THERMOCLK_PIN, THERMOCS2_PIN, THERMODO_PIN);
MAX6675 thermocouple3(THERMOCLK_PIN, THERMOCS3_PIN, THERMODO_PIN);
NAU7802 nau;
SPIClass spiSD(HSPI);
File logFile;
Preferences prefs;
Adafruit_MPU6050 mpu;

bool mpu_6050_ok = false;
bool sd_init_ok = false;
bool sd_ok = true; // começa como true por que vai ser chamado depois, mais facil ver se errou de verdade
bool nau7802_init_ok = false;

static RadioEvents_t RadioEvents;
bool lora_idle = true;
unsigned long timer = 0;
uint8_t rxBuffer[16];
uint16_t rxSize = 0;
bool newCommand = false;
bool transferring = false;
File txFile;
uint32_t txSize = 0, txCrc = 0;

uint8_t txBuf[3 + CHUNK_SIZE];
char line[256];
char logPath[32];

/*uint8_t nanopbbuffer[128];

Telemetria txpacket = Telemetria_init_zero;
Telemetria rxpacket = Telemetria_init_zero;
size_t  packet_size = 0;*/

sensors_event_t a, g, temp;

int   packet_id = 0;
float t1 = 0;
float t2 = 0;
float t3 = 0;
float pressure = 0;
float weight = 0;
float accel_x = 0;
float accel_y = 0;
float accel_z = 0;

bool logging = false;

uint32_t crc32_update(uint32_t crc, const uint8_t *data, size_t len) {
  crc = ~crc;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (int k = 0; k < 8; k++) crc = (crc >> 1) ^ (0xEDB88320 & -(crc & 1));
  }
  return ~crc;
}

bool prepareTransfer() {
  txFile = SD.open(logPath, FILE_READ);
  if (!txFile) return false;
  txSize = txFile.size();
  uint32_t crc = 0;
  uint8_t buf[256];
  size_t n;
  while ((n = txFile.read(buf, sizeof(buf))) > 0) crc = crc32_update(crc, buf, n);
  txCrc = crc;
  return true;
}

void sendInfo() {
  txBuf[0] = 'I';
  memcpy(txBuf + 1, &txSize, 4);
  memcpy(txBuf + 5, &txCrc, 4);
  lora_idle = false;
  Radio.Send(txBuf, 9);
}

void sendChunk(uint16_t n) {
  if ((uint32_t)n * CHUNK_SIZE >= txSize) return;       // pedido fora do arquivo
  txFile.seek((uint32_t)n * CHUNK_SIZE);
  size_t len = txFile.read(txBuf + 3, CHUNK_SIZE);
  if (len == 0) return;
  txBuf[0] = 'D';
  memcpy(txBuf + 1, &n, 2);
  lora_idle = false;
  Radio.Send(txBuf, 3 + len);
}

bool initSD() {
  spiSD.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS);
  if (!SD.begin(SD_CS, spiSD)) {
    Serial.println("Failed to mount SD Card!");
    return false;
  }
  if (SD.cardType() == CARD_NONE) {
    Serial.println("No SD card attached.");
    return false;
  }
  Serial.println("SD Card mounted successfully!");
  return true;
}

bool startLog() { 
  int i = 0;
  do { snprintf(logPath, sizeof(logPath), "/teste_%03d.csv", i++); }
  while (SD.exists(logPath));

  logFile = SD.open(logPath, FILE_WRITE);
  if (!logFile) {
    sd_ok = false;
    return false;
  }

  sd_ok = true;
  logFile.print(LOG_HEADER);
  logFile.flush();
  return true;
}

void logLine(const char *line, size_t len) {
  logFile.write((const uint8_t*)line, len);
  if (qttFlushLines >= 10) { 
    logFile.flush();
    qttFlushLines = 0;
  }

  qttFlushLines++;
}

void logSample(uint32_t t, char id, float v) {
  if(!logging) return; // se não receber o comando INICIAR não guarda no SD
  int len = snprintf(line, sizeof(line), "%lu;%c;%.2f\n", t, id, v);
  logLine(line, len);
}

void stopLog() {
  logFile.flush();
  logFile.close();
}

float read_pressure_transdutor(){
  int read = analogRead(TRANSDUTOR_PIN);

  float adc_volts = analogReadMilliVolts(TRANSDUTOR_PIN) / 1000.0;

  float sensor_volts = adc_volts * (1300.0 / 900.0);

  float p = (sensor_volts - 0.5) * 250;

  return constrain(p, 0.0, 1000.0);
}

bool initMPU6050(){
  Wire1.begin(MPU6050_SDA_PIN, MPU6050_SCL_PIN);

  Serial.println("Iniciando MPU6050 (HW-290) no Wire1...");

  if (!mpu.begin(0x68, &Wire1)) {
    Serial.println("Falha ao encontrar o chip MPU6050!");
    return false;
  }

  mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_44_HZ);
  mpu.setSampleRateDivisor(9);

  return true;
}

void readMPU6050(){
  if(mpu_6050_ok){
    mpu.getEvent(&a, &g, &temp);
    accel_x = a.acceleration.x;
    accel_y = a.acceleration.y;
    accel_z = a.acceleration.z;
  }
}

bool initNAU7802(){
  Wire.begin(NAU7802_SDA_PIN, NAU7802_SCL_PIN);

  if (!nau.begin(Wire)) {
    Serial.println("Erro ao inicializar NAU7802");
    return false;
  }

  nau.setLDO(NAU7802_LDO_3V0);
  nau.setGain(NAU7802_GAIN_128);
  nau.setSampleRate(NAU7802_SPS_80);

  if (!nau.calibrateAFE()) {
    Serial.println("Erro na calibração AFE");
    return false;
  }

  delay(250);
  return true;
}

void OnTxDone(void){
    lora_idle = true;
}

void OnTxTimeout(void){
    Serial.println("TX Timeout");
    Radio.Sleep();
    lora_idle = true;
}

void OnRxDone(uint8_t *payload, uint16_t size, int16_t rssi, int8_t snr) {
  if (size >= sizeof(rxBuffer)) size = sizeof(rxBuffer) - 1;
  memcpy(rxBuffer, payload, size);
  rxBuffer[size] = '\0';          // agora é uma string C
  newCommand = true;
  lora_idle = true;
}

void initLoRa(){
    Serial.println("LoRa Initialized");

    Mcu.begin(HELTEC_BOARD, SLOW_CLK_TPYE);
    RadioEvents.TxDone = OnTxDone;
    RadioEvents.TxTimeout = OnTxTimeout;
    RadioEvents.RxDone = OnRxDone;
    Radio.Init(&RadioEvents);
    Radio.SetChannel(RF_FREQUENCY);
    Radio.SetTxConfig(
        MODEM_LORA, TX_OUTPUT_POWER, 0, LORA_BANDWIDTH,
        LORA_SPREADING_FACTOR, LORA_CODINGRATE, LORA_PREAMBLE_LENGTH,
        LORA_FIX_LENGTH_PAYLOAD_ON, true, 0, 0, LORA_IQ_INVERSION_ON, 3000
    );
    Radio.SetRxConfig(MODEM_LORA, LORA_BANDWIDTH, LORA_SPREADING_FACTOR, LORA_CODINGRATE,
        0, LORA_PREAMBLE_LENGTH, 0, LORA_FIX_LENGTH_PAYLOAD_ON,
        0, true, 0, 0, LORA_IQ_INVERSION_ON, true);
}

void tare(){
  Serial.println("Não encoste na balanca! Fazendo a tara em 3 segundos...");
  delay(3000);

  nau.calculateZeroOffset(32, 1000);
}

void calibrateNAU7802(){
  tare();
  Serial.println("Coloque o objeto de 1000g (1kg) agora! Aguardando 10 segundos.");
  delay(10000);
  nau.calculateCalibrationFactor(1000.0, 32, 1000);
  saveCalibrationFactor();
  Serial.println("Calibração concluida!");
}

void saveCalibrationFactor() {
  prefs.begin("nau", false);                       // false = leitura e escrita
  prefs.putFloat("cal", nau.getCalibrationFactor());
  prefs.end();
}

bool loadCalibrationFactor() {
  prefs.begin("nau", true);                        // true = só leitura
  bool existe = prefs.isKey("cal");
  if (existe) nau.setCalibrationFactor(prefs.getFloat("cal"));
  prefs.end();
  return existe;
}

/*void applyNanopbEncoder(){
    pb_ostream_t stream = pb_ostream_from_buffer(nanopbbuffer, sizeof(nanopbbuffer));

    bool status = pb_encode(&stream, Telemetria_fields, &txpacket);

    if (!status) {
          Serial.println("Falhou o encode do Nanopb!");
          return;
    }
    
    packet_size = stream.bytes_written;
}

void applyNanopbDecoder() {  // test only
    pb_istream_t stream_out = pb_istream_from_buffer(nanopbbuffer, packet_size);

    bool statusDecode = pb_decode(&stream_out, Telemetria_fields, &rxpacket);

    if (!statusDecode) {
        Serial.println("Falha na decodificação!");
        return;
    }

    Serial.println("Dados decodificados com sucesso:");

    Serial.print("Id               : ");
    Serial.println(rxpacket.id);

    Serial.print("Tempo            : ");
    Serial.println(rxpacket.tempo_ms);

    Serial.print("Pressao          : ");
    Serial.println(rxpacket.pressao / 10.0, 1);

    Serial.print("Temperatura 1    : ");
    Serial.println(rxpacket.temperatura_1 / 10.0, 1);

    Serial.print("Temperatura 2    : ");
    Serial.println(rxpacket.temperatura_2 / 10.0, 1);

    Serial.print("Temperatura 3    : ");
    Serial.println(rxpacket.temperatura_3 / 10.0, 1);

    Serial.print("Peso             : ");
    Serial.println(rxpacket.peso / 10.0, 1);

    Serial.print("Accel X          : ");
    Serial.println(rxpacket.accel_x / 1000.0, 3);

    Serial.print("Accel Y          : ");
    Serial.println(rxpacket.accel_y / 1000.0, 3);

    Serial.print("Accel Z          : ");
    Serial.println(rxpacket.accel_z / 1000.0, 3);

    Serial.print("Gyro X          : ");
    Serial.println(rxpacket.gyro_x / 10.0, 1);

    Serial.print("Gyro Y          : ");
    Serial.println(rxpacket.gyro_y / 10.0, 1);

    Serial.print("Gyro Z          : ");
    Serial.println(rxpacket.gyro_z / 10.0, 1);
}

void buildTelemetryPacket() {
    txpacket = Telemetria_init_zero;

    txpacket.id = packet_id;
    txpacket.tempo_ms = millis();

    // Pressure transducer
    txpacket.pressao = (int32_t)(pressure * 10);

    // Thermocouples
    txpacket.temperatura_1 = (int32_t)(t1 * 10);
    txpacket.temperatura_2 = (int32_t)(t2 * 10);
    txpacket.temperatura_3 = (int32_t)(t3 * 10);

    // Load cell
    txpacket.peso = (int32_t)(weight * 10);

    // Accelerometer
    txpacket.accel_x = 12.3;//(int32_t)(mpu.accelX * 1000);
    txpacket.accel_y = 10.3;//(int32_t)(mpu.accelY * 1000);
    txpacket.accel_z = 98.3;//(int32_t)(mpu.accelZ * 1000);

    // Gyroscope
    txpacket.gyro_x = 43.3;//(int32_t)(mpu.gyroX * 10);
    txpacket.gyro_y = 21.5;//(int32_t)(mpu.gyroY * 10);
    txpacket.gyro_z = 78.5;//(int32_t)(mpu.gyroZ * 10);
}*/

// formato: [0xA5][comando][~comando]
void handleCommand() {
  const char *cmd = (const char*)rxBuffer;
  Serial.printf("RX: %s\n", cmd);

  if (strcmp(cmd, "ARMAR") == 0)        { /* armar */ }
  else if (strcmp(cmd, "INICIAR") == 0 && !logging) {
    if (!startLog()) { Serial.println("Falha ao abrir arquivo no SD"); return; }
    startTime = millis();
    qttFlushLines = 0;
    logging = true;
    Serial.println("Logging inicado.");
  }
  else if (strcmp(cmd, "DADOS") == 0) {
    char msg[128];
    int len = snprintf(msg, sizeof(msg), "T1=%.1f T2=%.1f T3=%.1f P=%.1f W=%.1f X=%.1f Y=%.1f Z=%.1f", t1, t2, t3, pressure, weight, accel_x, accel_y, accel_z);
    lora_idle = false;
    Radio.Send((uint8_t*)msg, len);
  }
  else if (strcmp(cmd, "HEALTH") == 0){
    char msg[128];
    int len = snprintf(msg, sizeof(msg), "SD_I= %d SD= %d MPU= %d NAU_I= %d NAU_L= %d", sd_init_ok, sd_ok, mpu_6050_ok, nau7802_init_ok, qttNAU7802Losses);
    lora_idle = false;
    Radio.Send((uint8_t*)msg, len);
  }
  else if (strcmp(cmd, "PARAR") == 0 && logging) {
    logging = false;
    stopLog();
    stopTime = millis();
    transferring = prepareTransfer();
    Serial.println(transferring ? "Teste finalizado. Pronto para transferir."
                                : "Teste finalizado, mas falhou ao abrir o arquivo.");
  }
  else if (transferring) {
    unsigned int n;
    if (strcmp(cmd, "INFO") == 0) sendInfo();
    else if (sscanf(cmd, "GET %u", &n) == 1) sendChunk(n);
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(TRANSDUTOR_PIN, INPUT);
  analogReadResolution(12);
  
  nau7802_init_ok = initNAU7802();
  sd_init_ok = initSD();
  mpu_6050_ok = initMPU6050();
  initLoRa();
  
  if(nau7802_init_ok) { calibrateNAU7802(); } // aumentar tempo de calibraçao ou enviar comando via lora
  delay(3000);
  if (!startLog()) { Serial.println("Falha ao abrir arquivo no SD"); return; }
}

void loop() {
  now = millis();
  Radio.IrqProcess();

  if(lora_idle){
    lora_idle = false;
    Radio.Rx(0);
  }

  if(newCommand){
    newCommand = false;
    handleCommand();
  }

  if (transferring) return;   // sem sensores nem telemetria durante a transferência

  if (now - lastThermoRead >= THERMOPAR_READ_INTERVAL){
    lastThermoRead = now;

    t1 = thermocouple1.readCelsius();
    t2 = thermocouple2.readCelsius();
    t3 = thermocouple3.readCelsius();

    logSample(now - startTime, '1', t1);
    logSample(now - startTime, '2', t2);
    logSample(now - startTime, '3', t3);
    qttThermoReads++;
  }

  if(now - lastTransdutorRead >= TRANSDUTOR_READ_INTERVAL){
    lastTransdutorRead = now;

    pressure = read_pressure_transdutor();
    logSample(now - startTime, 'P', pressure);
    qttTransdutorReads++;
  }

  /*if(nau7802_init_ok && (now - lastNAU7802Read >= NAU7802_READ_INTERVAL)){
    lastNAU7802Read = now;

    if(nau.available()){
      weight = nau.getWeight(true, 1, 200);
      qttNAU7802Reads++;
    }  else {
      qttNAU7802Losses++;
    }

    logSample(now - startTime, 'W', weight);
  }*/

  if(mpu_6050_ok && (now - lastMPU6050Read >= MPU6050_READ_INTERVAL)){
    lastMPU6050Read = now;

    readMPU6050();

    logSample(now - startTime, 'x', accel_x);
    logSample(now - startTime, 'y', accel_y);
    logSample(now - startTime, 'z', accel_z);
    
  }

  /*if(now - lastLoRaPacket >=  SEND_PACKET_BY_LORA_INTERVAL){ // pacote lora por enquanto só como resposta de um comando
    lastLoRaPacket = now;

    buildTelemetryPacket();
    applyNanopbEncoder();
    Serial.printf("t=%lu ms | T1=%.1f T2=%.1f T3=%.1f C | P=%.1f | Peso=%.1f g | NAU7802 Losses: %d | Logging: %d\n", now - startTime, t1, t2, t3, pressure, weight, qttNAU7802Losses, logging);
    //Radio.Send(nanopbbuffer, packet_size);
  }*/

}