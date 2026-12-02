#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

// Defina os pinos escolhidos para o segundo barramento I2C
#define I2C_2_SDA 38
#define I2C_2_SCL 39

Adafruit_MPU6050 mpu;

void initMPU6050(){
  Wire1.begin(I2C_2_SDA, I2C_2_SCL);
  Serial.println("Iniciando MPU6050 (HW-290) no Wire1...");
  // Passa o endereço padrão (0x68) e o ponteiro &Wire1
  if (!mpu.begin(0x68, &Wire1)) {
    Serial.println("Falha ao encontrar o chip MPU6050! Verifique as conexões.");
  } else {
    mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
  }
}

void setup() {
  Serial.begin(115200);
  while (!Serial) delay(10);
  initMPU6050();
}

void loop() {
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  Serial.print("Aceleração X: "); Serial.print(a.acceleration.x);
  Serial.print(" | Y: "); Serial.print(a.acceleration.y);
  Serial.print(" | Z: "); Serial.print(a.acceleration.z);
  Serial.println(" m/s^2");

  delay(500);
}
