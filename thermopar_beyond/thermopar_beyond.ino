#include "max6675.h"

int thermoDO = 6;
int thermoCLK = 4;

int thermoCS1 = 7;
int thermoCS2 = 36;
int thermoCS3 = 19;

MAX6675 thermocouple1(thermoCLK, thermoCS1, thermoDO);
MAX6675 thermocouple2(thermoCLK, thermoCS2, thermoDO);
MAX6675 thermocouple3(thermoCLK, thermoCS3, thermoDO);


void setup() {
  Serial.begin(9600);

  Serial.println("MAX6675 test");
  // wait for MAX chip to stabilize
  delay(500);
}

void loop() {
  // basic readout test, just print the current temp
  
  Serial.print("C1 = "); 
  Serial.println(thermocouple1.readCelsius());


  Serial.print("C2 = "); 
  Serial.println(thermocouple2.readCelsius());

  
  Serial.print("C3 = "); 
  Serial.println(thermocouple2.readCelsius());


  // For the MAX6675 to update, you must delay AT LEAST 250ms between reads!
  delay(250);
}