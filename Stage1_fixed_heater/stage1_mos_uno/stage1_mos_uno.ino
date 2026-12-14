/*
 * stage1_mos_uno.ino  -  MOS sensor array logger, Stage 1 (fixed sensor-heater voltage)
 * Board: Arduino Uno. Serial: 9600 baud. Built from mos_uno.ino (F8-F10); behaviour
 * unchanged apart from the settings block and time_sec no longer wrapping after 9 h.
 *
 * Reads TGS2600, TGS2602, TGS2620, TGS2611 (A0-A3) and the heater voltage (A4) once a
 * second, holds the sensor heater at TARGET_HEATER_VOLTAGE with the heater digipot,
 * and sets each load digipot to its FIXED code.
 * Data line:  time_sec,MOS1,MOS2,MOS3,MOS4,Heater Voltage: 4.49512
 * Calibration mode: switch on pin 2 HIGH -> pots step toward `baseline` volts and the
 * line shows the four voltages and UP/DOWN/OK per pot (no time_sec).
 */

#include <SPI.h>

// ============================ USER SETTINGS ================================
// Upload again after any change.
const float TARGET_HEATER_VOLTAGE    = 4.5;   // MOS sensor-heater voltage held all run, V
const float HEATER_VOLTAGE_TOLERANCE = 0.05;  // regulation band, V

// Load potentiometer codes (0-255), applied at start-up and after calibration mode.
// Find them with calibration mode (switch on pin 2 HIGH): each pot steps until its
// sensor reads about `baseline` volts in clean air; copy the printed codes here.
// F8-F9 used 3 / 70 / 2 / 32; F10 and all later sessions used 10 / 70 / 8 / 32.
const int FIXED_TGS2600 = 10;
const int FIXED_TGS2602 = 70;
const int FIXED_TGS2620 = 8;
const int FIXED_TGS2611 = 32;
const float baseline = 1.00000;               // calibration-mode target for every sensor, V
// ========================== END OF USER SETTINGS ===========================

#define tgs2600_port A0
#define tgs2602_port A1
#define tgs2620_port A2
#define tgs2611_port A3
#define heatervoltage_port A4

#define sensor_heater_input 9
#define sensing_material_input 8
#define pneumatics_input 10

#define calibrationSwitch 2

#define digiPot_TGS2600 7
#define digiPot_TGS2602 6
#define digiPot_TGS2620 5
#define digiPot_TGS2611 4

unsigned long time_sec = 0;
int digital_tgs2600 = 0;
float analogue_tgs2600 = 0;
int digital_tgs2602 = 0;
float analogue_tgs2602 = 0;
int digital_tgs2620 = 0;
float analogue_tgs2620 = 0;
int digital_tgs2611 = 0;
float analogue_tgs2611 = 0;
int digital_heatervoltage = 0;
float real_heatervoltage = 0;
float analogue_heatervoltage = 0;


bool potsFixed = false;          // true once fixed values written for this run

int issueCalibration = 0;
int commandByte = B00010001;
int commandByte_V2 = 0x00;
int dataByte_TGS2600 = 128;
int dataByte_TGS2602 = 128;
int dataByte_TGS2620 = 128;
int dataByte_TGS2611 = 128;
int dataByte_heater = 73;

SPISettings settingsForDigiPot(1000000, MSBFIRST, SPI_MODE0);


void setup()
{
  pinMode(calibrationSwitch, INPUT);
  pinMode(digiPot_TGS2600, OUTPUT);
  pinMode(digiPot_TGS2602, OUTPUT);
  pinMode(digiPot_TGS2620, OUTPUT);
  pinMode(digiPot_TGS2611, OUTPUT);
  pinMode(sensor_heater_input, OUTPUT);

  void initialiseSlaveSelect();

  Serial.begin(9600);
  SPI.begin();

  digiPotDataWrite(sensor_heater_input, commandByte_V2, dataByte_heater);
  digiPotDataWrite(digiPot_TGS2600, commandByte, dataByte_TGS2600);
  digiPotDataWrite(digiPot_TGS2602, commandByte, dataByte_TGS2602);
  digiPotDataWrite(digiPot_TGS2620, commandByte, dataByte_TGS2620);
  digiPotDataWrite(digiPot_TGS2611, commandByte, dataByte_TGS2611);
}

void initialiseSlaveSelect()
{
  digitalWrite(digiPot_TGS2600, HIGH);
  digitalWrite(digiPot_TGS2602, HIGH);
  digitalWrite(digiPot_TGS2620, HIGH);
  digitalWrite(digiPot_TGS2611, HIGH);
  digitalWrite(sensor_heater_input, HIGH);
  digitalWrite(sensing_material_input, HIGH);
  digitalWrite(pneumatics_input, HIGH);
}

void digiPotDataWrite(int slaveSelect, int firstByte, int secondByte)
{
  SPI.beginTransaction(settingsForDigiPot);
  digitalWrite(slaveSelect, LOW);
  delay(100);
  SPI.transfer(firstByte);
  SPI.transfer(secondByte);
  delay(100);
  digitalWrite(slaveSelect, HIGH);
  SPI.endTransaction();
}

// --- Apply the fixed digipot values for normal operation (NEW) ---
void applyFixedDigiPots()
{
  dataByte_TGS2600 = FIXED_TGS2600;
  dataByte_TGS2602 = FIXED_TGS2602;
  dataByte_TGS2620 = FIXED_TGS2620;
  dataByte_TGS2611 = FIXED_TGS2611;

  digiPotDataWrite(digiPot_TGS2600, commandByte, dataByte_TGS2600);
  digiPotDataWrite(digiPot_TGS2602, commandByte, dataByte_TGS2602);
  digiPotDataWrite(digiPot_TGS2620, commandByte, dataByte_TGS2620);
  digiPotDataWrite(digiPot_TGS2611, commandByte, dataByte_TGS2611);

  Serial.print("# POTS FIXED: 2600=");  Serial.print(dataByte_TGS2600);
  Serial.print(" 2602=");               Serial.print(dataByte_TGS2602);
  Serial.print(" 2620=");               Serial.print(dataByte_TGS2620);
  Serial.print(" 2611=");               Serial.println(dataByte_TGS2611);
}

void regulateHeaterVoltage()
{
  digital_heatervoltage = analogRead(heatervoltage_port);
  analogue_heatervoltage = 5.0 * float(digital_heatervoltage + 1) / 1024.0;

  float deviation = analogue_heatervoltage - TARGET_HEATER_VOLTAGE;

  if (abs(deviation) > HEATER_VOLTAGE_TOLERANCE)
  {
    if (deviation < 0 && dataByte_heater < 255)
    {
      dataByte_heater++;
      digiPotDataWrite(sensor_heater_input, commandByte_V2, dataByte_heater);
    }
    else if (deviation > 0 && dataByte_heater > 0)
    {
      dataByte_heater--;
      digiPotDataWrite(sensor_heater_input, commandByte_V2, dataByte_heater);
    }
  }
}

void calibrate()
{
  float deviation = 0;
  int initialDataByte_TGS2600 = dataByte_TGS2600;
  int initialDataByte_TGS2602 = dataByte_TGS2602;
  int initialDataByte_TGS2620 = dataByte_TGS2620;
  int initialDataByte_TGS2611 = dataByte_TGS2611;

  digital_tgs2600 = analogRead(tgs2600_port);
  analogue_tgs2600 = 5 * float(digital_tgs2600 + 1) / 1024;
  Serial.print(String(analogue_tgs2600, 5)); Serial.print(",");

  digital_tgs2602 = analogRead(tgs2602_port);
  analogue_tgs2602 = 5 * float(digital_tgs2602 + 1) / 1024;
  Serial.print(String(analogue_tgs2602, 5)); Serial.print(",");

  digital_tgs2620 = analogRead(tgs2620_port);
  analogue_tgs2620 = 5 * float(digital_tgs2620 + 1) / 1024;
  Serial.print(String(analogue_tgs2620, 5)); Serial.print(",");

  digital_tgs2611 = analogRead(tgs2611_port);
  analogue_tgs2611 = 5 * float(digital_tgs2611 + 1) / 1024;
  Serial.print(String(analogue_tgs2611, 5));

  Serial.println();

  // TGS2600
  deviation = analogue_tgs2600 - baseline;
  if (abs(deviation) < 0.02)                                       { Serial.print("OK, "); }
  else if (deviation < 0 && dataByte_TGS2600 < 255) { dataByte_TGS2600 = initialDataByte_TGS2600 + 1; digiPotDataWrite(digiPot_TGS2600, commandByte, dataByte_TGS2600); Serial.print("UP ("); Serial.print(dataByte_TGS2600); Serial.print("), "); }
  else if (deviation < 0)                                          { Serial.print("MAX, "); }
  else if (deviation > 0 && dataByte_TGS2600 > 1)   { dataByte_TGS2600 = initialDataByte_TGS2600 - 1; digiPotDataWrite(digiPot_TGS2600, commandByte, dataByte_TGS2600); Serial.print("DOWN ("); Serial.print(dataByte_TGS2600); Serial.print("), "); }
  else                                                             { Serial.print("MIN, "); }

  // TGS2602
  deviation = analogue_tgs2602 - baseline;
  if (abs(deviation) < 0.02)                                       { Serial.print("OK, "); }
  else if (deviation < 0 && dataByte_TGS2602 < 255) { dataByte_TGS2602 = initialDataByte_TGS2602 + 1; digiPotDataWrite(digiPot_TGS2602, commandByte, dataByte_TGS2602); Serial.print("UP ("); Serial.print(dataByte_TGS2602); Serial.print("), "); }
  else if (deviation < 0)                                          { Serial.print("MAX, "); }
  else if (deviation > 0 && dataByte_TGS2602 > 1)   { dataByte_TGS2602 = initialDataByte_TGS2602 - 1; digiPotDataWrite(digiPot_TGS2602, commandByte, dataByte_TGS2602); Serial.print("DOWN ("); Serial.print(dataByte_TGS2602); Serial.print("), "); }
  else                                                             { Serial.print("MIN, "); }

  // TGS2620
  deviation = analogue_tgs2620 - baseline;
  if (abs(deviation) < 0.02)                                       { Serial.print("OK, "); }
  else if (deviation < 0 && dataByte_TGS2620 < 255) { dataByte_TGS2620 = initialDataByte_TGS2620 + 1; digiPotDataWrite(digiPot_TGS2620, commandByte, dataByte_TGS2620); Serial.print("UP ("); Serial.print(dataByte_TGS2620); Serial.print("), "); }
  else if (deviation < 0)                                          { Serial.print("MAX, "); }
  else if (deviation > 0 && dataByte_TGS2620 > 1)   { dataByte_TGS2620 = initialDataByte_TGS2620 - 1; digiPotDataWrite(digiPot_TGS2620, commandByte, dataByte_TGS2620); Serial.print("DOWN ("); Serial.print(dataByte_TGS2620); Serial.print("), "); }
  else                                                             { Serial.print("MIN, "); }

  // TGS2611
  deviation = analogue_tgs2611 - baseline;
  if (abs(deviation) < 0.02)                                       { Serial.print("OK"); }
  else if (deviation < 0 && dataByte_TGS2611 < 255) { dataByte_TGS2611 = initialDataByte_TGS2611 + 1; digiPotDataWrite(digiPot_TGS2611, commandByte, dataByte_TGS2611); Serial.print("UP ("); Serial.print(dataByte_TGS2611); Serial.print(") "); }
  else if (deviation < 0)                                          { Serial.print("MAX"); }
  else if (deviation > 0 && dataByte_TGS2611 > 1)   { dataByte_TGS2611 = initialDataByte_TGS2611 - 1; digiPotDataWrite(digiPot_TGS2611, commandByte, dataByte_TGS2611); Serial.print("DOWN ("); Serial.print(dataByte_TGS2611); Serial.print(") "); }
  else                                                             { Serial.print("MIN"); }

  Serial.println();
}

void loop()
{
  issueCalibration = digitalRead(calibrationSwitch);

  while (issueCalibration == 1)
  {
    calibrate();
    regulateHeaterVoltage();
    delay(100);
    issueCalibration = digitalRead(calibrationSwitch);
    time_sec = 0;
    potsFixed = false;          // re-apply fixed values on exit from calibration
  }

  // --- Lock digipots to fixed values for normal operation (NEW) ---
  if (!potsFixed)
  {
    applyFixedDigiPots();
    potsFixed = true;
  }

  regulateHeaterVoltage();

  Serial.print(time_sec); Serial.print(",");

  digital_tgs2600 = analogRead(tgs2600_port);
  analogue_tgs2600 = 5 * float(digital_tgs2600 + 1) / 1024;
  Serial.print(String(analogue_tgs2600, 5)); Serial.print(",");

  digital_tgs2602 = analogRead(tgs2602_port);
  analogue_tgs2602 = 5 * float(digital_tgs2602 + 1) / 1024;
  Serial.print(String(analogue_tgs2602, 5)); Serial.print(",");

  digital_tgs2620 = analogRead(tgs2620_port);
  analogue_tgs2620 = 5 * float(digital_tgs2620 + 1) / 1024;
  Serial.print(String(analogue_tgs2620, 5)); Serial.print(",");

  digital_tgs2611 = analogRead(tgs2611_port);
  analogue_tgs2611 = 5 * float(digital_tgs2611 + 1) / 1024;
  Serial.print(String(analogue_tgs2611, 5)); Serial.print(",");

  // Re-read heater voltage for display (regulateHeaterVoltage already updated it, but re-read for accuracy)
  digital_heatervoltage = analogRead(heatervoltage_port);
  analogue_heatervoltage = 5.0 * float(digital_heatervoltage + 1) / 1024.0;
  Serial.print("Heater Voltage: "); Serial.print(String(analogue_heatervoltage, 5));

  Serial.println();
  time_sec++;
  delay(800);
  delay(200);
}
