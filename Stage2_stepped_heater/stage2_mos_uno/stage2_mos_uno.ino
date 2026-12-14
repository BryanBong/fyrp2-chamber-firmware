/*
 * stage2_mos_uno.ino  -  MOS sensor array logger, Stage 2 (stepped sensor-heater voltage)
 * Board: Arduino Uno. Serial: 9600 baud. Built from mos_vsweep.ino (M1); behaviour
 * unchanged apart from the settings block.
 *
 * As stage1_mos_uno, plus a settable heater voltage:
 *  - "V4.3" + newline sets the heater target (clamped HEATER_V_MIN-HEATER_V_MAX).
 *    run_logger.py sends these itself when STEPPED_HEATER = True.
 *  - Regulation uses the mean of 16 ADC reads, so neighbouring 0.1 V steps do not overlap.
 *  - Event lines: "# VSET 4.30" on a new target, "# VREACHED 4.30" once in band for
 *    REACHED_LOOPS loops, "# VSTATUS set=4.30 reached=1" every 60 loops.
 * Data line (same as Stage 1):  time_sec,MOS1,MOS2,MOS3,MOS4,Heater Voltage: x
 */

#include <SPI.h>

// ============================ USER SETTINGS ================================
// Upload again after any change.
const float START_HEATER_V = 4.5;             // heater voltage at power-up, until the PC sends "V<volts>"
const float HEATER_V_MIN = 4.00, HEATER_V_MAX = 5.00;   // commanded voltages are clamped to this range
const float HEATER_VOLTAGE_TOLERANCE = 0.03;  // regulation band on the 16-read mean, V
const int   REACHED_LOOPS = 10;               // loops in band before "# VREACHED" is sent

// Load potentiometer codes (0-255), as in stage1_mos_uno. M1-M5 and B1-B5 used 10 / 70 / 8 / 32.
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

float targetHeaterV = START_HEATER_V;         // changed over serial with "V<volts>"
int  inBandLoops = 0;
bool reachedAnnounced = false;
unsigned long loopCount = 0;
char cmdBuf[16];
byte cmdLen = 0;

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

float meanHeaterVoltage()
{
  long sum = 0;
  for (int i = 0; i < 16; i++) sum += analogRead(heatervoltage_port);
  return 5.0 * (float(sum) / 16.0 + 1.0) / 1024.0;
}

void printTarget(const __FlashStringHelper* tag)
{
  Serial.print(tag); Serial.println(targetHeaterV, 2);
}

void readCommands()
{
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      cmdBuf[cmdLen] = 0;
      if (cmdLen > 1 && (cmdBuf[0] == 'V' || cmdBuf[0] == 'v')) {
        float v = atof(cmdBuf + 1);
        if (v >= HEATER_V_MIN - 0.001 && v <= HEATER_V_MAX + 0.001) {
          targetHeaterV = v;
          inBandLoops = 0;
          reachedAnnounced = false;
          printTarget(F("# VSET "));
        } else {
          Serial.print(F("# VSET_REJECTED ")); Serial.println(cmdBuf);
        }
      }
      cmdLen = 0;
    } else if (cmdLen < sizeof(cmdBuf) - 1) {
      cmdBuf[cmdLen++] = c;
    }
  }
}

void regulateHeaterVoltage()
{
  analogue_heatervoltage = meanHeaterVoltage();

  float deviation = analogue_heatervoltage - targetHeaterV;
  if (abs(deviation) <= HEATER_VOLTAGE_TOLERANCE) {
    if (++inBandLoops >= REACHED_LOOPS && !reachedAnnounced) {
      reachedAnnounced = true;
      printTarget(F("# VREACHED "));
    }
  } else {
    inBandLoops = 0;
  }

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

  readCommands();
  regulateHeaterVoltage();
  if (++loopCount % 60 == 0) {
    Serial.print(F("# VSTATUS set=")); Serial.print(targetHeaterV, 2);
    Serial.print(F(" reached=")); Serial.println(reachedAnnounced ? 1 : 0);
  }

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
