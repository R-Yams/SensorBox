#include <Arduino.h>
#include "myFunks_Drone.h"
#include <TinyGPSPlus.h>
#include "DFRobot_MultiGasSensor.h"
#include <SensirionI2cSen66.h>
#include <WiFiClientSecure.h>

float PM10_CF = 1.0; //default CF for PM10
static char errorMessage[64];
int16_t error;

//SEN66 
SensirionI2cSen66 Sen66;
float S66_PM1 = 0.0;
float S66_PM2_5 = 0.0;
float S66_PM4 = 0.0;
float S66_PM10 = 0.0;
float S66_HUMIDITY = 0.0;
float S66_TEMPERATURE = 0.0;
float S66_VOC_INDEX = 0.0;
float S66_NOX_INDEX = 0.0;
uint16_t S66_CO2 = 0;

// Averaging variables
int sampleCount = 0;
float sum_S66_PM1 = 0, sum_S66_PM2_5 = 0, sum_S66_PM4 = 0, sum_S66_PM10 = 0;
float sum_S66_HUMIDITY = 0, sum_S66_TEMPERATURE = 0;
float sum_S66_VOC_INDEX = 0, sum_S66_NOX_INDEX = 0;
float sum_S66_CO2 = 0;
float sum_H2S_ppm = 0, sum_NH3_ppm = 0;

// Average values to log
float avg_S66_PM1 = 0, avg_S66_PM2_5 = 0, avg_S66_PM4 = 0, avg_S66_PM10 = 0;
float avg_S66_HUMIDITY = 0, avg_S66_TEMPERATURE = 0;
float avg_S66_VOC_INDEX = 0, avg_S66_NOX_INDEX = 0;
float avg_S66_CO2 = 0;
float avg_H2S_ppm = 0, avg_NH3_ppm = 0;

#ifdef NO_ERROR
#undef NO_ERROR
#endif
#define NO_ERROR 0

//DFRobot_MultiGasSensor
float H2S_ppm = 0.0;
float NH3_ppm = 0.0;  

#define I2C_ADDRESS_H2S   0x75
#define I2C_ADDRESS_NH3   0x74
DFRobot_GAS_I2C gas_H2S(&Wire ,I2C_ADDRESS_H2S);
DFRobot_GAS_I2C gas_NH3(&Wire ,I2C_ADDRESS_NH3);


int next_reading = 0;
int addr = 0;
int MonitorID = 999;
String Vers = "2.02";
#define EEPROM_SIZE 64
bool isWritePrefs = false;
bool isBLE_enabled = false;
String BLE_deviceName = "Sen01";
int logint=1;
int displayInt = 1;

//---BLE
BLEServer* pServer = NULL;
BLECharacteristic* pCharacteristic = NULL;
bool deviceConnected = false;

#define SERVICE_UUID        "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
#define CHARACTERISTIC_UUID "beb5483e-36e1-4688-b7f5-ea07361b26a8"

class MyServerCallbacks: public BLEServerCallbacks {
    void onConnect(BLEServer* pServer) override {
      deviceConnected = true;
      Serial.println("BLE device connected");
    }

    void onDisconnect(BLEServer* pServer) {
      deviceConnected = false;
      Serial.println("BLE device disconnected");
      // Add a delay before restarting advertising to help Windows reset
      delay(500);
      // Restart advertising
      BLEDevice::startAdvertising();
      Serial.println("Advertising restarted");
    }
};

//--display
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

//---RTC
ESP32Time ESP32_rtc; 
int8_t timeOffset = 0;
String sDateRTC;
String sTimeRTC;

//---SD card reader
#define SD_MOSI     9
#define SD_MISO     8
#define SD_SCK      7
#define SD_CS       4
char filename[] = "/BBXXX-YYYYMMDD-00.CSV";
SPIClass mySPI(FSPI);  // Use FSPI bus instead of SPI
File myFile;

//---GPS
float TargetLat = 0;
float TargetLon = 0;
int Status = 0;
uint16_t gpsChkSum = 0; 
TinyGPSPlus gps;
HardwareSerial GPS_Serial(1);

// Function prototypes
byte decToBcd(byte val);
byte bcdToDec(byte val);
void getDateTime(uint16_t* date, uint16_t* time);

#define LOGO_HEIGHT   128
#define LOGO_WIDTH    64
const unsigned char DroneSplash [] = {
0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
0x00, 0x00, 0x00, 0x3F, 0xE0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
0x00, 0x00, 0x01, 0xFF, 0xF8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
0x00, 0x00, 0x03, 0xFF, 0xFE, 0x00, 0x00, 0x00, 0x00, 0xFE, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
0x00, 0x00, 0x0F, 0xE0, 0x7F, 0x00, 0x00, 0x00, 0x00, 0xFF, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00,
0x00, 0x00, 0x1F, 0x80, 0x0F, 0x80, 0x00, 0x00, 0x00, 0xE3, 0xC0, 0x00, 0x00, 0x00, 0x00, 0x00,
0x00, 0x00, 0x3E, 0x00, 0x07, 0xC0, 0x00, 0x00, 0x00, 0xE0, 0xC0, 0x00, 0x00, 0x00, 0x00, 0x00,
0x00, 0x00, 0x3C, 0x0F, 0x01, 0xE0, 0x00, 0x00, 0x00, 0xE0, 0xE7, 0x63, 0xE0, 0xEF, 0x03, 0xE0,
0x00, 0x00, 0x78, 0x3F, 0xE1, 0xF0, 0x00, 0x00, 0x00, 0xE0, 0xE7, 0xE7, 0xF8, 0xFF, 0x87, 0xF0,
0x00, 0x00, 0x70, 0x7F, 0xF0, 0xF0, 0x00, 0x00, 0x00, 0xE0, 0xE7, 0x8F, 0x38, 0xF3, 0x8E, 0x38,
0x00, 0x00, 0xF0, 0xFF, 0xF8, 0x78, 0x00, 0x00, 0x00, 0xE0, 0xE7, 0x0E, 0x1C, 0xE1, 0x8C, 0x38,
0x00, 0x00, 0xE1, 0xFF, 0xF8, 0x78, 0x00, 0x00, 0x00, 0xE0, 0xE7, 0x0C, 0x1C, 0xE1, 0x9F, 0xF8,
0x00, 0x00, 0xE1, 0xFF, 0xFC, 0x38, 0x00, 0x00, 0x00, 0xE0, 0xE7, 0x0C, 0x0C, 0xE1, 0x9F, 0xF8,
0x00, 0x01, 0xE1, 0xFF, 0xFC, 0x3C, 0x00, 0x00, 0x00, 0xE0, 0xE7, 0x0C, 0x1C, 0xE1, 0x9C, 0x00,
0x00, 0x0F, 0xE1, 0xFF, 0xFC, 0x3F, 0x80, 0x00, 0x00, 0xE1, 0xC7, 0x0E, 0x1C, 0xE1, 0x9C, 0x00,
0x00, 0x7F, 0xE1, 0xBF, 0xCC, 0x3F, 0xE0, 0x00, 0x00, 0xE3, 0xC7, 0x0F, 0x38, 0xE1, 0x8E, 0x10,
0x01, 0xFF, 0xE1, 0x8F, 0x8C, 0x3F, 0xF8, 0x00, 0x00, 0xFF, 0x87, 0x07, 0xF8, 0xE1, 0x87, 0xF8,
0x07, 0xFF, 0xE1, 0x87, 0x0C, 0x3F, 0xFE, 0x00, 0x00, 0xFE, 0x07, 0x03, 0xE0, 0xE1, 0x83, 0xE0,
0x0F, 0xFF, 0xE1, 0xC7, 0x18, 0x3F, 0xFF, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
0x1F, 0xFF, 0xF0, 0xE6, 0x38, 0x7F, 0xFF, 0xC0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
0x3F, 0xFF, 0xF8, 0xFF, 0xF1, 0xFF, 0xFF, 0xE0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
0x7F, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xF0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
0x7F, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xF0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xF8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xF8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xF8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xF8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
0xFF, 0x87, 0xFF, 0xFF, 0xFF, 0xFE, 0x1F, 0xF8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
0xFF, 0x83, 0xFF, 0xFF, 0xFF, 0xFE, 0x0F, 0xFB, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
0x7F, 0x83, 0xFF, 0xFF, 0xFF, 0xFC, 0x0F, 0xF3, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
0x7F, 0x83, 0xFF, 0xFF, 0xFF, 0xFE, 0x0F, 0xE3, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
0x3F, 0xC7, 0xFF, 0xF8, 0xFF, 0xFF, 0x1F, 0xE3, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
0x1F, 0xFF, 0xFF, 0xF0, 0x7F, 0xFF, 0xFF, 0xC3, 0x80, 0x1F, 0x01, 0xEC, 0x1E, 0xC1, 0xF0, 0xDC,
0x0F, 0xFF, 0xFF, 0xF0, 0x7F, 0xFF, 0xFF, 0x03, 0x80, 0x3F, 0xC3, 0xFC, 0x7F, 0xC7, 0xF8, 0xFC,
0x03, 0xFF, 0xFF, 0xF0, 0x7F, 0xFF, 0xFE, 0x03, 0x80, 0x71, 0xC7, 0x1C, 0x71, 0xC7, 0x18, 0xE0,
0x01, 0xFF, 0xFF, 0xF0, 0xFF, 0xFF, 0xF8, 0x03, 0x80, 0x70, 0xE7, 0x0C, 0xE0, 0xCE, 0x1C, 0xC0,
0x00, 0x7F, 0xFF, 0xFD, 0xFF, 0xFF, 0xF0, 0x03, 0x80, 0x60, 0xE6, 0x0C, 0xE0, 0xCF, 0xFC, 0xC0,
0x00, 0x1F, 0xFF, 0xFF, 0xFF, 0xFF, 0x80, 0x03, 0x80, 0xE0, 0xE6, 0x0C, 0xE0, 0xCF, 0xFC, 0xC0,
0x00, 0x03, 0xFF, 0xFF, 0xFF, 0xFC, 0x00, 0x03, 0x80, 0x60, 0xE6, 0x0C, 0xE0, 0xCE, 0x00, 0xC0,
0x00, 0x00, 0x3F, 0xFF, 0xFF, 0xC0, 0x00, 0x03, 0x80, 0x60, 0xE6, 0x0C, 0xE0, 0xCE, 0x00, 0xC0,
0x00, 0x00, 0x00, 0x3F, 0xC0, 0x00, 0x00, 0x03, 0x80, 0x71, 0xC7, 0x1C, 0x71, 0xC7, 0x18, 0xC0,
0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x03, 0xFE, 0x3F, 0xC3, 0xFC, 0x7F, 0xC7, 0xF8, 0xC0,
0x00, 0xE0, 0x00, 0x00, 0x00, 0x00, 0x78, 0x03, 0xFE, 0x1F, 0x01, 0xEC, 0x1F, 0xC1, 0xF0, 0xC0,
0x01, 0xE0, 0x00, 0x00, 0x00, 0x00, 0x3C, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x01, 0xC0, 0x00, 0x00,
0x03, 0x80, 0x00, 0x00, 0x00, 0x00, 0x1E, 0x00, 0x00, 0x00, 0x02, 0x1C, 0x61, 0xC0, 0x00, 0x00,
0x0F, 0x00, 0x00, 0x06, 0x00, 0x00, 0x0F, 0x00, 0x00, 0x00, 0x07, 0xF8, 0x7F, 0x80, 0x00, 0x00,
0x1E, 0x00, 0x00, 0x07, 0x00, 0x00, 0x03, 0x80, 0x00, 0x00, 0x01, 0xF0, 0x3F, 0x00, 0x00, 0x00,
0x3C, 0x00, 0x00, 0x07, 0x00, 0x00, 0x01, 0xE0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
0x18, 0x00, 0x00, 0x07, 0x00, 0x00, 0x00, 0xC0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
0x00, 0x00, 0x00, 0x07, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
0x00, 0x00, 0x00, 0x07, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
0x00, 0x00, 0x00, 0x07, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
0x00, 0x00, 0x00, 0x07, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
0x00, 0x00, 0x00, 0x07, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
};

// Function definitions

//Add SEN66 functions

//--------------------SEN66
void setupSEN66() {
  Sen66.begin(Wire, SEN66_I2C_ADDR_6B);
  error = Sen66.deviceReset();
  if (error != NO_ERROR & Serial){
    Serial.print("Error trying to execute deviceReset(): ");
    errorToString(error, errorMessage, sizeof errorMessage);
    Serial.println(errorMessage);
    return;
  }
  delay(1200);
  int8_t serialNumber[32] = {0};
  error = Sen66.getSerialNumber(serialNumber, 32);
  if (error != NO_ERROR  & Serial) {
    Serial.print("Error trying to execute getSerialNumber(): ");
    errorToString(error, errorMessage, sizeof errorMessage);
    Serial.println(errorMessage);
    return;
  }
  if (Serial) {
    Serial.print("serialNumber: ");
    Serial.print((const char*)serialNumber);
    Serial.println();
  }
  error = Sen66.startContinuousMeasurement();
  if (error != NO_ERROR & Serial) {
    Serial.print("Error trying to execute startContinuousMeasurement(): ");
    errorToString(error, errorMessage, sizeof errorMessage);
    Serial.println(errorMessage);
    return;
  }
}

///Add get data from SEN66 functions
void readSEN66(){
  error = Sen66.readMeasuredValues(S66_PM1, S66_PM2_5, S66_PM4, S66_PM10,
        S66_HUMIDITY, S66_TEMPERATURE, S66_VOC_INDEX, S66_NOX_INDEX, S66_CO2);  
  if (error != NO_ERROR & Serial) {
    Serial.print("Error trying to execute readMeasuredValues(): ");
    errorToString(error, errorMessage, sizeof errorMessage);
    Serial.println(errorMessage);
    return;
  }
}

//Add DFRobot functions
  //Sensor init, used to init serial port or I2C, depending on the communication mode currently used
void setupDFRSensors() {
  while(!gas_H2S.begin())
  {
    if (Serial)
      Serial.println("NO H2S Device!");
    indicatorRGB(255,0,0,"NO H2S Device!");
    delay(1000);
  }
  if (Serial)
    Serial.println("DFRobot H2S connected successfully!");
    
  while(!gas_NH3.begin())
  {
    if (Serial)
      Serial.println("NO NH3 Device!");
    indicatorRGB(255,0,0,"NO NH3 Device!");  
    delay(1000);
  }
  if (Serial)
    Serial.println("DFRobot NH3 connected successfully!");
  //Mode of obtaining data: the main controller needs to request the sensor for data
  gas_H2S.changeAcquireMode(gas_H2S.PASSIVITY);
  gas_NH3.changeAcquireMode(gas_NH3.PASSIVITY);
  delay(1000);

  /**
   *Turn on temperature compensation: gas.ON : turn on
   *             gas.OFF：turn off
   */
  gas_H2S.setTempCompensation(gas_H2S.ON);
  gas_NH3.setTempCompensation(gas_NH3.ON);
}
//set up functions to read from DFRobot sensors

void readDFRSensors() {
  H2S_ppm = gas_H2S.readGasConcentrationPPM();
  NH3_ppm = gas_NH3.readGasConcentrationPPM();
}

// Accumulate sensor readings for averaging
void accumulateSensorData() {
  sum_S66_PM1 += S66_PM1;
  sum_S66_PM2_5 += S66_PM2_5;
  sum_S66_PM4 += S66_PM4;
  sum_S66_PM10 += S66_PM10;
  sum_S66_HUMIDITY += S66_HUMIDITY;
  sum_S66_TEMPERATURE += S66_TEMPERATURE;
  sum_S66_VOC_INDEX += S66_VOC_INDEX;
  sum_S66_NOX_INDEX += S66_NOX_INDEX;
  sum_S66_CO2 += S66_CO2;
  sum_H2S_ppm += H2S_ppm;
  sum_NH3_ppm += NH3_ppm;
  sampleCount++;
}

// Compute averages from accumulated data
void computeAverages() {
  if (sampleCount > 0) {
    avg_S66_PM1 = sum_S66_PM1 / sampleCount;
    avg_S66_PM2_5 = sum_S66_PM2_5 / sampleCount;
    avg_S66_PM4 = sum_S66_PM4 / sampleCount;
    avg_S66_PM10 = sum_S66_PM10 / sampleCount;
    avg_S66_HUMIDITY = sum_S66_HUMIDITY / sampleCount;
    avg_S66_TEMPERATURE = sum_S66_TEMPERATURE / sampleCount;
    avg_S66_VOC_INDEX = sum_S66_VOC_INDEX / sampleCount;
    avg_S66_NOX_INDEX = sum_S66_NOX_INDEX / sampleCount;
    avg_S66_CO2 = sum_S66_CO2 / sampleCount;
    avg_H2S_ppm = sum_H2S_ppm / sampleCount;
    avg_NH3_ppm = sum_NH3_ppm / sampleCount;
    
    if (Serial) {
      Serial.print("Averaged ");
      Serial.print(sampleCount);
      Serial.println(" samples");
    }
  }
}

// Reset accumulators after logging
void resetAccumulators() {
  sum_S66_PM1 = 0;
  sum_S66_PM2_5 = 0;
  sum_S66_PM4 = 0;
  sum_S66_PM10 = 0;
  sum_S66_HUMIDITY = 0;
  sum_S66_TEMPERATURE = 0;
  sum_S66_VOC_INDEX = 0;
  sum_S66_NOX_INDEX = 0;
  sum_S66_CO2 = 0;
  sum_H2S_ppm = 0;
  sum_NH3_ppm = 0;
  sampleCount = 0;
}

//-----------------------------EEPROM----------------------------------------------------------------------


void setupEEPROM() {
  //Retrieve the monitor ID from EEPROM
  if (!EEPROM.begin(EEPROM_SIZE))
  {
    return; //yellow err code
  }
  int hundreds = EEPROM.read(0);
  int tens = EEPROM.read(1);
  int ones = EEPROM.read(2);

  MonitorID = hundreds * 100 + tens * 10 + ones;

  if (Serial) {
    Serial.print("Monitor ID read from EEPROM: ");
    Serial.println(MonitorID);
  }
}
//-----------------  Message  --------------------- 
// input message color and fatal or not 
// output message to serial monitor, LED color, 

//-----------------------------RBG LED--------------------------------------------------------------------
/* void setupRGB(int ledR, int ledG, int ledB){
  ledcAttach(ledR, 12000, 8);
  ledcAttach(ledG, 12000, 8);
  ledcAttach(ledB, 12000, 8);
  Serial.println("RGB setup worked");
} */

void indicatorRGB(int R2, int G2, int B2, String myString, bool fatal)
{
  if (Serial)
    Serial.println(myString);
  display.println(myString);
  display.display();
 // delay(4000);
  // ledcWrite(1, R2);
  // ledcWrite(2, G2);
  // ledcWrite(3, B2);
  if (fatal) {
    // Unrecoverable error: halt here so the last message stays on screen/serial.
    while (1) {
      delay(1000);
    }
  }
}

// ----------------------------Display----------------------------------------------------------------------
void setupDisplay(){
  // I2C device
  if(!display.begin(SSD1306_SWITCHCAPVCC, SCREEN_ADDRESS)) {
    indicatorRGB(0,0,0,"SSD1306 allocation failed", true);
  }
  display.clearDisplay();
  display.drawBitmap(0, 0, DroneSplash, 128, 64, SSD1306_WHITE);
  display.display();
  delay(3000);  
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0,0);
  display.println("DL v" + Vers + " Mon ID " + String(MonitorID));
  display.display();
  if (Serial)
    Serial.println("Display initialized successfully");
  delay(2000);
}

void updateDisplay() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setCursor(0, 0);
  String formattedDate = sDateRTC.substring(0, 4) + "-" + 
                      sDateRTC.substring(4, 6) + "-" + sDateRTC.substring(6, 8);
  display.print(formattedDate);
  display.print("   ");
  String formattedTime = sTimeRTC.substring(0, 2) + ":" + 
                      sTimeRTC.substring(2, 4) + ":" + sTimeRTC.substring(4, 6);  
  display.print(formattedTime);

  //Line 2
  display.setCursor(2, 14);
  int roundedNum = S66_PM1; // Round to zero decimal place
  display.print("PM1 " + String(roundedNum));
  roundedNum= S66_PM10; // Round to zero decimal place
  display.setCursor(48, 14);
  display.print("PM10 " + String(roundedNum) );
  display.setCursor(90, 14);
  display.print(" ug/m3");

  //Line 3
  display.setCursor(2, 28);
  roundedNum = NH3_ppm; // Round to zero decimal place
  display.print("NH3 " + String(roundedNum));
  display.setCursor(48, 28);
  roundedNum = H2S_ppm; // Round to zero decimal place
  display.print("H2S " + String(roundedNum));

  display.setCursor(95, 28);
  display.print(" ppm");

  //Line 4
  display.setCursor(2, 42);
  roundedNum = S66_TEMPERATURE; // Round to zero decimal place
  display.print("T'C " + String(roundedNum));
  roundedNum = S66_HUMIDITY; // Round to zero decimal place
  display.setCursor(48, 42);
  display.print("RH% " + String(roundedNum));

    //Line 5
  display.setCursor(2, 56);
  roundedNum = S66_VOC_INDEX; // Round to zero decimal place
  display.print("VOC " + String(roundedNum));
  display.setCursor(40, 56);
  roundedNum = S66_NOX_INDEX; // Round to zero decimal place
  display.print("NOx " + String(roundedNum));
  display.setCursor(80, 56);
  roundedNum = S66_CO2; // Round to zero decimal place
  display.print("CO2 " + String(roundedNum));
  display.display();
}

//-----------------------------RTC------------------------------------------------------------------------
void setupRTC() {
  ESP32_rtc.setTime(30, 24, 15, 17, 1, 2021);  //TEMP - Set RTC to GPS time.
  ESP32_rtc.offset = timeOffset*3600; // Set the timezone offset
}

void isRTC() {
  // Use system clock + TZ (set by configTzTime) directly, bypassing ESP32Time offset
  time_t now = time(nullptr);
  struct tm timeinfo;
  localtime_r(&now, &timeinfo);
  char buf[16];
  strftime(buf, sizeof(buf), "%Y%m%d", &timeinfo);
  sDateRTC = String(buf);
  strftime(buf, sizeof(buf), "%H%M%S", &timeinfo);
  sTimeRTC = String(buf);
}

void updateRTC(){
  ESP32_rtc.setTime(gps.time.second(), gps.time.minute(), gps.time.hour(), 
                    gps.date.day(), gps.date.month(), gps.date.year());
  sDateRTC = ESP32_rtc.getDate(); // Get the date from the RTC
  sTimeRTC = ESP32_rtc.getTime(); // Get the time from the RTC
  if (Serial)
    Serial.println("ESP32 RTC updated!");
}

//-------------------------------------------SD Card Functions----------------------------------------------
void writePrefsFile() {
  myFile = SD.open("/prefs.txt", FILE_WRITE);
  if (Serial)
    Serial.println("xxx   tried to open prefs.txt for write");
  if (myFile) {
    myFile.println("# Example configuration prefs.txt file");
    myFile.println("# for Black Beauty Logger.");
    myFile.println("# BB will make a default file if no file found.");
    myFile.println("# You can edit this file on the SD card to change the ");
    myFile.println("# time zone, PM10 correction factor (PM10_CF), or log interval.");
    myFile.println("#");
    myFile.println("# timeOffset can be found by Googling: 'timezone difference between your timezone and UTC'.");
    myFile.println("# For me, CDT is 5 or 6 hrs behind UTC. Thus, timeOffset is -5 or -6. I use -5 as default");
    myFile.println("# Default PM10_CF is 1, which means no correction. ");
    myFile.println("# You can change this value to align BB readings to a reference device.");
    myFile.println("# logint is the log interval in seconds. Default is 1 second.");
    myFile.println("# displayUpdateInterval is the frequency that the display is updated. Default is 1 second.");
    myFile.println("# GPS_on is true or false to indicate if you want to wait to get an accurate time from GPS.");
    myFile.println("# BLE_enabled is true or false to enable Bluetooth Low Energy data transmission to PC.");
    myFile.println("# BLE_deviceName is the name that will be broadcast for BLE connections.");
    myFile.println("# wifi_ssid is the SSID of the WiFi network for NTP time sync.");
    myFile.println("# wifi_password is the password for the WiFi network.");
    myFile.println("# wifi_identity is the username/identity for WPA2 Enterprise networks (e.g. user@domain.edu).");
    myFile.println("#");
    myFile.println("timeOffset=-6");
    myFile.println("PM10_CF=1.0");
    myFile.println("logint=1");
    myFile.println("displayUpdateInterval=1");
    myFile.println("GPS_on=true");
    myFile.println("BLE_enabled=true");
    myFile.println("BLE_deviceName=Sen00");
    myFile.println("wifi_ssid=UI-DeviceNet");
    myFile.println("wifi_password=UI-DeviceNet");
    myFile.println("wifi_identity=");
    myFile.println("# tz_posix: POSIX timezone string (handles DST automatically).");
    myFile.println("# Examples: CST6CDT,M3.2.0,M11.1.0  EST5EDT,M3.2.0,M11.1.0  MST7MDT,M3.2.0,M11.1.0  PST8PDT,M3.2.0,M11.1.0");
    myFile.println("tz_posix=CST6CDT,M3.2.0,M11.1.0");
    myFile.close();
    timeOffset = -6; //default to -6 for CDT in winter
    PM10_CF = 1.0; //default to 1.0
    logint = 1; //default to 1 sec
    displayInt = 1; //default to 1 sec
    isGPS_on = true; //default to true
    isBLE_enabled = false; //default to false
    BLE_deviceName = "Sen00"; //default device name
    wifi_ssid = "UI-DeviceNet";
    wifi_password = "UI-DeviceNet";
    wifi_identity = "";
    tz_posix = "CST6CDT,M3.2.0,M11.1.0";

    if (Serial)
      Serial.println("New prefs.txt saved. Check time.");
  } else {
    indicatorRGB(255, 0, 0, "Error write prefs.txt");
  }
}

void setupSD() {
  if (Serial) {
    Serial.println("Setting up SD Card"); 
    Serial.flush();
  }

  // Initialize CS pin
  pinMode(SD_CS, OUTPUT);
  digitalWrite(SD_CS, HIGH);
  delay(200);
  
  if (Serial) {
    Serial.println("Initializing SPI..."); 
    Serial.flush();
  }
  
  // Initialize SPI bus
  mySPI.begin(SD_SCK, SD_MISO, SD_MOSI); // Don't pass CS to begin
  delay(200); // Give SPI time to stabilize
  
  if (Serial) {
    Serial.println("Calling SD.begin()..."); 
    Serial.flush();
  }
  
  // Try to initialize SD card with slower clock speed
  if (!SD.begin(SD_CS, mySPI, 1000000)) {  // 1MHz clock
    if (Serial){
      Serial.println("Card Mount Failed");
      delay(1000);
    }
    indicatorRGB(255, 0, 0, "SD FAIL; Insert SD Card and reboot.");  
    delay(2000);
    while (-1); //hang here   
  } 
  else
  {
    delay(200); // Allow SD card to fully initialize
    if (Serial) Serial.println("SD Card initialized successfully");
    
    if (!SD.exists("/prefs.txt")) { //does the prefs file exist?
      isWritePrefs = true;  //if not, set the flag to write it.
      return;
    } else {
    if (readConfiguration() == false ) {  //if it does exist, read it.
      indicatorRGB(138, 43, 226, "Error read prefs");
      return;
    }
   }
 }  
}

bool readConfiguration() {
  delay(50); // Delay before file access
  myFile = SD.open("/prefs.txt", FILE_READ);
  if (!myFile) {                                // Check if the file opened successfully
    Serial.println("Read config problem.");     //if not print error message
    return false;
  } 
  else                                          //if it did open, read   
  { 
    isWritePrefs = false;                      // Read each line from the file
    while (myFile.available()) {
      yield(); // Feed the watchdog timer
      String line = myFile.readStringUntil('\n');
    //  Serial.println(line);
      line.trim(); // Remove any leading or trailing whitespace
      if (line.startsWith("#")) {
        continue;
      }
      // Split the line at the '=' delimiter
      int delimiterIndex = line.indexOf('=');
      if (delimiterIndex == -1) {
        // Handle the case where there is no '=' in the line
        Serial.println("Invalid line format: " + line);
        continue;
      }

      String key = line.substring(0, delimiterIndex);
      String value = line.substring(delimiterIndex + 1);

      if (key == "PM10_CF") {
        PM10_CF = value.toFloat();
        Serial.println("PM10_CF is: " + String(PM10_CF));
      } else if (key == "timeOffset") {
        timeOffset = value.toInt();
        Serial.println("Time offset is: " + String(timeOffset));
      } else if (key == "logint") {
        logint = value.toInt();
        Serial.println("Log interval is: " + String(logint));
      } else if (key == "displayUpdateInterval") {
        displayInt = value.toInt();
        Serial.println("Display update interval is: " + String(displayInt));
      } else if (key == "GPS_on") {
        value.trim();
        // Parse boolean: accept "true" (case-insensitive) or "1" as true
        isGPS_on = (value.equalsIgnoreCase("true") || value == "1");
        Serial.println(String("GPS on: ") + (isGPS_on ? "true" : "false"));
      } else if (key == "BLE_enabled") {
        value.trim();
        // Parse boolean: accept "true" (case-insensitive) or "1" as true
        isBLE_enabled = (value.equalsIgnoreCase("true") || value == "1");
        Serial.println(String("BLE enabled: ") + (isBLE_enabled ? "true" : "false"));
      } else if (key == "BLE_deviceName") {
        value.trim();
        BLE_deviceName = value;
        Serial.println("BLE device name: " + BLE_deviceName);
      } else if (key == "wifi_ssid") {
        value.trim();
        wifi_ssid = value;
        Serial.println("WiFi SSID: " + wifi_ssid);
      } else if (key == "wifi_password") {
        value.trim();
        wifi_password = value;
        Serial.println("WiFi password set from prefs");
      } else if (key == "wifi_identity") {
        value.trim();
        wifi_identity = value;
        Serial.println("WiFi identity: " + wifi_identity);
      } else if (key == "tz_posix") {
        value.trim();
        tz_posix = value;
        Serial.println("Timezone: " + tz_posix);
      }
    }
    myFile.close();
    return true;
  }
  return false;
}

void appendFile(const char * message) {
  //  Serial.printf("Appending to myFile: %s\n", path);
  delay(10); // Small delay before SD access
  myFile = SD.open(filename, FILE_APPEND);
  if (!myFile) {
    indicatorRGB(255, 0, 0, "Append failed");
    return;
  }
  if (myFile.println(message)) {
  } else {
    Serial.println("Append failed");
    indicatorRGB(255, 0, 0, "Append failed");
  }
  myFile.close();
  delay(10); // Small delay after SD access
}

void setupFile() {
  isRTC();
  String FName = "/BB";
  FName += MonitorID; FName += "-";
  FName += String(sDateRTC) + "-00.csv";
  if (Serial){
    Serial.println("FName is " + FName);
    Serial.println(String("dateRTC is ") + String(sDateRTC));
    Serial.println(FName + "  ------------------------------ " );
  }
  FName.toCharArray(filename, 24);
  for (uint8_t i = 0; i < 100; i++) {
    yield(); // Feed watchdog
    filename[16] = i / 10 + '0';
    filename[17] = i % 10 + '0';
  if (Serial)
    Serial.println(filename);

  delay(20); // Delay before checking file existence
  if (!SD.exists(filename)) {
      delay(20); // Delay before opening file
      myFile = SD.open(filename, FILE_WRITE);
      if (!myFile) {
        //sd2.errorHalt("opening test.txt for write failed");
      }
      if (Serial)
        Serial.println(String(filename) + " created");
      break;  // leave the loop!
    }
  }
  if (!myFile) {
    indicatorRGB(255, 0, 0, "Check SD Card");
    if (Serial) Serial.println("ERROR: Failed to create file!");
    return; // Exit if file creation failed
  }
  if (Serial){
    Serial.print("Logging to: ");
    Serial.println(filename);
  }
  
  delay(50); // Delay before writing to file
  
  String OutLine;
  //  //print header to file
  OutLine = "Logger v" + Vers + " Monitor ID " + String(MonitorID)+ 
                   " Time Offset " + String(timeOffset) ;
  if (Serial)
    Serial.println(OutLine);
  int OutLine_len = OutLine.length() + 1;
  char char_array[OutLine_len];
  OutLine.toCharArray(char_array, OutLine_len);
  if (myFile.println(char_array)) {
    //    Serial.println("Message appended");
  } else {
    indicatorRGB(255, 0, 0, "Append failed");
  }
  String OutLine2 = "Date, Time, Lat, Long, T_C, RH_%, PM_1_ug_m3, PM2_5, PM_4, PM_10, VOC_Index, NOx_Index, CO2_ppm, H2S_ppm, NH3_ppm";  
  if (Serial)
    Serial.println(OutLine2);
  int OutLine_len2 = OutLine2.length() + 1;

  char char_array2[OutLine_len2];
  OutLine2.toCharArray(char_array2, OutLine_len2);

  if (myFile.println(char_array2)) {
    //    Serial.println("Message appended");
  } else {
    indicatorRGB(255, 0, 0, "Append failed");
  } 
  myFile.close();
 }

String getDateTime() {
    // Format date as YYYYMMDD
  uint16_t year = ::year();
  uint16_t month = ::month();
  uint16_t day = ::day();
  String myDate = String((year << 9) | (month << 5) | day);

  // Format time as HHMMSS
  uint16_t hour = ::hour();
  uint16_t minute = ::minute();
  uint16_t second = ::second();
  String myTime = String((hour << 11) | (minute << 5) | (second >> 1));
  return myDate + myTime;
}
//-----------------------------GPS------------------------------------------------------------------------
void smartDelay(unsigned long ms)
{
  unsigned long start = millis();
  do
  {
    while (GPS_Serial.available())
      gps.encode(GPS_Serial.read());
  } while (millis() - start < ms);
}

// Keep waiting until the fix is valid

void setupGPS() {
  unsigned long startTime = millis();
  indicatorRGB(0, 0, 255, "Starting GPS");
  if (!isGPS_on){ // if GPS is off, then simulate
    if (Serial)
      Serial.println(" SetupGPS: GPS Turned Off - simulation mode");
    return;
  }
  GPS_Serial.begin(9600, SERIAL_8N1,GPS_RX_Pin); // Start GPS Serial port);
  if (!GPS_Serial)   {
    indicatorRGB(0,0,255,"Unable to open GPS Serial Port");
    while(1);
  }
  while( !gps.location.isValid() )
  {
    smartDelay(1000);
    if (millis() > 5000 && gps.charsProcessed() < 10)
      indicatorRGB(0,0,255,"No GPS: Go Outside");
     // Serial.println(F(""));
  }
  unsigned long elapsedTime = millis() - startTime; 
  
  indicatorRGB(0, 0, 0, "Fix in "  + String(elapsedTime) + " ms");
}

void isGPS() {
  // Receives NEMA data from GPS receiver
  // This sketch displays information every time a new sentence is correctly encoded.
  if (!isGPS_on) {
    if (Serial){
      Serial.println("isGPS: GPS Turned Off - simulation mode");
    }  
    TargetLat = 41.6627;
    TargetLon = 91.5550;
    Status = 2;
    return;
  }
  while ( GPS_Serial.available() > 0)
    if (gps.encode( GPS_Serial.read() ))
    {
      displayGPSInfo();
    }
  if (millis() > 5000 && gps.charsProcessed() < 10)
  {
    while (true);
  }
}

void displayGPSInfo()
{
  if (gps.location.isValid())
  {
    //  error("location.isValid");
    TargetLat = gps.location.lat();
    TargetLon = gps.location.lng();
    Status = 2;
  }
  else
  {
    Status = 0;
  }
}

//-----------------------------BLE------------------------------------------------------------------------
void setupBLE() {
  // Initialize BLE Device
  BLEDevice::init(BLE_deviceName.c_str());

  // TEMP: clear stale bond keys (mismatched LTK causes encryption to silently
  // fail forever, so the peer's "subscribe/start" never completes). Remove
  // this block once pairing has been verified working, and re-pair the
  // device fresh on the PC side too.
  int bondedCount = esp_ble_get_bond_device_num();
  if (bondedCount > 0) {
    esp_ble_bond_dev_t *bondedDevices = (esp_ble_bond_dev_t *)malloc(sizeof(esp_ble_bond_dev_t) * bondedCount);
    esp_ble_get_bond_device_list(&bondedCount, bondedDevices);
    for (int i = 0; i < bondedCount; i++) {
      esp_ble_remove_bond_device(bondedDevices[i].bd_addr);
    }
    free(bondedDevices);
    if (Serial) Serial.println("INFO: Cleared " + String(bondedCount) + " stale BLE bond(s)");
  }

  // Set BLE power to maximum for better range
  BLEDevice::setPower(ESP_PWR_LVL_P9);
  
  // Configure BLE Security - CRITICAL for Windows pairing
  BLESecurity *pSecurity = new BLESecurity();
  pSecurity->setAuthenticationMode(ESP_LE_AUTH_BOND);  // Enable bonding
  pSecurity->setCapability(ESP_IO_CAP_NONE);           // No input/output capability (no PIN)
  pSecurity->setInitEncryptionKey(ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK);
  pSecurity->setRespEncryptionKey(ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK);
  
  // Create the BLE Server
  pServer = BLEDevice::createServer();
  pServer->setCallbacks(new MyServerCallbacks());
  
  // Create the BLE Service
  BLEService *pService = pServer->createService(SERVICE_UUID);
  
  // Create a BLE Characteristic
  // INDICATE omitted: firmware only notifies and never sends indication confirms,
  // which caused clients that try to subscribe for indications to error/timeout.
  pCharacteristic = pService->createCharacteristic(
                      CHARACTERISTIC_UUID,
                      BLECharacteristic::PROPERTY_READ   |
                      BLECharacteristic::PROPERTY_WRITE  |
                      BLECharacteristic::PROPERTY_NOTIFY
                    );
  
  // CCCD descriptor required so clients can subscribe to notifications
  pCharacteristic->addDescriptor(new BLE2902());

  // Set a default value for the characteristic
  pCharacteristic->setValue("DroneSensor Ready");
  
  // Start the service
  pService->start();
  
  // Configure advertising parameters for better Windows compatibility
  BLEAdvertising *pAdvertising = BLEDevice::getAdvertising();
  pAdvertising->addServiceUUID(SERVICE_UUID);
  pAdvertising->setScanResponse(true);
  pAdvertising->setMinPreferred(0x06);  // Connection interval 7.5ms
  pAdvertising->setMaxPreferred(0x12);  // Connection interval 22.5ms
  pAdvertising->setMinInterval(0x20);   // Advertising interval min 20ms
  pAdvertising->setMaxInterval(0x40);   // Advertising interval max 40ms
  
  // Start advertising
  BLEDevice::startAdvertising();
  
  Serial.println("BLE initialized - Device name: " + BLE_deviceName);
  Serial.println("Service UUID: " + String(SERVICE_UUID));
  Serial.println("Characteristic UUID: " + String(CHARACTERISTIC_UUID));
  Serial.println("BLE Security: Bonding enabled, No PIN required");
  Serial.println("Waiting for client connection to notify...");
}

void sendBLEData(String data) {
  if (!deviceConnected) {
    if (Serial) Serial.println("No BLE device connected");
    return;
  }

  const int maxChunkSize = 180; // conservative; increase if you know the peer MTU
  int dataLen = data.length();
  const char *buf = data.c_str();

  if (dataLen <= maxChunkSize) {
    pCharacteristic->setValue((uint8_t*)buf, (size_t)dataLen);
    pCharacteristic->notify();
  } else {
    for (int i = 0; i < dataLen; i += maxChunkSize) {
      int chunkLen = min(maxChunkSize, dataLen - i);
      pCharacteristic->setValue((uint8_t*)(buf + i), (size_t)chunkLen);
      pCharacteristic->notify();
      delay(10); // small pause between notifications
    }
  }

  if (Serial) Serial.println("Data sent over BLE");
}
//-----------------------------WiFi / NTP-------------------------------------------------------------------

// UI-DeviceNet is always tried first as WPA2 Personal (no enterprise auth).
// Set the password below. Leave blank if it is an open network.
static const char* UI_DEVICENET_SSID = "UI-DeviceNet";
static const char* UI_DEVICENET_PASS = "UI-DeviceNet";  // <-- Set your UI-DeviceNet password here

String wifi_ssid     = "UI-DeviceNet";
String wifi_password = "UI-DeviceNet";
String wifi_identity = "";
String tz_posix      = "CST6CDT,M3.2.0,M11.1.0"; // Central Time with auto DST

static String wifiStatusStr(wl_status_t s) {
  switch (s) {
    case WL_IDLE_STATUS:     return "IDLE";
    case WL_NO_SSID_AVAIL:   return "NO_SSID_AVAIL";
    case WL_SCAN_COMPLETED:  return "SCAN_COMPLETED";
    case WL_CONNECTED:       return "CONNECTED";
    case WL_CONNECT_FAILED:  return "CONNECT_FAILED";
    case WL_CONNECTION_LOST: return "CONNECTION_LOST";
    case WL_DISCONNECTED:    return "DISCONNECTED";
    default:                 return "UNKNOWN(" + String((int)s) + ")";
  }
}

// Attempt WPA2 Personal connection. Returns true if connected.
static bool tryConnectPersonal(const String& ssid, const String& pass, int timeoutSec) {
  WiFi.disconnect(false);
  delay(300);
  if (Serial) Serial.println("INFO: Trying WPA2 Personal: [" + ssid + "]");
  if (pass.length() > 0)
    WiFi.begin(ssid.c_str(), pass.c_str());
  else
    WiFi.begin(ssid.c_str()); // open network
  while (WiFi.status() != WL_CONNECTED && timeoutSec-- > 0) {
    delay(1000);
    if (Serial) Serial.println("  WiFi status: " + wifiStatusStr(WiFi.status()) + " (" + String(timeoutSec) + "s left)");
  }
  return WiFi.status() == WL_CONNECTED;
}

static void showWiFiConnected(const String& ssid) {
  if (Serial) {
    Serial.println("INFO: WiFi connected to [" + ssid + "]");
    Serial.println("INFO: IP address: " + WiFi.localIP().toString());
    Serial.println("INFO: Gateway:    " + WiFi.gatewayIP().toString());
    Serial.println("INFO: RSSI:       " + String(WiFi.RSSI()) + " dBm");
  }
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println("WiFi Connected");
  display.println(ssid);
  display.println(WiFi.localIP().toString());
  display.println("RSSI: " + String(WiFi.RSSI()) + " dBm");
  display.display();
  delay(2000);
}

void setupWiFi() {
  // Initialize radio
  WiFi.mode(WIFI_STA);
  delay(1000);
  WiFi.disconnect(false);
  delay(500);
  WiFi.persistent(false);

  if (Serial) {
    Serial.println("INFO: WiFi MAC: " + WiFi.macAddress());
    // Serial.println("INFO: Scanning for WiFi networks...");
    // int n = WiFi.scanNetworks();
    // if (n <= 0) {
    //   Serial.println("WARN: No networks found");
    // } else {
    //   Serial.println("INFO: " + String(n) + " networks found:");
    //   for (int i = 0; i < n; i++)
    //     Serial.println("  [" + WiFi.SSID(i) + "] RSSI:" + String(WiFi.RSSI(i)));
    // }
    // WiFi.scanDelete();
  }
  delay(500);

  // --- Step 1: Try UI-DeviceNet (WPA2 Personal) ---
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println("WiFi connecting...");
  display.println(UI_DEVICENET_SSID);
  display.display();

  if (tryConnectPersonal(UI_DEVICENET_SSID, UI_DEVICENET_PASS, 15)) {
    showWiFiConnected(UI_DEVICENET_SSID);
    return;
  }

  // --- Step 2: Fall back to prefs.txt credentials ---
  if (Serial) Serial.println("WARN: UI-DeviceNet failed, trying prefs network: [" + wifi_ssid + "]");

  display.clearDisplay();
  display.setCursor(0, 0);
  display.println("WiFi connecting...");
  display.println(wifi_ssid);
  display.display();

  WiFi.disconnect(false);
  delay(300);

  if (wifi_identity.length() > 0) {
    // WPA2 Enterprise (PEAP/MSCHAPv2)
    if (Serial) {
      Serial.println("INFO: Mode: WPA2 Enterprise");
      Serial.println("INFO: Identity: " + wifi_identity);
    }
    esp_wifi_sta_wpa2_ent_set_identity((uint8_t *)wifi_identity.c_str(), wifi_identity.length());
    esp_wifi_sta_wpa2_ent_set_username((uint8_t *)wifi_identity.c_str(), wifi_identity.length());
    esp_wifi_sta_wpa2_ent_set_password((uint8_t *)wifi_password.c_str(), wifi_password.length());
    esp_wifi_sta_wpa2_ent_enable();
    WiFi.begin(wifi_ssid.c_str());
  } else {
    if (Serial) Serial.println("INFO: Mode: WPA2 Personal");
    WiFi.begin(wifi_ssid.c_str(), wifi_password.c_str());
  }

  int timeout = 30;
  while (WiFi.status() != WL_CONNECTED && timeout > 0) {
    delay(1000);
    timeout--;
    if (Serial) Serial.println("  WiFi status: " + wifiStatusStr(WiFi.status()) + " (" + String(timeout) + "s left)");
  }

  if (WiFi.status() == WL_CONNECTED) {
    showWiFiConnected(wifi_ssid);
  } else {
    if (Serial) {
      Serial.println("WARN: WiFi connection failed");
      Serial.println("WARN: Final status: " + wifiStatusStr(WiFi.status()));
      Serial.println("WARN: Continuing without NTP");
    }
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 0);
    display.println("WiFi FAILED");
    display.println(wifiStatusStr(WiFi.status()));
    display.println("No NTP sync");
    display.display();
    delay(2000);
  }
}

// Helper: run SNTP with given servers for up to timeoutSec seconds.
// Returns true if a valid time (year >= 2024) was received.
// configTzTime() internally calls sntp_stop()+sntp_init() and sets mode to POLL;
// we override to IMMED immediately after so the first reply triggers a sync.
static bool runSNTP(const char* tz, const char* s1, const char* s2, const char* s3, int timeoutSec) {
  configTzTime(tz, s1, s2, s3);
  sntp_set_sync_mode(SNTP_SYNC_MODE_IMMED); // override POLL set by configTzTime
  struct tm timeinfo = {};
  for (int i = 0; i < timeoutSec; i++) {
    delay(1000);
    getLocalTime(&timeinfo);
    if (Serial) Serial.print(".");
    if (timeinfo.tm_year + 1900 >= 2024) break;
  }
  if (Serial) Serial.println();
  return timeinfo.tm_year + 1900 >= 2024;
}

// Fallback time source for networks that block outbound NTP (UDP/123).
// Opens an HTTPS (TCP/443) connection and reads the "Date:" response
// header, which almost every web server sends in RFC 1123 GMT format.
static bool syncTimeFromHttps() {
  const char* host = "www.google.com";
  WiFiClientSecure client;
  client.setInsecure(); // Skip certificate validation; we only need the Date header

  if (Serial) Serial.println("INFO: Use HTTPS time sync...");
  if (!client.connect(host, 443)) {
    if (Serial) Serial.println("WARN: HTTPS connection failed.");
    return false;
  }

  client.print(String("HEAD / HTTP/1.1\r\nHost: ") + host + "\r\nConnection: close\r\n\r\n");

  unsigned long start = millis();
  while (client.connected() && !client.available()) {
    if (millis() - start > 5000) {
      if (Serial) Serial.println("WARN: HTTPS response timed out.");
      client.stop();
      return false;
    }
    delay(10);
  }

  char dateHeader[40] = {0};
  while (client.connected() || client.available()) {
    String line = client.readStringUntil('\n');
    line.trim();
    if (line.startsWith("Date:")) {
      String dateValue = line.substring(5);
      dateValue.trim();
      dateValue.toCharArray(dateHeader, sizeof(dateHeader));
    }
    if (line.length() == 0) break; // blank line = end of headers
  }
  client.stop();

  if (strlen(dateHeader) == 0) {
    if (Serial) Serial.println("WARN: No Date header found in HTTPS response.");
    return false;
  }

  // Date header format, e.g. "Wed, 21 Oct 2015 07:28:00 GMT"
  struct tm tmStruct = {};
  if (strptime(dateHeader, "%a, %d %b %Y %H:%M:%S", &tmStruct) == nullptr) {
    if (Serial) Serial.printf("WARN: Failed to parse Date header: %s\n", dateHeader);
    return false;
  }

  // The header is GMT; timegm() isn't available on this core, so instead
  // temporarily switch TZ to UTC before mktime() interprets tmStruct.
  setenv("TZ", "UTC0", 1);
  tzset();
  time_t utcTime = mktime(&tmStruct);
  struct timeval now = { .tv_sec = utcTime, .tv_usec = 0 };
  settimeofday(&now, nullptr);

  // Apply the local timezone so getLocalTime()/localtime() convert correctly
  setenv("TZ", tz_posix.c_str(), 1);
  tzset();

  if (Serial) Serial.println("INFO: Time synced via HTTPS.");
  return true;
}

void syncTimeNTP() {
  if (WiFi.status() != WL_CONNECTED) {
    if (Serial) Serial.println("WARN: NTP sync skipped – WiFi not connected");
    return;
  }

  if (Serial) {
    Serial.println("INFO: Syncing time...");
    Serial.println("INFO: Timezone: " + tz_posix);
  }

  bool synced = false;
  if (wifi_ssid == "UI-DeviceNet") {
    // Stage 0: HTTPS (TCP/443) Date-header fallback – works even when UDP/123 is blocked
    for (int attempt = 1; attempt <= 5 && !synced; attempt++) {
      if (Serial) Serial.printf("INFO: Stage 0 – HTTPS Date-header for UI-DeviceNet (attempt %d/5)\n", attempt);
      delay(500); // Allow WiFi to stabilize
      synced = syncTimeFromHttps();
    }
  }
  
    // Stage 1: hostname-based servers (20 s)
  if (Serial) Serial.println("INFO: Stage 1 – hostname NTP servers");
  if (!synced) {
     synced = runSNTP(tz_posix.c_str(),
                        "time.google.com", "time.cloudflare.com", "pool.ntp.org", 20);
  }

  // Stage 2: IP-direct servers – bypasses DNS, confirms whether UDP 123 is open (20 s)
  if (!synced) {
    if (Serial) Serial.println("INFO: Stage 2 – IP-direct NTP (216.239.35.0, 162.159.200.123, 129.6.15.28)");
    synced = runSNTP(tz_posix.c_str(),
                     "216.239.35.0", "162.159.200.123", "129.6.15.28", 20);
  }

  if (synced) {
    ESP32_rtc.offset = 0; // TZ string handles offset+DST; avoid double-shift
    time_t rawUTC = time(nullptr);
    struct tm utcTm;
    gmtime_r(&rawUTC, &utcTm);
    struct tm localTm;
    localtime_r(&rawUTC, &localTm);
    if (Serial) {
      Serial.println("INFO: Time sync successful");
      Serial.printf("INFO: UTC: %04d-%02d-%02d %02d:%02d:%02d  Local: %02d:%02d:%02d\n",
        utcTm.tm_year+1900, utcTm.tm_mon+1, utcTm.tm_mday,
        utcTm.tm_hour, utcTm.tm_min, utcTm.tm_sec,
        localTm.tm_hour, localTm.tm_min, localTm.tm_sec);
    }
  } else {
    if (Serial) {
      Serial.println("WARN: Time sync failed (NTP timed out, HTTPS fallback also failed)");
      Serial.println("WARN: UDP port 123 may be blocked on this network");
      Serial.println("WARN: RTC unchanged");
    }
  }

  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
}