#ifndef myFunks_Drone
#define myFunks_Drone

//includes
#include <EEPROM.h>
#include <Arduino.h>
#include <iostream>
#include <string>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Fonts/FreeSans18pt7b.h>
#include <Fonts/FreeSans9pt7b.h>
#include <ESP32Time.h>

#include <TimeLib.h>
#include <TinyGPSPlus.h>
#include <Adafruit_Sensor.h>
#include <DHTesp.h>
#include "SPI.h"
#include "FS.h"
#include "SD.h"

#include "DFRobot_MultiGasSensor.h"
#include "SensirionI2cSen66.h"
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <WiFi.h>
#include "esp_wpa2.h"
#include <esp32-hal-ledc.h>
#include <time.h>
#include "esp_sntp.h"

//extern char errorMessage[];
//extern int16_t error;

extern float PM10_CF; 
extern int next_reading;
extern int isGPS_on;
extern boolean isPC_connected;
extern bool isWritePrefs;
extern bool isBLE_enabled;
extern String BLE_deviceName;
extern String Vers;
extern SPIClass mySPI;
extern int logint;
extern int displayInt;

//---SEN66
extern SensirionI2cSen66 Sen66;
extern int8_t serialNumber[32];
extern float S66_PM1;
extern float S66_PM2_5;
extern float S66_PM4;
extern float S66_PM10;
extern float S66_HUMIDITY;
extern float S66_TEMPERATURE;
extern float S66_VOC_INDEX;
extern float S66_NOX_INDEX;
extern uint16_t S66_CO2;

// Averaging variables
extern int sampleCount;
extern float avg_S66_PM1, avg_S66_PM2_5, avg_S66_PM4, avg_S66_PM10;
extern float avg_S66_HUMIDITY, avg_S66_TEMPERATURE;
extern float avg_S66_VOC_INDEX, avg_S66_NOX_INDEX;
extern float avg_S66_CO2;
extern float avg_H2S_ppm, avg_NH3_ppm;

void setupSEN66();
void readSEN66();
void accumulateSensorData();
void computeAverages();
void resetAccumulators();

//---DFRobot_MultiGasSensor
extern float H2S_ppm;
extern float NH3_ppm;
void setupDFRSensors();
void readDFRSensors();

//---EEPROM
void setupEEPROM(); //setup EEPROM for monitor id

//-oled display
#define SCREEN_WIDTH 128 // OLED display width, in pixels
#define SCREEN_HEIGHT 64 // OLED display height, in pixels
// The pins for I2C are defined by the Wire-library. On an ESP: 20(SDA), 21(SCL)
#define OLED_RESET -1 // Reset pin # (or -1 if sharing Arduino reset pin)
#define SCREEN_ADDRESS 0x3C ///< See datasheet for Address; 0x3D for 128x64, 0x3C for 128x32
extern Adafruit_SSD1306 display;
void setupDisplay();
void isDisplayOn();
void updateDisplay();

//---RGB
void setupRGB(int ledR, int ledG, int ledB);
void indicatorRGB(int R2, int G2, int B2, String myString, bool fatal = false);

//---RTC
extern ESP32Time ESP32_rtc;
void setupRTC();
void isRTC();
void updateRTC();
extern String sDateRTC;
extern String sTimeRTC;

extern File myFile;
extern char filename[];
void setupSD();
void writePrefsFile();
bool readConfiguration();
void setupFile(); 
void appendFile(const char * message);
void readConfiguration2();

extern int8_t timeOffset;
extern int addr;
//#define EEPROM_SIZE 64
extern int MonitorID ;

//// GPS Receiver
const int GPS_RX_Pin = D0;
const int GPS_TX_Pin = D1;
extern float TargetLat;
extern float TargetLon;
extern int Status;
extern TinyGPSPlus gps;
extern HardwareSerial GPS_Serial;
void setupGPS();
void displayGPSInfo();
void isGPS() ;

void smartDelay(unsigned long ms);

//---BLE
extern BLEServer* pServer;
extern BLECharacteristic* pCharacteristic;
extern bool deviceConnected;
void setupBLE();
void sendBLEData(String data);

//---WiFi / NTP
extern String wifi_ssid;
extern String wifi_password;
extern String wifi_identity;
extern String tz_posix;
void setupWiFi();
void syncTimeNTP();

#endif
