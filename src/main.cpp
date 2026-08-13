// Drone Sensor Logger V2.01
// Created by: Tom Peters
// Date: 2026-07-15

//Try UI-DeviceNet first and then network from prefs.txt

#include "myFunks_Drone.h"
#include <DS3231.h>

int isGPS_on = 0;//0 for false when GPS connection poor and 1 for good GPS
const int interval = 5000;     // interval for reporting in ms
bool readOneLine = false;
int lastsecs = -1;

void setup() {
  Serial.begin(115200); // Start serial communication at 115200 baud rate
  delay(1000); // give time for serial monitor to open
  if (Serial) 
    Serial.println("INFO---------: Serial Monitor connected");
  delay(1000); // give time for serial monitor to open
  setupEEPROM(); //read Monitor ID from EEPROM
  if (Serial) Serial.println("INFO: EEPROM setup complete");
  
  setupDisplay();
  if (Serial) Serial.println("INFO: Display setup complete");

  setupSD();   //setup SD card
  if (Serial) Serial.println("INFO: SD setup complete");
  
  if (isWritePrefs) {
    if (Serial) Serial.println("INFO: Writing prefs file...");
    writePrefsFile(); //if there was no prefs.txt file, create one
    if (Serial) Serial.println("INFO: Prefs file written");
  }
  
  setupRTC();  //using internal ESP32 RTC-----------------
  if (Serial) Serial.println("INFO: RTC setup complete");

  setupWiFi(); //connect to WiFi for NTP sync
  if (Serial) Serial.println("INFO: WiFi setup complete");

  syncTimeNTP(); //sync ESP32 RTC from NTP
  if (Serial) Serial.println("INFO: NTP sync complete");
   
  if (isGPS_on==1){ //if GPS turned on, do these steps
    setupGPS(); //setup GPS    
    updateRTC(); 
    if (Serial) Serial.println("INFO: GPS setup complete");
  }
  
  setupSEN66();   //remove and replace with SEN66
  if (Serial) Serial.println("INFO: SEN66 setup complete");
  
 // setupDFRSensors();
  
  if (isBLE_enabled) {
    setupBLE();
    if (Serial) Serial.println("INFO: BLE setup complete");
  }   
  
  if (Serial) Serial.println("INFO: Starting setupFile...");
  setupFile();
  if (Serial) Serial.println("INFO: setupFile complete");

  next_reading = +interval; 
  if (Serial) 
    Serial.println("INFO---------: Setup complete"); 
  indicatorRGB(0, 255, 0, "Setup complete"); //green indicator light
  delay(500); //give time for indicator light to show
}

void loop() {
  String OutLine;
  int secs = ESP32_rtc.getSecond();
  
  // Update all sensors
  if (isGPS_on) isGPS();
  readSEN66();
  isRTC();
  readDFRSensors();
  
  // Accumulate sensor data for averaging
  accumulateSensorData();
  
  // Update display with current readings
  updateDisplay();
  
  // Check if it's time to log data
  if (secs % logint == 0 && secs != lastsecs) {
    lastsecs = secs;
    
    // Compute averages from accumulated samples
    computeAverages();
    
    // Log averaged data
    OutLine = sDateRTC + "," + sTimeRTC + "," + 
              String(TargetLat, 6) + "," + String(TargetLon, 6) + "," + 
              String(avg_S66_TEMPERATURE, 2) + "," + String(avg_S66_HUMIDITY, 2) + "," + 
              String(avg_S66_PM1, 2) + "," + String(avg_S66_PM2_5, 2) + "," + 
              String(avg_S66_PM4, 2) + "," + String(avg_S66_PM10, 2) + "," + 
              String(avg_S66_VOC_INDEX, 2) + "," + String(avg_S66_NOX_INDEX, 2) + "," + 
              String((int)avg_S66_CO2) + "," + String(avg_H2S_ppm, 2) + "," + String(avg_NH3_ppm, 2);
    
    if (Serial)
      Serial.println(OutLine);
      
    int OutLine_len = OutLine.length() + 1;
    char char_array[OutLine_len];
    OutLine.toCharArray(char_array, OutLine_len);
    appendFile(char_array);
    
    // Send data over BLE if enabled
    if (isBLE_enabled) {
      sendBLEData(OutLine);
    }
    
    // Reset accumulators for next logging interval
    resetAccumulators();
  }
  
  delay(250);
}