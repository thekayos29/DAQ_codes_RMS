#include <Wire.h>
#include <math.h>
#include <SPI.h>
#include <SD.h>
#include "driver/twai.h"

// ==========================================
// CAN & ANALOG CONFIGURATION
// ==========================================
#define CAN_RX_PIN 4
#define CAN_TX_PIN 16
const int potPins[5] = {34, 35, 32, 33, 25}; 
#define BRAKE_PRESSURE_PIN 27                

const float N_MAX = 6000.0;           
const float RAW_MAX = 32767.0;        

unsigned long lastRequestTime = 0;
float absoluteRPM = 0;
float motorTemp = 0;
float mcuTemp = 0;
float iqActual = 0;      // New variable for Register 0x27 [cite: 961]
float potVolts[5] = {0, 0, 0, 0, 0};  
float brakePressureVolt = 0;          

// ==========================================
// SD CARD CONFIGURATION
// ==========================================
#define SD_CS_PIN 5
File dataFile;
char currentFileName[16]; 

// ==========================================
// IMU CONFIGURATION (ASM330LHH)
// ==========================================
#define ASM330_ADDR 0x6A
#define GYRO_SENSITIVITY 0.0175f
#define ACC_SENSITIVITY 0.000244f
#define GRAVITY 9.81f
#define CALIB_SAMPLES 2000

#define SDA_PIN 21
#define SCL_PIN 22

int16_t rawAccX, rawAccY, rawAccZ;
int16_t rawGyroX, rawGyroY, rawGyroZ;
float accX, accY, accZ;
float gyroX, gyroY, gyroZ;
float gyroXoffset = 0.0f, gyroYoffset = 0.0f, gyroZoffset = 0.0f;
float Ax, Ay, Az;

unsigned long lastImuRunTime = 0;

// ─────────────────────────────
// IMU FUNCTIONS
// ─────────────────────────────
void writeReg(uint8_t reg, uint8_t data) {
  Wire.beginTransmission(ASM330_ADDR);
  Wire.write(reg);
  Wire.write(data);
  Wire.endTransmission();
}

uint8_t readReg(uint8_t reg) {
  Wire.beginTransmission(ASM330_ADDR);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom((uint8_t)ASM330_ADDR, (uint8_t)1);
  return Wire.available() ? Wire.read() : 0xFF;
}

bool readRaw() {
  Wire.beginTransmission(ASM330_ADDR);
  Wire.write(0x22); 
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)ASM330_ADDR, (uint8_t)12) < 12) return false;

  uint8_t buff[12];
  for (int i = 0; i < 12; i++) buff[i] = Wire.read();

  rawGyroX = (int16_t)(buff[0] | (buff[1] << 8));
  rawGyroY = (int16_t)(buff[2] | (buff[3] << 8));
  rawGyroZ = (int16_t)(buff[4] | (buff[5] << 8));
  rawAccX  = (int16_t)(buff[6] | (buff[7] << 8));
  rawAccY  = (int16_t)(buff[8] | (buff[9] << 8));
  rawAccZ  = (int16_t)(buff[10] | (buff[11] << 8));

  return true;
}

void calibrateGyro() {
  Serial.println("Calibrating... KEEP STILL!");
  float x = 0, y = 0, z = 0;
  for (int i = 0; i < CALIB_SAMPLES; i++) {
    if (readRaw()) {
      x += rawGyroX * GYRO_SENSITIVITY;
      y += rawGyroY * GYRO_SENSITIVITY;
      z += rawGyroZ * GYRO_SENSITIVITY;
    }
    delay(2);
  }
  gyroXoffset = x / CALIB_SAMPLES;
  gyroYoffset = y / CALIB_SAMPLES;
  gyroZoffset = z / CALIB_SAMPLES;
  Serial.println("Calibration complete.");
}

// ─────────────────────────────
// CAN (BAMOCAR) FUNCTIONS
// ─────────────────────────────
void requestBamocarData(uint8_t regID) {
  twai_message_t msg;
  msg.identifier = 0x201; // Default RxID [cite: 559, 747]
  msg.extd = 0;           
  msg.data_length_code = 3; 
  msg.data[0] = 0x3D;     // Parameter transmission request [cite: 733, 831]
  msg.data[1] = regID;    
  msg.data[2] = 0x00;     // Transmit once [cite: 733, 831]
  twai_transmit(&msg, pdMS_TO_TICKS(1)); 
}

// ─────────────────────────────
// SETUP
// ─────────────────────────────
void setup() {
  Serial.begin(115200);
  while (!Serial); 
  delay(1000);

  // --- 1. Init SD Card & Create Unique File ---
  if (!SD.begin(SD_CS_PIN)) {
    Serial.println("WARNING: SD Card mount failed!");
  } else {
    bool fileCreated = false;
    for (int i = 0; i < 1000; i++) {
      sprintf(currentFileName, "/log_%03d.csv", i);
      if (!SD.exists(currentFileName)) {
        dataFile = SD.open(currentFileName, FILE_WRITE);
        if (dataFile) {
          fileCreated = true;
          // Updated Header to include Iq_Actual
          dataFile.println("Time(ms),RPM,MotorTemp,MCUTemp,Iq_Actual,Pot1,Pot2,Pot3,Pot4,Pot5,BrakeVolt,Ax,Ay,Az,RollRate,PitchRate,YawRate");
          dataFile.flush();
        }
        break; 
      }
    }
  }

  // --- 2. Init IMU ---
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000); 

  uint8_t id = readReg(0x0F);
  if (id != 0x6B) Serial.println("WARNING: IMU WHO_AM_I failed.");

  writeReg(0x10, 0x4E); 
  writeReg(0x11, 0x44); 
  writeReg(0x12, 0x44); 
  writeReg(0x15, 0x00); 
  delay(100); 

  calibrateGyro();
  
  // --- 3. Init CAN ---
  twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)CAN_TX_PIN, (gpio_num_t)CAN_RX_PIN, TWAI_MODE_NORMAL);
  twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS(); // Unitek Standard [cite: 576]
  twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&g_config, &t_config, &f_config) == ESP_OK) twai_start();

  Serial.println("Starting logging...");
  delay(2000);
}

// ─────────────────────────────
// MAIN LOOP
// ─────────────────────────────
void loop() {
  unsigned long now = millis();

  // --- TASK 1: CAN Request (Cycled 100Hz) ---
  static uint8_t stage = 0;
  if (now - lastRequestTime >= 10) {
    switch(stage) {
      case 0: requestBamocarData(0x30); break; // SPEED_ACTUAL [cite: 961]
      case 1: requestBamocarData(0x49); break; // T_MOTOR [cite: 964]
      case 2: requestBamocarData(0x4A); break; // T_IGBT [cite: 964]
      case 3: requestBamocarData(0x27); break; // IQ_ACTUAL [cite: 961]
    }
    stage = (stage + 1) % 4; // Cycled through 4 parameters
    lastRequestTime = now;
  }

  // --- TASK 2: CAN Receive ---
  twai_message_t rx_msg;
  if (twai_receive(&rx_msg, pdMS_TO_TICKS(1)) == ESP_OK) {
    if (rx_msg.identifier == 0x181) { // Default TxID [cite: 559, 825]
      int16_t rawValue = (rx_msg.data[2] << 8) | rx_msg.data[1]; // Little-Endian [cite: 579, 697]
      
      if (rx_msg.data[0] == 0x30) absoluteRPM = (rawValue / RAW_MAX) * N_MAX; 
      else if (rx_msg.data[0] == 0x49) motorTemp = (rawValue / RAW_MAX) * 60.0; 
      else if (rx_msg.data[0] == 0x4A) mcuTemp = (rawValue / RAW_MAX) * 60.0;   
      else if (rx_msg.data[0] == 0x27) iqActual = (float)rawValue; // Raw numerical value [cite: 933, 961]
    }
  }

  // --- TASK 3: IMU Reading ---
  if (now - lastImuRunTime >= 10) {
    if (readRaw()) {
      Ax = rawAccX * ACC_SENSITIVITY * GRAVITY;
      Ay = rawAccY * ACC_SENSITIVITY * GRAVITY;
      Az = rawAccZ * ACC_SENSITIVITY * GRAVITY;
      gyroX = (rawGyroX * GYRO_SENSITIVITY) - gyroXoffset;
      gyroY = (rawGyroY * GYRO_SENSITIVITY) - gyroYoffset;
      gyroZ = (rawGyroZ * GYRO_SENSITIVITY) - gyroZoffset;
    }
    lastImuRunTime = now;
  }

  // --- TASK 4: Master Output & SD Logging (100Hz) ---
  static unsigned long lastPrint = 0;
  if (now - lastPrint >= 10) {
    for (int i = 0; i < 5; i++) potVolts[i] = (analogRead(potPins[i]) * 3.3) / 4095.0;
    brakePressureVolt = (analogRead(BRAKE_PRESSURE_PIN) * 3.3) / 4095.0;

    // Serial Monitor Output
    Serial.printf("Ax: %5.2f  Ay: %5.2f  Az: %5.2f  |  RollRate: %6.2f  PitchRate: %6.2f  YawRate: %6.2f\n",
                  Ax, Ay, Az, gyroX, gyroY, gyroZ);
    Serial.printf("RPM: %.0f | Iq: %.2f | Motor: %.1fC | MCU: %.1fC\n", absoluteRPM, iqActual, motorTemp, mcuTemp);
    Serial.print(" | Pots: ");
    for(int i=0; i<5; i++) {
      Serial.print(potVolts[i], 2); Serial.print(i < 4 ? ", " : "");
    }
    Serial.print(" | Brake: "); Serial.print(brakePressureVolt, 2);
    Serial.println("\n"); 


    // Save to SD Card
    if (dataFile) {
      dataFile.printf("%lu,%.0f,%.1f,%.1f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f\n",
                      now, absoluteRPM, motorTemp, mcuTemp, iqActual,
                      potVolts[0], potVolts[1], potVolts[2], potVolts[3], potVolts[4], 
                      brakePressureVolt, Ax, Ay, Az, gyroX, gyroY, gyroZ);
      dataFile.flush(); 
    }
    lastPrint = now;
  }
}