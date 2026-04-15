#ifndef LSM9DS1_H
#define LSM9DS1_H

#include "I2CManager.h"

typedef struct {
    float x;
    float y;
    float z;
} Vector3f;

class LSM9DS1 {
private:
    I2CManager i2c_accel_gyro;  // Address 0x6A
    I2CManager i2c_mag;          // Address 0x1C
    
    // Sensor status
    bool accel_gyro_initialized;
    bool mag_initialized;
    
    // Calibration offsets
    Vector3f accel_offset;
    Vector3f gyro_offset;
    Vector3f mag_offset;
    Vector3f mag_scale;
    
    // I2C addresses
    static const uint8_t ADDR_ACCEL_GYRO = 0x6A;
    static const uint8_t ADDR_MAG = 0x1C;
    
    // Register addresses
    static const uint8_t CTRL_REG1_G = 0x10;   // Gyroscope control
    static const uint8_t CTRL_REG1_XL = 0x20;  // Accelerometer control
    static const uint8_t CTRL_REG1_M = 0x20;   // Magnetometer control
    static const uint8_t CTRL_REG2_M = 0x21;   // Magnetometer scale control
    static const uint8_t CTRL_REG3_M = 0x22;   // Magnetometer mode control
    
    // Output registers
    static const uint8_t OUT_X_L_XL = 0x28;    // Accelerometer
    static const uint8_t OUT_X_L_G = 0x18;     // Gyroscope
    static const uint8_t OUT_X_L_M = 0x28;     // Magnetometer
    
    // Configuration values
    static const uint8_t ACCEL_CONFIG = 0x60;  // 119Hz, ±2g
    static const uint8_t GYRO_CONFIG = 0x60;   // 119Hz, ±245dps
    static const uint8_t GYRO_INT_ENABLE = 0x68; // Interrupt enable
    static const uint8_t MAG_CONTINUOUS = 0x00;  // Continuous mode
    
    // Scale factors
    static const float ACCEL_SCALE;    // 0.000061 g/LSB for ±2g
    static const float GYRO_SCALE;     // 0.00875 dps/LSB for ±245dps
    static const float MAG_SCALE;      // 0.00014 gauss/LSB for ±4gauss
    
    bool init_accel_gyro();
    bool init_magnetometer();
    bool unbind_kernel_driver();
    
    int read_raw_accel(int16_t* x, int16_t* y, int16_t* z);
    int read_raw_gyro(int16_t* x, int16_t* y, int16_t* z);
    int read_raw_mag(int16_t* x, int16_t* y, int16_t* z);
    
public:
    LSM9DS1();
    ~LSM9DS1();
    
    bool init();
    bool isAccelGyroReady() const { return accel_gyro_initialized; }
    bool isMagReady() const { return mag_initialized; }
    
    Vector3f readAccelerometer();
    Vector3f readGyroscope();
    Vector3f readMagnetometer();
    
    // Calibration methods
    void calibrateAccelerometer();
    void calibrateGyroscope();
    void calibrateMagnetometer();
    void resetCalibration();
    
    // Save/load calibration to file
    void saveCalibration(const char* filename);
    void loadCalibration(const char* filename);
};

#endif