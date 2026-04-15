#ifndef IMU_HAL_H
#define IMU_HAL_H

#include "LSM9DS1.h"

class IMUHAL {
private:
    LSM9DS1 imu;
    bool initialized;
    
public:
    IMUHAL();
    ~IMUHAL();
    
    bool init();
    bool isInitialized() const { return initialized; }
    
    // Accelerometer (g-force)
    float getAccelX();
    float getAccelY();
    float getAccelZ();
    
    // Gyroscope (degrees per second)
    float getGyroX();
    float getGyroY();
    float getGyroZ();
    
    // Magnetometer (gauss)
    float getMagX();
    float getMagY();
    float getMagZ();
    
    // Calibration
    void calibrateAccelerometer();
    void calibrateGyroscope();
    void calibrateMagnetometer();
    
    const char* getSensorInfo();
};

#endif