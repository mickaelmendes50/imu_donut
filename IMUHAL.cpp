#include "IMUHAL.h"
#include <android-base/logging.h>
#include <cstring>

IMUHAL::IMUHAL() : initialized(false) {}

IMUHAL::~IMUHAL() {}

bool IMUHAL::init() {
    LOG(INFO) << "Initializing IMU HAL...";
    initialized = imu.init();
    
    if (initialized) {
        LOG(INFO) << "IMU HAL initialized successfully";
    } else {
        LOG(ERROR) << "Failed to initialize IMU HAL";
    }
    
    return initialized;
}

float IMUHAL::getAccelX() {
    if (!initialized) return 0.0f;
    return imu.readAccelerometer().x;
}

float IMUHAL::getAccelY() {
    if (!initialized) return 0.0f;
    return imu.readAccelerometer().y;
}

float IMUHAL::getAccelZ() {
    if (!initialized) return 0.0f;
    return imu.readAccelerometer().z;
}

float IMUHAL::getGyroX() {
    if (!initialized) return 0.0f;
    return imu.readGyroscope().x;
}

float IMUHAL::getGyroY() {
    if (!initialized) return 0.0f;
    return imu.readGyroscope().y;
}

float IMUHAL::getGyroZ() {
    if (!initialized) return 0.0f;
    return imu.readGyroscope().z;
}

float IMUHAL::getMagX() {
    if (!initialized) return 0.0f;
    return imu.readMagnetometer().x;
}

float IMUHAL::getMagY() {
    if (!initialized) return 0.0f;
    return imu.readMagnetometer().y;
}

float IMUHAL::getMagZ() {
    if (!initialized) return 0.0f;
    return imu.readMagnetometer().z;
}

void IMUHAL::calibrateAccelerometer() {
    if (initialized) {
        imu.calibrateAccelerometer();
    }
}

void IMUHAL::calibrateGyroscope() {
    if (initialized) {
        imu.calibrateGyroscope();
    }
}

void IMUHAL::calibrateMagnetometer() {
    LOG(WARNING) << "Magnetometer calibration requires 3D rotation - implement ellipsoid fit";
    // For now, just reset
    imu.resetCalibration();
}

const char* IMUHAL::getSensorInfo() {
    static char info[256];
    snprintf(info, sizeof(info), 
             "Sense HAT IMU (LSM9DS1)\n"
             "Accel/Gyro Address: 0x6A\n"
             "Magnetometer Address: 0x1C\n"
             "Accel Scale: ±2g, Gyro Scale: ±245dps, Mag Scale: ±4gauss");
    return info;
}