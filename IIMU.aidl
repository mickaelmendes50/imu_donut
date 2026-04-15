package com.android.imu_donut;

/**
 * IMU Binder Interface for Sense HAT
 * This AIDL file generates Binder code automatically
 */
interface IIMU {
    // Accelerometer (returns values in g-force)
    float getAccelX();
    float getAccelY();
    float getAccelZ();
    
    // Gyroscope (returns values in degrees per second)
    float getGyroX();
    float getGyroY();
    float getGyroZ();
    
    // Magnetometer (returns values in gauss)
    float getMagX();
    float getMagY();
    float getMagZ();
    
    // Calibration methods
    void calibrateAccelerometer();
    void calibrateGyroscope();
    void calibrateMagnetometer();
    
    // Utility methods
    boolean isInitialized();
    String getSensorInfo();
}