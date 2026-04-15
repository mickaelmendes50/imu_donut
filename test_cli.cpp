#include "IMUHAL.h"
#include <iostream>
#include <iomanip>
#include <unistd.h>

int main() {
    IMUHAL hal;
    
    std::cout << "Initializing IMU HAL..." << std::endl;
    if (!hal.init()) {
        std::cerr << "Failed to initialize IMU HAL!" << std::endl;
        return 1;
    }
    
    std::cout << hal.getSensorInfo() << std::endl;
    std::cout << "\nReading sensors for 10 seconds...\n" << std::endl;
    
    for (int i = 0; i < 10; i++) {
        std::cout << std::fixed << std::setprecision(3);
        std::cout << "Accel (g):   X=" << hal.getAccelX() 
                  << " Y=" << hal.getAccelY() 
                  << " Z=" << hal.getAccelZ() << std::endl;
        std::cout << "Gyro (dps):  X=" << hal.getGyroX() 
                  << " Y=" << hal.getGyroY() 
                  << " Z=" << hal.getGyroZ() << std::endl;
        std::cout << "Mag (Gauss): X=" << hal.getMagX() 
                  << " Y=" << hal.getMagY() 
                  << " Z=" << hal.getMagZ() << std::endl;
        std::cout << "---" << std::endl;
        
        sleep(1);
    }
    
    return 0;
}