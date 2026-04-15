#include <android/binder_manager.h>
#include <android/binder_process.h>
#include <android-base/logging.h>
#include <aidl/com/android/imu_donut/BnIMU.h>
#include "IMUHAL.h"

using aidl::com::android::imu_donut::BnIMU;
using ndk::ScopedAStatus;

class IMUService : public BnIMU {
private:
    IMUHAL* hal;
    
public:
    IMUService() {
        hal = new IMUHAL();
        if (!hal->init()) {
            LOG(ERROR) << "Failed to initialize IMU HAL";
        }
    }
    
    ~IMUService() {
        delete hal;
    }
    
    // Accelerometer methods
    ScopedAStatus getAccelX(float* _aidl_return) override {
        *_aidl_return = hal->getAccelX();
        return ScopedAStatus::ok();
    }
    
    ScopedAStatus getAccelY(float* _aidl_return) override {
        *_aidl_return = hal->getAccelY();
        return ScopedAStatus::ok();
    }
    
    ScopedAStatus getAccelZ(float* _aidl_return) override {
        *_aidl_return = hal->getAccelZ();
        return ScopedAStatus::ok();
    }
    
    // Gyroscope methods
    ScopedAStatus getGyroX(float* _aidl_return) override {
        *_aidl_return = hal->getGyroX();
        return ScopedAStatus::ok();
    }
    
    ScopedAStatus getGyroY(float* _aidl_return) override {
        *_aidl_return = hal->getGyroY();
        return ScopedAStatus::ok();
    }
    
    ScopedAStatus getGyroZ(float* _aidl_return) override {
        *_aidl_return = hal->getGyroZ();
        return ScopedAStatus::ok();
    }
    
    // Magnetometer methods
    ScopedAStatus getMagX(float* _aidl_return) override {
        *_aidl_return = hal->getMagX();
        return ScopedAStatus::ok();
    }
    
    ScopedAStatus getMagY(float* _aidl_return) override {
        *_aidl_return = hal->getMagY();
        return ScopedAStatus::ok();
    }
    
    ScopedAStatus getMagZ(float* _aidl_return) override {
        *_aidl_return = hal->getMagZ();
        return ScopedAStatus::ok();
    }
    
    // Calibration methods
    ScopedAStatus calibrateAccelerometer() override {
        hal->calibrateAccelerometer();
        return ScopedAStatus::ok();
    }
    
    ScopedAStatus calibrateGyroscope() override {
        hal->calibrateGyroscope();
        return ScopedAStatus::ok();
    }
    
    ScopedAStatus calibrateMagnetometer() override {
        hal->calibrateMagnetometer();
        return ScopedAStatus::ok();
    }
    
    // Utility methods
    ScopedAStatus isInitialized(bool* _aidl_return) override {
        *_aidl_return = hal->isInitialized();
        return ScopedAStatus::ok();
    }
    
    ScopedAStatus getSensorInfo(std::string* _aidl_return) override {
        *_aidl_return = hal->getSensorInfo();
        return ScopedAStatus::ok();
    }
};

int main() {
    android::base::InitLogging(nullptr, android::base::LogdLogger(android::base::SYSTEM));
    LOG(INFO) << "Starting IMU Daemon for Sense HAT...";
    
    ABinderProcess_setThreadPoolMaxThreadCount(1);
    ABinderProcess_startThreadPool();
    
    std::shared_ptr<IMUService> service = ndk::SharedRefBase::make<IMUService>();
    const std::string service_name = "imu_" + std::string("donut");
    
    binder_status_t status = AServiceManager_addService(
        service->asBinder().get(), 
        service_name.c_str()
    );
    
    if (status != STATUS_OK) {
        LOG(ERROR) << "Failed to register IMU service!";
        return -1;
    }
    
    LOG(INFO) << "IMU Service registered as '" << service_name << "'";
    ABinderProcess_joinThreadPool();
    
    return 0;
}