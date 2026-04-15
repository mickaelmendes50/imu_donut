#include "LSM9DS1.h"
#include <android-base/logging.h>
#include <cstdlib>
#include <cmath>

// Scale factor definitions
const float LSM9DS1::ACCEL_SCALE = 0.000061f;  // 0.061 mg/LSB = 0.000061 g/LSB
const float LSM9DS1::GYRO_SCALE = 0.00875f;    // 8.75 mdps/digit = 0.00875 dps/digit
const float LSM9DS1::MAG_SCALE = 0.00014f;     // 0.14 mgauss/digit = 0.00014 gauss/digit
// Calibration file path
static const char* CALIBRATION_FILE = "/data/local/tmp/imu_calibration.txt";

LSM9DS1::LSM9DS1() 
    : accel_gyro_initialized(false)
    , mag_initialized(false) {
    // Initialize all offsets to zero
    accel_offset = {0.0f, 0.0f, 0.0f};
    gyro_offset = {0.0f, 0.0f, 0.0f};
    mag_offset = {0.0f, 0.0f, 0.0f};
    mag_scale = {1.0f, 1.0f, 1.0f};
}

LSM9DS1::~LSM9DS1() {
    i2c_accel_gyro.close();
    i2c_mag.close();
}

bool LSM9DS1::unbind_kernel_driver() {
    LOG(INFO) << "Unbinding kernel driver from I2C addresses...";
    
    // Unbind accelerometer/gyroscope address (0x6A)
    int ret = system("echo '1-006a' > /sys/bus/i2c/drivers/simple-mfd-i2c/unbind 2> /dev/null");
    if (ret != 0) {
        LOG(WARNING) << "Could not unbind 0x6a (may already be free)";
    }
    
    // Unbind magnetometer address (0x1C)
    ret = system("echo '1-001c' > /sys/bus/i2c/drivers/st-magn-i2c/unbind 2> /dev/null");
    if (ret != 0) {
        LOG(WARNING) << "Could not unbind 0x1c (may already be free)";
    }
    
    usleep(100000);  // Wait 100ms for unbind to complete
    return true;
}

bool LSM9DS1::init_accel_gyro() {
    if (!i2c_accel_gyro.init(1, ADDR_ACCEL_GYRO)) {
        LOG(ERROR) << "Failed to initialize I2C for accelerometer/gyroscope";
        return false;
    }
    
    // Configure gyroscope interrupt (from your working example)
    if (!i2c_accel_gyro.writeByte(CTRL_REG1_G, GYRO_INT_ENABLE)) {
        LOG(ERROR) << "Failed to configure gyroscope";
        return false;
    }
    
    // Configure accelerometer (119Hz, ±2g)
    if (!i2c_accel_gyro.writeByte(CTRL_REG1_XL, ACCEL_CONFIG)) {
        LOG(ERROR) << "Failed to configure accelerometer";
        return false;
    }
    
    LOG(INFO) << "Accelerometer and Gyroscope initialized successfully";
    return true;
}

bool LSM9DS1::init_magnetometer() {
    if (!i2c_mag.init(1, ADDR_MAG)) {
        LOG(ERROR) << "Failed to initialize I2C for magnetometer";
        return false;
    }
    
    // Configure magnetometer in continuous mode (40Hz, ±4 gauss)
    if (!i2c_mag.writeByte(CTRL_REG1_M, 0x1D)) {  // 0x1D = 40Hz continuous mode
        LOG(ERROR) << "Failed to configure magnetometer";
        return false;
    }
    
    // Set scale to ±4 gauss (default)
    if (!i2c_mag.writeByte(CTRL_REG2_M, 0x00)) {
        LOG(ERROR) << "Failed to set magnetometer scale";
        return false;
    }
    
    // Continuous conversion mode
    if (!i2c_mag.writeByte(CTRL_REG3_M, 0x00)) {
        LOG(ERROR) << "Failed to set magnetometer mode";
        return false;
    }
    
    LOG(INFO) << "Magnetometer initialized successfully";
    return true;
}

bool LSM9DS1::init() {
    LOG(INFO) << "Initializing LSM9DS1 IMU...";
    
    // First, unbind kernel drivers
    unbind_kernel_driver();
    
    // Initialize both parts of the sensor
    accel_gyro_initialized = init_accel_gyro();
    mag_initialized = init_magnetometer();
    
    if (!accel_gyro_initialized && !mag_initialized) {
        LOG(ERROR) << "Failed to initialize any IMU sensors";
        return false;
    }
    
    // Load saved calibration AFTER successful init
    loadCalibration(CALIBRATION_FILE);
    
    LOG(INFO) << "LSM9DS1 initialization complete (Accel/Gyro: " 
              << accel_gyro_initialized << ", Mag: " << mag_initialized << ")";
    return true;
}

int LSM9DS1::read_raw_accel(int16_t* x, int16_t* y, int16_t* z) {
    if (!accel_gyro_initialized) return -1;
    
    uint8_t data[6];
    if (!i2c_accel_gyro.readBytesAutoInc(OUT_X_L_XL, data, 6)) {
        LOG(ERROR) << "Failed to read accelerometer data";
        return -1;
    }
    
    *x = (int16_t)((data[1] << 8) | data[0]);
    *y = (int16_t)((data[3] << 8) | data[2]);
    *z = (int16_t)((data[5] << 8) | data[4]);
    
    return 0;
}

int LSM9DS1::read_raw_gyro(int16_t* x, int16_t* y, int16_t* z) {
    if (!accel_gyro_initialized) return -1;
    
    uint8_t data[6];
    if (!i2c_accel_gyro.readBytesAutoInc(OUT_X_L_G, data, 6)) {
        LOG(ERROR) << "Failed to read gyroscope data";
        return -1;
    }
    
    *x = (int16_t)((data[1] << 8) | data[0]);
    *y = (int16_t)((data[3] << 8) | data[2]);
    *z = (int16_t)((data[5] << 8) | data[4]);
    
    return 0;
}

int LSM9DS1::read_raw_mag(int16_t* x, int16_t* y, int16_t* z) {
    if (!mag_initialized) return -1;
    
    uint8_t data[6];
    if (!i2c_mag.readBytesAutoInc(OUT_X_L_M, data, 6)) {
        LOG(ERROR) << "Failed to read magnetometer data";
        return -1;
    }
    
    *x = (int16_t)((data[1] << 8) | data[0]);
    *y = (int16_t)((data[3] << 8) | data[2]);
    *z = (int16_t)((data[5] << 8) | data[4]);
    
    return 0;
}

Vector3f LSM9DS1::readAccelerometer() {
    Vector3f result = {0.0f, 0.0f, 0.0f};
    int16_t raw_x, raw_y, raw_z;
    
    if (read_raw_accel(&raw_x, &raw_y, &raw_z) < 0) {
        return result;
    }
    
    result.x = raw_x * ACCEL_SCALE - accel_offset.x;
    result.y = raw_y * ACCEL_SCALE - accel_offset.y;
    result.z = raw_z * ACCEL_SCALE - accel_offset.z;
    
    return result;
}

Vector3f LSM9DS1::readGyroscope() {
    Vector3f result = {0.0f, 0.0f, 0.0f};
    int16_t raw_x, raw_y, raw_z;
    
    if (read_raw_gyro(&raw_x, &raw_y, &raw_z) < 0) {
        return result;
    }
    
    result.x = raw_x * GYRO_SCALE - gyro_offset.x;
    result.y = raw_y * GYRO_SCALE - gyro_offset.y;
    result.z = raw_z * GYRO_SCALE - gyro_offset.z;
    
    return result;
}

Vector3f LSM9DS1::readMagnetometer() {
    Vector3f result = {0.0f, 0.0f, 0.0f};
    int16_t raw_x, raw_y, raw_z;
    
    if (read_raw_mag(&raw_x, &raw_y, &raw_z) < 0) {
        return result;
    }
    
    result.x = (raw_x * MAG_SCALE - mag_offset.x) * mag_scale.x;
    result.y = (raw_y * MAG_SCALE - mag_offset.y) * mag_scale.y;
    result.z = (raw_z * MAG_SCALE - mag_offset.z) * mag_scale.z;
    
    return result;
}

void LSM9DS1::calibrateAccelerometer() {
    LOG(INFO) << "Calibrating accelerometer... Keep sensor STILL";
    
    const int SAMPLES = 100;
    float sum_x = 0, sum_y = 0, sum_z = 0;
    
    for (int i = 0; i < SAMPLES; i++) {
        Vector3f data = readAccelerometer();
        sum_x += data.x;
        sum_y += data.y;
        sum_z += data.z;
        usleep(10000);  // 10ms between samples
    }
    
    // Average should be (0, 0, 1g) when stationary on flat surface
    accel_offset.x = sum_x / SAMPLES;
    accel_offset.y = sum_y / SAMPLES;
    accel_offset.z = (sum_z / SAMPLES) - 1.0f;
    
    LOG(INFO) << "Accelerometer calibration complete. Offsets: X=" << accel_offset.x
              << " Y=" << accel_offset.y << " Z=" << accel_offset.z;
}

void LSM9DS1::calibrateGyroscope() {
    LOG(INFO) << "Calibrating gyroscope... Keep sensor STILL";
    
    const int SAMPLES = 100;
    float sum_x = 0, sum_y = 0, sum_z = 0;
    
    for (int i = 0; i < SAMPLES; i++) {
        Vector3f data = readGyroscope();
        sum_x += data.x;
        sum_y += data.y;
        sum_z += data.z;
        usleep(10000);
    }
    
    // Gyro should read 0 when stationary
    gyro_offset.x = sum_x / SAMPLES;
    gyro_offset.y = sum_y / SAMPLES;
    gyro_offset.z = sum_z / SAMPLES;
    
    LOG(INFO) << "Gyroscope calibration complete. Offsets: X=" << gyro_offset.x
              << " Y=" << gyro_offset.y << " Z=" << gyro_offset.z;
}

void LSM9DS1::calibrateMagnetometer() {
    LOG(INFO) << "Calibrating magnetometer... Rotate device in figure-8 pattern";
    
    const int SAMPLES = 200;
    float min_x = 1000, min_y = 1000, min_z = 1000;
    float max_x = -1000, max_y = -1000, max_z = -1000;
    
    for (int i = 0; i < SAMPLES; i++) {
        Vector3f data = readMagnetometer();
        
        // Track min/max values
        if (data.x < min_x) min_x = data.x;
        if (data.y < min_y) min_y = data.y;
        if (data.z < min_z) min_z = data.z;
        if (data.x > max_x) max_x = data.x;
        if (data.y > max_y) max_y = data.y;
        if (data.z > max_z) max_z = data.z;
        
        usleep(50000);  // 50ms between samples
    }
    
    // Calculate hard iron offsets (center of the sphere)
    mag_offset.x = (max_x + min_x) / 2.0f;
    mag_offset.y = (max_y + min_y) / 2.0f;
    mag_offset.z = (max_z + min_z) / 2.0f;
    
    // Calculate soft iron scale (radius normalization)
    float avg_x = (max_x - min_x) / 2.0f;
    float avg_y = (max_y - min_y) / 2.0f;
    float avg_z = (max_z - min_z) / 2.0f;
    float avg = (avg_x + avg_y + avg_z) / 3.0f;
    
    mag_scale.x = avg / avg_x;
    mag_scale.y = avg / avg_y;
    mag_scale.z = avg / avg_z;
    
    LOG(INFO) << "Magnetometer calibration complete.";
    LOG(INFO) << "Hard Iron Offsets: X=" << mag_offset.x << " Y=" << mag_offset.y << " Z=" << mag_offset.z;
    LOG(INFO) << "Soft Iron Scales: X=" << mag_scale.x << " Y=" << mag_scale.y << " Z=" << mag_scale.z;
    saveCalibration(CALIBRATION_FILE);
}

void LSM9DS1::saveCalibration(const char* filename) {
    FILE* f = fopen(filename, "w");
    if (f) {
        fprintf(f, "%f %f %f\n", accel_offset.x, accel_offset.y, accel_offset.z);
        fprintf(f, "%f %f %f\n", gyro_offset.x, gyro_offset.y, gyro_offset.z);
        fprintf(f, "%f %f %f\n", mag_offset.x, mag_offset.y, mag_offset.z);
        fprintf(f, "%f %f %f\n", mag_scale.x, mag_scale.y, mag_scale.z);
        fclose(f);
        LOG(INFO) << "Calibration saved to " << filename;
    }
}

void LSM9DS1::loadCalibration(const char* filename) {
    FILE* f = fopen(filename, "r");
    if (f) {
        fscanf(f, "%f %f %f\n", &accel_offset.x, &accel_offset.y, &accel_offset.z);
        fscanf(f, "%f %f %f\n", &gyro_offset.x, &gyro_offset.y, &gyro_offset.z);
        fscanf(f, "%f %f %f\n", &mag_offset.x, &mag_offset.y, &mag_offset.z);
        fscanf(f, "%f %f %f\n", &mag_scale.x, &mag_scale.y, &mag_scale.z);
        fclose(f);
        LOG(INFO) << "Calibration loaded from " << filename;
    } else {
        LOG(INFO) << "No calibration file found, using defaults";
    }
}

void LSM9DS1::resetCalibration() {
    accel_offset = {0.0f, 0.0f, 0.0f};
    gyro_offset = {0.0f, 0.0f, 0.0f};
    mag_offset = {0.0f, 0.0f, 0.0f};
    mag_scale = {1.0f, 1.0f, 1.0f};
    LOG(INFO) << "All calibration offsets reset to zero";
}