#include "I2CManager.h"
#include <fcntl.h>
#include <unistd.h>
#include <linux/i2c-dev.h>
#include <sys/ioctl.h>
#include <android-base/logging.h>
#include <cstring>

I2CManager::I2CManager() : fd(-1), device_addr(0), is_open(false) {}

I2CManager::~I2CManager() {
    close();
}

bool I2CManager::init(int bus_number, uint8_t addr) {
    if (is_open) {
        close();
    }
    
    char bus_path[32];
    snprintf(bus_path, sizeof(bus_path), "/dev/i2c-%d", bus_number);
    
    fd = open(bus_path, O_RDWR);
    if (fd < 0) {
        LOG(ERROR) << "Failed to open " << bus_path << ": " << strerror(errno);
        return false;
    }
    
    device_addr = addr;
    if (ioctl(fd, I2C_SLAVE, addr) < 0) {
        LOG(ERROR) << "Failed to set I2C slave address 0x" << std::hex << addr;
        ::close(fd);  // ← FIXED: changed from close(fd) to ::close(fd)
        fd = -1;
        return false;
    }
    
    is_open = true;
    LOG(INFO) << "I2C bus " << bus_number << " opened at address 0x" << std::hex << addr;
    return true;
}

void I2CManager::close() {
    if (fd >= 0) {
        ::close(fd);
        fd = -1;
    }
    is_open = false;
}

bool I2CManager::isOpen() const {
    return is_open;
}

bool I2CManager::writeByte(uint8_t reg, uint8_t value) {
    if (!is_open) return false;
    
    uint8_t buffer[2] = {reg, value};
    if (write(fd, buffer, 2) != 2) {
        LOG(ERROR) << "I2C write failed at reg 0x" << std::hex << (int)reg;
        return false;
    }
    return true;
}

bool I2CManager::readByte(uint8_t reg, uint8_t* value) {
    if (!is_open) return false;
    
    if (write(fd, &reg, 1) != 1) {
        return false;
    }
    if (read(fd, value, 1) != 1) {
        return false;
    }
    return true;
}

bool I2CManager::readBytes(uint8_t reg, uint8_t* buffer, int length) {
    if (!is_open) return false;
    
    if (write(fd, &reg, 1) != 1) {
        return false;
    }
    if (read(fd, buffer, length) != length) {
        return false;
    }
    return true;
}

bool I2CManager::readBytesAutoInc(uint8_t reg, uint8_t* buffer, int length) {
    // Set MSB to enable auto-increment for multi-byte reads
    return readBytes(reg | 0x80, buffer, length);
}