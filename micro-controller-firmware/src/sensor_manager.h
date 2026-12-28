#ifndef SENSOR_MANAGER_H
#define SENSOR_MANAGER_H

#include <Arduino.h>
#include <SparkFunLSM6DSO.h>

#define CS_IMU 14
#define IMU_ID_LSM6DSO 0x6C
#define IMU_ID_LSM6DS3TR_C 0x6A // Same registers and scales, fitted on some boards
#define IMU_SETUP_ATTEMPTS 5
#define IMU_SETUP_RETRY_DELAY_MS 10
#define IMU_RECONNECT_INTERVAL_MS 1000
#define IMU_MAX_FAILED_READS 5

struct SensorData {
    float gyro_x = 0.0f;
    float gyro_y = 0.0f;
    float gyro_z = 0.0f;
    float accel_x = 0.0f;
    float accel_y = 0.0f;
    float accel_z = 0.0f;
    float temperature = 0.0f;
    float right_rpm = 0.0f;
    float left_rpm = 0.0f;
    uint32_t last_update_ms = 0;
    bool data_valid = false;
};

class SensorManager {
public:
    SensorManager();
    ~SensorManager();
    
    // Initialization
    bool initialize();
    void cleanup();
    
    // Data access
    SensorData getLatestData();
    bool isDataValid() const;
    
    // Update methods
    void update();
    
    // IMU specific methods
    bool isIMUReady() const;
    float getTemperature() const;
    
    // Single-threaded operation
    void startSensorTask() {} // No-op for compatibility
    void stopSensorTask() {}  // No-op for compatibility
    
private:
    // IMU
    LSM6DSO imu_;
    bool imu_initialized_;
    int cs_pin_;
    int failed_reads_ = 0;
    uint32_t last_setup_attempt_ms_ = 0;
    
    // Sensor data
    SensorData sensor_data_;
    
    // Internal methods
    bool setUpIMU();
    bool isIMUResponding();
    void clearIMUData();
    void readIMUData();
};

#endif // SENSOR_MANAGER_H
