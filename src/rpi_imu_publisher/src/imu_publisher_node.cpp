// src/imu_publisher_node.cpp
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <iostream>
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <linux/i2c-dev.h>
#include <sys/ioctl.h>
#include <fcntl.h>
#include <cstring>
#include <chrono>
#include <thread>
#include <cmath>
#include <memory>

// MPU9250 Register addresses
#define MPU9250_ADDRESS         0x68
#define PWR_MGMT_1              0x6B
#define PWR_MGMT_2              0x6C
#define SMPLRT_DIV              0x19
#define CONFIG                  0x1A
#define GYRO_CONFIG             0x1B
#define ACCEL_CONFIG            0x1C
#define ACCEL_CONFIG2           0x1D
#define ACCEL_XOUT_H            0x3B
#define GYRO_XOUT_H             0x43

// ROBOTIS 칼리브레이션 상수들
#define MPU_CALI_COUNT 512
#define ROLL  0
#define PITCH 1
#define YAW   2

// Madgwick filter
class MadgwickFilter {
private:
    float beta;
    float q0, q1, q2, q3;
    float invSampleFreq;
    
    // 역제곱근
    inline float invSqrt(float x) {
        float halfx = 0.5f * x;
        float y = x;
        long i = *(long*)&y;
        i = 0x5f3759df - (i>>1);
        y = *(float*)&i;
        y = y * (1.5f - (halfx * y * y));
        y = y * (1.5f - (halfx * y * y));
        return y; 
    }
    
public:
    MadgwickFilter() : beta(0.1f), q0(1.0f), q1(0.0f), q2(0.0f), q3(0.0f) {}
    
    void setBeta(float new_beta) { beta = new_beta; }
    
    void begin(float sampleFrequency) {
        invSampleFreq = 1.0f / sampleFrequency;
    }
    
    void updateIMU(float gx, float gy, float gz, float ax, float ay, float az) {
        float recipNorm;
        float s0, s1, s2, s3;
        float qDot1, qDot2, qDot3, qDot4;
        float _2q0, _2q1, _2q2, _2q3, _4q0, _4q1, _4q2 ,_8q1, _8q2, q0q0, q1q1, q2q2, q3q3;

        // Convert gyroscope degrees/sec to radians/sec
        gx *= 0.0174533f;
        gy *= 0.0174533f;
        gz *= 0.0174533f;

        // Rate of change of quaternion from gyroscope
        qDot1 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
        qDot2 = 0.5f * (q0 * gx + q2 * gz - q3 * gy);
        qDot3 = 0.5f * (q0 * gy - q1 * gz + q3 * gx);
        qDot4 = 0.5f * (q0 * gz + q1 * gy - q2 * gx);

        // Compute feedback only if accelerometer measurement valid
        if(!((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f))) {
            // Normalise accelerometer measurement
            recipNorm = invSqrt(ax * ax + ay * ay + az * az);
            ax *= recipNorm;
            ay *= recipNorm;
            az *= recipNorm;

            // Auxiliary variables to avoid repeated arithmetic
            _2q0 = 2.0f * q0;
            _2q1 = 2.0f * q1;
            _2q2 = 2.0f * q2;
            _2q3 = 2.0f * q3;
            _4q0 = 4.0f * q0;
            _4q1 = 4.0f * q1;
            _4q2 = 4.0f * q2;
            _8q1 = 8.0f * q1;
            _8q2 = 8.0f * q2;
            q0q0 = q0 * q0;
            q1q1 = q1 * q1;
            q2q2 = q2 * q2;
            q3q3 = q3 * q3;

            // Gradient decent algorithm corrective step
            s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay;
            s1 = _4q1 * q3q3 - _2q3 * ax + 4.0f * q0q0 * q1 - _2q0 * ay - _4q1 + _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * az;
            s2 = 4.0f * q0q0 * q2 + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2 + _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * az;
            s3 = 4.0f * q1q1 * q3 - _2q1 * ax + 4.0f * q2q2 * q3 - _2q2 * ay;
            recipNorm = invSqrt(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
            s0 *= recipNorm;
            s1 *= recipNorm;
            s2 *= recipNorm;
            s3 *= recipNorm;

            // Apply feedback step
            qDot1 -= beta * s0;
            qDot2 -= beta * s1;
            qDot3 -= beta * s2;
            qDot4 -= beta * s3;
        }

        // Integrate rate of change of quaternion
        q0 += qDot1 * invSampleFreq;
        q1 += qDot2 * invSampleFreq;
        q2 += qDot3 * invSampleFreq;
        q3 += qDot4 * invSampleFreq;

        // Normalise quaternion
        recipNorm = invSqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
        q0 *= recipNorm;
        q1 *= recipNorm;
        q2 *= recipNorm;
        q3 *= recipNorm;
    }
    
    // Get quaternion components
    float getQ0() { return q0; }
    float getQ1() { return q1; }
    float getQ2() { return q2; }
    float getQ3() { return q3; }
};

// I2C Communication class
class I2C_IMU {
private:
    int file_i2c;
    int addr;
    
public:
    I2C_IMU(int address = MPU9250_ADDRESS) : addr(address), file_i2c(-1) {}
    
    bool init(const std::string& device = "/dev/i2c-1") {
        // I2C 디바이스 열기
        if ((file_i2c = open(device.c_str(), O_RDWR)) < 0) {
            return false;
        }
        
        if (ioctl(file_i2c, I2C_SLAVE, addr) < 0) {
            return false;
        }
        
        // MPU9250 초기화
        writeRegister(PWR_MGMT_1, 0x01);    // Clock source = PLL with X axis gyro reference
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        
        writeRegister(PWR_MGMT_2, 0x00);    // Enable all sensors
        writeRegister(CONFIG, 0x03);        // DLPF_CFG = 3 (44Hz)
        writeRegister(SMPLRT_DIV, 0x04);    // Sample Rate = 200Hz
        writeRegister(GYRO_CONFIG, 0x18);   // Gyro range ±2000°/s
        writeRegister(ACCEL_CONFIG, 0x08);  // Accel range ±4g
        writeRegister(ACCEL_CONFIG2, 0x03); // Accel DLPF = 44Hz
        
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        return true;
    }
    
    void writeRegister(uint8_t reg, uint8_t value) {
        uint8_t buffer[2] = {reg, value};
        write(file_i2c, buffer, 2);
    }
    
    uint8_t readRegister(uint8_t reg) {
        write(file_i2c, &reg, 1);
        uint8_t buffer[1] = {0};
        read(file_i2c, buffer, 1);
        return buffer[0];
    }
    
    void readRegisters(uint8_t reg, uint8_t* buffer, int length) {
        write(file_i2c, &reg, 1);
        read(file_i2c, buffer, length);
    }
    
    bool readSensorData(float& aX, float& aY, float& aZ, float& gX, float& gY, float& gZ) {
        uint8_t buffer[14];
        readRegisters(ACCEL_XOUT_H, buffer, 14);
        
        // 가속도 데이터 (±4g range, 16-bit)
        int16_t raw_aX = (buffer[0] << 8) | buffer[1];
        int16_t raw_aY = (buffer[2] << 8) | buffer[3];
        int16_t raw_aZ = (buffer[4] << 8) | buffer[5];
        
        // 자이로 데이터 (±2000°/s range, 16-bit)
        int16_t raw_gX = (buffer[8] << 8) | buffer[9];
        int16_t raw_gY = (buffer[10] << 8) | buffer[11];
        int16_t raw_gZ = (buffer[12] << 8) | buffer[13];
        
        // 물리 단위로 변환
        aX = raw_aX / 8192.0f;  // ±4g / 32768 = 1/8192
        aY = raw_aY / 8192.0f;
        aZ = raw_aZ / 8192.0f;
        
        gX = raw_gX / 16.384f;  // ±2000°/s / 32768 = 1/16.384
        gY = raw_gY / 16.384f;
        gZ = raw_gZ / 16.384f;
        
        return true;
    }
    
    ~I2C_IMU() {
        if (file_i2c >= 0) {
            close(file_i2c);
        }
    }
};

// ROS2 IMU Publisher Node
class IMUPublisherNode : public rclcpp::Node {
private:
    // ROS2 components
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
    
    // IMU components
    std::unique_ptr<I2C_IMU> imu_;
    std::unique_ptr<MadgwickFilter> filter_;
    
    // Calibration variables (ROBOTIS style)
    int16_t gyroADC[3], accADC[3];
    int16_t gyroZero[3] = {0, 0, 0};
    int16_t accZero[3] = {0, 0, 0};
    uint16_t calibratingG;
    uint16_t calibratingA;
    
    // Sensor data cache
    struct SensorData {
        float aX, aY, aZ;  // 칼리브레이션 적용 후 가속도 (g)
        float gX, gY, gZ;  // 칼리브레이션 적용 후 자이로 (deg/s)
        bool valid;
        bool calibrated;   // 칼리브레이션 완료 여부
    } sensorData;
    
    // Parameters
    std::string frame_id_;
    std::string i2c_device_;
    int mpu_address_;
    int calibration_samples_;
    double publish_frequency_;
    double madgwick_beta_;
    std::vector<double> orientation_covariance_;
    std::vector<double> angular_velocity_covariance_;
    std::vector<double> linear_acceleration_covariance_;
    
    // Constants
    static constexpr double GRAVITY = 9.80665;
    static constexpr double DEG_TO_RAD = M_PI / 180.0;
    
public:
    IMUPublisherNode() : Node("imu_publisher_node") {
        // Parameters 선언
        this->declare_parameter("frame_id", "imu_link");
        this->declare_parameter("publish_frequency", 100.0);
        this->declare_parameter("i2c_device", "/dev/i2c-1");
        this->declare_parameter("mpu_address", 0x68);
        this->declare_parameter("calibration_samples", 512);
        this->declare_parameter("madgwick_beta", 0.1);
        this->declare_parameter("orientation_covariance", 
            std::vector<double>{0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.01});
        this->declare_parameter("angular_velocity_covariance", 
            std::vector<double>{0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.01});
        this->declare_parameter("linear_acceleration_covariance", 
            std::vector<double>{0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.01});
        
        // Parameters 읽기
        frame_id_ = this->get_parameter("frame_id").as_string();
        publish_frequency_ = this->get_parameter("publish_frequency").as_double();
        i2c_device_ = this->get_parameter("i2c_device").as_string();
        mpu_address_ = this->get_parameter("mpu_address").as_int();
        calibration_samples_ = this->get_parameter("calibration_samples").as_int();
        madgwick_beta_ = this->get_parameter("madgwick_beta").as_double();
        orientation_covariance_ = this->get_parameter("orientation_covariance").as_double_array();
        angular_velocity_covariance_ = this->get_parameter("angular_velocity_covariance").as_double_array();
        linear_acceleration_covariance_ = this->get_parameter("linear_acceleration_covariance").as_double_array();
        
        // 칼리브레이션 변수 초기화
        calibratingG = calibration_samples_;
        calibratingA = calibration_samples_;
        
        // IMU 초기화
        imu_ = std::make_unique<I2C_IMU>(mpu_address_);
        if (!imu_->init(i2c_device_)) {
            RCLCPP_ERROR(this->get_logger(), "Failed to initialize IMU!");
            rclcpp::shutdown();
            return;
        }
        
        // Madgwick 필터 초기화
        filter_ = std::make_unique<MadgwickFilter>();
        filter_->setBeta(madgwick_beta_);
        filter_->begin(publish_frequency_);
        
        // Publisher 생성
        imu_publisher_ = this->create_publisher<sensor_msgs::msg::Imu>("/imu", 10);
        
        // Timer 생성
        auto timer_period = std::chrono::duration<double>(1.0 / publish_frequency_);
        timer_ = this->create_wall_timer(
            std::chrono::duration_cast<std::chrono::nanoseconds>(timer_period),
            std::bind(&IMUPublisherNode::timer_callback, this));
        
        RCLCPP_INFO(this->get_logger(), "IMU Publisher Node started");
        RCLCPP_INFO(this->get_logger(), "Starting calibration... Keep IMU still!");
    }
    
private:
    // ROBOTIS 자이로 칼리브레이션
    void gyro_common() {
        static int16_t previousGyroADC[3];
        static int32_t g[3];
        uint8_t axis, tilt = 0;

        if (calibratingG > 0) {
            for (axis = 0; axis < 3; axis++) {
                if (calibratingG == calibration_samples_) {
                    g[axis] = 0;
                    previousGyroADC[axis] = gyroADC[axis];
                }
                if (calibratingG % 10 == 0) {
                    previousGyroADC[axis] = gyroADC[axis];
                }
                g[axis] += gyroADC[axis];
                gyroZero[axis] = g[axis] >> 9; // 512로 나누기

                if (calibratingG == 1) {
                    RCLCPP_INFO(this->get_logger(), 
                        "Gyro calibration complete! Bias: [%d, %d, %d]",
                        gyroZero[0], gyroZero[1], gyroZero[2]);
                }
            }

            if (tilt) {
                calibratingG = 1000;
            } else {
                calibratingG--;
            }
            return;
        }

        // 칼리브레이션 완료 후 바이어스 제거
        for (axis = 0; axis < 3; axis++) {
            gyroADC[axis] -= gyroZero[axis];
            previousGyroADC[axis] = gyroADC[axis];
        }
    }

    // ROBOTIS 가속도 칼리브레이션
    void acc_common() {
        static int32_t a[3];

        if (calibratingA > 0) {
            calibratingA--;
            for (uint8_t axis = 0; axis < 3; axis++) {
                if (calibratingA == (calibration_samples_ - 1)) a[axis] = 0;
                a[axis] += accADC[axis];
                accZero[axis] = a[axis] >> 9; // 512로 나누기
            }
            if (calibratingA == 0) {
                accZero[YAW] = 0; // Z축 중력 오프셋은 제거하지 않음
                RCLCPP_INFO(this->get_logger(), 
                    "Acc calibration complete! Bias: [%d, %d, %d]",
                    accZero[0], accZero[1], accZero[2]);
            }
        }

        // 칼리브레이션 적용
        accADC[ROLL]  -= accZero[ROLL];
        accADC[PITCH] -= accZero[PITCH];
        accADC[YAW]   -= accZero[YAW];
    }
    
    // 센서 데이터 읽기 및 칼리브레이션 적용
    bool readSensorData() {
        float raw_aX, raw_aY, raw_aZ, raw_gX, raw_gY, raw_gZ;
        
        if (!imu_->readSensorData(raw_aX, raw_aY, raw_aZ, raw_gX, raw_gY, raw_gZ)) {
            sensorData.valid = false;
            return false;
        }
        
        // float을 int16_t로 변환 (ROBOTIS 로직 적용을 위해)
        gyroADC[ROLL]  = (int16_t)(raw_gX * 100);  // 0.01 deg/s 단위
        gyroADC[PITCH] = (int16_t)(raw_gY * 100);
        gyroADC[YAW]   = (int16_t)(raw_gZ * 100);
        
        accADC[ROLL]  = (int16_t)(raw_aX * 1000);  // 0.001g 단위
        accADC[PITCH] = (int16_t)(raw_aY * 1000);
        accADC[YAW]   = (int16_t)(raw_aZ * 1000);
        
        // ROBOTIS 칼리브레이션 적용
        gyro_common();
        acc_common();
        
        // 칼리브레이션 적용된 값을 다시 float으로 변환
        sensorData.gX = gyroADC[ROLL] / 100.0f;   // deg/s
        sensorData.gY = gyroADC[PITCH] / 100.0f;
        sensorData.gZ = gyroADC[YAW] / 100.0f;
        
        sensorData.aX = accADC[ROLL] / 1000.0f;   // g
        sensorData.aY = accADC[PITCH] / 1000.0f;
        sensorData.aZ = accADC[YAW] / 1000.0f;
        
        // 칼리브레이션 완료 여부 확인
        sensorData.calibrated = (calibratingG == 0 && calibratingA == 0);
        sensorData.valid = true;
        
        return true;
    }
    
    void timer_callback() {
        if (!readSensorData()) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, 
                "Failed to read sensor data");
            return;
        }
        
        // 칼리브레이션 진행 상황 출력
        if (!sensorData.calibrated) {
            static auto last_print = this->now();
            auto current_time = this->now();
            if ((current_time - last_print).seconds() >= 1.0) {
                RCLCPP_INFO(this->get_logger(), 
                    "Calibrating... Gyro: %d, Acc: %d", calibratingG, calibratingA);
                last_print = current_time;
            }
            return; // 칼리브레이션 중에는 퍼블리시하지 않음
        }
        
        // Madgwick 필터 업데이트
        filter_->updateIMU(sensorData.gX, sensorData.gY, sensorData.gZ, 
                          sensorData.aX, sensorData.aY, sensorData.aZ);
        
        // IMU 메시지 생성 및 발행
        auto imu_msg = sensor_msgs::msg::Imu();
        
        // Header 설정
        imu_msg.header.stamp = this->now();
        imu_msg.header.frame_id = frame_id_;
        
        // Linear acceleration (m/s²)
        imu_msg.linear_acceleration.x = sensorData.aX * GRAVITY;
        imu_msg.linear_acceleration.y = sensorData.aY * GRAVITY;
        imu_msg.linear_acceleration.z = sensorData.aZ * GRAVITY;
        
        // Angular velocity (rad/s)
        imu_msg.angular_velocity.x = sensorData.gX * DEG_TO_RAD;
        imu_msg.angular_velocity.y = sensorData.gY * DEG_TO_RAD;
        imu_msg.angular_velocity.z = sensorData.gZ * DEG_TO_RAD;
        
        // Orientation (quaternion from Madgwick filter)
        imu_msg.orientation.w = filter_->getQ0();
        imu_msg.orientation.x = filter_->getQ1();
        imu_msg.orientation.y = filter_->getQ2();
        imu_msg.orientation.z = filter_->getQ3();
        
        // Covariance 설정
        for (size_t i = 0; i < 9; ++i) {
            imu_msg.orientation_covariance[i] = orientation_covariance_[i];
            imu_msg.angular_velocity_covariance[i] = angular_velocity_covariance_[i];
            imu_msg.linear_acceleration_covariance[i] = linear_acceleration_covariance_[i];
        }
        
        // 메시지 발행
        imu_publisher_->publish(imu_msg);
        
        // 주기적으로 데이터 출력 (디버깅용)
        static auto last_debug_print = this->now();
        auto current_time = this->now();
        if ((current_time - last_debug_print).seconds() >= 2.0) {
            RCLCPP_INFO(this->get_logger(), 
                "IMU Data - Accel: [%.3f, %.3f, %.3f] g, Gyro: [%.3f, %.3f, %.3f] deg/s, "
                "Quat: [%.3f, %.3f, %.3f, %.3f]",
                sensorData.aX, sensorData.aY, sensorData.aZ,
                sensorData.gX, sensorData.gY, sensorData.gZ,
                filter_->getQ0(), filter_->getQ1(), filter_->getQ2(), filter_->getQ3());
            last_debug_print = current_time;
        }
    }
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    
    try {
        auto node = std::make_shared<IMUPublisherNode>();
        rclcpp::spin(node);
    } catch (const std::exception& e) {
        RCLCPP_ERROR(rclcpp::get_logger("main"), "Exception in main: %s", e.what());
    }
    
    rclcpp::shutdown();
    return 0;
}
