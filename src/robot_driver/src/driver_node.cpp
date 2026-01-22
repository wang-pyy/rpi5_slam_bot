/**
 * @file driver_node.cpp
 * @brief ROS 2 driver node for Raspberry Pi 5 robot
 *
 * Hardware:
 * - Yahboom 4-channel motor driver (I2C address 0x16) on /dev/i2c-2
 * - BNO055 IMU sensor (I2C address 0x28) on /dev/i2c-1
 *
 * This node:
 * - Subscribes to /cmd_vel and converts to motor commands
 * - Reads BNO055 IMU data and publishes to /imu/data
 */

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/float64.hpp>

#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <linux/i2c-dev.h>
#include <cmath>
#include <memory>
#include <chrono>

using namespace std::chrono_literals;

// I2C device addresses
constexpr uint8_t MOTOR_DRIVER_ADDR = 0x16;
constexpr uint8_t BNO055_ADDR = 0x28;

// Yahboom motor driver registers
constexpr uint8_t REG_MOTOR_LEFT_FRONT = 0x01;
constexpr uint8_t REG_MOTOR_RIGHT_FRONT = 0x02;
constexpr uint8_t REG_MOTOR_LEFT_REAR = 0x03;
constexpr uint8_t REG_MOTOR_RIGHT_REAR = 0x04;

// BNO055 registers
constexpr uint8_t BNO055_CHIP_ID_ADDR = 0x00;
constexpr uint8_t BNO055_OPR_MODE_ADDR = 0x3D;
constexpr uint8_t BNO055_PWR_MODE_ADDR = 0x3E;
constexpr uint8_t BNO055_SYS_TRIGGER_ADDR = 0x3F;
constexpr uint8_t BNO055_UNIT_SEL_ADDR = 0x3B;

// BNO055 data registers
constexpr uint8_t BNO055_ACCEL_DATA_X_LSB_ADDR = 0x08;
constexpr uint8_t BNO055_GYRO_DATA_X_LSB_ADDR = 0x14;
constexpr uint8_t BNO055_QUATERNION_DATA_W_LSB_ADDR = 0x20;

// BNO055 operation modes
constexpr uint8_t BNO055_OPERATION_MODE_CONFIG = 0x00;
constexpr uint8_t BNO055_OPERATION_MODE_NDOF = 0x0C;  // 9DOF fusion mode

// Robot parameters (adjust based on your robot's dimensions)
constexpr double WHEEL_BASE = 0.15;      // Distance between left and right wheels (meters)
constexpr double MAX_WHEEL_SPEED = 100;  // Maximum motor PWM value (0-100)

class DriverNode : public rclcpp::Node
{
public:
    DriverNode() : Node("driver_node"), motor_fd_(-1), imu_fd_(-1)
    {
        // Declare parameters for separate I2C devices
        this->declare_parameter<std::string>("motor_i2c_device", "/dev/i2c-2");
        this->declare_parameter<std::string>("imu_i2c_device", "/dev/i2c-1");
        this->declare_parameter<double>("wheel_base", WHEEL_BASE);
        this->declare_parameter<double>("max_linear_speed", 0.5);   // m/s
        this->declare_parameter<double>("max_angular_speed", 2.0);  // rad/s
        this->declare_parameter<int>("imu_publish_rate", 50);       // Hz
        this->declare_parameter<std::string>("imu_frame_id", "imu_link");

        // Get parameters
        motor_i2c_device_ = this->get_parameter("motor_i2c_device").as_string();
        imu_i2c_device_ = this->get_parameter("imu_i2c_device").as_string();
        wheel_base_ = this->get_parameter("wheel_base").as_double();
        max_linear_speed_ = this->get_parameter("max_linear_speed").as_double();
        max_angular_speed_ = this->get_parameter("max_angular_speed").as_double();
        int imu_rate = this->get_parameter("imu_publish_rate").as_int();
        imu_frame_id_ = this->get_parameter("imu_frame_id").as_string();

        // Initialize I2C for motor driver
        motor_fd_ = initI2C(motor_i2c_device_);
        if (motor_fd_ < 0) {
            RCLCPP_ERROR(this->get_logger(), "Failed to initialize motor I2C device: %s", motor_i2c_device_.c_str());
            RCLCPP_ERROR(this->get_logger(), "Please check I2C connection and permissions for motor driver.");
            rclcpp::shutdown();
            return;
        }
        RCLCPP_INFO(this->get_logger(), "Motor I2C initialized on %s", motor_i2c_device_.c_str());

        // Initialize I2C for IMU
        imu_fd_ = initI2C(imu_i2c_device_);
        if (imu_fd_ < 0) {
            RCLCPP_ERROR(this->get_logger(), "Failed to initialize IMU I2C device: %s", imu_i2c_device_.c_str());
            RCLCPP_ERROR(this->get_logger(), "Please check I2C connection and permissions for IMU.");
            // Close motor fd before shutdown
            if (motor_fd_ >= 0) {
                close(motor_fd_);
                motor_fd_ = -1;
            }
            rclcpp::shutdown();
            return;
        }
        RCLCPP_INFO(this->get_logger(), "IMU I2C initialized on %s", imu_i2c_device_.c_str());

        // Initialize BNO055 IMU
        if (!initBNO055()) {
            RCLCPP_WARN(this->get_logger(), "Failed to initialize BNO055 IMU. IMU data will not be available.");
            imu_initialized_ = false;
        } else {
            imu_initialized_ = true;
            RCLCPP_INFO(this->get_logger(), "BNO055 IMU initialized successfully.");
        }

        // Create subscriber for velocity commands
        cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "cmd_vel", 10,
            std::bind(&DriverNode::cmdVelCallback, this, std::placeholders::_1));

        // Create publisher for IMU data
        imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>("imu/data", 10);

        // Create timer for IMU reading
        if (imu_initialized_) {
            auto imu_period = std::chrono::milliseconds(1000 / imu_rate);
            imu_timer_ = this->create_wall_timer(
                imu_period,
                std::bind(&DriverNode::readAndPublishIMU, this));
        }

        // Create timer for watchdog (stop motors if no cmd_vel received)
        watchdog_timer_ = this->create_wall_timer(
            500ms,
            std::bind(&DriverNode::watchdogCallback, this));

        last_cmd_time_ = this->now();

        RCLCPP_INFO(this->get_logger(), "Driver node initialized.");
        RCLCPP_INFO(this->get_logger(), "  - Motor I2C device: %s", motor_i2c_device_.c_str());
        RCLCPP_INFO(this->get_logger(), "  - IMU I2C device: %s", imu_i2c_device_.c_str());
        RCLCPP_INFO(this->get_logger(), "  - Wheel base: %.3f m", wheel_base_);
        RCLCPP_INFO(this->get_logger(), "  - IMU rate: %d Hz", imu_rate);
    }

    ~DriverNode()
    {
        // Stop motors on shutdown
        setMotorSpeeds(0, 0, 0, 0);

        // Close motor I2C file descriptor
        if (motor_fd_ >= 0) {
            close(motor_fd_);
            RCLCPP_INFO(this->get_logger(), "Motor I2C device closed.");
        }

        // Close IMU I2C file descriptor
        if (imu_fd_ >= 0) {
            close(imu_fd_);
            RCLCPP_INFO(this->get_logger(), "IMU I2C device closed.");
        }

        RCLCPP_INFO(this->get_logger(), "Driver node shutdown. Motors stopped.");
    }

private:
    // Separate I2C file descriptors for motor and IMU
    int motor_fd_;
    int imu_fd_;
    std::string motor_i2c_device_;
    std::string imu_i2c_device_;
    bool imu_initialized_ = false;

    // Robot parameters
    double wheel_base_;
    double max_linear_speed_;
    double max_angular_speed_;
    std::string imu_frame_id_;

    // ROS interfaces
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
    rclcpp::TimerBase::SharedPtr imu_timer_;
    rclcpp::TimerBase::SharedPtr watchdog_timer_;

    // Watchdog
    rclcpp::Time last_cmd_time_;

    /**
     * @brief Initialize I2C bus and return file descriptor
     * @param device_path Path to the I2C device (e.g., "/dev/i2c-1")
     * @return File descriptor on success, -1 on failure
     */
    int initI2C(const std::string& device_path)
    {
        int fd = open(device_path.c_str(), O_RDWR);
        if (fd < 0) {
            RCLCPP_ERROR(this->get_logger(), "Cannot open I2C device %s: %s",
                         device_path.c_str(), strerror(errno));
            return -1;
        }
        return fd;
    }

    /**
     * @brief Set I2C slave address for a specific file descriptor
     * @param fd File descriptor for the I2C device
     * @param addr I2C slave address
     */
    bool setI2CAddress(int fd, uint8_t addr)
    {
        if (ioctl(fd, I2C_SLAVE, addr) < 0) {
            RCLCPP_ERROR(this->get_logger(), "Cannot set I2C address 0x%02X: %s",
                         addr, strerror(errno));
            return false;
        }
        return true;
    }

    /**
     * @brief Write a byte to I2C register using IMU file descriptor
     */
    bool writeRegister(uint8_t reg, uint8_t value)
    {
        uint8_t buffer[2] = {reg, value};
        if (write(imu_fd_, buffer, 2) != 2) {
            RCLCPP_ERROR(this->get_logger(), "I2C write failed for register 0x%02X", reg);
            return false;
        }
        return true;
    }

    /**
     * @brief Read bytes from I2C register using IMU file descriptor
     */
    bool readRegisters(uint8_t reg, uint8_t* buffer, size_t length)
    {
        if (write(imu_fd_, &reg, 1) != 1) {
            return false;
        }
        if (read(imu_fd_, buffer, length) != static_cast<ssize_t>(length)) {
            return false;
        }
        return true;
    }

    /**
     * @brief Initialize BNO055 IMU sensor
     */
    bool initBNO055()
    {
        if (!setI2CAddress(imu_fd_, BNO055_ADDR)) {
            return false;
        }

        // Check chip ID
        uint8_t chip_id = 0;
        if (!readRegisters(BNO055_CHIP_ID_ADDR, &chip_id, 1) || chip_id != 0xA0) {
            RCLCPP_ERROR(this->get_logger(), "BNO055 not found. Chip ID: 0x%02X (expected 0xA0)", chip_id);
            return false;
        }

        // Set to config mode
        if (!writeRegister(BNO055_OPR_MODE_ADDR, BNO055_OPERATION_MODE_CONFIG)) {
            return false;
        }
        usleep(25000);  // Wait for mode switch

        // Reset
        if (!writeRegister(BNO055_SYS_TRIGGER_ADDR, 0x20)) {
            return false;
        }
        usleep(650000);  // Wait for reset

        // Wait for chip ID to be readable again
        for (int i = 0; i < 10; i++) {
            if (readRegisters(BNO055_CHIP_ID_ADDR, &chip_id, 1) && chip_id == 0xA0) {
                break;
            }
            usleep(100000);
        }

        // Set power mode to normal
        if (!writeRegister(BNO055_PWR_MODE_ADDR, 0x00)) {
            return false;
        }
        usleep(10000);

        // Set units: m/s^2 for acceleration, rad/s for gyro, quaternion
        if (!writeRegister(BNO055_UNIT_SEL_ADDR, 0x02)) {  // SI units, radians
            return false;
        }

        // Set to NDOF mode (full sensor fusion)
        if (!writeRegister(BNO055_OPR_MODE_ADDR, BNO055_OPERATION_MODE_NDOF)) {
            return false;
        }
        usleep(20000);

        return true;
    }

    /**
     * @brief Read IMU data and publish
     */
    void readAndPublishIMU()
    {
        if (!setI2CAddress(imu_fd_, BNO055_ADDR)) {
            return;
        }

        auto imu_msg = sensor_msgs::msg::Imu();
        imu_msg.header.stamp = this->now();
        imu_msg.header.frame_id = imu_frame_id_;

        // Read quaternion (8 bytes: w, x, y, z as int16)
        uint8_t quat_buffer[8];
        if (readRegisters(BNO055_QUATERNION_DATA_W_LSB_ADDR, quat_buffer, 8)) {
            // BNO055 quaternion is in 2^14 LSB units
            constexpr double QUAT_SCALE = 1.0 / (1 << 14);
            int16_t quat_w = (quat_buffer[1] << 8) | quat_buffer[0];
            int16_t quat_x = (quat_buffer[3] << 8) | quat_buffer[2];
            int16_t quat_y = (quat_buffer[5] << 8) | quat_buffer[4];
            int16_t quat_z = (quat_buffer[7] << 8) | quat_buffer[6];

            imu_msg.orientation.w = quat_w * QUAT_SCALE;
            imu_msg.orientation.x = quat_x * QUAT_SCALE;
            imu_msg.orientation.y = quat_y * QUAT_SCALE;
            imu_msg.orientation.z = quat_z * QUAT_SCALE;

            // Orientation covariance (estimated)
            imu_msg.orientation_covariance[0] = 0.01;
            imu_msg.orientation_covariance[4] = 0.01;
            imu_msg.orientation_covariance[8] = 0.01;
        } else {
            // Set covariance to -1 if data unavailable
            imu_msg.orientation_covariance[0] = -1;
        }

        // Read gyroscope (6 bytes: x, y, z as int16)
        uint8_t gyro_buffer[6];
        if (readRegisters(BNO055_GYRO_DATA_X_LSB_ADDR, gyro_buffer, 6)) {
            // BNO055 gyro is in 900 LSB/rad/s (when set to radians mode)
            constexpr double GYRO_SCALE = 1.0 / 900.0;
            int16_t gyro_x = (gyro_buffer[1] << 8) | gyro_buffer[0];
            int16_t gyro_y = (gyro_buffer[3] << 8) | gyro_buffer[2];
            int16_t gyro_z = (gyro_buffer[5] << 8) | gyro_buffer[4];

            imu_msg.angular_velocity.x = gyro_x * GYRO_SCALE;
            imu_msg.angular_velocity.y = gyro_y * GYRO_SCALE;
            imu_msg.angular_velocity.z = gyro_z * GYRO_SCALE;

            // Angular velocity covariance
            imu_msg.angular_velocity_covariance[0] = 0.02;
            imu_msg.angular_velocity_covariance[4] = 0.02;
            imu_msg.angular_velocity_covariance[8] = 0.02;
        } else {
            imu_msg.angular_velocity_covariance[0] = -1;
        }

        // Read accelerometer (6 bytes: x, y, z as int16)
        uint8_t accel_buffer[6];
        if (readRegisters(BNO055_ACCEL_DATA_X_LSB_ADDR, accel_buffer, 6)) {
            // BNO055 accel is in 100 LSB/m/s^2
            constexpr double ACCEL_SCALE = 1.0 / 100.0;
            int16_t accel_x = (accel_buffer[1] << 8) | accel_buffer[0];
            int16_t accel_y = (accel_buffer[3] << 8) | accel_buffer[2];
            int16_t accel_z = (accel_buffer[5] << 8) | accel_buffer[4];

            imu_msg.linear_acceleration.x = accel_x * ACCEL_SCALE;
            imu_msg.linear_acceleration.y = accel_y * ACCEL_SCALE;
            imu_msg.linear_acceleration.z = accel_z * ACCEL_SCALE;

            // Linear acceleration covariance
            imu_msg.linear_acceleration_covariance[0] = 0.05;
            imu_msg.linear_acceleration_covariance[4] = 0.05;
            imu_msg.linear_acceleration_covariance[8] = 0.05;
        } else {
            imu_msg.linear_acceleration_covariance[0] = -1;
        }

        imu_pub_->publish(imu_msg);
    }

    /**
     * @brief Set motor speeds via I2C (uses motor_fd_)
     * @param lf Left front motor speed (-100 to 100)
     * @param rf Right front motor speed (-100 to 100)
     * @param lr Left rear motor speed (-100 to 100)
     * @param rr Right rear motor speed (-100 to 100)
     */
    bool setMotorSpeeds(int lf, int rf, int lr, int rr)
    {
        if (!setI2CAddress(motor_fd_, MOTOR_DRIVER_ADDR)) {
            return false;
        }

        // Clamp values to valid range
        auto clamp = [](int val) -> int {
            return std::max(-100, std::min(100, val));
        };

        lf = clamp(lf);
        rf = clamp(rf);
        lr = clamp(lr);
        rr = clamp(rr);

        // Yahboom protocol: send direction and speed
        // For each motor: [register, direction, speed]
        // direction: 0 = forward, 1 = backward
        // speed: 0-100

        auto sendMotorCmd = [this](uint8_t reg, int speed) -> bool {
            uint8_t direction = (speed >= 0) ? 0 : 1;
            uint8_t abs_speed = static_cast<uint8_t>(std::abs(speed));
            uint8_t buffer[3] = {reg, direction, abs_speed};
            if (write(motor_fd_, buffer, 3) != 3) {
                RCLCPP_WARN(this->get_logger(), "Failed to send motor command for register 0x%02X", reg);
                return false;
            }
            return true;
        };

        bool success = true;
        success &= sendMotorCmd(REG_MOTOR_LEFT_FRONT, lf);
        success &= sendMotorCmd(REG_MOTOR_RIGHT_FRONT, rf);
        success &= sendMotorCmd(REG_MOTOR_LEFT_REAR, lr);
        success &= sendMotorCmd(REG_MOTOR_RIGHT_REAR, rr);

        return success;
    }

    /**
     * @brief Callback for velocity commands
     */
    void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        last_cmd_time_ = this->now();

        double linear_x = msg->linear.x;
        double angular_z = msg->angular.z;

        // Clamp to max speeds
        linear_x = std::max(-max_linear_speed_, std::min(max_linear_speed_, linear_x));
        angular_z = std::max(-max_angular_speed_, std::min(max_angular_speed_, angular_z));

        // Differential drive kinematics
        // v_left = linear_x - angular_z * wheel_base / 2
        // v_right = linear_x + angular_z * wheel_base / 2
        double v_left = linear_x - angular_z * wheel_base_ / 2.0;
        double v_right = linear_x + angular_z * wheel_base_ / 2.0;

        // Normalize to motor PWM range (-100 to 100)
        double max_v = max_linear_speed_ + max_angular_speed_ * wheel_base_ / 2.0;
        int left_pwm = static_cast<int>((v_left / max_v) * MAX_WHEEL_SPEED);
        int right_pwm = static_cast<int>((v_right / max_v) * MAX_WHEEL_SPEED);

        // For 4-wheel drive, front and rear wheels on same side have same speed
        setMotorSpeeds(left_pwm, right_pwm, left_pwm, right_pwm);

        RCLCPP_DEBUG(this->get_logger(), "cmd_vel: linear=%.2f, angular=%.2f -> L=%d, R=%d",
                     linear_x, angular_z, left_pwm, right_pwm);
    }

    /**
     * @brief Watchdog callback to stop motors if no command received
     */
    void watchdogCallback()
    {
        auto now = this->now();
        auto elapsed = (now - last_cmd_time_).seconds();

        // Stop motors if no command received for 0.5 seconds
        if (elapsed > 0.5) {
            setMotorSpeeds(0, 0, 0, 0);
        }
    }
};

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<DriverNode>();

    rclcpp::spin(node);

    rclcpp::shutdown();
    return 0;
}
