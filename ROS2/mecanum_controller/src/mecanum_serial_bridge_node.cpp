#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <std_msgs/msg/u_int32_multi_array.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <iostream>
#include <string>
#include <thread>
#include <chrono>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

class MecanumSerialBridge : public rclcpp::Node
{
public:
    MecanumSerialBridge() : Node("mecanum_serial_bridge"), running_(true)
    {
        // Mở cổng Serial kết nối STM32
        serial_port_ = open("/dev/ttyAMA0", O_RDWR | O_NOCTTY | O_NDELAY);
        if (serial_port_ < 0) {
            RCLCPP_ERROR(this->get_logger(), "Không thể mở cổng Serial /dev/ttyAMA0!");
        } else {
            configure_serial();
            RCLCPP_INFO(this->get_logger(), "Đã mở thành công cổng Serial kết nối STM32.");
        }

        // Đăng ký nhận lệnh từ ROS 2 (/cmd_vel)
        cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "/cmd_vel", 10,
            std::bind(&MecanumSerialBridge::cmdVelCallback, this, std::placeholders::_1));

        // Khai báo các Publisher để đẩy thông số phản hồi lên ROS 2
        rpm_pub_ = this->create_publisher<std_msgs::msg::Float32MultiArray>("/robot/actual_rpm", 10);
        sonar_pub_ = this->create_publisher<std_msgs::msg::UInt32MultiArray>("/robot/ultrasonic_dist", 10);
        imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>("/imu/data", 20);

        // Khởi động một luồng riêng (thread) liên tục đọc dữ liệu từ STM32 gửi lên
        read_thread_ = std::thread(&MecanumSerialBridge::readSerialLoop, this);
    }

    ~MecanumSerialBridge()
    {
        running_ = false;
        if (read_thread_.joinable()) {
            read_thread_.join();
        }
        if (serial_port_ >= 0) {
            close(serial_port_);
        }
    }

private:
    int serial_port_;
    bool running_;
    std::thread read_thread_;

    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr rpm_pub_;
    rclcpp::Publisher<std_msgs::msg::UInt32MultiArray>::SharedPtr sonar_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;

    void configure_serial()
    {
        struct termios tty;
        if (tcgetattr(serial_port_, &tty) != 0) {
            RCLCPP_ERROR(this->get_logger(), "Lỗi khi đọc cấu hình termios");
            return;
        }

        cfsetospeed(&tty, B115200);
        cfsetispeed(&tty, B115200);

        tty.c_cflag &= ~PARENB;
        tty.c_cflag &= ~CSTOPB;
        tty.c_cflag &= ~CSIZE;
        tty.c_cflag |= CS8;
        tty.c_cflag &= ~CRTSCTS;
        tty.c_cflag |= CREAD | CLOCAL;

        tty.c_lflag &= ~ICANON;
        tty.c_lflag &= ~ECHO;
        tty.c_lflag &= ~ECHOE;
        tty.c_lflag &= ~ISIG;
        tty.c_iflag &= ~(IXON | IXOFF | IXANY);
        tty.c_iflag &= ~(IGNBRK|BRKINT|PARMRK|ISTRIP|INLCR|IGNCR|ICRNL);
        tty.c_oflag &= ~OPOST;
        tty.c_oflag &= ~ONLCR;

        if (tcsetattr(serial_port_, TCSANOW, &tty) != 0) {
            RCLCPP_ERROR(this->get_logger(), "Lỗi khi thiết lập thông số Serial");
        }
    }

    // Gửi lệnh xuống STM32 khi có tin nhắn /cmd_vel
    void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        double vx = msg->linear.x;
        double vy = msg->linear.y;
        double w  = msg->angular.z;

        double r = 0.0325;
        double lx_ly = 0.15;

        double omega1 = (vx - vy - w * lx_ly) / r;
        double omega2 = (vx + vy + w * lx_ly) / r;
        double omega3 = (vx + vy - w * lx_ly) / r;
        double omega4 = (vx - vy + w * lx_ly) / r;

        float target_rpm1 = static_cast<float>(omega1 * 9.5493f);
        float target_rpm2 = static_cast<float>(omega2 * 9.5493f);
        float target_rpm3 = static_cast<float>(omega3 * 9.5493f);
        float target_rpm4 = static_cast<float>(omega4 * 9.5493f);

        char buffer[64];
        int len = snprintf(buffer, sizeof(buffer), "%.1f,%.1f,%.1f,%.1f\n",
                           target_rpm1, target_rpm2, target_rpm3, target_rpm4);

        if (serial_port_ >= 0 && len > 0) {
            write(serial_port_, buffer, len);
        }
    }

    // Luồng nền chạy liên tục để đọc phản hồi từ STM32
    void readSerialLoop()
    {
        std::string line = "";
        char read_buf;
        while (running_ && rclcpp::ok()) {
            int n = read(serial_port_, &read_buf, 1);
            if (n > 0) {
                if (read_buf == '\n') {
                    parseTelemetry(line);
                    line = "";
                } else {
                    line += read_buf;
                    if (line.length() > 200) line = ""; // Tránh tràn bộ đệm chuỗi
                }
            } else {
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            }
        }
    }

    // Bóc tách chuỗi phản hồi và Publish lên ROS 2 Topic
    void parseTelemetry(const std::string &data)
    {
        float r1, r2, r3, r4;
        unsigned int d1, d2, d3, d4;
        float ax, ay, az, gx, gy, gz;

        // Định dạng kỳ vọng từ STM32: "v1,v2,v3,v4|d1,d2,d3,d4|ax,ay,az,gx,gy,gz"
        if (sscanf(data.c_str(), "%f,%f,%f,%f|%u,%u,%u,%u|%f,%f,%f,%f,%f,%f",
                   &r1, &r2, &r3, &r4, &d1, &d2, &d3, &d4, &ax, &ay, &az, &gx, &gy, &gz) == 14) {
            // Publish tốc độ thực tế
            auto rpm_msg = std_msgs::msg::Float32MultiArray();
            rpm_msg.data = {r1, r2, r3, r4};
            rpm_pub_->publish(rpm_msg);

            // Publish khoảng cách siêu âm
            auto sonar_msg = std_msgs::msg::UInt32MultiArray();
            sonar_msg.data = {d1, d2, d3, d4};
            sonar_pub_->publish(sonar_msg);

            // Publish dữ liệu IMU (m/s^2 và rad/s)
            auto imu_msg = sensor_msgs::msg::Imu();
            imu_msg.header.stamp = this->now();
            imu_msg.header.frame_id = "imu_link";
            imu_msg.linear_acceleration.x = ax;
            imu_msg.linear_acceleration.y = ay;
            imu_msg.linear_acceleration.z = az;
            imu_msg.angular_velocity.x = gx;
            imu_msg.angular_velocity.y = gy;
            imu_msg.angular_velocity.z = gz;
            imu_msg.orientation_covariance[0] = -1.0; // Chưa ước lượng orientation trực tiếp trên node này
            imu_pub_->publish(imu_msg);
        }
    }
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<MecanumSerialBridge>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
