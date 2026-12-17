#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <std_msgs/msg/u_int32_multi_array.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <cmath>
#include <iostream>
#include <string>
#include <thread>
#include <chrono>
#include <mutex>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

class MecanumSerialBridge : public rclcpp::Node
{
public:
    MecanumSerialBridge()
        : Node("mecanum_serial_bridge"),
          serial_port_(-1),
          running_(true),
          x_(0.0),
          y_(0.0),
          yaw_(0.0),
          has_last_odom_time_(false)
    {
        this->declare_parameter<std::string>("serial_port", "/dev/ttyAMA0");
        this->declare_parameter<std::string>("odom_frame", "odom");
        this->declare_parameter<std::string>("base_frame", "base_link");
        this->declare_parameter<std::string>("imu_frame", "imu_link");
        this->declare_parameter<double>("wheel_radius", 0.04);
        this->declare_parameter<double>("lx_plus_ly", 0.2675);
        this->declare_parameter<double>("odom_linear_scale", 1.115);
        this->declare_parameter<double>("odom_angular_scale", 1.113);
        this->declare_parameter<bool>("publish_odom_tf", true);

        serial_port_path_ = this->get_parameter("serial_port").as_string();
        odom_frame_ = this->get_parameter("odom_frame").as_string();
        base_frame_ = this->get_parameter("base_frame").as_string();
        imu_frame_ = this->get_parameter("imu_frame").as_string();
        wheel_radius_ = this->get_parameter("wheel_radius").as_double();
        lx_ly_ = this->get_parameter("lx_plus_ly").as_double();
        odom_linear_scale_ = this->get_parameter("odom_linear_scale").as_double();
        odom_angular_scale_ = this->get_parameter("odom_angular_scale").as_double();
        publish_odom_tf_ = this->get_parameter("publish_odom_tf").as_bool();

        serial_port_ = open(serial_port_path_.c_str(), O_RDWR | O_NOCTTY | O_NDELAY);
        if (serial_port_ < 0) {
            RCLCPP_ERROR(this->get_logger(), "Không thể mở cổng Serial %s!", serial_port_path_.c_str());
        } else {
            configure_serial();
            RCLCPP_INFO(this->get_logger(), "Đã mở thành công cổng Serial %s.", serial_port_path_.c_str());
        }

        cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "/cmd_vel", 10,
            std::bind(&MecanumSerialBridge::cmdVelCallback, this, std::placeholders::_1));

        rpm_pub_ = this->create_publisher<std_msgs::msg::Float32MultiArray>("/robot/actual_rpm", 10);
        sonar_pub_ = this->create_publisher<std_msgs::msg::UInt32MultiArray>("/robot/ultrasonic_dist", 10);
        imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>("/imu/data", 20);
        body_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/robot/body_vel", 20);
        odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/odom", 20);

        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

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
    std::string serial_port_path_;
    std::string odom_frame_;
    std::string base_frame_;
    std::string imu_frame_;
    double wheel_radius_;
    double lx_ly_;
    double odom_linear_scale_;
    double odom_angular_scale_;
    bool publish_odom_tf_;

    int serial_port_;
    bool running_;
    std::thread read_thread_;
    std::mutex serial_write_mutex_;

    double x_;
    double y_;
    double yaw_;
    bool has_last_odom_time_;
    rclcpp::Time last_odom_time_;

    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr rpm_pub_;
    rclcpp::Publisher<std_msgs::msg::UInt32MultiArray>::SharedPtr sonar_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr body_vel_pub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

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

    void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        double vx = msg->linear.x;
        double vy = msg->linear.y;
        double w  = msg->angular.z;

        double omega1 = (vx - vy - w * lx_ly_) / wheel_radius_;
        double omega2 = (vx + vy + w * lx_ly_) / wheel_radius_;
        double omega3 = (vx + vy - w * lx_ly_) / wheel_radius_;
        double omega4 = (vx - vy + w * lx_ly_) / wheel_radius_;

        constexpr double radps_to_rpm = 60.0 / (2.0 * M_PI);
        float target_rpm1 = static_cast<float>(omega1 * radps_to_rpm);
        float target_rpm2 = static_cast<float>(omega2 * radps_to_rpm);
        float target_rpm3 = static_cast<float>(omega3 * radps_to_rpm);
        float target_rpm4 = static_cast<float>(omega4 * radps_to_rpm);

        char buffer[64];
        int len = snprintf(buffer, sizeof(buffer), "%.1f,%.1f,%.1f,%.1f\n",
                           target_rpm1, target_rpm2, target_rpm3, target_rpm4);

        if (serial_port_ >= 0 && len > 0) {
            std::lock_guard<std::mutex> lock(serial_write_mutex_);
            ssize_t written = write(serial_port_, buffer, static_cast<size_t>(len));
            (void)written;
        }
    }

    void readSerialLoop()
    {
        std::string line = "";
        char read_buf;
        while (running_ && rclcpp::ok()) {
            if (serial_port_ < 0) {
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
                continue;
            }

            ssize_t n = read(serial_port_, &read_buf, 1);
            if (n > 0) {
                if (read_buf == '\n') {
                    if (!line.empty() && line.back() == '\r') {
                        line.pop_back();
                    }
                    parseTelemetry(line);
                    line = "";
                } else {
                    line += read_buf;
                    if (line.length() > 240) line = "";
                }
            } else {
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            }
        }
    }

    void publishOdometryAndTF(double vx, double vy, double wz, bool wheels_stationary, const rclcpp::Time &stamp)
    {
        if (!has_last_odom_time_) {
            last_odom_time_ = stamp;
            has_last_odom_time_ = true;
            return;
        }

        double dt = (stamp - last_odom_time_).seconds();
        last_odom_time_ = stamp;
        if (dt <= 0.0 || dt > 0.5) {
            return;
        }

        constexpr double vx_deadband = 0.010;  // m/s
        constexpr double vy_deadband = 0.010;  // m/s
        constexpr double wz_deadband = 0.030;  // rad/s

        if (wheels_stationary) {
            vx = 0.0;
            vy = 0.0;
            wz = 0.0;
        } else {
            if (std::fabs(vx) < vx_deadband) vx = 0.0;
            if (std::fabs(vy) < vy_deadband) vy = 0.0;
            if (std::fabs(wz) < wz_deadband) wz = 0.0;
        }

        double scaled_vx = vx * odom_linear_scale_;
        double scaled_vy = vy * odom_linear_scale_;

        double delta_x = (scaled_vx * std::cos(yaw_) - scaled_vy * std::sin(yaw_)) * dt;
        double delta_y = (scaled_vx * std::sin(yaw_) + scaled_vy * std::cos(yaw_)) * dt;
        double scaled_wz = wz * odom_angular_scale_;
        double delta_yaw = scaled_wz * dt;

        x_ += delta_x;
        y_ += delta_y;
        yaw_ = std::atan2(std::sin(yaw_ + delta_yaw), std::cos(yaw_ + delta_yaw));

        double qz = std::sin(0.5 * yaw_);
        double qw = std::cos(0.5 * yaw_);

        nav_msgs::msg::Odometry odom_msg;
        odom_msg.header.stamp = stamp;
        odom_msg.header.frame_id = odom_frame_;
        odom_msg.child_frame_id = base_frame_;

        odom_msg.pose.pose.position.x = x_;
        odom_msg.pose.pose.position.y = y_;
        odom_msg.pose.pose.position.z = 0.0;
        odom_msg.pose.pose.orientation.x = 0.0;
        odom_msg.pose.pose.orientation.y = 0.0;
        odom_msg.pose.pose.orientation.z = qz;
        odom_msg.pose.pose.orientation.w = qw;

        odom_msg.twist.twist.linear.x = scaled_vx;
        odom_msg.twist.twist.linear.y = scaled_vy;
        odom_msg.twist.twist.angular.z = scaled_wz;

        odom_pub_->publish(odom_msg);

        if (publish_odom_tf_ && tf_broadcaster_) {
            geometry_msgs::msg::TransformStamped tf_msg;
            tf_msg.header.stamp = stamp;
            tf_msg.header.frame_id = odom_frame_;
            tf_msg.child_frame_id = base_frame_;
            tf_msg.transform.translation.x = x_;
            tf_msg.transform.translation.y = y_;
            tf_msg.transform.translation.z = 0.0;
            tf_msg.transform.rotation.x = 0.0;
            tf_msg.transform.rotation.y = 0.0;
            tf_msg.transform.rotation.z = qz;
            tf_msg.transform.rotation.w = qw;
            tf_broadcaster_->sendTransform(tf_msg);
        }
    }

    void parseTelemetry(const std::string &data)
    {
        float r1, r2, r3, r4;
        unsigned int d1, d2, d3, d4;
        float ax, ay, az, gx, gy, gz;
        float vx = 0.0f, vy = 0.0f, wz = 0.0f;

        int parsed = sscanf(data.c_str(), "%f,%f,%f,%f|%u,%u,%u,%u|%f,%f,%f,%f,%f,%f|%f,%f,%f",
                            &r1, &r2, &r3, &r4, &d1, &d2, &d3, &d4,
                            &ax, &ay, &az, &gx, &gy, &gz, &vx, &vy, &wz);

        if (parsed >= 14) {
            rclcpp::Time now_stamp = this->now();

            auto rpm_msg = std_msgs::msg::Float32MultiArray();
            rpm_msg.data = {r1, r2, r3, r4};
            rpm_pub_->publish(rpm_msg);

            auto sonar_msg = std_msgs::msg::UInt32MultiArray();
            sonar_msg.data = {d1, d2, d3, d4};
            sonar_pub_->publish(sonar_msg);

            auto imu_msg = sensor_msgs::msg::Imu();
            imu_msg.header.stamp = now_stamp;
            imu_msg.header.frame_id = imu_frame_;
            imu_msg.linear_acceleration.x = ax;
            imu_msg.linear_acceleration.y = ay;
            imu_msg.linear_acceleration.z = az;
            imu_msg.angular_velocity.x = gx;
            imu_msg.angular_velocity.y = gy;
            imu_msg.angular_velocity.z = gz;
            imu_msg.orientation_covariance[0] = -1.0;
            imu_pub_->publish(imu_msg);

            double body_vx = static_cast<double>(vx);
            double body_vy = static_cast<double>(vy);
            double body_wz = static_cast<double>(wz);

            if (parsed < 17) {
                constexpr double rpm_to_radps = (2.0 * M_PI) / 60.0;
                double w1 = static_cast<double>(r1) * rpm_to_radps;
                double w2 = static_cast<double>(r2) * rpm_to_radps;
                double w3 = static_cast<double>(r3) * rpm_to_radps;
                double w4 = static_cast<double>(r4) * rpm_to_radps;
                body_vx = (wheel_radius_ / 4.0) * (w1 + w2 + w3 + w4);
                body_vy = (wheel_radius_ / 4.0) * (-w1 + w2 + w3 - w4);
                body_wz = (wheel_radius_ / (4.0 * lx_ly_)) * (-w1 + w2 - w3 + w4);
            }

            constexpr float rpm_deadband = 1.5f;
            bool wheels_stationary =
                (std::fabs(r1) < rpm_deadband) &&
                (std::fabs(r2) < rpm_deadband) &&
                (std::fabs(r3) < rpm_deadband) &&
                (std::fabs(r4) < rpm_deadband);

            if (wheels_stationary) {
                body_vx = 0.0;
                body_vy = 0.0;
                body_wz = 0.0;
            }

            auto vel_msg = geometry_msgs::msg::Twist();
            vel_msg.linear.x = body_vx;
            vel_msg.linear.y = body_vy;
            vel_msg.angular.z = body_wz;
            body_vel_pub_->publish(vel_msg);

            publishOdometryAndTF(body_vx, body_vy, body_wz, wheels_stationary, now_stamp);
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
