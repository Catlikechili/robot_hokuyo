#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include "urg_sensor.h"
#include "urg_utils.h"
#include <stdlib.h>
#include <stdio.h>
#include <math.h>
#include <limits>
#include <vector>
#include <string>
#include <thread>
#include <atomic>
#include <chrono>

class LidarPublisher : public rclcpp::Node
{
public:
    LidarPublisher() : Node("lidar_hokuyo_node"), 
                        urg_initialized_(false), 
                        error_count_(0),
                        running_(true)
    {
        // 1. Khai báo parameters
        this->declare_parameter<std::string>("port", "/dev/ttyACM0");
        this->declare_parameter<int>("baud", 115200);
        this->declare_parameter<std::string>("frame_id", "lidar_link");
        this->declare_parameter<double>("range_min", 0.02);
        this->declare_parameter<double>("range_max", 30.0);
        this->declare_parameter<double>("scan_time", 0.1);
        this->declare_parameter<int>("error_threshold", 5);       // số lần lỗi trước khi reconnect
        this->declare_parameter<int>("reconnect_interval_ms", 2000); // thời gian chờ giữa các lần thử

        // 2. Lấy giá trị
        port_ = this->get_parameter("port").as_string();
        baud_ = this->get_parameter("baud").as_int();
        frame_id_ = this->get_parameter("frame_id").as_string();
        range_min_ = this->get_parameter("range_min").as_double();
        range_max_ = this->get_parameter("range_max").as_double();
        scan_time_ = this->get_parameter("scan_time").as_double();
        error_threshold_ = this->get_parameter("error_threshold").as_int();
        reconnect_interval_ms_ = this->get_parameter("reconnect_interval_ms").as_int();

        // 3. Publisher: giữ RELIABLE để tương thích cả subscriber reliable (person_tracker, ekf_odom,
        //    leg_follower, RViz) lẫn best-effort (slam_toolbox, nav2). Depth 5 để không dồn scan cũ.
        scan_pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>("/scan", rclcpp::QoS(rclcpp::KeepLast(5)));

        // 4. Thử kết nối lần đầu
        if (!initialize_lidar()) {
            RCLCPP_ERROR(this->get_logger(), "Initial connection failed. Will retry in background thread.");
        }

        // 5. Luồng đọc chuyên biệt đồng bộ trực tiếp với chu kỳ phần cứng LiDAR
        // Tránh hiện tượng lệch pha giữa ROS timer (100ms) và tốc độ quay thực tế gây tràn buffer Serial
        scan_thread_ = std::thread(&LidarPublisher::scan_loop, this);
    }

    ~LidarPublisher()
    {
        running_ = false;
        if (scan_thread_.joinable()) {
            scan_thread_.join();
        }
        if (urg_initialized_) {
            urg_close(&urg_);
            RCLCPP_INFO(this->get_logger(), "LiDAR closed on shutdown");
        }
    }

private:
    // Hàm khởi tạo (mở cổng, cấu hình, start measurement)
    bool initialize_lidar()
    {
        // Đóng kết nối cũ nếu có
        if (urg_initialized_) {
            urg_close(&urg_);
            urg_initialized_ = false;
        }

        RCLCPP_INFO(this->get_logger(), "Opening LiDAR on %s at %d baud", port_.c_str(), baud_);
        if (urg_open(&urg_, URG_SERIAL, port_.c_str(), baud_) < 0) {
            RCLCPP_ERROR(this->get_logger(), "Cannot open LiDAR at %s", port_.c_str());
            return false;
        }

        // Đặt timeout ngắn hơn (500ms thay vì 1000ms mặc định) để phát hiện lỗi nhanh
        urg_set_timeout_msec(&urg_, 500);

        int max_size = urg_max_data_size(&urg_);
        if (max_size <= 0) {
            RCLCPP_ERROR(this->get_logger(), "Invalid max_data_size");
            urg_close(&urg_);
            return false;
        }
        data_.resize(max_size);

        if (urg_start_measurement(&urg_, URG_DISTANCE, URG_SCAN_INFINITY, 0, 1) < 0) {
            RCLCPP_ERROR(this->get_logger(), "Failed to start measurement: %s", urg_error(&urg_));
            urg_close(&urg_);
            return false;
        }

        // Lấy min/max distance và chuẩn bị sẵn các trường cố định của message
        urg_distance_min_max(&urg_, &min_distance_, &max_distance_);

        scan_msg_.header.frame_id = frame_id_;
        scan_msg_.scan_time = scan_time_;
        scan_msg_.time_increment = 0.0;
        scan_msg_.range_min = range_min_;
        scan_msg_.range_max = range_max_;
        scan_msg_.ranges.resize(max_size);

        urg_initialized_ = true;
        error_count_ = 0;                // reset lỗi
        RCLCPP_INFO(this->get_logger(), "LiDAR initialized successfully (max points: %d)", max_size);
        return true;
    }

    // Vòng lặp đọc liên tục trên luồng riêng để xả buffer Serial tức thì
    void scan_loop()
    {
        while (rclcpp::ok() && running_) {
            if (!urg_initialized_) {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Attempting to reconnect LiDAR...");
                if (!initialize_lidar()) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(reconnect_interval_ms_));
                }
                continue;
            }

            long timestamp = 0;
            int n = urg_get_distance(&urg_, data_.data(), &timestamp);
            if (n <= 0) {
                error_count_++;
                RCLCPP_WARN(this->get_logger(), "urg_get_distance failed (%d/%d): %s",
                            error_count_, error_threshold_, urg_error(&urg_));

                if (error_count_ >= error_threshold_) {
                    RCLCPP_ERROR(this->get_logger(), "Too many errors (%d), reopening LiDAR port...", error_count_);
                    urg_close(&urg_);
                    urg_initialized_ = false;
                    std::this_thread::sleep_for(std::chrono::milliseconds(reconnect_interval_ms_));
                } else {
                    // Lưu ý quan trọng: Khi có lỗi checksum/timeout, hàm nội bộ của urg_sensor.c
                    // tự động gửi lệnh "QT\n" làm dừng quá trình đo URG_SCAN_INFINITY.
                    // Cần gọi lại urg_start_measurement ngay để LiDAR tiếp tục gửi dữ liệu!
                    urg_start_measurement(&urg_, URG_DISTANCE, URG_SCAN_INFINITY, 0, 1);
                }
                continue;
            }

            // Reset lỗi khi đọc thành công
            error_count_ = 0;

            if (n < 2) {
                continue;
            }

            scan_msg_.header.stamp = this->now();
            scan_msg_.angle_min = urg_index2rad(&urg_, 0);
            scan_msg_.angle_max = urg_index2rad(&urg_, n - 1);
            scan_msg_.angle_increment = (scan_msg_.angle_max - scan_msg_.angle_min) / (n - 1);

            if (static_cast<int>(scan_msg_.ranges.size()) != n) {
                scan_msg_.ranges.resize(n);
            }

            const float inv_1000 = 0.001f;
            const float inf = std::numeric_limits<float>::infinity();
            for (int i = 0; i < n; ++i) {
                long l = data_[i];
                if ((l <= min_distance_) || (l >= max_distance_)) {
                    scan_msg_.ranges[i] = inf;
                } else {
                    scan_msg_.ranges[i] = static_cast<float>(l) * inv_1000;
                }
            }

            scan_pub_->publish(scan_msg_);
        }
    }

    // Các biến thành viên
    urg_t urg_;
    std::atomic<bool> urg_initialized_;
    int error_count_;                  // số lần đọc lỗi liên tiếp
    int error_threshold_;
    int reconnect_interval_ms_;
    std::atomic<bool> running_;
    std::thread scan_thread_;

    std::vector<long> data_;
    long min_distance_, max_distance_;
    sensor_msgs::msg::LaserScan scan_msg_;

    std::string port_;
    int baud_;
    std::string frame_id_;
    double range_min_, range_max_, scan_time_;

    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<LidarPublisher>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}