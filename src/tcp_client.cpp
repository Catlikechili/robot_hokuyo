#include <rclcpp/rclcpp.hpp>

#include <iostream>
#include <string>
#include <cstring>
#include <cmath>

#include <future>
#include <chrono>

#include <unistd.h>
#include <arpa/inet.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <cerrno>

#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/bool.hpp>

class TcpClientNode : public rclcpp::Node
{
public:
    TcpClientNode() : Node("tcp_client_node"), sock_(-1)
    {
        /* Subscriber */
        cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "/cmd_vel",
            10,
            std::bind(&TcpClientNode::cmdCallback, this, std::placeholders::_1));

        ip_sub_ = this->create_subscription<std_msgs::msg::String>(
            "/ip_connect",
            10,
            std::bind(&TcpClientNode::ipCallback, this, std::placeholders::_1));

        camera_sub_ = this->create_subscription<std_msgs::msg::Bool>(
            "/camera_status",
            10,
            std::bind(&TcpClientNode::cameraCallback, this, std::placeholders::_1));

        cmd_timeout_ = this->declare_parameter("cmd_timeout", 0.5);
        camera_status_timeout_ = this->declare_parameter("camera_status_timeout", 1.5);
        // [HRI] false: chi dung LiDAR, khong chan /cmd_vel khi khong co /camera_status
        // (mac dinh true = giu nguyen hanh vi cu cua person_follow)
        require_camera_ = this->declare_parameter("require_camera", true);
        last_cmd_time_ = this->now();
        last_camera_status_time_ = this->now();

        // Watchdog 10 Hz: không có /cmd_vel (tracker/GUI chết, treo) hoặc không có /camera_status
        // trong thời gian cho phép -> gửi "0,0" và đợi tín hiệu quay lại
        watchdog_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(100),
            std::bind(&TcpClientNode::watchdogCallback, this));

        /* TCP */
        RCLCPP_INFO(
            this->get_logger(),
            "Waiting IP from GUI topic /ip_connect");
    }

    ~TcpClientNode()
    {
        if (sock_ >= 0)
        {
            // Tắt node (Ctrl+C / GUI stop): báo ESP32 dừng trước khi đóng socket,
            // nếu không ESP32 sẽ giữ nguyên tốc độ cuối cùng
            const char stop_msg[] = "0,0\n";
            send(sock_, stop_msg, sizeof(stop_msg) - 1, MSG_NOSIGNAL);
            close(sock_);
            sock_ = -1;
        }
    }

private:
    /* TCP */
    int sock_;
    struct sockaddr_in server_addr_;
    std::string last_sent_msg_;
    rclcpp::Time last_send_time_{0, 0, RCL_ROS_TIME};
    rclcpp::Time last_reconnect_try_{0, 0, RCL_ROS_TIME};
    std::string last_ip_;
    int last_port_ = 1234;

    /* Watchdog */
    rclcpp::TimerBase::SharedPtr watchdog_timer_;
    rclcpp::Time last_cmd_time_{0, 0, RCL_ROS_TIME};
    rclcpp::Time last_camera_status_time_{0, 0, RCL_ROS_TIME};
    double cmd_timeout_ = 0.5;
    double camera_status_timeout_ = 1.5;
    bool cmd_timed_out_ = true;

    /* ROS */
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr ip_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr camera_sub_;

    double L = 0.25;
    double linear_velocity_ = 0.0;
    double angular_velocity_ = 0.0;

    bool is_camera = false;
    bool require_camera_ = true; // [HRI]

    bool connectTCP(const std::string &server_ip, int server_port)
    {
        if (sock_ >= 0)
        {
            close(sock_);
            sock_ = -1;
        }

        sock_ = socket(AF_INET, SOCK_STREAM, 0);

        if (sock_ < 0)
        {
            RCLCPP_ERROR(
                this->get_logger(),
                "Cannot create socket: %s",
                strerror(errno));

            return false;
        }

        // Trên Linux, SO_SNDTIMEO cũng là timeout của connect(): cho 2s để bắt tay qua Wi-Fi
        // (không để mặc định ~2 phút làm treo executor khi nhập sai IP / ESP32 tắt)
        setSendTimeoutMs(2000);

        memset(&server_addr_, 0, sizeof(server_addr_));

        server_addr_.sin_family = AF_INET;
        server_addr_.sin_port = htons(server_port);

        int ret = inet_pton(
            AF_INET,
            server_ip.c_str(),
            &server_addr_.sin_addr);

        if (ret <= 0)
        {
            RCLCPP_ERROR(
                this->get_logger(),
                "Invalid IP address");
            close(sock_);
            sock_ = -1;

            return false;
        }

        RCLCPP_INFO(
            this->get_logger(),
            "Try connect to %s:%d",
            server_ip.c_str(),
            server_port);

        ret = connect(
            sock_,
            (struct sockaddr *)&server_addr_,
            sizeof(server_addr_));

        if (ret < 0)
        {
            RCLCPP_ERROR(
                this->get_logger(),
                "Connection failed: %s",
                strerror(errno));

            close(sock_);
            sock_ = -1;

            return false;
        }

        last_sent_msg_.clear();

        // Sau khi đã kết nối: timeout gửi ngắn (200ms) để không treo executor,
        // tắt Nagle để lệnh ~10 byte được gửi ngay thay vì bị gom chờ ACK (giảm trễ điều khiển)
        setSendTimeoutMs(200);
        int nodelay = 1;
        setsockopt(sock_, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));

        RCLCPP_INFO(
            this->get_logger(),
            "Connected to ESP32");

        return true;
    }

    void setSendTimeoutMs(int ms)
    {
        struct timeval tv;
        tv.tv_sec = ms / 1000;
        tv.tv_usec = (ms % 1000) * 1000;
        setsockopt(sock_, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
    }

    // Thử kết nối lại IP cuối cùng, tối đa 1 lần / 2s
    void tryReconnect()
    {
        if (last_ip_.empty())
            return;

        auto now = this->now();
        if ((now - last_reconnect_try_).seconds() < 2.0)
            return;

        last_reconnect_try_ = now;
        RCLCPP_WARN(this->get_logger(), "Reconnecting to %s:%d ...", last_ip_.c_str(), last_port_);
        connectTCP(last_ip_, last_port_);
    }

    // Gửi lệnh; nếu socket hỏng (ESP32 reset / rớt Wi-Fi) thì đóng và tự kết nối lại
    bool sendTCP(const std::string &data)
    {
        if (sock_ < 0)
        {
            tryReconnect();
            return false;
        }

        ssize_t n = send(sock_, data.c_str(), data.length(), MSG_NOSIGNAL);
        if (n == static_cast<ssize_t>(data.length()))
            return true;

        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK))
        {
            // Bộ đệm gửi đầy tạm thời: bỏ gói này, lệnh kế tiếp sẽ thay thế
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "TCP send buffer full, dropping command");
            return false;
        }

        RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                              "TCP send failed (%s) -> closing socket", n < 0 ? strerror(errno) : "partial write");
        close(sock_);
        sock_ = -1;
        tryReconnect();
        return false;
    }

    void watchdogCallback()
    {
        auto now = this->now();
        const std::string stop_msg = "0,0\n";

        // 1) Không nhận /camera_status quá lâu (node camera chết đột ngột, không kịp gửi False)
        if (require_camera_ && is_camera && (now - last_camera_status_time_).seconds() > camera_status_timeout_)
        {
            is_camera = false;
            RCLCPP_WARN(this->get_logger(), "No /camera_status for %.1fs -> treat as camera lost, STOP", camera_status_timeout_);
            if (sendTCP(stop_msg))
            {
                last_sent_msg_ = stop_msg;
                last_send_time_ = now;
            }
        }

        // 2) Không nhận /cmd_vel quá cmd_timeout -> dừng
        if ((now - last_cmd_time_).seconds() <= cmd_timeout_)
            return;

        if (!cmd_timed_out_)
        {
            cmd_timed_out_ = true;
            RCLCPP_WARN(this->get_logger(), "No /cmd_vel for %.1fs -> STOP and wait for commands", cmd_timeout_);
        }

        // Gửi "0,0" ngay lần đầu, sau đó nhắc lại mỗi 0.5s (phòng gói trước bị mất / ESP32 vừa kết nối lại)
        if (last_sent_msg_ != stop_msg || (now - last_send_time_).seconds() > 0.5)
        {
            if (sendTCP(stop_msg))
            {
                last_sent_msg_ = stop_msg;
                last_send_time_ = now;
            }
        }
    }

    void ipCallback(const std_msgs::msg::String::SharedPtr msg)
    {
        std::string data = msg->data;
        std::string ip;
        int port = 1234;

        size_t pos = data.find(':');

        if (pos != std::string::npos)
        {
            ip = data.substr(0, pos);
            try
            {
                port = std::stoi(data.substr(pos + 1));
            }
            catch (const std::exception &)
            {
                RCLCPP_ERROR(this->get_logger(), "Invalid port in '%s'", data.c_str());
                return;
            }
        }
        else
        {
            ip = data;
        }

        RCLCPP_INFO(this->get_logger(), "Received IP: %s", ip.c_str());

        last_ip_ = ip;
        last_port_ = port;
        last_reconnect_try_ = this->now();
        connectTCP(ip, port);
    }

    void cameraCallback(const std_msgs::msg::Bool::SharedPtr msg)
    {
        bool prev_camera = is_camera;
        is_camera = msg->data;
        last_camera_status_time_ = this->now();

        if (!is_camera && require_camera_)
        {
            if (prev_camera)
            {
                std::string msg_tcp = "0,0\n";
                if (sendTCP(msg_tcp))
                    last_sent_msg_ = msg_tcp;
            }
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Camera Lost!!!");
            return;
        }
    }

    void cmdCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        // Camera mất -> bỏ qua lệnh và KHÔNG làm mới mốc thời gian,
        // để watchdog tiếp tục nhắc "0,0" mỗi 0.5s
        if (require_camera_ && !is_camera)
        {
            return;
        }

        last_cmd_time_ = this->now();
        if (cmd_timed_out_)
        {
            cmd_timed_out_ = false;
            RCLCPP_INFO(this->get_logger(), "/cmd_vel resumed");
        }
        linear_velocity_ = msg->linear.x;
        angular_velocity_ = msg->angular.z;

        // compute msg send to tcp
        double vR = linear_velocity_ + L / 2.0 * angular_velocity_;
        double vL = linear_velocity_ - L / 2.0 * angular_velocity_;

        int msg_vel_L = static_cast<int>(std::round(-(vL - 0.00053) / 0.001915));
        int msg_vel_R = static_cast<int>(std::round((vR - 0.00053) / 0.001915));

        std::string msg_tcp = std::to_string(msg_vel_L) + "," +
                              std::to_string(msg_vel_R) + "\n";

        auto now = this->now();
        // Tránh bắn trùng lặp cùng một lệnh "0,0" liên tục làm nghẽn buffer TCP của ESP32 và GUI Log
        if (msg_tcp == last_sent_msg_ && (now - last_send_time_).seconds() < 0.25)
        {
            return;
        }

        if (sendTCP(msg_tcp))
        {
            last_sent_msg_ = msg_tcp;
            last_send_time_ = now;
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 500, "Sent: %s", msg_tcp.c_str());
        }
    }
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<TcpClientNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}