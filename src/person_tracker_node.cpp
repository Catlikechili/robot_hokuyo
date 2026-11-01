#include <memory>
#include <vector>
#include <cmath>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <std_msgs/msg/string.hpp>
#include <algorithm>
#include <string>

#include "person_detector/types.hpp"
#include "person_detector/clustering.hpp"
#include "person_detector/person_filter.hpp"
#include "person_detector/visualization.hpp"

#include <fstream>
#include <chrono>
#include <iomanip>

class PersonDetector : public rclcpp::Node
{
public:
    PersonDetector() : Node("person_detector")
    {
        loadParameters();

        scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
            "/scan",
            10,
            std::bind(&PersonDetector::scanCallback, this, std::placeholders::_1));

        camera_sub_ = create_subscription<geometry_msgs::msg::Point>(
            "/person_detection",
            10,
            std::bind(&PersonDetector::cameraCallback, this, std::placeholders::_1));

        marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
            "/leg_markers",
            10);

        cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(
            "/cmd_vel",
            10);

        state_pub_ = this->create_publisher<std_msgs::msg::String>("/person_tracker/state", 10);

        // Khởi tạo mốc thời gian bằng clock của node (tránh lỗi trừ 2 rclcpp::Time khác loại clock)
        last_scan_time_ = now();
        last_camera_time_ = now();
        last_detect_time_ = now();

        // Watchdog 10 Hz: dừng robot ngay khi mất LiDAR/camera, tự chạy lại khi tín hiệu về
        watchdog_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(100),
            std::bind(&PersonDetector::watchdogCallback, this));

        log_file_.open("person_tracking_log.csv");

        if (log_file_.is_open())
        {
            log_file_ << "time,num_persons,distance,angle\n";
        }

        RCLCPP_INFO(this->get_logger(), "Leg Detector + Person follower started!");
    }

    ~PersonDetector()
    {
        if (log_file_.is_open())
        {
            log_file_.close();
        }
    }

private:
    LegDetectorConfig config;
    std::ofstream log_file_;
    double last_log_time_ = 0.0;

    void loadParameters()
    {
        // CLUSTERING
        this->declare_parameter("cluster_eps", 0.06);

        // CONTROLLER
        this->declare_parameter("target_distance", 1.0);
        this->declare_parameter("kp_linear", 1.8);
        this->declare_parameter("kp_angular", 2.50);
        this->declare_parameter("max_linear_veclocity", 0.18);
        this->declare_parameter("max_angular_veclocity", 0.5);
        this->declare_parameter("stop_radius", 0.2);
        this->declare_parameter("danger_radius", 0.2);
        this->declare_parameter("angle_stop", 0.35);

        // Load value
        config.cluster_eps = this->get_parameter("cluster_eps").as_double();
        config.target_distance = this->get_parameter("target_distance").as_double();
        config.kp_linear = this->get_parameter("kp_linear").as_double();
        config.kp_angular = this->get_parameter("kp_angular").as_double();
        config.max_linear_veclocity = this->get_parameter("max_linear_veclocity").as_double();
        config.max_angular_veclocity = this->get_parameter("max_angular_veclocity").as_double();
        config.stop_radius = this->get_parameter("stop_radius").as_double();
        config.danger_radius = this->get_parameter("danger_radius").as_double();
        config.angle_stop = this->get_parameter("angle_stop").as_double();

        // SAFETY (dừng & chờ khi mất tín hiệu)
        scan_timeout_ = this->declare_parameter("scan_timeout", 0.5);          // s, LiDAR 10 Hz
        camera_timeout_ = this->declare_parameter("camera_timeout", 1.0);      // s, camera AI 5 Hz
        detect_hold_ = this->declare_parameter("detect_hold", 0.6);            // s, giữ phát hiện khi camera chập chờn
        max_target_lost_frames_ = this->declare_parameter("max_target_lost_frames", 3); // scan
    }

    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
    rclcpp::Subscription<geometry_msgs::msg::Point>::SharedPtr camera_sub_;

    rclcpp::Time last_camera_time_;
    bool camera_connected_ = false;
    bool first_camera_msg_ = false;

    std::vector<TrackedPerson> tracks_;

    Point2D camera_pos;

    int next_track_id_ = 1;

    bool camera_detected_ = false;
    float camera_distance_ = 0.0f;
    float camera_angle_ = 0.0f;

    static constexpr int LOST_THRESHOLD = 10;   // ~1s
    static constexpr int SEARCH_THRESHOLD = 30; // ~3s

    float ROI_RADIUS = 0.0;

    // ===================== AN TOÀN: DỪNG & CHỜ TÍN HIỆU =====================
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
    rclcpp::TimerBase::SharedPtr watchdog_timer_;
    rclcpp::Time last_scan_time_;
    rclcpp::Time last_detect_time_;
    bool first_scan_msg_ = false;
    bool has_detection_ = false;
    bool tracking_active_ = false;
    std::string state_;
    double scan_timeout_ = 0.5;
    double camera_timeout_ = 1.0;
    double detect_hold_ = 0.6;
    int max_target_lost_frames_ = 3;

    void publishStop()
    {
        tracking_active_ = false;
        geometry_msgs::msg::Twist stop_cmd; // mặc định linear/angular = 0
        cmd_pub_->publish(stop_cmd);
    }

    void setState(const std::string &s)
    {
        if (s != state_)
        {
            if (s == "TRACKING" || s == "SEARCHING")
                RCLCPP_INFO(get_logger(), "State: %s -> %s", state_.c_str(), s.c_str());
            else
                RCLCPP_WARN(get_logger(), "State: %s -> %s (robot STOPPED, waiting for signal...)",
                            state_.c_str(), s.c_str());
            state_ = s;
        }
        std_msgs::msg::String msg;
        msg.data = state_;
        state_pub_->publish(msg);
    }

    // Chạy 10 Hz độc lập với /scan: nếu LiDAR chết thì scanCallback không còn được gọi,
    // nên phải có timer riêng mới phát được lệnh dừng.
    void watchdogCallback()
    {
        auto t = now();
        bool scan_ok = first_scan_msg_ && (t - last_scan_time_).seconds() < scan_timeout_;
        bool cam_ok = first_camera_msg_ && (t - last_camera_time_).seconds() < camera_timeout_;
        camera_connected_ = cam_ok;

        if (!scan_ok || !cam_ok)
        {
            publishStop(); // phát lặp 10 Hz cho tới khi có lại tín hiệu
            setState(!scan_ok && !cam_ok ? "WAIT_LIDAR_CAMERA" : (!scan_ok ? "WAIT_LIDAR" : "WAIT_CAMERA"));
            return;
        }
        setState(tracking_active_ ? "TRACKING" : "SEARCHING");
    }

    // vung ban kinh xung quanh camera
    std::vector<Point2D> extractCameraROI(const std::vector<Point2D> &points)
    {
        std::vector<Point2D> roi;

        if (!camera_detected_)
            return roi;

        camera_pos.x = camera_distance_ * std::cos(camera_angle_);
        camera_pos.y = camera_distance_ * std::sin(camera_angle_);

        ROI_RADIUS = std::max(0.8f, camera_distance_ * 0.4f);

        for (const auto &p : points)
        {
            if (distance(p, camera_pos) < ROI_RADIUS)
            {
                roi.push_back(p);
            }
        }

        return roi;
    }

    //
    void updateTracks(const std::vector<Person> &persons)
    {
        for (auto &t : tracks_)
        {
            t.matched = false;
        }

        for (const auto &person : persons)
        {
            float best_dist = 999.0f;
            int best_track = -1;

            for (size_t i = 0; i < tracks_.size(); i++)
            {
                auto &t = tracks_[i];

                if (t.matched)
                    continue;

                Point2D predicted;

                predicted.x = t.center.x + t.velocity.x;

                predicted.y = t.center.y + t.velocity.y;

                float d = distance(predicted, person.center);

                if (d < best_dist)
                {
                    best_dist = d;
                    best_track = i;
                }
            }

            if (best_track >= 0 && best_dist < 0.6f)
            {
                auto &t = tracks_[best_track];

                t.velocity.x = person.center.x - t.center.x;
                t.velocity.y = person.center.y - t.center.y;
                t.center = person.center;
                t.person = person;
                t.age++;
                t.lost_frames = 0;
                t.matched = true;
            }
            else
            {
                TrackedPerson t;

                t.track_id = next_track_id_++;
                t.center = person.center;
                t.person = person;
                t.age = 1;
                t.matched = true;

                tracks_.push_back(t);
            }
        }

        for (auto &t : tracks_)
        {
            if (!t.matched)
            {
                t.lost_frames++;
            }
        }

        tracks_.erase(std::remove_if(
                          tracks_.begin(),
                          tracks_.end(),
                          [](const TrackedPerson &t)
                          {
                              return t.lost_frames > 50;
                          }),
                      tracks_.end());
    }

    // Find target next to camera
    TrackedPerson *findCameraTarget()
    {
        if (tracks_.empty() || !camera_detected_)
            return nullptr;

        Point2D camera_pos;

        camera_pos.x = camera_distance_ * std::cos(camera_angle_);
        camera_pos.y = camera_distance_ * std::sin(camera_angle_);

        float best_dist = 999;
        TrackedPerson *best = nullptr;

        for (auto &t : tracks_)
        {
            // Bỏ qua track đã mất dấu nhiều scan: tránh lao tới vị trí cũ "đóng băng"
            if (t.lost_frames > max_target_lost_frames_)
                continue;

            float d = distance(t.center, camera_pos);

            if (d < best_dist)
            {
                best_dist = d;
                best = &t;
            }
        }
        return best;
    }

    // Follow controller
    void followTarget(const Point2D &target)
    {
        geometry_msgs::msg::Twist cmd;

        float dist = std::hypot(target.x, target.y);
        float angle = std::atan2(target.y, target.x);

        float linear = config.kp_linear * (dist - config.target_distance);
        float angular = config.kp_angular * angle;

        linear = std::clamp(linear, -config.max_linear_veclocity, config.max_linear_veclocity);
        angular = std::clamp(angular, -config.max_angular_veclocity, config.max_angular_veclocity);

        if (std::abs(dist - config.target_distance) < config.stop_radius)
        {
            linear = 0.0f;
        }

        if(std::abs(angle) < config.angle_stop)
        {
            angular = 0.0f;
        }

        if (dist < config.danger_radius)
        {
            linear = -0.2f;
        }

        cmd.linear.x = linear;
        cmd.angular.z = angular;

        cmd_pub_->publish(cmd);
    }

    // Camera callback
    void cameraCallback(const geometry_msgs::msg::Point::SharedPtr msg)
    {
        // Có gói tin = camera còn sống (kể cả khi không thấy người)
        last_camera_time_ = now();
        camera_connected_ = true;
        first_camera_msg_ = true;

        // Chỉ cập nhật vị trí khi thật sự thấy người; gói "không có người" (0,0,0)
        // không được ghi đè -> tránh ROI nhảy về gốc robot
        if (msg->z > 0.5)
        {
            camera_distance_ = msg->x;
            camera_angle_ = -msg->y;
            last_detect_time_ = last_camera_time_;
            has_detection_ = true;
        }
    }

    // Scan callback
    void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr scan)
    {
        auto t_now = now();
        last_scan_time_ = t_now;
        first_scan_msg_ = true;

        // Camera chưa từng gửi hoặc quá camera_timeout -> dừng (watchdog báo trạng thái WAIT_CAMERA)
        double dt = first_camera_msg_ ? (t_now - last_camera_time_).seconds() : 1e9;
        if (!first_camera_msg_ || dt > camera_timeout_)
        {
            camera_connected_ = false;
            publishStop();
            return;
        }

        // Coi là camera đang thấy người nếu lần phát hiện gần nhất còn trong detect_hold
        camera_detected_ = has_detection_ && (t_now - last_detect_time_).seconds() < detect_hold_;

        // Convert scan -> XY
        std::vector<Point2D> points;

        points.reserve(scan->ranges.size());

        for (size_t i = 0; i < scan->ranges.size(); i++)
        {
            float r = scan->ranges[i];

            // Remove invalid
            if (!std::isfinite(r))
                continue;

            // Distance filter 0.1 - 2.5m
            if (r < 0.10 || r > 2.5)
                continue;

            float angle = scan->angle_min + i * scan->angle_increment;

            Point2D p;

            p.x = r * std::cos(angle);
            p.y = r * std::sin(angle);

            points.push_back(p);
        }

        auto roi_points = extractCameraROI(points);

        auto roi_clusters = createClusters(roi_points,
                                           config.cluster_eps,
                                           scan->angle_increment);

        auto persons = detectPersons(roi_clusters);

        updateTracks(persons);

        auto target = findCameraTarget();

        if (target)
        {
            float dist = std::hypot(target->center.x, target->center.y);
            float angle = std::atan2(target->center.y, target->center.x) * 180.0 / M_PI;

            // Timestamp
            double now_time = this->now().seconds();

            if (now_time - last_log_time_ >= 1.0)
            {
                if (log_file_.is_open())
                {
                    log_file_ << now_time << ","
                              << persons.size() << ","
                              << dist << ","
                              << angle
                              << "\n";
                }
                last_log_time_ = now_time;
            }

            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                        "Tracked Person | Distance: %.3f m | Angle: %.2f deg",
                        dist, angle);

            tracking_active_ = true;
            followTarget(target->center);
        }
        else
        {
            geometry_msgs::msg::Twist cmd;

            cmd.linear.x = 0;
            cmd.angular.z = 0;
            tracking_active_ = false;

            cmd_pub_->publish(cmd);
        }

        // Publish markers
        Point2D target_marker;
        Point2D *target_ptr = nullptr;

        if (target)
        {
            target_marker = target->center;
            target_ptr = &target_marker;
        }

        auto markers = createMarkers(roi_clusters,
                                     target_ptr,
                                     camera_detected_ ? &camera_pos : nullptr,
                                     camera_detected_,
                                     ROI_RADIUS);

        marker_pub_->publish(markers);
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<PersonDetector>();
    rclcpp::spin(node);
    rclcpp::shutdown();

    return 0;
}