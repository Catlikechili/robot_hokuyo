// =============================================================================
// hri_node.cpp  --  Safe and efficient HRI with a single 2D LiDAR (ROS 2)
//
// Package robot_hokuyo. Reuses, unchanged, the existing library in include/leg_detector/:
//   types.cpp (Point2D, Cluster, Person, computeCenter, computeWidth),
//   clustering.cpp (createClusters), person_filter.cpp (detectPersons, legacy mode).
//
// Pipeline (matches the paper, Fig. 3):
//   /scan --> pre-processing (range gating, polar->XY)
//         --> createClusters()          [leg_detector/clustering.cpp, UNCHANGED]
//         --> leg validation            (bearing-independent width W = computeWidth(), Sec. IV-C)
//         --> leg pairing               (Eq. 6)
//         --> lock-on + gated tracking  (Eq. 7) + EMA (Eq. 8) + hold
//         --> 3-zone HRI controller     (Eqs. 1-2)  --> /cmd_vel --> tcp_client --> ESP32
//   /odom (T265 VIO), /t265/confidence --> CSV log (and optional ego-motion compensation)
//   /hri_event (std_msgs/String)        --> labels written into the CSV (e.g. "S1_+30")
//
// Pure logic (namespace hri) does not depend on ROS and can be unit-tested with
//   g++ -std=c++17 -DHRI_CORE_ONLY -I<include> test.cpp
// =============================================================================

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "leg_detector/types.hpp"   // Point2D, Cluster, Person

namespace hri
{
constexpr double kPi = 3.14159265358979323846;
inline double deg2rad(double d) { return d * kPi / 180.0; }
inline double rad2deg(double r) { return r * 180.0 / kPi; }
inline double clip(double v, double lo, double hi) { return std::max(lo, std::min(hi, v)); }
inline double wrapPi(double a)
{
    while (a > kPi) a -= 2.0 * kPi;
    while (a < -kPi) a += 2.0 * kPi;
    return a;
}

// ------------------------------------------------------------------ perception
struct Leg { double x, y, width; int n; };
struct Hyp { double x, y; int n_legs; double conf; };   // n_legs: 2 = pair, 1 = single leg, 0 = legacy filter

struct PerceptionParams
{
    int min_pts = 5;        // MIN_PTS
    double w_min = 0.03;    // [m] leg width bounds (W = max point-to-point distance)
    double w_max = 0.30;
    double step_max = 0.45; // [m] max distance between the two legs of one person
};

// Bearing-independent leg validation. createClusters() already trimmed outliers
// (1.8 x mean radius) but computed the centre BEFORE trimming and measured the width
// as the x-extent of the bounding box, which depends on the bearing of the leg.
// Here the centre is recomputed from the trimmed points (computeCenter) and W is the
// largest point-to-point distance (computeWidth, already in types.cpp), as in the paper.
inline std::vector<Leg> validateLegs(const std::vector<Cluster> &clusters, const PerceptionParams &p)
{
    std::vector<Leg> legs;
    for (const auto &c : clusters)
    {
        const int n = static_cast<int>(c.points.size());
        if (n < p.min_pts)
            continue;

        const double W = computeWidth(c.points);
        if (W < p.w_min || W > p.w_max)
            continue;
        const Point2D ctr = computeCenter(c.points);
        legs.push_back({ctr.x, ctr.y, W, n});
    }
    return legs;
}

// Leg pairing (paper Eq. 6): closest pairs first, each leg used at most once;
// unpaired legs (merged legs, self-occlusion) become single-leg hypotheses.
inline std::vector<Hyp> pairLegs(const std::vector<Leg> &legs, double step_max)
{
    struct Pair { double d; int a, b; };
    std::vector<Pair> pairs;
    for (size_t a = 0; a < legs.size(); ++a)
        for (size_t b = a + 1; b < legs.size(); ++b)
        {
            const double d = std::hypot(legs[a].x - legs[b].x, legs[a].y - legs[b].y);
            if (d <= step_max)
                pairs.push_back({d, static_cast<int>(a), static_cast<int>(b)});
        }
    std::sort(pairs.begin(), pairs.end(), [](const Pair &l, const Pair &r) { return l.d < r.d; });

    std::vector<bool> used(legs.size(), false);
    std::vector<Hyp> hyps;
    for (const auto &pr : pairs)
    {
        if (used[pr.a] || used[pr.b])
            continue;
        used[pr.a] = used[pr.b] = true;
        hyps.push_back({0.5 * (legs[pr.a].x + legs[pr.b].x), 0.5 * (legs[pr.a].y + legs[pr.b].y), 2, 1.0});
    }
    for (size_t i = 0; i < legs.size(); ++i)
        if (!used[i])
            hyps.push_back({legs[i].x, legs[i].y, 1, 1.0});
    return hyps;
}

// ------------------------------------------------------------------ tracking
enum class TrackState { SEARCH, TRACK, HOLD };
inline const char *toStr(TrackState s)
{
    switch (s)
    {
    case TrackState::SEARCH: return "SEARCH";
    case TrackState::TRACK:  return "TRACK";
    default:                 return "HOLD";
    }
}

struct TrackParams
{
    double lock_sector = deg2rad(30.0); // |bearing| allowed for lock-on
    double lock_range = 2.5;            // [m] lock-on only inside the active zone
    int n_init = 3;                     // consecutive scans needed to lock
    double gate = 0.50;                 // [m] R_gate
    double hold_time = 1.0;             // [s] T_hold
    double alpha = 0.35;                // EMA factor
};

struct TrackOutput
{
    TrackState state = TrackState::SEARCH;
    bool meas_valid = false; // a hypothesis was associated in this scan
    double zx = 0.0, zy = 0.0; // raw associated measurement
    double x = 0.0, y = 0.0;   // EMA estimate p*
    int track_id = 0;
    int lock_count = 0;
};

class Tracker
{
public:
    explicit Tracker(const TrackParams &p = TrackParams()) : p_(p) {}
    void setParams(const TrackParams &p) { p_ = p; }
    void reset() { state_ = TrackState::SEARCH; cand_count_ = 0; }
    TrackState state() const { return state_; }

    // Optional ego-motion compensation: robot moved (dx, dy) [m] in its previous
    // body frame and rotated by dpsi [rad] since the previous scan.
    void compensate(double dx, double dy, double dpsi)
    {
        auto tf = [&](double &x, double &y) {
            const double tx = x - dx, ty = y - dy;
            const double c = std::cos(-dpsi), s = std::sin(-dpsi);
            x = c * tx - s * ty;
            y = s * tx + c * ty;
        };
        if (state_ != TrackState::SEARCH) tf(x_, y_);
        if (cand_count_ > 0) tf(cx_, cy_);
    }

    TrackOutput update(double t, const std::vector<Hyp> &hyps)
    {
        TrackOutput o;
        if (state_ == TrackState::SEARCH)
        {
            // Lock-on: nearest hypothesis in the front sector, stable for n_init scans
            int best = -1;
            double bd = 1e9;
            for (size_t i = 0; i < hyps.size(); ++i)
            {
                const double d = std::hypot(hyps[i].x, hyps[i].y);
                const double b = std::atan2(hyps[i].y, hyps[i].x);
                if (std::fabs(b) <= p_.lock_sector && d <= p_.lock_range && d < bd)
                {
                    bd = d;
                    best = static_cast<int>(i);
                }
            }
            if (best < 0)
                cand_count_ = 0;
            else
            {
                const Hyp &h = hyps[best];
                if (cand_count_ > 0 && std::hypot(h.x - cx_, h.y - cy_) <= p_.gate)
                    ++cand_count_;
                else
                    cand_count_ = 1;
                cx_ = h.x;
                cy_ = h.y;
                if (cand_count_ >= p_.n_init)
                {
                    state_ = TrackState::TRACK;
                    x_ = h.x;
                    y_ = h.y;
                    last_seen_ = t;
                    ++track_id_;
                    cand_count_ = 0;
                    o.meas_valid = true;
                    o.zx = h.x;
                    o.zy = h.y;
                }
            }
        }
        else
        {
            // Gated nearest-neighbour association (Eq. 7) + EMA (Eq. 8)
            int best = -1;
            double bd = p_.gate;
            for (size_t i = 0; i < hyps.size(); ++i)
            {
                const double d = std::hypot(hyps[i].x - x_, hyps[i].y - y_);
                if (d <= bd)
                {
                    bd = d;
                    best = static_cast<int>(i);
                }
            }
            if (best >= 0)
            {
                const Hyp &h = hyps[best];
                x_ = p_.alpha * x_ + (1.0 - p_.alpha) * h.x;
                y_ = p_.alpha * y_ + (1.0 - p_.alpha) * h.y;
                last_seen_ = t;
                state_ = TrackState::TRACK;
                o.meas_valid = true;
                o.zx = h.x;
                o.zy = h.y;
            }
            else if (t - last_seen_ <= p_.hold_time)
                state_ = TrackState::HOLD;
            else
                reset();
        }
        o.state = state_;
        o.x = x_;
        o.y = y_;
        o.track_id = (state_ == TrackState::SEARCH) ? 0 : track_id_;
        o.lock_count = cand_count_;
        return o;
    }

private:
    TrackParams p_;
    TrackState state_ = TrackState::SEARCH;
    double x_ = 0.0, y_ = 0.0, last_seen_ = 0.0;
    double cx_ = 0.0, cy_ = 0.0; // lock-on candidate
    int cand_count_ = 0;
    int track_id_ = 0;
};

// ------------------------------------------------------------------ control
enum class Zone { NONE, DANGER, ACTIVE, IDLE };
inline const char *toStr(Zone z)
{
    switch (z)
    {
    case Zone::DANGER: return "DANGER";
    case Zone::ACTIVE: return "ACTIVE";
    case Zone::IDLE:   return "IDLE";
    default:           return "NONE";
    }
}

struct CtrlParams
{
    double R_d = 0.50, R_s = 2.50, d_target = 0.80, delta_d = 0.20;
    double theta_dead = deg2rad(15.0);
    double kv = 0.45, kw = 0.80;
    double v_max = 0.18, w_max = 0.50, v_retreat = 0.18;
    bool danger_use_raw = true;    // danger test on the raw (un-smoothed) distance
    bool hold_keep_retreat = true; // keep retreating during HOLD if the last zone was DANGER
};

struct Cmd { double v = 0.0, w = 0.0; Zone zone = Zone::NONE; };

// Three-zone proxemics controller, paper Eqs. (1)-(2).
inline Cmd computeCmd(const TrackOutput &o, const CtrlParams &c, Zone last_zone)
{
    Cmd u;
    if (o.state == TrackState::SEARCH)
        return u; // no target -> stand still
    if (o.state == TrackState::HOLD)
    {
        // Target briefly lost: stand still, except an ongoing straight retreat continues
        if (c.hold_keep_retreat && last_zone == Zone::DANGER)
        {
            u.v = -c.v_retreat;
            u.zone = Zone::DANGER;
        }
        return u;
    }

    const double d = std::hypot(o.x, o.y);
    const double th = std::atan2(o.y, o.x);
    const double d_chk = (c.danger_use_raw && o.meas_valid) ? std::hypot(o.zx, o.zy) : d;

    if (d_chk < c.R_d) // danger zone: straight retreat, no rotation
    {
        u.v = -c.v_retreat;
        u.w = 0.0;
        u.zone = Zone::DANGER;
        return u;
    }
    if (d > c.R_s) // idle zone
    {
        u.zone = Zone::IDLE;
        return u;
    }
    u.zone = Zone::ACTIVE;
    const double e = d - c.d_target;
    u.v = (std::fabs(e) <= c.delta_d) ? 0.0 : clip(c.kv * e, -c.v_max, c.v_max);
    u.w = (std::fabs(th) <= c.theta_dead) ? 0.0 : clip(c.kw * th, -c.w_max, c.w_max);
    return u;
}
} // namespace hri

// =============================================================================
//                                 ROS 2 NODE
// =============================================================================
#ifndef HRI_CORE_ONLY

#include <atomic>
#include <chrono>
#include <csignal>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <thread>
#include <sys/resource.h>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "leg_detector/clustering.hpp"
#include "leg_detector/person_filter.hpp"

using SteadyClock = std::chrono::steady_clock;
static std::atomic<bool> g_stop_requested{false};

class HriNode : public rclcpp::Node
{
public:
    HriNode() : Node("hri_node")
    {
        loadParameters();

        scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
            scan_topic_, 10, std::bind(&HriNode::onScan, this, std::placeholders::_1));
        odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
            odom_topic_, 10, std::bind(&HriNode::onOdom, this, std::placeholders::_1));
        conf_sub_ = create_subscription<std_msgs::msg::Int32>(
            "/t265/confidence", 10, [this](const std_msgs::msg::Int32::SharedPtr m) { t265_conf_ = m->data; });
        event_sub_ = create_subscription<std_msgs::msg::String>(
            "/hri_event", 10, std::bind(&HriNode::onEvent, this, std::placeholders::_1));

        cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>(cmd_topic_, 10);
        marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("/hri_markers", 10);
        target_pub_ = create_publisher<geometry_msgs::msg::PointStamped>("/hri_target", 10);

        watchdog_ = create_wall_timer(std::chrono::milliseconds(50), std::bind(&HriNode::onWatchdog, this));

        openLog();
        last_scan_steady_ = SteadyClock::now();
        RCLCPP_INFO(get_logger(), "hri_node started (filter=%s, ego_motion_comp=%s), log: %s",
                    legacy_filter_ ? "legacy detectPersons" : "paper (bearing-independent)",
                    ego_comp_ ? "on" : "off", log_path_.c_str());
    }

    ~HriNode() override
    {
        if (csv_.is_open())
            csv_.close();
    }

    // Called from main() before rclcpp::shutdown(): leave the robot standing still.
    void stopRobot()
    {
        for (int i = 0; i < 3; ++i)
        {
            publishCmd(0.0, 0.0);
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
        RCLCPP_INFO(get_logger(), "Zero velocity sent, exiting.");
    }

private:
    // ---------------------------------------------------------------- params
    std::string scan_topic_, odom_topic_, cmd_topic_, lidar_frame_, log_dir_, trial_;
    double r_min_ = 0.10, r_max_ = 3.0, eps_base_ = 0.06, scan_timeout_ = 0.3;
    bool legacy_filter_ = false, ego_comp_ = false, publish_markers_ = true;
    hri::PerceptionParams pp_;
    hri::TrackParams tp_;
    hri::CtrlParams cp_;
    hri::Tracker tracker_;

    void loadParameters()
    {
        scan_topic_ = declare_parameter<std::string>("scan_topic", "/scan");
        odom_topic_ = declare_parameter<std::string>("odom_topic", "/odom");
        cmd_topic_ = declare_parameter<std::string>("cmd_topic", "/cmd_vel");
        lidar_frame_ = declare_parameter<std::string>("lidar_frame", "lidar_link");
        log_dir_ = declare_parameter<std::string>("log_dir", "");
        trial_ = declare_parameter<std::string>("trial", "run");

        // Pre-processing + DBSCAN (createClusters uses base_eps + 1.5*r*dtheta + 0.01)
        r_min_ = declare_parameter<double>("r_min", 0.10);
        r_max_ = declare_parameter<double>("r_max", 3.0);
        eps_base_ = declare_parameter<double>("cluster_eps", 0.06);

        // Leg validation / pairing
        pp_.min_pts = static_cast<int>(declare_parameter<int64_t>("leg_min_pts", 5));
        pp_.w_min = declare_parameter<double>("leg_w_min", 0.03);
        pp_.w_max = declare_parameter<double>("leg_w_max", 0.30);
        pp_.step_max = declare_parameter<double>("step_max", 0.45);
        legacy_filter_ = declare_parameter<bool>("use_legacy_person_filter", false);

        // Tracking
        tp_.lock_sector = hri::deg2rad(declare_parameter<double>("lock_sector_deg", 30.0));
        tp_.n_init = static_cast<int>(declare_parameter<int64_t>("lock_n_init", 3));
        tp_.gate = declare_parameter<double>("gate_radius", 0.50);
        tp_.hold_time = declare_parameter<double>("hold_time", 1.0);
        tp_.alpha = declare_parameter<double>("ema_alpha", 0.35);
        ego_comp_ = declare_parameter<bool>("ego_motion_comp", false);

        // Control (paper Eqs. 1-2)
        cp_.R_d = declare_parameter<double>("danger_radius", 0.50);
        cp_.R_s = declare_parameter<double>("idle_radius", 2.50);
        cp_.d_target = declare_parameter<double>("target_distance", 0.80);
        cp_.delta_d = declare_parameter<double>("distance_deadzone", 0.20);
        cp_.theta_dead = hri::deg2rad(declare_parameter<double>("angle_deadzone_deg", 15.0));
        cp_.kv = declare_parameter<double>("kp_linear", 0.45);
        cp_.kw = declare_parameter<double>("kp_angular", 0.80);
        cp_.v_max = declare_parameter<double>("max_linear_velocity", 0.18);
        cp_.w_max = declare_parameter<double>("max_angular_velocity", 0.50);
        cp_.v_retreat = declare_parameter<double>("retreat_velocity", 0.18);
        cp_.danger_use_raw = declare_parameter<bool>("danger_use_raw", true);
        cp_.hold_keep_retreat = declare_parameter<bool>("hold_keep_retreat", true);
        tp_.lock_range = cp_.R_s;

        scan_timeout_ = declare_parameter<double>("scan_timeout", 0.3);
        publish_markers_ = declare_parameter<bool>("publish_markers", true);

        tracker_.setParams(tp_);
    }

    // ---------------------------------------------------------------- ROS I/O
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr conf_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr event_sub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr target_pub_;
    rclcpp::TimerBase::SharedPtr watchdog_;

    // ---------------------------------------------------------------- state
    hri::Zone last_zone_ = hri::Zone::NONE;
    double cmd_v_ = 0.0, cmd_w_ = 0.0;
    SteadyClock::time_point last_scan_steady_;
    bool watchdog_stopped_ = false;

    // T265 odometry (camera pose ~ robot pose; lever arm ignored)
    bool odom_received_ = false;
    double odom_x_ = 0.0, odom_y_ = 0.0, odom_yaw_ = 0.0, odom_wz_ = 0.0, odom_v_ = 0.0;
    double odom_stamp_ = 0.0;
    SteadyClock::time_point odom_steady_;
    int t265_conf_ = -1;
    bool have_prev_scan_odom_ = false;
    double prev_ox_ = 0.0, prev_oy_ = 0.0, prev_oyaw_ = 0.0;

    // Events / labels
    std::string label_, pending_event_;

    // Logging
    std::ofstream csv_;
    std::string log_path_;
    double t_first_scan_ = -1.0;
    double cpu_pct_ = 0.0;
    SteadyClock::time_point cpu_wall_prev_;
    double cpu_time_prev_ = -1.0;

    // ---------------------------------------------------------------- helpers
    static std::string sanitize(std::string s)
    {
        std::replace(s.begin(), s.end(), ',', ';');
        std::replace(s.begin(), s.end(), '\n', ' ');
        return s;
    }

    static double processCpuSeconds()
    {
        rusage ru{};
        getrusage(RUSAGE_SELF, &ru);
        return ru.ru_utime.tv_sec + ru.ru_utime.tv_usec * 1e-6 + ru.ru_stime.tv_sec + ru.ru_stime.tv_usec * 1e-6;
    }

    void updateCpu()
    {
        const auto now_w = SteadyClock::now();
        const double now_c = processCpuSeconds();
        if (cpu_time_prev_ < 0.0)
        {
            cpu_time_prev_ = now_c;
            cpu_wall_prev_ = now_w;
            return;
        }
        const double dw = std::chrono::duration<double>(now_w - cpu_wall_prev_).count();
        if (dw >= 1.0) // update once per second (percentage of ONE core)
        {
            cpu_pct_ = 100.0 * (now_c - cpu_time_prev_) / dw;
            cpu_time_prev_ = now_c;
            cpu_wall_prev_ = now_w;
        }
    }

    bool odomFresh() const
    {
        return odom_received_ && std::chrono::duration<double>(SteadyClock::now() - odom_steady_).count() < 0.5;
    }

    void publishCmd(double v, double w)
    {
        geometry_msgs::msg::Twist cmd;
        cmd.linear.x = v;
        cmd.angular.z = w;
        cmd_pub_->publish(cmd);
        cmd_v_ = v;
        cmd_w_ = w;
    }

    // ---------------------------------------------------------------- callbacks
    void onOdom(const nav_msgs::msg::Odometry::SharedPtr m)
    {
        const auto &q = m->pose.pose.orientation;
        const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        const double x = m->pose.pose.position.x, y = m->pose.pose.position.y;
        const double stamp = rclcpp::Time(m->header.stamp).seconds();
        if (odom_received_)
        {
            const double dt = stamp - odom_stamp_;
            if (dt > 1e-3 && dt < 0.5) // forward speed in the body frame, from position differences
                odom_v_ = ((x - odom_x_) * std::cos(yaw) + (y - odom_y_) * std::sin(yaw)) / dt;
        }
        odom_x_ = x;
        odom_y_ = y;
        odom_yaw_ = yaw;
        odom_wz_ = m->twist.twist.angular.z; // yaw rate (T265 gyro, via pose_camera)
        odom_stamp_ = stamp;
        odom_steady_ = SteadyClock::now();
        odom_received_ = true;
    }

    void onEvent(const std_msgs::msg::String::SharedPtr m)
    {
        const std::string s = sanitize(m->data);
        pending_event_ = s;
        label_ = (s == "clear") ? "" : s;
        RCLCPP_INFO(get_logger(), "Event: %s", s.c_str());
    }

    void onWatchdog()
    {
        const double age = std::chrono::duration<double>(SteadyClock::now() - last_scan_steady_).count();
        if (age > scan_timeout_ && !watchdog_stopped_)
        {
            publishCmd(0.0, 0.0);
            tracker_.reset();
            last_zone_ = hri::Zone::NONE;
            watchdog_stopped_ = true;
            RCLCPP_WARN(get_logger(), "No /scan for %.2f s -> robot stopped, target released", age);
        }
    }

    void onScan(const sensor_msgs::msg::LaserScan::SharedPtr scan)
    {
        const auto t0 = SteadyClock::now();
        last_scan_steady_ = t0;
        watchdog_stopped_ = false;
        const double t = rclcpp::Time(scan->header.stamp).seconds();
        if (t_first_scan_ < 0.0)
            t_first_scan_ = t;

        // 1) pre-processing (same as the previous nodes)
        std::vector<Point2D> points;
        points.reserve(scan->ranges.size());
        for (size_t i = 0; i < scan->ranges.size(); ++i)
        {
            const float r = scan->ranges[i];
            if (!std::isfinite(r) || r < r_min_ || r > r_max_)
                continue;
            const float a = scan->angle_min + static_cast<float>(i) * scan->angle_increment;
            Point2D p;
            p.x = r * std::cos(a);
            p.y = r * std::sin(a);
            points.push_back(p);
        }
        const auto t1 = SteadyClock::now();

        // 2) adaptive DBSCAN (user's implementation, unchanged)
        auto clusters = createClusters(points, static_cast<float>(eps_base_), scan->angle_increment);
        const auto t2 = SteadyClock::now();

        // 3) legs -> person hypotheses
        std::vector<hri::Leg> legs;
        std::vector<hri::Hyp> hyps;
        if (legacy_filter_)
        {
            auto cl = clusters; // detectPersons() takes a non-const reference
            for (const auto &p : detectPersons(cl))
                hyps.push_back({p.center.x, p.center.y, 0, p.confidence});
        }
        else
        {
            legs = hri::validateLegs(clusters, pp_);
            hyps = hri::pairLegs(legs, pp_.step_max);
        }
        const auto t3 = SteadyClock::now();

        // 4) optional ego-motion compensation with T265 odometry
        const bool odom_ok = odomFresh();
        if (odom_ok)
        {
            if (ego_comp_ && have_prev_scan_odom_)
            {
                const double dxw = odom_x_ - prev_ox_, dyw = odom_y_ - prev_oy_;
                const double c = std::cos(prev_oyaw_), s = std::sin(prev_oyaw_);
                tracker_.compensate(c * dxw + s * dyw, -s * dxw + c * dyw, hri::wrapPi(odom_yaw_ - prev_oyaw_));
            }
            prev_ox_ = odom_x_;
            prev_oy_ = odom_y_;
            prev_oyaw_ = odom_yaw_;
            have_prev_scan_odom_ = true;
        }

        // 5) tracking + control
        const auto o = tracker_.update(t, hyps);
        const auto u = hri::computeCmd(o, cp_, last_zone_);
        last_zone_ = u.zone;
        publishCmd(u.v, u.w);
        const auto t4 = SteadyClock::now();

        // 6) outputs
        if (o.state != hri::TrackState::SEARCH)
        {
            geometry_msgs::msg::PointStamped tp;
            tp.header = scan->header;
            tp.header.frame_id = lidar_frame_;
            tp.point.x = o.x;
            tp.point.y = o.y;
            target_pub_->publish(tp);
        }
        updateCpu();
        const auto ms = [](SteadyClock::time_point a, SteadyClock::time_point b) {
            return std::chrono::duration<double, std::milli>(b - a).count();
        };
        writeLog(t, o, u, points.size(), clusters.size(), legs.size(), hyps.size(), odom_ok,
                 ms(t0, t1), ms(t1, t2), ms(t2, t3), ms(t3, t4), ms(t0, t4));
        if (publish_markers_)
            publishMarkers(scan->header.stamp, legs, hyps, o);
    }

    // ---------------------------------------------------------------- logging
    void openLog()
    {
        std::string dir = log_dir_;
        if (dir.empty())
        {
            const char *home = std::getenv("HOME");
            dir = std::string(home ? home : ".") + "/hri_logs";
        }
        std::error_code ec;
        std::filesystem::create_directories(dir, ec);

        const std::time_t now = std::time(nullptr);
        std::tm tm{};
        localtime_r(&now, &tm);
        std::ostringstream name;
        name << dir << "/hri_" << std::put_time(&tm, "%Y%m%d_%H%M%S") << "_" << sanitize(trial_) << ".csv";
        log_path_ = name.str();
        csv_.open(log_path_);
        if (!csv_.is_open())
        {
            RCLCPP_ERROR(get_logger(), "Cannot open log file %s", log_path_.c_str());
            return;
        }

        // Parameters as comment lines -> pandas.read_csv(path, comment='#')
        csv_ << "# hri_node log, trial=" << sanitize(trial_) << "\n"
             << "# filter=" << (legacy_filter_ ? "legacy" : "paper") << " ego_motion_comp=" << ego_comp_ << "\n"
             << "# r_min=" << r_min_ << " r_max=" << r_max_ << " cluster_eps=" << eps_base_
             << " leg_min_pts=" << pp_.min_pts << " leg_w=[" << pp_.w_min << "," << pp_.w_max << "]"
             << " step_max=" << pp_.step_max << "\n"
             << "# lock_sector_deg=" << hri::rad2deg(tp_.lock_sector) << " lock_n_init=" << tp_.n_init
             << " gate=" << tp_.gate << " hold_time=" << tp_.hold_time << " ema_alpha=" << tp_.alpha << "\n"
             << "# R_d=" << cp_.R_d << " R_s=" << cp_.R_s << " d_target=" << cp_.d_target
             << " delta_d=" << cp_.delta_d << " theta_dead_deg=" << hri::rad2deg(cp_.theta_dead)
             << " kv=" << cp_.kv << " kw=" << cp_.kw << " v_max=" << cp_.v_max << " w_max=" << cp_.w_max
             << " v_retreat=" << cp_.v_retreat << " danger_use_raw=" << cp_.danger_use_raw
             << " hold_keep_retreat=" << cp_.hold_keep_retreat << "\n";

        csv_ << "stamp,t_rel,label,event,state,zone,track_id,lock_count,"
                "n_points,n_clusters,n_legs,n_hyp,"
                "meas_valid,z_x,z_y,d_raw,theta_raw_deg,"
                "x_ema,y_ema,d_ema,theta_ema_deg,"
                "cmd_v,cmd_w,"
                "odom_ok,odom_x,odom_y,odom_yaw_deg,odom_yaw_rate,odom_v,t265_conf,"
                "target_world_x,target_world_y,"
                "t_pre_ms,t_cluster_ms,t_legs_ms,t_ctrl_ms,t_total_ms,cpu_pct\n";
        csv_ << std::fixed << std::setprecision(4);
    }

    void writeLog(double t, const hri::TrackOutput &o, const hri::Cmd &u, size_t n_pts, size_t n_cl,
                  size_t n_legs, size_t n_hyp, bool odom_ok,
                  double t_pre, double t_cl, double t_legs, double t_ctrl, double t_tot)
    {
        if (!csv_.is_open())
            return;
        const bool tracked = (o.state != hri::TrackState::SEARCH);

        csv_ << t << "," << (t - t_first_scan_) << "," << label_ << "," << pending_event_ << ","
             << hri::toStr(o.state) << "," << hri::toStr(u.zone) << "," << o.track_id << "," << o.lock_count << ","
             << n_pts << "," << n_cl << "," << n_legs << "," << n_hyp << ",";
        pending_event_.clear();

        if (o.meas_valid)
            csv_ << "1," << o.zx << "," << o.zy << "," << std::hypot(o.zx, o.zy) << ","
                 << hri::rad2deg(std::atan2(o.zy, o.zx)) << ",";
        else
            csv_ << "0,,,,,";

        if (tracked)
            csv_ << o.x << "," << o.y << "," << std::hypot(o.x, o.y) << ","
                 << hri::rad2deg(std::atan2(o.y, o.x)) << ",";
        else
            csv_ << ",,,,";

        csv_ << cmd_v_ << "," << cmd_w_ << ",";

        if (odom_ok)
            csv_ << "1," << odom_x_ << "," << odom_y_ << "," << hri::rad2deg(odom_yaw_) << ","
                 << odom_wz_ << "," << odom_v_ << "," << t265_conf_ << ",";
        else
            csv_ << "0,,,,,,," ;

        if (odom_ok && tracked)
        {
            const double c = std::cos(odom_yaw_), s = std::sin(odom_yaw_);
            csv_ << odom_x_ + c * o.x - s * o.y << "," << odom_y_ + s * o.x + c * o.y << ",";
        }
        else
            csv_ << ",,";

        csv_ << t_pre << "," << t_cl << "," << t_legs << "," << t_ctrl << "," << t_tot << "," << cpu_pct_ << "\n";
        csv_.flush();
    }

    // ---------------------------------------------------------------- RViz
    visualization_msgs::msg::Marker baseMarker(const builtin_interfaces::msg::Time &stamp, const std::string &ns,
                                               int id, int type) const
    {
        visualization_msgs::msg::Marker m;
        m.header.frame_id = lidar_frame_;
        m.header.stamp = stamp;
        m.ns = ns;
        m.id = id;
        m.type = type;
        m.action = visualization_msgs::msg::Marker::ADD;
        m.pose.orientation.w = 1.0;
        return m;
    }

    static void addCircle(visualization_msgs::msg::Marker &m, double cx, double cy, double r)
    {
        for (int k = 0; k <= 48; ++k)
        {
            geometry_msgs::msg::Point p;
            p.x = cx + r * std::cos(2.0 * hri::kPi * k / 48.0);
            p.y = cy + r * std::sin(2.0 * hri::kPi * k / 48.0);
            m.points.push_back(p);
        }
    }

    void publishMarkers(const builtin_interfaces::msg::Time &stamp, const std::vector<hri::Leg> &legs,
                        const std::vector<hri::Hyp> &hyps, const hri::TrackOutput &o)
    {
        using visualization_msgs::msg::Marker;
        visualization_msgs::msg::MarkerArray arr;

        Marker clear;
        clear.action = Marker::DELETEALL;
        arr.markers.push_back(clear);

        int id = 0;
        // HRI zones around the robot
        const double radii[3] = {cp_.R_d, cp_.d_target, cp_.R_s};
        const float cols[3][3] = {{1.f, 0.f, 0.f}, {0.f, 0.8f, 0.f}, {1.f, 0.6f, 0.f}};
        for (int k = 0; k < 3; ++k)
        {
            Marker z = baseMarker(stamp, "zones", id++, Marker::LINE_STRIP);
            z.scale.x = 0.01;
            z.color.r = cols[k][0];
            z.color.g = cols[k][1];
            z.color.b = cols[k][2];
            z.color.a = 0.8f;
            addCircle(z, 0.0, 0.0, radii[k]);
            arr.markers.push_back(z);
        }
        // validated legs (blue)
        for (const auto &l : legs)
        {
            Marker m = baseMarker(stamp, "legs", id++, Marker::SPHERE);
            m.pose.position.x = l.x;
            m.pose.position.y = l.y;
            m.scale.x = m.scale.y = std::max(l.width, 0.05);
            m.scale.z = 0.05;
            m.color.b = 1.0f;
            m.color.g = 0.4f;
            m.color.a = 0.7f;
            arr.markers.push_back(m);
        }
        // person hypotheses (yellow)
        for (const auto &h : hyps)
        {
            Marker m = baseMarker(stamp, "hypotheses", id++, Marker::CYLINDER);
            m.pose.position.x = h.x;
            m.pose.position.y = h.y;
            m.pose.position.z = 0.2;
            m.scale.x = m.scale.y = 0.15;
            m.scale.z = 0.4;
            m.color.r = m.color.g = 1.0f;
            m.color.a = 0.5f;
            arr.markers.push_back(m);
        }
        // locked target (red) + gate circle + state text
        if (o.state != hri::TrackState::SEARCH)
        {
            Marker t = baseMarker(stamp, "target", id++, Marker::SPHERE);
            t.pose.position.x = o.x;
            t.pose.position.y = o.y;
            t.pose.position.z = 0.1;
            t.scale.x = t.scale.y = t.scale.z = 0.12;
            t.color.r = 1.0f;
            t.color.a = 1.0f;
            arr.markers.push_back(t);

            Marker g = baseMarker(stamp, "gate", id++, Marker::LINE_STRIP);
            g.scale.x = 0.01;
            g.color.r = 0.8f;
            g.color.b = 0.8f;
            g.color.a = 0.9f;
            addCircle(g, o.x, o.y, tp_.gate);
            arr.markers.push_back(g);

            Marker txt = baseMarker(stamp, "state", id++, Marker::TEXT_VIEW_FACING);
            txt.pose.position.x = o.x;
            txt.pose.position.y = o.y;
            txt.pose.position.z = 0.8;
            txt.scale.z = 0.12;
            txt.color.r = txt.color.g = txt.color.b = txt.color.a = 1.0f;
            std::ostringstream ss;
            ss << hri::toStr(o.state) << " #" << o.track_id << "  " << std::fixed << std::setprecision(2)
               << std::hypot(o.x, o.y) << " m  " << std::setprecision(0)
               << hri::rad2deg(std::atan2(o.y, o.x)) << " deg";
            txt.text = ss.str();
            arr.markers.push_back(txt);
        }
        marker_pub_->publish(arr);
    }
};

static void onSignal(int) { g_stop_requested = true; }

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<HriNode>();

    // Own SIGINT/SIGTERM handler (installed after rclcpp::init) so that a zero
    // velocity can still be published before the context shuts down.
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);

    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(node);
    while (rclcpp::ok() && !g_stop_requested)
        exec.spin_once(std::chrono::milliseconds(50));

    node->stopRobot();
    rclcpp::shutdown();
    return 0;
}
#endif // HRI_CORE_ONLY
