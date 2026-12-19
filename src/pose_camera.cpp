#include <librealsense2/rs.hpp>

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/int32.hpp>   // [HRI] tracker confidence
#include <sensor_msgs/msg/imu.hpp>   // [HRI] IMU tu T265
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include <iostream>
#include <iomanip>
#include <cmath>

class PoseOdomPublisher : public rclcpp::Node
{
public:
    PoseOdomPublisher() : Node("pose_odom_publisher"), pipe_running_(false)
    {
        // Publisher /odom
        odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
        status_pub_ = this->create_publisher<std_msgs::msg::Bool>("/camera_status", 10);
        tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);
        static_tf_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
        joint_pub_ = this->create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);
        // [HRI] IMU + do tin cay cua T265 (chi de log, khong tham gia dieu khien)
        imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>("/t265/imu", 10);
        conf_pub_ = this->create_publisher<std_msgs::msg::Int32>("/t265/confidence", 10);

        // map -> odom
        geometry_msgs::msg::TransformStamped static_tf;

        static_tf.header.stamp = this->now();
        static_tf.header.frame_id = "map";
        static_tf.child_frame_id = "odom";

        static_tf.transform.translation.x = 0.0;
        static_tf.transform.translation.y = 0.0;
        static_tf.transform.translation.z = 0.0;

        static_tf.transform.rotation.x = 0.0;
        static_tf.transform.rotation.y = 0.0;
        static_tf.transform.rotation.z = 0.0;
        static_tf.transform.rotation.w = 1.0;

        static_tf_broadcaster_->sendTransform(static_tf);

        // Khởi tạo kết nối camera lần đầu (hỗ trợ tự động kết nối lại nếu chưa cắm)
        init_camera_pipeline();

        // Timer publish /odom (20Hz = 50ms)
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(50),
            std::bind(&PoseOdomPublisher::publish_odom, this));

        last_frame_time_ = this->now();
        last_reconnect_attempt_ = this->now();
    }

    ~PoseOdomPublisher()
    {
        publish_camera_status(false);
        stop_pipeline_safe();
    }

private:
    void stop_pipeline_safe()
    {
        if (pipe_running_)
        {
            try
            {
                pipe_.stop();
            }
            catch (const std::exception &e)
            {
                RCLCPP_WARN(this->get_logger(), "Warning stopping pipeline: %s", e.what());
            }
            catch (...)
            {
            }
            pipe_running_ = false;
        }
    }

    bool init_camera_pipeline()
    {
        stop_pipeline_safe();

        try
        {
            std::string serial;
            if (!find_device_with_pose_stream(serial))
            {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                                     "No RealSense device with pose stream found. Waiting to reconnect...");
                return false;
            }

            rs2::config cfg;
            if (!serial.empty())
                cfg.enable_device(serial);

            cfg.disable_all_streams();
            cfg.enable_stream(RS2_STREAM_POSE, RS2_FORMAT_6DOF);

            pipe_.start(cfg);
            pipe_running_ = true;
            first_frame_received_ = false;
            last_frame_time_ = this->now();

            RCLCPP_INFO(this->get_logger(), "Pose Odom publisher started successfully (serial: %s)", serial.c_str());
            return true;
        }
        catch (const rs2::error &e)
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to start RealSense pipeline: %s", e.what());
            pipe_running_ = false;
            return false;
        }
        catch (const std::exception &e)
        {
            RCLCPP_ERROR(this->get_logger(), "Exception starting camera: %s", e.what());
            pipe_running_ = false;
            return false;
        }
    }

    void publish_camera_status(bool status)
    {
        std_msgs::msg::Bool msg;
        msg.data = status;

        status_pub_->publish(msg);
    }

    void publish_odom()
    {
        auto now = this->now();

        if (!pipe_running_)
        {
            publish_camera_status(false);
            if ((now - last_reconnect_attempt_).seconds() >= 2.0)
            {
                last_reconnect_attempt_ = now;
                init_camera_pipeline();
            }
            return;
        }

        try
        {
            // Xả toàn bộ các frame cũ trong hàng đợi 200Hz của T265, chỉ lấy frame mới nhất
            rs2::frameset frames;
            rs2::frameset latest_frames;
            bool got_frame = false;

            while (pipe_.poll_for_frames(&frames))
            {
                latest_frames = frames;
                got_frame = true;
            }

            if (!got_frame)
            {
                // Chưa từng nhận frame nào (camera mới khởi động)
                if (!first_frame_received_)
                {
                    if ((now - last_frame_time_).seconds() > 5.0)
                    {
                        RCLCPP_WARN(this->get_logger(), "Camera startup timeout (5s) -> restarting pipeline...");
                        stop_pipeline_safe();
                        last_reconnect_attempt_ = now;
                    }
                    return;
                }

                // Đã từng nhận frame nhưng bị timeout > 1.5s -> tự động khởi động lại pipeline thay vì shutdown
                double dt = (now - last_frame_time_).seconds();
                if (dt > 1.5)
                {
                    publish_camera_status(false);
                    RCLCPP_WARN(this->get_logger(), "Camera frame timeout (%.2fs) -> resetting pipeline for auto-reconnect", dt);
                    stop_pipeline_safe();
                    last_reconnect_attempt_ = now;
                }
                return;
            }

            publish_camera_status(true);

            first_frame_received_ = true;
            last_frame_time_ = now;

            auto f = latest_frames.first_or_default(RS2_STREAM_POSE);

            if (!f)
                return;

            auto pose_data = f.as<rs2::pose_frame>().get_pose_data();

            // Publish /odom
            nav_msgs::msg::Odometry odom_msg;

            odom_msg.header.stamp = now;
            odom_msg.header.frame_id = "odom";
            odom_msg.child_frame_id = "base_footprint";

            odom_msg.pose.pose.position.x = -pose_data.translation.z;
            odom_msg.pose.pose.position.y = -pose_data.translation.x;
            odom_msg.pose.pose.position.z = pose_data.translation.y;

            odom_msg.pose.pose.orientation.x = -pose_data.rotation.z;
            odom_msg.pose.pose.orientation.y = -pose_data.rotation.x;
            odom_msg.pose.pose.orientation.z = pose_data.rotation.y;
            odom_msg.pose.pose.orientation.w = pose_data.rotation.w;

            odom_msg.twist.twist.linear.x = -pose_data.velocity.z;
            odom_msg.twist.twist.linear.y = -pose_data.velocity.x;
            odom_msg.twist.twist.linear.z = pose_data.velocity.y;

            odom_msg.twist.twist.angular.x = -pose_data.angular_velocity.z;
            odom_msg.twist.twist.angular.y = -pose_data.angular_velocity.x;
            odom_msg.twist.twist.angular.z = pose_data.angular_velocity.y;

            odom_pub_->publish(odom_msg);

            // [HRI] ---- IMU (doi truc giong odom: x=-z, y=-x, z=y) ----
            // rs2_pose da fuse gyro/accel 200 Hz cua T265 (VIO). Gia toc la gia toc
            // chuyen dong trong he the gioi, KHONG gom trong luc -> frame_id = "odom".
            sensor_msgs::msg::Imu imu_msg;
            imu_msg.header.stamp = odom_msg.header.stamp;
            imu_msg.header.frame_id = "odom";
            imu_msg.orientation = odom_msg.pose.pose.orientation;
            imu_msg.angular_velocity = odom_msg.twist.twist.angular;
            imu_msg.linear_acceleration.x = -pose_data.acceleration.z;
            imu_msg.linear_acceleration.y = -pose_data.acceleration.x;
            imu_msg.linear_acceleration.z = pose_data.acceleration.y;
            imu_pub_->publish(imu_msg);

            // [HRI] ---- tracker_confidence: 0 = failed, 1 = low, 2 = medium, 3 = high ----
            std_msgs::msg::Int32 conf_msg;
            conf_msg.data = static_cast<int>(pose_data.tracker_confidence);
            conf_pub_->publish(conf_msg);

            // Publish /tf
            geometry_msgs::msg::TransformStamped tf_msg;

            tf_msg.header.stamp = odom_msg.header.stamp;
            tf_msg.header.frame_id = "odom";
            tf_msg.child_frame_id = "base_footprint";

            tf_msg.transform.translation.x = odom_msg.pose.pose.position.x;
            tf_msg.transform.translation.y = odom_msg.pose.pose.position.y;
            tf_msg.transform.translation.z = odom_msg.pose.pose.position.z;
            tf_msg.transform.rotation = odom_msg.pose.pose.orientation;

            tf_broadcaster_->sendTransform(tf_msg);

            // Publish Joint State
            sensor_msgs::msg::JointState joint_msg;

            joint_msg.header.stamp = odom_msg.header.stamp;
            joint_msg.name.push_back("left_joint");
            joint_msg.name.push_back("right_joint");

            static double left_pos = 0.0;
            static double right_pos = 0.0;

            double dt = 0.05; // timer 50ms

            double linear_vel = odom_msg.twist.twist.linear.x;
            double angular_vel = odom_msg.twist.twist.angular.z;

            double wheel_separation = 0.25;
            double wheel_radius = 0.0325;

            double left_wheel_vel = (linear_vel - angular_vel * wheel_separation / 2.0) / wheel_radius;
            double right_wheel_vel = (linear_vel + angular_vel * wheel_separation / 2.0) / wheel_radius;

            left_pos += left_wheel_vel * dt;
            right_pos += right_wheel_vel * dt;

            joint_msg.position.push_back(left_pos);
            joint_msg.position.push_back(right_pos);

            joint_msg.velocity.push_back(left_wheel_vel);
            joint_msg.velocity.push_back(right_wheel_vel);

            joint_pub_->publish(joint_msg);
        }
        catch (const rs2::error &e)
        {
            publish_camera_status(false);
            RCLCPP_ERROR(this->get_logger(), "RealSense error: %s -> resetting pipeline for reconnect", e.what());
            stop_pipeline_safe();
            last_reconnect_attempt_ = this->now();
        }
        catch (const std::exception &e)
        {
            RCLCPP_ERROR(this->get_logger(), "Error: %s", e.what());
        }
    }

    bool find_device_with_pose_stream(std::string &serial)
    {
        rs2::context ctx;
        auto devices = ctx.query_devices();

        if (devices.size() == 0)
        {
            return false;
        }

        for (auto &&dev : devices)
        {
            try
            {
                serial = dev.get_info(RS2_CAMERA_INFO_SERIAL_NUMBER);
                RCLCPP_INFO(this->get_logger(), "Found RealSense device: %s", serial.c_str());
                return true;
            }
            catch (const rs2::error &e)
            {
                RCLCPP_WARN(this->get_logger(), "Device query warning: %s", e.what());
                continue;
            }
        }
        serial.clear();
        return false;
    }

    rs2::pipeline pipe_;
    bool pipe_running_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr status_pub_;
    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_broadcaster_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;      // [HRI]
    rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr conf_pub_;      // [HRI]
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Time last_frame_time_;
    rclcpp::Time last_reconnect_attempt_;
    bool first_frame_received_ = false;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<PoseOdomPublisher>();
    // Node chỉ có 1 timer -> SingleThreadedExecutor đủ, tránh tạo thread pool thừa
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();
    rclcpp::shutdown();

    return 0;
}
