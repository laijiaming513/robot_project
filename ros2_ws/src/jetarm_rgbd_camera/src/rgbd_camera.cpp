#include <libobsensor/ObSensor.hpp>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_ros/static_transform_broadcaster.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <deque>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>

using namespace std::chrono_literals;

namespace {
constexpr uint64_t pair_tolerance_us = 2000;

struct Pair {
    std::shared_ptr<ob::Frame> color;
    std::shared_ptr<ob::Frame> depth;
};

sensor_msgs::msg::CameraInfo camera_info(
        const ob::VideoStreamProfile &profile, const std::string &frame_id) {
    const auto k = profile.getIntrinsic();
    const auto d = profile.getDistortion();
    if (!(std::isfinite(k.fx) && std::isfinite(k.fy) && k.fx > 0 && k.fy > 0)) {
        throw std::runtime_error("Invalid camera intrinsics");
    }
    sensor_msgs::msg::CameraInfo info;
    info.header.frame_id = frame_id;
    info.width = profile.getWidth();
    info.height = profile.getHeight();
    info.distortion_model = "rational_polynomial";
    info.d = {d.k1, d.k2, d.p1, d.p2, d.k3, d.k4, d.k5, d.k6};
    info.k = {k.fx, 0, k.cx, 0, k.fy, k.cy, 0, 0, 1};
    info.r = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    info.p = {k.fx, 0, k.cx, 0, 0, k.fy, k.cy, 0, 0, 0, 1, 0};
    return info;
}
}  // namespace

class RgbdCamera final : public rclcpp::Node {
public:
    RgbdCamera()
        : Node("jetarm_rgbd_camera"),
          context_((ament_index_cpp::get_package_share_directory("jetarm_rgbd_camera") + "/config/local.xml").c_str()) {
        color_frame_ = declare_parameter<std::string>("color_frame", "gemini_color_optical_frame");
        depth_frame_ = declare_parameter<std::string>("depth_frame", "gemini_depth_optical_frame");
        const auto image_qos = rclcpp::SensorDataQoS().keep_last(2);
        const auto calibration_qos = rclcpp::QoS(1).reliable().transient_local();
        color_pub_ = create_publisher<sensor_msgs::msg::CompressedImage>(
            "camera/image_raw/compressed", image_qos);
        depth_pub_ = create_publisher<sensor_msgs::msg::Image>("camera/depth/image_raw", image_qos);
        color_info_pub_ = create_publisher<sensor_msgs::msg::CameraInfo>("camera/camera_info", calibration_qos);
        depth_info_pub_ = create_publisher<sensor_msgs::msg::CameraInfo>("camera/depth/camera_info", calibration_qos);
        broadcaster_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);
        const auto expected_serial = declare_parameter<std::string>("serial_number", "CPC9363000C5");
        const auto stream_fps = declare_parameter<int>("stream_fps", 5);
        const auto depth_resolution = declare_parameter<std::string>("depth_resolution", "640x360");
        if (stream_fps != 5 && stream_fps != 10 && stream_fps != 60) {
            throw std::invalid_argument("stream_fps must be 5, 10 or 60 for these resolutions");
        }
        if (depth_resolution == "640x360" && stream_fps != 60) {
            depth_width_ = 640;
            depth_height_ = 360;
        } else if (depth_resolution != "848x480") {
            throw std::invalid_argument("Use 848x480 or 640x360 (5/10 fps only)");
        }

        const auto devices = context_.queryDeviceList();
        if (devices->getCount() != 1) throw std::runtime_error("Expected one Gemini camera");
        device_ = devices->getDevice(0);
        const auto info = device_->getDeviceInfo();
        if (info->getPid() != 0x0807 || expected_serial != info->serialNumber()) {
            throw std::runtime_error("Camera identifier does not match calibration target");
        }
        color_sensor_ = device_->getSensor(OB_SENSOR_COLOR);
        depth_sensor_ = device_->getSensor(OB_SENSOR_DEPTH);
        color_profile_ = color_sensor_->getStreamProfileList()->getVideoStreamProfile(1280, 720, OB_FORMAT_MJPG, stream_fps);
        depth_profile_ = depth_sensor_->getStreamProfileList()->getVideoStreamProfile(
            depth_width_, depth_height_, OB_FORMAT_Y16, stream_fps);
        if (!color_profile_ || !depth_profile_ || depth_profile_->getWidth() != depth_width_ ||
            depth_profile_->getHeight() != depth_height_ || depth_profile_->getFps() != stream_fps ||
            color_profile_->getFps() != stream_fps) {
            throw std::runtime_error("Requested RGB-D profiles are unavailable on the current USB connection");
        }

        try {
            device_->timerSyncWithHost();
            if (stream_fps == 60) start_color();
            depth_sensor_->start(depth_profile_, [this](auto frame) { collect(std::move(frame), true); });
            depth_started_ = true;
            if (stream_fps != 60) {
                // Let depth settle before adding color on the low-rate USB path.
                std::this_thread::sleep_for(4s);
                if (!rclcpp::ok()) throw std::runtime_error("Camera startup interrupted");
                start_color();
            }
            publish_calibration();
            last_pair_ = std::chrono::steady_clock::now();
            timer_ = create_wall_timer(2ms, [this]() { publish_next(); });
        } catch (...) {
            stop();
            throw;
        }
    }

    ~RgbdCamera() override { stop(); }

private:
    void start_color() {
        color_sensor_->start(color_profile_, [this](auto frame) { collect(std::move(frame), false); });
        color_started_ = true;
    }

    void stop() noexcept {
        for (auto config : {std::make_pair(depth_sensor_, depth_started_),
                           std::make_pair(color_sensor_, color_started_)}) {
            if (!config.second) continue;
            try { config.first->stop(); }
            catch (const std::exception &error) { RCLCPP_ERROR(get_logger(), "Stopping camera: %s", error.what()); }
        }
    }

    void publish_calibration() {
        color_info_pub_->publish(camera_info(*color_profile_, color_frame_));
        depth_info_pub_->publish(camera_info(*depth_profile_, depth_frame_));
        const auto ext = depth_profile_->getExtrinsicTo(color_profile_);
        geometry_msgs::msg::TransformStamped tf;
        tf.header.stamp = now();
        tf.header.frame_id = color_frame_;
        tf.child_frame_id = depth_frame_;
        tf.transform.translation.x = ext.trans[0] / 1000.0;
        tf.transform.translation.y = ext.trans[1] / 1000.0;
        tf.transform.translation.z = ext.trans[2] / 1000.0;
        tf2::Quaternion rotation;
        tf2::Matrix3x3(ext.rot[0], ext.rot[1], ext.rot[2], ext.rot[3], ext.rot[4], ext.rot[5],
                      ext.rot[6], ext.rot[7], ext.rot[8]).getRotation(rotation);
        rotation.normalize();
        tf.transform.rotation.x = rotation.x();
        tf.transform.rotation.y = rotation.y();
        tf.transform.rotation.z = rotation.z();
        tf.transform.rotation.w = rotation.w();
        broadcaster_->sendTransform(tf);
    }

    void collect(std::shared_ptr<ob::Frame> frame, bool depth) {
        if (!frame || frame->timeStampUs() == 0) return;
        std::lock_guard<std::mutex> lock(mutex_);
        auto &queue = depth ? depths_ : colors_;
        auto &last = depth ? last_depth_us_ : last_color_us_;
        const auto time = frame->timeStampUs();
        if (time <= last) {
            timing_failed_ = true;
            pending_.clear();
            return;
        }
        last = time;
        if (timing_failed_) return;
        queue.push_back(std::move(frame));
        if (queue.size() > 4) queue.pop_front();
        while (!colors_.empty() && !depths_.empty()) {
            const auto rgb_time = colors_.front()->timeStampUs();
            const auto depth_time = depths_.front()->timeStampUs();
            if (rgb_time + pair_tolerance_us < depth_time) {
                colors_.pop_front();
            } else if (depth_time + pair_tolerance_us < rgb_time) {
                depths_.pop_front();
            } else {
                pending_.push_back({colors_.front(), depths_.front()});
                colors_.pop_front();
                depths_.pop_front();
                if (pending_.size() > 2) pending_.pop_front();
            }
        }
    }

    void publish_next() {
        std::optional<Pair> pair;
        bool failed;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            failed = timing_failed_;
            if (!pending_.empty()) {
                pair = std::move(pending_.front());
                pending_.pop_front();
            }
        }
        if (failed || !pair) {
            if (failed || std::chrono::steady_clock::now() - last_pair_ > 1s) {
                RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 3000, "No valid RGB-D pair; capture unavailable");
            }
            return;
        }
        const auto color_size = pair->color->getDataSize();
        const auto depth_bytes = static_cast<std::size_t>(depth_width_) * depth_height_ * 2;
        if (color_size == 0 || pair->depth->getDataSize() != depth_bytes) return;
        const auto scale = pair->depth->as<ob::DepthFrame>()->getValueScale();
        if (!std::isfinite(scale) || scale <= 0) return;

        const auto device_us = pair->color->timeStampUs();
        if (!origin_us_) {
            origin_us_ = device_us;
            origin_ros_ = now();
        }
        const auto stamp = origin_ros_ + rclcpp::Duration::from_nanoseconds(
            static_cast<int64_t>((device_us - *origin_us_) * 1000));
        if (std::llabs((now() - stamp).nanoseconds()) > 200000000LL) {
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 3000, "Camera timestamp does not match ROS time");
            return;
        }
        auto rgb = std::make_unique<sensor_msgs::msg::CompressedImage>();
        rgb->header.stamp = stamp;
        rgb->header.frame_id = color_frame_;
        rgb->format = "jpeg";
        const auto *jpeg = reinterpret_cast<const uint8_t *>(pair->color->getData());
        rgb->data.assign(jpeg, jpeg + color_size);

        auto depth = std::make_unique<sensor_msgs::msg::Image>();
        depth->header.stamp = stamp;
        depth->header.frame_id = depth_frame_;
        depth->width = depth_width_;
        depth->height = depth_height_;
        depth->encoding = "16UC1";
        depth->is_bigendian = false;
        depth->step = depth_width_ * 2;
        const auto *data = reinterpret_cast<const uint8_t *>(pair->depth->getData());
        depth->data.resize(depth_bytes);
        for (std::size_t index = 0; index < depth_bytes; index += 2) {
            const uint16_t raw = data[index] | (static_cast<uint16_t>(data[index + 1]) << 8);
            const double mm = raw * static_cast<double>(scale);
            const uint16_t value = raw != 65535 && mm >= 0.5 && mm < 65534.5 ? std::lround(mm) : 0;
            depth->data[index] = static_cast<uint8_t>(value);
            depth->data[index + 1] = static_cast<uint8_t>(value >> 8);
        }
        color_pub_->publish(std::move(rgb));
        depth_pub_->publish(std::move(depth));
        last_pair_ = std::chrono::steady_clock::now();
    }

    ob::Context context_;
    std::shared_ptr<ob::Device> device_;
    std::shared_ptr<ob::Sensor> color_sensor_, depth_sensor_;
    std::shared_ptr<ob::VideoStreamProfile> color_profile_, depth_profile_;
    bool color_started_ = false, depth_started_ = false;
    std::string color_frame_, depth_frame_;
    uint32_t depth_width_ = 848, depth_height_ = 480;
    rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr color_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr depth_pub_;
    rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr color_info_pub_, depth_info_pub_;
    std::unique_ptr<tf2_ros::StaticTransformBroadcaster> broadcaster_;
    rclcpp::TimerBase::SharedPtr timer_;
    std::mutex mutex_;
    std::deque<std::shared_ptr<ob::Frame>> colors_, depths_;
    std::deque<Pair> pending_;
    uint64_t last_color_us_ = 0, last_depth_us_ = 0;
    bool timing_failed_ = false;
    std::optional<uint64_t> origin_us_;
    rclcpp::Time origin_ros_;
    std::chrono::steady_clock::time_point last_pair_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    int status = 0;
    try { rclcpp::spin(std::make_shared<RgbdCamera>()); }
    catch (const std::exception &error) {
        RCLCPP_ERROR(rclcpp::get_logger("rgbd_camera"), "%s", error.what());
        status = 1;
    }
    if (rclcpp::ok()) rclcpp::shutdown();
    return status;
}
