// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 hudiwens
//
// The part of the ROS 1 API that Coco-LIC uses, on top of ROS 2. The sources of Coco-LIC are compiled without changes: the
// build makes a header for every ROS 1 header that they include (ros/ros.h, sensor_msgs/Imu.h, ...), which includes this file.
//
// - The messages are plain structs with the members of ROS 1. They are converted to those of ROS 2 when they are published
//   and from those of ROS 2 when they are read from a bag.
// - The four topics for Gaussian-LIC are also written into the bag given by the parameter "recording", so that no message can
//   get lost.
// - The messages of the Livox drivers are read without their packages, which define the same message under different names.
// - Not supported: the messages defined by Coco-LIC itself, which only its viewers used.
#pragma once

#include <array>
#include <atomic>
#include <cassert>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include <boost/filesystem.hpp>  // Coco-LIC gets it from the headers of ROS 1
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <pcl/PCLPointCloud2.h>
#include <pcl/conversions.h>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_cpp/writer.hpp>
#include <rosbag2_storage/storage_filter.hpp>
#include <rosbag2_storage/storage_options.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

// ---------------------------------------------------------------------------------------------------------- time, messages

namespace ros
{

// The conversions from and to seconds round like those of ROS 1.
struct Duration
{
    std::int64_t ns = 0;

    Duration() = default;
    explicit Duration(double seconds)
    {
        const std::int64_t whole = static_cast<std::int64_t>(std::floor(seconds));
        ns = whole * 1000000000 + std::llround((seconds - static_cast<double>(whole)) * 1e9);
    }
    double toSec() const
    {
        const std::int64_t whole = (ns >= 0 ? ns : ns - 999999999) / 1000000000;
        return static_cast<double>(whole) + 1e-9 * static_cast<double>(ns - whole * 1000000000);
    }
};

struct Time
{
    std::uint32_t sec = 0, nsec = 0;

    Time() = default;
    Time(std::uint32_t seconds, std::uint32_t nanoseconds) : sec(seconds), nsec(nanoseconds) {}

    static Time now()
    {
        return Time().fromNSec(std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count());
    }
    double toSec() const { return static_cast<double>(sec) + 1e-9 * static_cast<double>(nsec); }
    std::uint64_t toNSec() const { return static_cast<std::uint64_t>(sec) * 1000000000ull + nsec; }
    Time& fromNSec(std::uint64_t ns)
    {
        sec = static_cast<std::uint32_t>(ns / 1000000000ull);
        nsec = static_cast<std::uint32_t>(ns % 1000000000ull);
        return *this;
    }
    Time& fromSec(double seconds) { return fromNSec(static_cast<std::uint64_t>(Duration(seconds).ns)); }
    Time& operator+=(const Duration& d) { return fromNSec(toNSec() + d.ns); }
    Time operator+(const Duration& d) const { return Time(*this) += d; }
    Duration operator-(const Time& other) const
    {
        Duration d;
        d.ns = static_cast<std::int64_t>(toNSec()) - static_cast<std::int64_t>(other.toNSec());
        return d;
    }
};

}  // namespace ros

#define ROS1_COMPAT_POINTERS(Message)            \
    using Ptr = std::shared_ptr<Message>;        \
    using ConstPtr = std::shared_ptr<const Message>;

namespace std_msgs
{
struct Header { std::uint32_t seq = 0; ros::Time stamp; std::string frame_id; };
}  // namespace std_msgs

namespace geometry_msgs
{
struct Vector3 { double x = 0, y = 0, z = 0; };
struct Point { double x = 0, y = 0, z = 0; };
struct Quaternion { double x = 0, y = 0, z = 0, w = 0; };
struct Pose { Point position; Quaternion orientation; };
struct PoseStamped { std_msgs::Header header; Pose pose; ROS1_COMPAT_POINTERS(PoseStamped) };
struct PoseWithCovariance { Pose pose; };
}  // namespace geometry_msgs

namespace nav_msgs
{
struct Path { std_msgs::Header header; std::vector<geometry_msgs::PoseStamped> poses; };
struct Odometry { std_msgs::Header header; std::string child_frame_id; geometry_msgs::PoseWithCovariance pose; };
}  // namespace nav_msgs

namespace sensor_msgs
{

struct Imu
{
    std_msgs::Header header;
    geometry_msgs::Quaternion orientation;
    geometry_msgs::Vector3 angular_velocity, linear_acceleration;
    ROS1_COMPAT_POINTERS(Imu)
};
using ImuConstPtr = Imu::ConstPtr;

struct Image
{
    std_msgs::Header header;
    std::uint32_t height = 0, width = 0;
    std::string encoding;
    std::uint8_t is_bigendian = 0;
    std::uint32_t step = 0;
    std::vector<std::uint8_t> data;
    ROS1_COMPAT_POINTERS(Image)
};
using ImagePtr = Image::Ptr;
using ImageConstPtr = Image::ConstPtr;

struct CompressedImage
{
    std_msgs::Header header;
    std::string format;
    std::vector<std::uint8_t> data;
    ROS1_COMPAT_POINTERS(CompressedImage)
};
using CompressedImageConstPtr = CompressedImage::ConstPtr;

struct PointField { std::string name; std::uint32_t offset = 0; std::uint8_t datatype = 0; std::uint32_t count = 0; };

struct PointCloud2
{
    std_msgs::Header header;
    std::uint32_t height = 0, width = 0;
    std::vector<PointField> fields;
    bool is_bigendian = false;
    std::uint32_t point_step = 0, row_step = 0;
    std::vector<std::uint8_t> data;
    bool is_dense = false;
    ROS1_COMPAT_POINTERS(PointCloud2)
};
using PointCloud2ConstPtr = PointCloud2::ConstPtr;

struct PointCloud { std_msgs::Header header; ROS1_COMPAT_POINTERS(PointCloud) };
using PointCloudConstPtr = PointCloud::ConstPtr;

namespace image_encodings
{
const std::string BGR8 = "bgr8", RGB8 = "rgb8", MONO8 = "mono8", BGRA8 = "bgra8", RGBA8 = "rgba8", TYPE_32FC1 = "32FC1";
}  // namespace image_encodings

}  // namespace sensor_msgs

namespace cocolic  // the messages of Coco-LIC
{
struct feature_cloud
{
    std_msgs::Header header;
    sensor_msgs::PointCloud2 full_cloud, corner_cloud, surface_cloud;
    ROS1_COMPAT_POINTERS(feature_cloud)
};
struct imu_array
{
    std_msgs::Header header;
    std::vector<double> timestamps;
    std::vector<geometry_msgs::Vector3> angular_velocities, linear_accelerations;
};
struct pose_array
{
    std_msgs::Header header;
    std::vector<double> timestamps;
    std::vector<geometry_msgs::Vector3> positions;
    std::vector<geometry_msgs::Quaternion> orientations;
};
}  // namespace cocolic

namespace livox_ros_driver
{
struct CustomPoint
{
    std::uint32_t offset_time = 0;
    float x = 0, y = 0, z = 0;
    std::uint8_t reflectivity = 0, tag = 0, line = 0;
};
struct CustomMsg
{
    std_msgs::Header header;
    std::uint64_t timebase = 0;
    std::uint32_t point_num = 0;
    std::uint8_t lidar_id = 0;
    std::array<std::uint8_t, 3> rsvd{};
    std::vector<CustomPoint> points;
    ROS1_COMPAT_POINTERS(CustomMsg)
};
}  // namespace livox_ros_driver

// --------------------------------------------------------------------------------------------------- cv_bridge and PCL

namespace cv_bridge
{

struct Exception : std::runtime_error { using std::runtime_error::runtime_error; };

struct CvImage
{
    std_msgs::Header header;
    std::string encoding;
    cv::Mat image;

    void toImageMsg(sensor_msgs::Image& message) const
    {
        message.header = header;
        message.height = image.rows;
        message.width = image.cols;
        message.encoding = encoding;
        message.is_bigendian = 0;
        message.step = static_cast<std::uint32_t>(image.cols * image.elemSize());
        message.data.resize(static_cast<std::size_t>(message.step) * message.height);
        for (int row = 0; row < image.rows; ++row)
            std::memcpy(message.data.data() + static_cast<std::size_t>(message.step) * row, image.ptr(row), message.step);
    }
    sensor_msgs::ImagePtr toImageMsg() const
    {
        auto message = std::make_shared<sensor_msgs::Image>();
        toImageMsg(*message);
        return message;
    }
};
using CvImagePtr = std::shared_ptr<CvImage>;

// Copies of 8-bit images in the order BGR; Coco-LIC does not ask for another one.
inline CvImagePtr toBgr(const std_msgs::Header& header, const cv::Mat& image, const std::string& from, const std::string& to)
{
    if (to != sensor_msgs::image_encodings::BGR8) throw Exception("unsupported conversion to " + to);
    auto result = std::make_shared<CvImage>();
    result->header = header;
    result->encoding = to;
    if (from == "bgr8" || from == "8UC3") result->image = image.clone();
    else if (from == "rgb8") cv::cvtColor(image, result->image, cv::COLOR_RGB2BGR);
    else if (from == "bgra8") cv::cvtColor(image, result->image, cv::COLOR_BGRA2BGR);
    else if (from == "rgba8") cv::cvtColor(image, result->image, cv::COLOR_RGBA2BGR);
    else if (from == "mono8" || from == "8UC1") cv::cvtColor(image, result->image, cv::COLOR_GRAY2BGR);
    else throw Exception("unsupported image encoding " + from);
    return result;
}

inline CvImagePtr toCvCopy(const sensor_msgs::ImageConstPtr& message, const std::string& encoding)
{
    const std::string& from = message->encoding;
    const int channels = from == "mono8" || from == "8UC1" ? 1 : from == "bgra8" || from == "rgba8" ? 4 : 3;
    if (message->step < message->width * channels ||
        message->data.size() < static_cast<std::size_t>(message->step) * message->height)
        throw Exception("the image is shorter than its header says");
    const cv::Mat image(message->height, message->width, CV_8UC(channels), const_cast<std::uint8_t*>(message->data.data()),
                        message->step);
    return toBgr(message->header, image, from, encoding);
}

inline CvImagePtr toCvCopy(const sensor_msgs::CompressedImageConstPtr& message, const std::string& encoding)
{
    const cv::Mat image = cv::imdecode(message->data, cv::IMREAD_UNCHANGED);
    return toBgr(message->header, image, image.channels() == 1 ? "mono8" : image.channels() == 4 ? "bgra8" : "bgr8", encoding);
}

}  // namespace cv_bridge

namespace pcl
{

template <typename Point>
void fromROSMsg(const sensor_msgs::PointCloud2& message, pcl::PointCloud<Point>& cloud)
{
    pcl::PCLPointCloud2 blob;
    blob.header.seq = message.header.seq;
    blob.header.stamp = message.header.stamp.toNSec() / 1000ull;
    blob.header.frame_id = message.header.frame_id;
    blob.height = message.height;
    blob.width = message.width;
    for (const auto& field : message.fields)
    {
        pcl::PCLPointField copy;
        copy.name = field.name;
        copy.offset = field.offset;
        copy.datatype = field.datatype;
        copy.count = field.count;
        blob.fields.push_back(copy);
    }
    blob.is_bigendian = message.is_bigendian;
    blob.point_step = message.point_step;
    blob.row_step = message.row_step;
    blob.data = message.data;
    blob.is_dense = message.is_dense;
    pcl::fromPCLPointCloud2(blob, cloud);
}

template <typename Point>
void toROSMsg(const pcl::PointCloud<Point>& cloud, sensor_msgs::PointCloud2& message)
{
    pcl::PCLPointCloud2 blob;
    pcl::toPCLPointCloud2(cloud, blob);
    message.header.seq = blob.header.seq;
    message.header.stamp.fromNSec(blob.header.stamp * 1000ull);
    message.header.frame_id = blob.header.frame_id;
    message.height = blob.height;
    message.width = blob.width;
    message.fields.clear();
    for (const auto& field : blob.fields) message.fields.push_back({field.name, field.offset, field.datatype, field.count});
    message.is_bigendian = blob.is_bigendian;
    message.point_step = blob.point_step;
    message.row_step = blob.row_step;
    message.data = std::move(blob.data);
    message.is_dense = blob.is_dense;
}

}  // namespace pcl

// ----------------------------------------------------------------------------------------- conversion from and to ROS 2

namespace ros1_compat
{

inline std_msgs::msg::Header toRos2(const std_msgs::Header& in)
{
    std_msgs::msg::Header out;
    out.stamp.sec = static_cast<std::int32_t>(in.stamp.sec);
    out.stamp.nanosec = in.stamp.nsec;
    out.frame_id = in.frame_id;
    return out;
}

inline geometry_msgs::msg::Pose toRos2(const geometry_msgs::Pose& in)
{
    geometry_msgs::msg::Pose out;
    out.position.x = in.position.x;
    out.position.y = in.position.y;
    out.position.z = in.position.z;
    out.orientation.x = in.orientation.x;
    out.orientation.y = in.orientation.y;
    out.orientation.z = in.orientation.z;
    out.orientation.w = in.orientation.w;
    return out;
}

inline geometry_msgs::msg::PoseStamped toRos2(const geometry_msgs::PoseStamped& in)
{
    geometry_msgs::msg::PoseStamped out;
    out.header = toRos2(in.header);
    out.pose = toRos2(in.pose);
    return out;
}

inline nav_msgs::msg::Path toRos2(const nav_msgs::Path& in)
{
    nav_msgs::msg::Path out;
    out.header = toRos2(in.header);
    for (const auto& pose : in.poses) out.poses.push_back(toRos2(pose));
    return out;
}

inline nav_msgs::msg::Odometry toRos2(const nav_msgs::Odometry& in)
{
    nav_msgs::msg::Odometry out;
    out.header = toRos2(in.header);
    out.child_frame_id = in.child_frame_id;
    out.pose.pose = toRos2(in.pose.pose);
    return out;
}

inline sensor_msgs::msg::Imu toRos2(const sensor_msgs::Imu& in)
{
    sensor_msgs::msg::Imu out;
    out.header = toRos2(in.header);
    out.orientation.x = in.orientation.x;
    out.orientation.y = in.orientation.y;
    out.orientation.z = in.orientation.z;
    out.orientation.w = in.orientation.w;
    out.angular_velocity.x = in.angular_velocity.x;
    out.angular_velocity.y = in.angular_velocity.y;
    out.angular_velocity.z = in.angular_velocity.z;
    out.linear_acceleration.x = in.linear_acceleration.x;
    out.linear_acceleration.y = in.linear_acceleration.y;
    out.linear_acceleration.z = in.linear_acceleration.z;
    return out;
}

inline sensor_msgs::msg::Image toRos2(const sensor_msgs::Image& in)
{
    sensor_msgs::msg::Image out;
    out.header = toRos2(in.header);
    out.height = in.height;
    out.width = in.width;
    out.encoding = in.encoding;
    out.is_bigendian = in.is_bigendian;
    out.step = in.step;
    out.data = in.data;
    return out;
}

inline sensor_msgs::msg::Image toRos2(const cv_bridge::CvImage& in) { return toRos2(*in.toImageMsg()); }

inline sensor_msgs::msg::CompressedImage toRos2(const sensor_msgs::CompressedImage& in)
{
    sensor_msgs::msg::CompressedImage out;
    out.header = toRos2(in.header);
    out.format = in.format;
    out.data = in.data;
    return out;
}

inline sensor_msgs::msg::PointCloud2 toRos2(const sensor_msgs::PointCloud2& in)
{
    sensor_msgs::msg::PointCloud2 out;
    out.header = toRos2(in.header);
    out.height = in.height;
    out.width = in.width;
    for (const auto& field : in.fields)
    {
        sensor_msgs::msg::PointField copy;
        copy.name = field.name;
        copy.offset = field.offset;
        copy.datatype = field.datatype;
        copy.count = field.count;
        out.fields.push_back(copy);
    }
    out.is_bigendian = in.is_bigendian;
    out.point_step = in.point_step;
    out.row_step = in.row_step;
    out.data = in.data;
    out.is_dense = in.is_dense;
    return out;
}

inline std_msgs::Header fromRos2(const std_msgs::msg::Header& in)
{
    std_msgs::Header out;
    out.stamp = ros::Time(static_cast<std::uint32_t>(in.stamp.sec), in.stamp.nanosec);
    out.frame_id = in.frame_id;
    return out;
}

inline void fromRos2(sensor_msgs::msg::Imu&& in, sensor_msgs::Imu& out)
{
    out.header = fromRos2(in.header);
    out.orientation = {in.orientation.x, in.orientation.y, in.orientation.z, in.orientation.w};
    out.angular_velocity = {in.angular_velocity.x, in.angular_velocity.y, in.angular_velocity.z};
    out.linear_acceleration = {in.linear_acceleration.x, in.linear_acceleration.y, in.linear_acceleration.z};
}

inline void fromRos2(sensor_msgs::msg::Image&& in, sensor_msgs::Image& out)
{
    out.header = fromRos2(in.header);
    out.height = in.height;
    out.width = in.width;
    out.encoding = in.encoding;
    out.is_bigendian = in.is_bigendian;
    out.step = in.step;
    out.data = std::move(in.data);
}

inline void fromRos2(sensor_msgs::msg::CompressedImage&& in, sensor_msgs::CompressedImage& out)
{
    out.header = fromRos2(in.header);
    out.format = in.format;
    out.data = std::move(in.data);
}

inline void fromRos2(sensor_msgs::msg::PointCloud2&& in, sensor_msgs::PointCloud2& out)
{
    out.header = fromRos2(in.header);
    out.height = in.height;
    out.width = in.width;
    for (const auto& field : in.fields) out.fields.push_back({field.name, field.offset, field.datatype, field.count});
    out.is_bigendian = in.is_bigendian;
    out.point_step = in.point_step;
    out.row_step = in.row_step;
    out.data = std::move(in.data);
    out.is_dense = in.is_dense;
}

// Reads CustomMsg of livox_ros_driver, livox_ros_driver2 or livox_interfaces, which have the same fields, from CDR.
inline void fromCdr(const rcutils_uint8_array_t& cdr, livox_ros_driver::CustomMsg& out)
{
    constexpr std::size_t header_size = 4;  // of CDR; the alignment counts from its end
    if (cdr.buffer_length < header_size || cdr.buffer[1] != 1) throw std::runtime_error("the Livox message is not little-endian CDR");
    const std::uint8_t* data = cdr.buffer + header_size;
    const std::size_t size = cdr.buffer_length - header_size;
    std::size_t position = 0;
    const auto skip = [&](std::size_t bytes, std::size_t alignment) {
        const std::size_t begin = (position + alignment - 1) / alignment * alignment;
        if (begin > size || bytes > size - begin) throw std::runtime_error("the Livox message is too short");
        position = begin + bytes;
        return data + begin;
    };
    const auto read = [&](auto& value) { std::memcpy(&value, skip(sizeof(value), sizeof(value)), sizeof(value)); };

    read(out.header.stamp.sec);
    read(out.header.stamp.nsec);
    std::uint32_t length = 0;
    read(length);
    const char* frame_id = reinterpret_cast<const char*>(skip(length, 1));
    out.header.frame_id.assign(frame_id, length > 0 ? length - 1 : 0);  // without the final zero
    read(out.timebase);
    read(out.point_num);
    read(out.lidar_id);
    for (auto& value : out.rsvd) read(value);
    read(length);
    if (length > size) throw std::runtime_error("the Livox message is too short");
    out.points.resize(length);
    for (auto& point : out.points)
    {
        read(point.offset_time);
        read(point.x);
        read(point.y);
        read(point.z);
        read(point.reflectivity);
        read(point.tag);
        read(point.line);
    }
}

// The message of ROS 2 that corresponds to a message of ROS 1, or void.
template <typename Message, typename = void>
struct Counterpart { using type = void; };
template <typename Message>
struct Counterpart<Message, std::void_t<decltype(toRos2(std::declval<const Message&>()))>>
{
    using type = decltype(toRos2(std::declval<const Message&>()));
};
template <typename Message>
using Ros2 = typename Counterpart<Message>::type;

// The node, and the bag into which the inputs of Gaussian-LIC are written.
struct Context
{
    std::shared_ptr<rclcpp::Node> node;
    std::atomic<bool> recording{false};

    static Context& instance()
    {
        static auto* context = new Context;  // never deleted: at the exit, the node would outlive the middleware
        return *context;
    }

    void open(int argc, char** argv, const std::string& name)
    {
        rclcpp::init(argc, argv);
        node = std::make_shared<rclcpp::Node>(name, rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
        std::string path;
        if (node->get_parameter("recording", path) && !path.empty())
        {
            writer_ = std::make_unique<rosbag2_cpp::Writer>();
            writer_->open(path);
            recording = true;
        }
    }

    bool records(const std::string& topic) const { return recording && recorded_topics_.count(topic); }

    template <typename Message>
    void record(const Message& message, const std::string& topic)
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        if (writer_) writer_->write(message, topic, rclcpp::Time(message.header.stamp));
    }

    void finishRecording()
    {
        recording = false;
        const std::lock_guard<std::mutex> lock(mutex_);
        writer_.reset();
    }

private:
    const std::set<std::string> recorded_topics_{"/image_for_gs", "/depth_for_gs", "/pose_for_gs", "/points_for_gs"};
    std::unique_ptr<rosbag2_cpp::Writer> writer_;
    std::mutex mutex_;
};

inline rclcpp::Logger logger()
{
    const auto& node = Context::instance().node;
    return node ? node->get_logger() : rclcpp::get_logger("coco_lic");
}

}  // namespace ros1_compat

#define ROS_INFO(...) RCLCPP_INFO(ros1_compat::logger(), __VA_ARGS__)
#define ROS_WARN(...) RCLCPP_WARN(ros1_compat::logger(), __VA_ARGS__)
#define ROS_ERROR(...) RCLCPP_ERROR(ros1_compat::logger(), __VA_ARGS__)
#define ROS_ASSERT(condition) assert(condition)

// --------------------------------------------------------------------------------------------------------- node and topics

namespace ros
{

inline void init(int argc, char** argv, const std::string& name) { ros1_compat::Context::instance().open(argc, argv, name); }
inline bool ok() { return rclcpp::ok(); }
inline void shutdown() { rclcpp::shutdown(); }
inline void spinOnce() {}  // there are no subscriptions

struct Subscriber {};

class Publisher
{
public:
    Publisher() = default;
    Publisher(std::string topic, rclcpp::PublisherBase::SharedPtr publisher)
        : topic_(std::move(topic)), publisher_(std::move(publisher)) {}

    std::uint32_t getNumSubscribers() const
    {
        return publisher_ ? static_cast<std::uint32_t>(publisher_->get_subscription_count()) : 0;
    }

    template <typename Message>
    void publish(const std::shared_ptr<Message>& message) const { publish(*message); }

    template <typename Message>
    void publish(const Message& message) const
    {
        using Ros2 = ros1_compat::Ros2<Message>;
        if constexpr (!std::is_void_v<Ros2>)
        {
            auto& context = ros1_compat::Context::instance();
            const bool record = context.records(topic_);
            if (!record && getNumSubscribers() == 0) return;
            auto converted = std::make_unique<Ros2>(ros1_compat::toRos2(message));
            if (record) context.record(*converted, topic_);
            const auto publisher = std::dynamic_pointer_cast<rclcpp::Publisher<Ros2>>(publisher_);
            if (publisher) publisher->publish(std::move(converted));
        }
    }

private:
    std::string topic_;
    rclcpp::PublisherBase::SharedPtr publisher_;
};

class NodeHandle
{
public:
    explicit NodeHandle(const std::string& = "") {}

    template <typename Message>
    Publisher advertise(const std::string& topic, std::uint32_t queue_size) const
    {
        using Ros2 = ros1_compat::Ros2<Message>;
        if constexpr (std::is_void_v<Ros2>) return Publisher();
        else return Publisher(topic, ros1_compat::Context::instance().node->create_publisher<Ros2>(
                                         topic, rclcpp::QoS(rclcpp::KeepLast(queue_size)).reliable()));
    }

    template <typename T>
    bool getParam(const std::string& name, T& value) const
    {
        return ros1_compat::Context::instance().node->get_parameter(name, value);
    }

    template <typename T>
    void param(const std::string& name, T& value, const T& fallback) const
    {
        if (!getParam(name, value)) value = fallback;
    }
};

}  // namespace ros

// ---------------------------------------------------------------------------------------------------------- transformations

namespace tf
{

inline void vectorEigenToMsg(const Eigen::Vector3d& in, geometry_msgs::Vector3& out) { out = {in.x(), in.y(), in.z()}; }
inline void pointEigenToMsg(const Eigen::Vector3d& in, geometry_msgs::Point& out) { out = {in.x(), in.y(), in.z()}; }
inline void quaternionEigenToMsg(const Eigen::Quaterniond& in, geometry_msgs::Quaternion& out)
{
    out = {in.x(), in.y(), in.z(), in.w()};
}

struct Vector3
{
    double x, y, z;
    Vector3(double x_, double y_, double z_) : x(x_), y(y_), z(z_) {}
};

struct Quaternion
{
    double x, y, z, w;
    Quaternion(double x_, double y_, double z_, double w_) : x(x_), y(y_), z(z_), w(w_) {}
};

struct Transform
{
    geometry_msgs::msg::Transform value;
    void setOrigin(const Vector3& t)
    {
        value.translation.x = t.x;
        value.translation.y = t.y;
        value.translation.z = t.z;
    }
    void setRotation(const Quaternion& q)
    {
        value.rotation.x = q.x;
        value.rotation.y = q.y;
        value.rotation.z = q.z;
        value.rotation.w = q.w;
    }
};

struct StampedTransform
{
    geometry_msgs::msg::TransformStamped value;
    StampedTransform(const Transform& transform, const ros::Time& stamp, const std::string& frame, const std::string& child)
    {
        std_msgs::Header header;
        header.stamp = stamp;
        header.frame_id = frame;
        value.header = ros1_compat::toRos2(header);
        value.child_frame_id = child;
        value.transform = transform.value;
    }
};

class TransformBroadcaster
{
public:
    void sendTransform(const StampedTransform& transform)
    {
        const auto& node = ros1_compat::Context::instance().node;
        if (!publisher_) publisher_ = node->create_publisher<tf2_msgs::msg::TFMessage>("/tf", rclcpp::QoS(100));
        tf2_msgs::msg::TFMessage message;
        message.transforms.push_back(transform.value);
        publisher_->publish(message);
    }

private:
    std::shared_ptr<rclcpp::Publisher<tf2_msgs::msg::TFMessage>> publisher_;
};

}  // namespace tf

// --------------------------------------------------------------------------------------------------------------------- bags

namespace rosbag
{

namespace bagmode
{
enum BagMode { Write = 1, Read = 2, Append = 4 };
}  // namespace bagmode

struct Bag
{
    std::string path;
    void open(const std::string& bag_path, std::uint32_t) { path = bag_path; }
};

struct TopicQuery
{
    std::vector<std::string> topics;
    explicit TopicQuery(const std::vector<std::string>& names) : topics(names) {}
};

class MessageInstance
{
public:
    const std::string& getTopic() const { return message_->topic_name; }
    ros::Time getTime() const { return ros::Time().fromNSec(message_->recv_timestamp); }
    std::string getDataType() const  // in the notation of ROS 1, for example sensor_msgs/Imu
    {
        const auto middle = type_.find("/msg/");
        return middle == std::string::npos ? type_ : type_.substr(0, middle) + type_.substr(middle + 4);
    }

    template <typename Message>
    bool isType() const
    {
        using Ros2 = ros1_compat::Ros2<Message>;
        if constexpr (std::is_same_v<Message, livox_ros_driver::CustomMsg>)
            return type_.rfind("livox", 0) == 0 && getDataType().substr(getDataType().find('/')) == "/CustomMsg";
        else if constexpr (std::is_void_v<Ros2>) return false;
        else return type_ == rosidl_generator_traits::name<Ros2>();
    }

    template <typename Message>
    std::shared_ptr<Message> instantiate() const
    {
        using Ros2 = ros1_compat::Ros2<Message>;
        if (!isType<Message>()) throw std::runtime_error("cannot read " + getTopic() + " of type " + type_);
        auto result = std::make_shared<Message>();
        if constexpr (std::is_same_v<Message, livox_ros_driver::CustomMsg>)
            ros1_compat::fromCdr(*message_->serialized_data, *result);
        else if constexpr (!std::is_void_v<Ros2>)
        {
            Ros2 converted;
            const rclcpp::SerializedMessage serialized(*message_->serialized_data);
            rclcpp::Serialization<Ros2>().deserialize_message(&serialized, &converted);
            ros1_compat::fromRos2(std::move(converted), *result);
        }
        return result;
    }

private:
    friend class View;
    std::shared_ptr<rosbag2_storage::SerializedBagMessage> message_;
    std::string type_;
};

// One pass over the messages of a bag in the order of their record times.
class View
{
public:
    void addQuery(const Bag& bag) { open(bag); }

    void addQuery(const Bag& bag, const TopicQuery& query, const ros::Time& start, const ros::Time& end)
    {
        open(bag);
        end_ns_ = static_cast<std::int64_t>(end.toNSec());
        rosbag2_storage::StorageFilter filter;
        filter.topics = query.topics;
        reader_->set_filter(filter);
        reader_->seek(static_cast<rcutils_time_point_value_t>(start.toNSec()));
        advance();
    }

    ros::Time getBeginTime() const { return ros::Time().fromNSec(begin_ns_); }
    ros::Time getEndTime() const { return ros::Time().fromNSec(end_ns_); }
    std::uint32_t size() const { return current_.message_ ? 1 : 0; }  // Coco-LIC only asks whether there are messages

    class iterator
    {
    public:
        iterator() = default;
        explicit iterator(View* view) : view_(view) {}
        const MessageInstance& operator*() const { return view_->current_; }
        void operator++(int) { view_->advance(); }
        bool operator==(const iterator& other) const { return finished() == other.finished(); }

    private:
        bool finished() const { return !view_ || !view_->current_.message_; }
        View* view_ = nullptr;
    };
    iterator begin() { return iterator(this); }
    iterator end() { return iterator(); }

private:
    void open(const Bag& bag)
    {
        reader_ = std::make_unique<rosbag2_cpp::Reader>();
        reader_->open(bag.path);
        const auto& metadata = reader_->get_metadata();
        begin_ns_ = metadata.starting_time.time_since_epoch().count();
        end_ns_ = begin_ns_ + metadata.duration.count();
        for (const auto& topic : reader_->get_all_topics_and_types()) types_[topic.name] = topic.type;
    }

    void advance()
    {
        current_.message_.reset();
        if (!reader_->has_next()) return;
        auto message = reader_->read_next();
        if (message->recv_timestamp > end_ns_) return;
        current_.type_ = types_[message->topic_name];
        current_.message_ = std::move(message);
    }

    std::unique_ptr<rosbag2_cpp::Reader> reader_;
    std::map<std::string, std::string> types_;
    std::int64_t begin_ns_ = 0, end_ns_ = 0;
    MessageInstance current_;
};

}  // namespace rosbag
