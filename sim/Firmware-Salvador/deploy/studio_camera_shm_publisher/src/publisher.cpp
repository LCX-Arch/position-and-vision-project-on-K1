#include <fcntl.h>
#include <semaphore.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstring>
#include <iostream>
#include <memory>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <booster_msgs/msg/rpc_req_msg.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/header.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>
#include <booster_interface/msg/low_state.hpp>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "drobotics_shm_publisher/shm_util.h"
#include "ipc/booster_detection_shm.h"
#include "ipc/booster_motion_shm.h"
#include "ipc/booster_sensor_shm.h"

namespace {
constexpr int kImageWidth = 544;
constexpr int kImageHeight = 448;
constexpr uint64_t kCameraCaptureLatencyNs = 100'000'000ULL;

uint64_t arrival_time_ns() {
    return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                         std::chrono::system_clock::now().time_since_epoch())
                                         .count());
}

class ShmWriter {
public:
    ShmWriter(const std::string& shm_name, const std::string& sem_name, size_t size)
        : shm_name_(shm_name), sem_name_(sem_name), size_(size) {
        shm_fd_ = shm_open(shm_name_.c_str(), O_CREAT | O_RDWR, 0666);
        if (shm_fd_ == -1) {
            throw std::runtime_error("shm_open failed: " + std::string(strerror(errno)));
        }
        if (ftruncate(shm_fd_, size_) == -1) {
            close(shm_fd_);
            shm_unlink(shm_name_.c_str());
            throw std::runtime_error("ftruncate failed: " + std::string(strerror(errno)));
        }

        ptr_ = mmap(0, size_, PROT_WRITE, MAP_SHARED, shm_fd_, 0);
        if (ptr_ == MAP_FAILED) {
            close(shm_fd_);
            shm_unlink(shm_name_.c_str());
            throw std::runtime_error("mmap failed: " + std::string(strerror(errno)));
        }

        sem_ = sem_open(sem_name_.c_str(), O_CREAT, 0666, 0);
        if (sem_ == SEM_FAILED) {
            munmap(ptr_, size_);
            close(shm_fd_);
            shm_unlink(shm_name_.c_str());
            throw std::runtime_error("sem_open failed: " + std::string(strerror(errno)));
        }
    }

    ~ShmWriter() {
        if (ptr_ != MAP_FAILED)
            munmap(ptr_, size_);
        if (shm_fd_ != -1)
            close(shm_fd_);
        shm_unlink(shm_name_.c_str());
        if (sem_ != SEM_FAILED) {
            sem_close(sem_);
            sem_unlink(sem_name_.c_str());
        }
    }

    void write(uint64_t stamp_ns, const std::string& encoding, uint32_t step,
               const uint8_t* data, size_t data_size) {
        if (!ptr_)
            return;

        size_t encoding_len = encoding.length() + 1;
        size_t header_size = sizeof(booster_camera::ShmHeader) + encoding_len;
        if (header_size + data_size > size_) {
            RCLCPP_ERROR(rclcpp::get_logger("studio_shm_publisher"),
                         "Image data exceeds shared memory size!");
            return;
        }

        auto* shm_header = static_cast<booster_camera::ShmHeader*>(ptr_);
        shm_header->timestamp_sec = stamp_ns / 1'000'000'000ULL;
        shm_header->timestamp_nanosec = stamp_ns % 1'000'000'000ULL;
        shm_header->width = kImageWidth;
        shm_header->height = kImageHeight;
        shm_header->step = step;
        shm_header->encoding_len = encoding_len;

        char* encoding_ptr = shm_header->encoding;
        memcpy(encoding_ptr, encoding.c_str(), encoding_len);
        uint8_t* data_ptr = reinterpret_cast<uint8_t*>(encoding_ptr + encoding_len);
        memcpy(data_ptr, data, data_size);
        sem_post(sem_);
    }

private:
    std::string shm_name_;
    std::string sem_name_;
    size_t size_;
    int shm_fd_ = -1;
    void* ptr_ = nullptr;
    sem_t* sem_ = SEM_FAILED;
};

class DepthPublisher : public rclcpp::Node {
public:
    DepthPublisher()
        : Node("studio_depth_shm_publisher"),
          writer_(booster_camera::DEPTH_SHM_NAME, booster_camera::DEPTH_SEM_NAME,
                  sizeof(booster_camera::ShmHeader) + 7 + kImageWidth * kImageHeight * 2) {
        subscription_ = create_subscription<sensor_msgs::msg::Image>(
                "/rgbd_camera/depth/image_raw", rclcpp::QoS(rclcpp::KeepLast(1)),
                [this](const sensor_msgs::msg::Image::SharedPtr msg) {
                    const uint64_t stamp_ns = arrival_time_ns() - kCameraCaptureLatencyNs;
                    cv::Mat input(msg->height, msg->width, CV_16UC1, msg->data.data());
                    cv::Mat resized;
                    cv::resize(input, resized, cv::Size(kImageWidth, kImageHeight), 0, 0,
                               cv::INTER_NEAREST);
                    writer_.write(stamp_ns, "mono16", resized.step, resized.data,
                                  resized.total() * resized.elemSize());
                });
        RCLCPP_INFO(get_logger(), "Depth SHM writer created for /rgbd_camera/depth/image_raw");
    }

private:
    ShmWriter writer_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr subscription_;
};

class RgbPublisher : public rclcpp::Node {
public:
    RgbPublisher()
        : Node("studio_rgb_shm_publisher"),
          writer_(booster_camera::RGB_SHM_NAME, booster_camera::RGB_SEM_NAME,
                  sizeof(booster_camera::ShmHeader) + 5 + kImageWidth * kImageHeight * 3 / 2) {
        subscription_ = create_subscription<sensor_msgs::msg::CompressedImage>(
                "/rgbd_camera/rgb/image_compressed", rclcpp::QoS(rclcpp::KeepLast(1)),
                [this](const sensor_msgs::msg::CompressedImage::SharedPtr msg) {
                    const uint64_t stamp_ns = arrival_time_ns() - kCameraCaptureLatencyNs;
                    cv::Mat bgr = cv::imdecode(msg->data, cv::IMREAD_REDUCED_COLOR_2);
                    if (bgr.empty()) {
                        RCLCPP_WARN(get_logger(), "Failed to decode RGB JPEG frame");
                        return;
                    }
                    cv::Mat resized;
                    cv::resize(bgr, resized, cv::Size(kImageWidth, kImageHeight));
                    cv::Mat i420;
                    cv::cvtColor(resized, i420, cv::COLOR_BGR2YUV_I420);
                    cv::Mat nv12(kImageHeight * 3 / 2, kImageWidth, CV_8UC1);
                    const size_t y_size = kImageWidth * kImageHeight;
                    const size_t chroma_size = y_size / 4;
                    memcpy(nv12.data, i420.data, y_size);
                    for (size_t i = 0; i < chroma_size; ++i) {
                        nv12.data[y_size + i * 2] = i420.data[y_size + i];
                        nv12.data[y_size + i * 2 + 1] = i420.data[y_size + chroma_size + i];
                    }
                    writer_.write(stamp_ns, "nv12", nv12.step, nv12.data, nv12.total());
                });
        RCLCPP_INFO(get_logger(), "RGB SHM writer created for /rgbd_camera/rgb/image_compressed");
    }

private:
    ShmWriter writer_;
    rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr subscription_;
};
class DetectionPublisher : public rclcpp::Node {
public:
    DetectionPublisher() : Node("studio_detection_shm_publisher") {
        shm_fd_ = shm_open(booster_detection::SHM_NAME, O_CREAT | O_RDWR, 0666);
        if (shm_fd_ == -1) {
            throw std::runtime_error("detection shm_open failed");
        }
        if (ftruncate(shm_fd_, sizeof(booster_detection::DetectionFrame)) == -1) {
            close(shm_fd_);
            throw std::runtime_error("detection ftruncate failed");
        }
        ptr_ = mmap(0, sizeof(booster_detection::DetectionFrame), PROT_WRITE, MAP_SHARED, shm_fd_, 0);
        if (ptr_ == MAP_FAILED) {
            close(shm_fd_);
            throw std::runtime_error("detection mmap failed");
        }
        sem_ = sem_open(booster_detection::SEM_NAME, O_CREAT, 0666, 0);
        if (sem_ == SEM_FAILED) {
            munmap(ptr_, sizeof(booster_detection::DetectionFrame));
            close(shm_fd_);
            throw std::runtime_error("detection sem_open failed");
        }

        subscription_ = create_subscription<vision_msgs::msg::Detection2DArray>(
                "/soccer/sim/vision/detections", rclcpp::QoS(rclcpp::KeepLast(1)),
                [this](const vision_msgs::msg::Detection2DArray::SharedPtr msg) {
                    booster_detection::DetectionFrame frame{};
                    frame.timestamp_sec = msg->header.stamp.sec;
                    frame.timestamp_nanosec = msg->header.stamp.nanosec;
                    for (const auto& detection : msg->detections) {
                        if (detection.results.empty() ||
                            frame.count >= booster_detection::MAX_DETECTIONS) {
                            continue;
                        }
                        auto& item = frame.items[frame.count++];
                        const auto& result = detection.results.front();
                        const auto& class_id = result.hypothesis.class_id;
                        std::strncpy(item.class_id, class_id.c_str(), sizeof(item.class_id) - 1);
                        item.confidence = result.hypothesis.score;
                        item.center_x = detection.bbox.center.position.x;
                        item.center_y = detection.bbox.center.position.y;
                        item.size_x = detection.bbox.size_x;
                        item.size_y = detection.bbox.size_y;
                    }
                    std::memcpy(ptr_, &frame, sizeof(frame));
                    sem_post(sem_);
                });
        RCLCPP_INFO(get_logger(), "Detection SHM writer created for /soccer/sim/vision/detections");
    }

    ~DetectionPublisher() {
        if (ptr_ != MAP_FAILED) {
            munmap(ptr_, sizeof(booster_detection::DetectionFrame));
        }
        if (shm_fd_ != -1) {
            close(shm_fd_);
        }
        if (sem_ != SEM_FAILED) {
            sem_close(sem_);
        }
        shm_unlink(booster_detection::SHM_NAME);
        sem_unlink(booster_detection::SEM_NAME);
    }

private:
    int shm_fd_ = -1;
    void* ptr_ = MAP_FAILED;
    sem_t* sem_ = SEM_FAILED;
    rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr subscription_;
};
class LowStatePublisher : public rclcpp::Node {
public:
    LowStatePublisher() : Node("studio_low_state_shm_publisher") {
        shm_fd_ = shm_open(booster_sensor::SHM_NAME, O_CREAT | O_RDWR, 0666);
        if (shm_fd_ == -1) {
            throw std::runtime_error("sensor shm_open failed");
        }
        if (ftruncate(shm_fd_, sizeof(booster_sensor::SensorFrame)) == -1) {
            close(shm_fd_);
            throw std::runtime_error("sensor ftruncate failed");
        }
        ptr_ = mmap(0, sizeof(booster_sensor::SensorFrame), PROT_WRITE, MAP_SHARED, shm_fd_, 0);
        if (ptr_ == MAP_FAILED) {
            close(shm_fd_);
            throw std::runtime_error("sensor mmap failed");
        }
        sem_ = sem_open(booster_sensor::SEM_NAME, O_CREAT, 0666, 0);
        if (sem_ == SEM_FAILED) {
            munmap(ptr_, sizeof(booster_sensor::SensorFrame));
            close(shm_fd_);
            throw std::runtime_error("sensor sem_open failed");
        }

        subscription_ = create_subscription<booster_interface::msg::LowState>(
                "/low_state", rclcpp::QoS(rclcpp::KeepLast(1)),
                [this](const booster_interface::msg::LowState::SharedPtr msg) {
                    booster_sensor::SensorFrame frame{};
                    const uint64_t stamp = arrival_time_ns();
                    frame.timestamp_sec = stamp / 1'000'000'000ULL;
                    frame.timestamp_nanosec = stamp % 1'000'000'000ULL;
                    for (int i = 0; i < 3; ++i) {
                        frame.gyro[i] = msg->imu_state.gyro[i];
                        frame.rpy[i] = msg->imu_state.rpy[i];
                        frame.acc[i] = msg->imu_state.acc[i];
                    }
                    for (uint32_t i = 0; i < booster_sensor::JOINT_COUNT; ++i) {
                        if (i < msg->motor_state_parallel.size()) {
                            auto& target = frame.parallel[i];
                            const auto& source = msg->motor_state_parallel[i];
                            target.q = source.q;
                            target.dq = source.dq;
                            target.ddq = source.ddq;
                            target.tau_est = source.tau_est;
                        }
                        if (i < msg->motor_state_serial.size()) {
                            auto& target = frame.serial[i];
                            const auto& source = msg->motor_state_serial[i];
                            target.q = source.q;
                            target.dq = source.dq;
                            target.ddq = source.ddq;
                            target.tau_est = source.tau_est;
                        }
                    }
                    std::memcpy(ptr_, &frame, sizeof(frame));
                    sem_post(sem_);
                });
        RCLCPP_INFO(get_logger(), "LowState SHM writer created for /low_state");
    }

    ~LowStatePublisher() {
        if (ptr_ != MAP_FAILED) {
            munmap(ptr_, sizeof(booster_sensor::SensorFrame));
        }
        if (shm_fd_ != -1) {
            close(shm_fd_);
        }
        if (sem_ != SEM_FAILED) {
            sem_close(sem_);
        }
        shm_unlink(booster_sensor::SHM_NAME);
        sem_unlink(booster_sensor::SEM_NAME);
    }

private:
    int shm_fd_ = -1;
    void* ptr_ = MAP_FAILED;
    sem_t* sem_ = SEM_FAILED;
    rclcpp::Subscription<booster_interface::msg::LowState>::SharedPtr subscription_;
};
class MotionPublisher : public rclcpp::Node {
public:
    MotionPublisher() : Node("studio_motion_publisher") {
        publisher_ = create_publisher<booster_msgs::msg::RpcReqMsg>(
                "/LocoApiTopicReq", rclcpp::QoS(rclcpp::KeepLast(10)));
        shm_fd_ = shm_open(booster_motion::SHM_NAME, O_CREAT | O_RDWR, 0666);
        if (shm_fd_ == -1) {
            throw std::runtime_error("motion shm_open failed");
        }
        if (ftruncate(shm_fd_, sizeof(booster_motion::MotionFrame)) == -1) {
            close(shm_fd_);
            throw std::runtime_error("motion ftruncate failed");
        }
        ptr_ = mmap(0, sizeof(booster_motion::MotionFrame), PROT_WRITE, MAP_SHARED, shm_fd_, 0);
        if (ptr_ == MAP_FAILED) {
            close(shm_fd_);
            throw std::runtime_error("motion mmap failed");
        }
        sem_ = sem_open(booster_motion::SEM_NAME, O_CREAT, 0666, 0);
        if (sem_ == SEM_FAILED) {
            munmap(ptr_, sizeof(booster_motion::MotionFrame));
            close(shm_fd_);
            throw std::runtime_error("motion sem_open failed");
        }
        worker_ = std::thread([this] { run(); });
        RCLCPP_INFO(get_logger(), "Motion publisher created for /LocoApiTopicReq");
    }

    ~MotionPublisher() {
        running_ = false;
        if (sem_ != SEM_FAILED) {
            sem_post(sem_);
        }
        if (worker_.joinable()) {
            worker_.join();
        }
        if (ptr_ != MAP_FAILED) {
            munmap(ptr_, sizeof(booster_motion::MotionFrame));
        }
        if (shm_fd_ != -1) {
            close(shm_fd_);
        }
        if (sem_ != SEM_FAILED) {
            sem_close(sem_);
        }
        shm_unlink(booster_motion::SHM_NAME);
        sem_unlink(booster_motion::SEM_NAME);
    }

private:
    void run() {
        while (running_) {
            if (sem_wait(sem_) == -1 && errno == EINTR) {
                continue;
            }
            if (!running_) {
                break;
            }
            booster_motion::MotionFrame frame{};
            std::memcpy(&frame, ptr_, sizeof(frame));
            auto* shm = static_cast<booster_motion::MotionFrame*>(ptr_);
            shm->ack_sequence = frame.sequence;

            booster_msgs::msg::RpcReqMsg msg;
            msg.uuid = std::to_string(frame.sequence);
            msg.header = "{\"api_id\":" + std::to_string(frame.api_id) + "}";
            switch (frame.api_id) {
                case booster_motion::MOVE:
                    msg.body = "{\"vx\":" + std::to_string(frame.params[0]) +
                               ",\"vy\":" + std::to_string(frame.params[1]) +
                               ",\"vyaw\":" + std::to_string(frame.params[2]) + "}";
                    break;
                case booster_motion::ROTATE_HEAD:
                    msg.body = "{\"pitch\":" + std::to_string(frame.params[0]) +
                               ",\"yaw\":" + std::to_string(frame.params[1]) + "}";
                    break;
                case booster_motion::CHANGE_MODE:
                    msg.body = "{\"mode\":" +
                               std::to_string(static_cast<int>(frame.params[0])) + "}";
                    break;
                case booster_motion::GET_UP:
                    msg.body = "{}";
                    break;
                default:
                    continue;
            }
            publisher_->publish(msg);
        }
    }

    int shm_fd_ = -1;
    void* ptr_ = MAP_FAILED;
    sem_t* sem_ = SEM_FAILED;
    bool running_ = true;
    std::thread worker_;
    rclcpp::Publisher<booster_msgs::msg::RpcReqMsg>::SharedPtr publisher_;
};
}  // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto depth_publisher = std::make_shared<DepthPublisher>();
    auto rgb_publisher = std::make_shared<RgbPublisher>();
    auto detection_publisher = std::make_shared<DetectionPublisher>();
    auto low_state_publisher = std::make_shared<LowStatePublisher>();
    auto motion_publisher = std::make_shared<MotionPublisher>();

    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(depth_publisher);
    executor.add_node(rgb_publisher);
    executor.add_node(detection_publisher);
    executor.add_node(low_state_publisher);
    executor.add_node(motion_publisher);
    executor.spin();

    rclcpp::shutdown();
    return 0;
}
