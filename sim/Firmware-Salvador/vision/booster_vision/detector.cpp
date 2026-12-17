#include "detector.h"

#include <fcntl.h>
#include <semaphore.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <cmath>
#include <cstring>
#include <stdexcept>
#include <filesystem>

#if defined(SIMULATION_MODE) && !defined(STUDIO_SIM_CAMERA)
#include "ipc/booster_detection_shm.h"
#endif

#if defined(DETECTOR_BACKEND_ORT)
#include "ort/impl.h"
#elif defined(TRT_6_0)
#include "trt_6.0/impl.h"
#elif defined(TRT_6_2)
#include "trt_6.2/impl.h"
#endif

#include "config.h"

namespace booster_vision {

const std::vector<std::string> YoloV8Detector::kClassLabels{"Ball", "Goalpost", "Person", "LCross",
                                                            "TCross", "XCross", "PenaltyPoint", "Opponent", "BRMarker"};

#if defined(SIMULATION_MODE) && !defined(STUDIO_SIM_CAMERA)
namespace {
class SharedMemoryYoloV8Detector final : public YoloV8Detector {
public:
    SharedMemoryYoloV8Detector() : YoloV8Detector("", 0.f) {}

    ~SharedMemoryYoloV8Detector() override {
        if (ptr_ != MAP_FAILED) {
            munmap(ptr_, sizeof(booster_detection::DetectionFrame));
        }
        if (fd_ != -1) {
            close(fd_);
        }
        if (sem_ != SEM_FAILED) {
            sem_close(sem_);
        }
    }

    std::vector<DetectionRes> Inference(const cv::Mat&) override {
        const auto detections = read_detections();
        std::vector<DetectionRes> result;
        for (const auto* group : {&detections.ball, &detections.goalpost, &detections.person,
                                  &detections.lcross, &detections.tcross, &detections.xcross,
                                  &detections.penaltypoint, &detections.opponent,
                                  &detections.brmarker}) {
            result.insert(result.end(), group->begin(), group->end());
        }
        return result;
    }

    Detections proceed(uint8_t*) override {
        return read_detections();
    }

private:
    void connect() {
        if (ptr_ != MAP_FAILED) {
            return;
        }
        fd_ = shm_open(booster_detection::SHM_NAME, O_RDONLY, 0666);
        if (fd_ == -1) {
            return;
        }
        struct stat info {};
        if (fstat(fd_, &info) == -1 || info.st_size != sizeof(booster_detection::DetectionFrame)) {
            close(fd_);
            fd_ = -1;
            return;
        }
        ptr_ = mmap(0, sizeof(booster_detection::DetectionFrame), PROT_READ, MAP_SHARED, fd_, 0);
        if (ptr_ == MAP_FAILED) {
            close(fd_);
            fd_ = -1;
            return;
        }
        sem_ = sem_open(booster_detection::SEM_NAME, 0);
        if (sem_ == SEM_FAILED) {
            munmap(ptr_, sizeof(booster_detection::DetectionFrame));
            ptr_ = MAP_FAILED;
            close(fd_);
            fd_ = -1;
        }
    }

    Detections read_detections() {
        connect();
        if (ptr_ == MAP_FAILED || sem_ == SEM_FAILED) {
            return {};
        }

        booster_detection::DetectionFrame frame{};
        bool have_frame = false;
        while (sem_trywait(sem_) == 0) {
            std::memcpy(&frame, ptr_, sizeof(frame));
            have_frame = true;
        }
        if (!have_frame) {
            return {};
        }

        Detections result;
        constexpr float scale_x = 544.0f / 1280.0f;
        constexpr float scale_y = 448.0f / 720.0f;
        const uint32_t count = frame.count < booster_detection::MAX_DETECTIONS
                                       ? frame.count
                                       : booster_detection::MAX_DETECTIONS;
        for (uint32_t i = 0; i < count; ++i) {
            const auto& item = frame.items[i];
            DetectionRes detection;
            const int width = std::max(1, static_cast<int>(std::lround(item.size_x * scale_x)));
            const int height = std::max(1, static_cast<int>(std::lround(item.size_y * scale_y)));
            const int x = static_cast<int>(std::lround(
                    (item.center_x - item.size_x * 0.5f) * scale_x));
            const int y = static_cast<int>(std::lround(
                    (item.center_y - item.size_y * 0.5f) * scale_y));
            detection.bbox = cv::Rect(x, y, width, height);
            detection.center = {item.center_x * scale_x, item.center_y * scale_y};
            detection.confidence = item.confidence;
            detection.class_name = item.class_id;

            if (detection.class_name == "Ball") {
                result.ball.push_back(detection);
            } else if (detection.class_name == "Goalpost") {
                result.goalpost.push_back(detection);
            } else if (detection.class_name == "Person") {
                result.person.push_back(detection);
            } else if (detection.class_name == "LCross" || detection.class_name == "L_cross") {
                result.lcross.push_back(detection);
            } else if (detection.class_name == "TCross" || detection.class_name == "T_cross") {
                result.tcross.push_back(detection);
            } else if (detection.class_name == "XCross" || detection.class_name == "X_cross") {
                result.xcross.push_back(detection);
            } else if (detection.class_name == "PenaltyPoint" ||
                       detection.class_name == "Penalty_point") {
                result.penaltypoint.push_back(detection);
            } else if (detection.class_name == "Opponent") {
                result.opponent.push_back(detection);
            } else if (detection.class_name == "BRMarker") {
                result.brmarker.push_back(detection);
            }
        }
        return result;
    }

    int fd_ = -1;
    void* ptr_ = MAP_FAILED;
    sem_t* sem_ = SEM_FAILED;
};
}  // namespace
#endif

std::shared_ptr<YoloV8Detector> YoloV8Detector::CreateYoloV8Detector() {
#if defined(SIMULATION_MODE) && !defined(STUDIO_SIM_CAMERA)
    return std::make_shared<SharedMemoryYoloV8Detector>();
#else
    VisionConfig config;
    try {
        std::string model_path = config.detection_model.model_path;
        float conf_thresh = config.detection_model.confidence_threshold;

#if defined(DETECTOR_BACKEND_ORT)
        return std::shared_ptr<YoloV8Detector>(new YoloV8DetectorORT(model_path, conf_thresh));
#elif defined(TRT_6_0) || defined(TRT_6_2)
        return std::shared_ptr<YoloV8Detector>(new YoloV8DetectorTRT(model_path, conf_thresh));
#else
        std::cerr << "No detector backend compiled in" << std::endl;
        return nullptr;
#endif
    } catch (const std::exception &e) {
        std::cerr << e.what() << std::endl;
        return nullptr;
    }
#endif
}

}
