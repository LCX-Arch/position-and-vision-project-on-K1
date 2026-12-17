#include "camera.h"

#include <cstdlib>

#include "named_thread.h"
#include "pub_sub/camera_pub_sub.h"

#if defined(ZED2_CAMERA)

#include <zed2.h>

std::unique_ptr<htwk::Camera> htwk::choose_camera() {
    return htwk::Camera::create_camera<Zed2>();
}

#elif defined(REALSENSE_CAMERA)

#include <realsense.h>

std::unique_ptr<htwk::Camera> htwk::choose_camera() {
    return htwk::Camera::create_camera<Realsense>();
}

#elif defined(BOOSTER_CAMERA)

#include <booster_camera.h>

std::unique_ptr<htwk::Camera> htwk::choose_camera() {
    return htwk::Camera::create_camera<Booster_Camera>();
}

#elif defined(STUDIO_SIM_CAMERA)

#include <studio_sim_camera.h>

std::unique_ptr<htwk::Camera> htwk::choose_camera() {
    return htwk::Camera::create_camera<StudioSimCamera>();
}

#else
#error "No valid camera selected"

std::unique_ptr<htwk::Camera> htwk::choose_camera() {
    return nullptr;
}

#endif

void htwk::Camera::start() {
    running = true;
    connector->start();

    cam_thread = named_thread("cam-thread", [this]() {
        LOG_F(INFO, "cam-thread started, initializing");
        while (running) {
            publishFrame();
        }
    });
}

htwk::Camera::Camera(std::unique_ptr<CameraConnector> connector)
    : connector(std::move(connector)) {}

void htwk::Camera::stop() {
    connector->stop();
    running = false;
    // Join the capture thread: destroying a joinable std::thread calls
    // std::terminate (observed as SIGABRT on Ctrl+C).
    if (cam_thread.joinable()) {
        cam_thread.join();
    }
}

void htwk::Camera::publishFrame() {
    auto img = connector->get_image();

    if (!img) {
        return;
    }

    std::shared_ptr<IMUJointState> imu_joint_states;
#ifdef SIMULATION_MODE
    if (auto hist = imu_joint_history.get_nearest(img->timestamp_us)) {
        imu_joint_states = *hist;
    }
#endif
    if (!imu_joint_states) {
        imu_joint_states = imu_joint_states_subscriber.latest();
    }
    if (!imu_joint_states) {
        LOG_F(WARNING, "no imu joint states");
        return;
    }

    MotorState head_yaw = imu_joint_states->serial[static_cast<size_t>(JointIndex::kHeadYaw)];
    MotorState head_pitch = imu_joint_states->serial[static_cast<size_t>(JointIndex::kHeadPitch)];
#if defined(ROBOT_MODEL_K1)
#ifdef STUDIO_SIM_CAMERA
    // 0.465 + 0.02 (foot_height) + 0.31 (torso_length) + 0.108 (cam_neck.z) = 0.903 m
    // matches K1.xml standing camera height (~0.9034 m at head_pitch=0).
    static const float k1_leg_height = []() {
        const char* env = std::getenv("HYWK_K1_LEG_HEIGHT");
        return (env && *env) ? std::strtof(env, nullptr) : 0.465f;
    }();
#elif defined(SIMULATION_MODE)
    constexpr float k1_leg_height = 0.556f;
#else
    constexpr float k1_leg_height = 0.435f;
#endif
    img->cam_pose_ptr = std::make_shared<CamPose>(k1_leg_height, imu_joint_states->imu.toOld().gyr,
                                                  YawPitch(head_yaw.q, head_pitch.q), img->HEIGHT,
                                                  img->fx, img->fy, img->cx, img->cy);
    float yaw_diff = head_yaw.q - last_cam_pose.head_angles.yaw;
    last_cam_pose = *img->cam_pose_ptr;
#elif defined(ROBOT_MODEL_T1)
    CamPose cam_pose(0.47f, imu_joint_states->imu.toOld().gyr, YawPitch(head_yaw.q, head_pitch.q),
                     img->HEIGHT, img->fx, img->fy, img->cx, img->cy);
    img->cam_pose_ptr = std::make_shared<CamPose>(cam_pose);

    float yaw_diff = cam_pose.head_angles.yaw - last_cam_pose.head_angles.yaw;
    last_cam_pose = cam_pose;
#endif
    Image::BGR2YUV444(img->data_yuv.data(), img->data_bgra.data(), CAMERA_WIDTH*CAMERA_HEIGHT, 4);
#if defined(SIMULATION_MODE) && !defined(STUDIO_SIM_CAMERA)
    if (last_image_time == 0) {
        last_image_time = img->timestamp_us;
    }
#endif
    img->last_image_time = last_image_time;
    last_image_time = img->timestamp_us;

#if !defined(SIMULATION_MODE) || defined(STUDIO_SIM_CAMERA)
    // decide if we want to log the image
    if (image_counter % 2 == 0) {
        img->log_image_ = true;
    } else {
        img->log_image_ = false;
    }

    if (image_counter % 30 == 0) {
        img->log_depth_image_ = true;
    } else {
        img->log_depth_image_ = false;
    }
#endif

    image_counter++;
    images.publish(img);
}
