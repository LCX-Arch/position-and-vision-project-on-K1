#include "sensor.h"

#include <atomic>

#include <booster/idl/b1/LowCmd.h>
#include <booster/idl/b1/LowState.h>
#include <booster/idl/b1/MotorCmd.h>

#include <booster/robot/b1/b1_api_const.hpp>
#include <booster/robot/b1/b1_loco_client.hpp>
#include <booster/robot/channel/channel_subscriber.hpp>

#include "imu_joint_state.h"
#include "logging.h"
#include "odometer.h"
#include "robot_time.h"

namespace htwk {

void Sensor::odoHandler_from_imu(const IMUJointState& imu_joint_state) {
    float current_yaw = imu_joint_state.imu.rpy[2];
    float yaw_diff = current_yaw - last_odo_yaw;
    // Normalize angle difference to [-π, π]
    while (yaw_diff > M_PI) {
        yaw_diff -= 2.0 * M_PI;
    }
    while (yaw_diff < -M_PI) {
        yaw_diff += 2.0 * M_PI;
    }

    last_odo_yaw = current_yaw;

    int64_t time = time_us();
    float dx = 0.0f;
    float dy = 0.0f;

    odometer_history.put(time, Odometer{dx, dy, yaw_diff});
    // clear all that is older then 2 seconds
    if (odometer_history.size() > 2000) {
        odometer_history.clear_last_n(100);
    }
};

void Sensor::odoHandler(const void* msg) {
    Odometer odometer_state;
    const auto* odom_msg = static_cast<const booster_interface::msg::Odometer*>(msg);

    int64_t time = time_us();

    odometer_state.x = odom_msg->x();
    odometer_state.y = odom_msg->y();
    odometer_state.theta = odom_msg->theta();
    odometer_state.timestamp_system_us = time;

#ifdef STUDIO_SIM_CAMERA
    std::lock_guard<std::mutex> lock(odo_mtx_);
    if (!has_last_sdk_odom_) {
        last_sdk_odom_ = odometer_state;
        has_last_sdk_odom_ = true;
        if (has_latest_imu_yaw_) {
            last_odo_yaw = latest_imu_yaw_;
            has_last_odo_yaw_ = true;
        }
        return;
    }

    Position rel = getRelativePosition(last_sdk_odom_, odometer_state);
    last_sdk_odom_ = odometer_state;

    // Reject single-step jumps (e.g. booster-motion ChangeMode frame resets).
    if (std::hypot(rel.x, rel.y) > 0.2f) {
        return;
    }

    float yaw_diff = rel.a;
    if (has_latest_imu_yaw_) {
        if (has_last_odo_yaw_) {
            yaw_diff = normalizeRotation(latest_imu_yaw_ - last_odo_yaw);
        }
        last_odo_yaw = latest_imu_yaw_;
        has_last_odo_yaw_ = true;
    }
    odometer_history.put(time, Odometer{rel.x, rel.y, yaw_diff});
#else
    odometer_history.put(time, Odometer{odometer_state.x, odometer_state.y, odometer_state.theta});
#endif
    // clear all that is older then 2 seconds
    if (odometer_history.size() > 2000) {
        odometer_history.clear_last_n(100);
    }
};

void Sensor::lowHandler(const void* msg) {
    const auto* low_state_msg = static_cast<const booster_interface::msg::LowState*>(msg);
    IMUJointState imu_joint_state{};
    imu_joint_state.timestamp_us = time_us();
    imu_joint_state.imu.gyro[0] = low_state_msg->imu_state().gyro()[0];
    imu_joint_state.imu.gyro[1] = low_state_msg->imu_state().gyro()[1];
    imu_joint_state.imu.gyro[2] = low_state_msg->imu_state().gyro()[2];
    imu_joint_state.imu.rpy[0] = low_state_msg->imu_state().rpy()[0];
    imu_joint_state.imu.rpy[1] = low_state_msg->imu_state().rpy()[1];
    imu_joint_state.imu.rpy[2] = low_state_msg->imu_state().rpy()[2];
    imu_joint_state.imu.acc[0] = low_state_msg->imu_state().acc()[0];
    imu_joint_state.imu.acc[1] = low_state_msg->imu_state().acc()[1];
    imu_joint_state.imu.acc[2] = low_state_msg->imu_state().acc()[2];

    // serial / parallel motor arrays.  The simulation publishes fewer entries
    // than the real K1 (and may only fill one of the two arrays), so never read
    // past the message: an out-of-range MotorState::q() segfaulted the firmware.
    const auto& serial = low_state_msg->motor_state_serial();
    const auto& parallel = low_state_msg->motor_state_parallel();
    for (int i = 0; i < joint_cnt; ++i) {
        if (i < static_cast<int>(parallel.size())) {
            imu_joint_state.parallel[i].q = parallel[i].q();
            imu_joint_state.parallel[i].dq = parallel[i].dq();
            imu_joint_state.parallel[i].ddq = parallel[i].ddq();
            imu_joint_state.parallel[i].tau_est = parallel[i].tau_est();
        }
        if (i < static_cast<int>(serial.size())) {
            imu_joint_state.serial[i].q = serial[i].q();
            imu_joint_state.serial[i].dq = serial[i].dq();
            imu_joint_state.serial[i].ddq = serial[i].ddq();
            imu_joint_state.serial[i].tau_est = serial[i].tau_est();
        }
    }
    /*auto gyro_arrows = rerun::Arrows3D::from_vectors({
               
    odoHandler_from_imu(imu_joint_state);                                              {1.0f, 0.0f, 0.0f},
                                                             {0.0f, 1.0f, 0.0f},
                                                             {0.0f, 0.0f, 1.0f},
                                                     })
                               .with_origins({{0, 0, 0}, {0, 0, 0}, {0, 0, 0}});*/
    // log raw IMU data
    LOG_F(OFFLINE, "imu_joint: %.*s", (int)sizeof(imu_joint_state), (const char*)&imu_joint_state);
    auto imu_joint_ptr = std::make_shared<IMUJointState>(imu_joint_state);
    imu_joint_history.put(time_us(), imu_joint_ptr);
    if (imu_joint_history.size() > 1000) {
        imu_joint_history.clear_last_n(200);
    }
    imu_joint_states_channel.publish(imu_joint_ptr);

#ifdef STUDIO_SIM_CAMERA
    if (use_sdk_odom_) {
        std::lock_guard<std::mutex> lock(odo_mtx_);
        latest_imu_yaw_ = imu_joint_state.imu.rpy[2];
        has_latest_imu_yaw_ = true;
    }
    // Otherwise OdometerProcessor in motionLoop is the single writer to odometer_history.
#else
    odoHandler_from_imu(imu_joint_state);
#endif
    update_fall_down_state(imu_joint_state);
};

void Sensor::update_fall_down_state(IMUJointState imu_joint_state) {
    FallDownState current_fall_down_state = fallen_subscriber.latest();

    if (current_fall_down_state.type == htwk::FallDownStateType::READY &&
        is_fallen(imu_joint_state.imu)) {
        current_fall_down_state.type = htwk::FallDownStateType::FALLEN;
        current_fall_down_state.side = get_fall_down_side(imu_joint_state.imu);
        LOG_F(INFO, "Set to FALLEN, side: %s",
              current_fall_down_state.side == htwk::FallDownSide::FRONT ? "FRONT" : "BACK");
        fallen_channel.publish(current_fall_down_state);
    } else if (current_fall_down_state.type == htwk::FallDownStateType::GETTING_UP) {
        float total_torque = 0.0f;
        for (const auto& joint : imu_joint_state.parallel) {
            total_torque += std::abs(joint.tau_est);
        }
        int64_t get_up_time;
        float torque_limit;
        if (current_fall_down_state.side == htwk::FallDownSide::FRONT) {
            get_up_time = front_get_up_time;
            torque_limit = front_torque_limit;
        } else {
            get_up_time = back_get_up_time;
            torque_limit = back_torque_limit;
        }
        if (time_us() - last_getup_started > 1_s && total_torque < torque_limit) {
            LOG_F(INFO, "GetUp Failure detected due to torque");
            current_fall_down_state.to_failed(get_fall_down_side(imu_joint_state.imu));
            fallen_channel.publish(current_fall_down_state);
            return;
        }
        if (time_us() - last_getup_started > get_up_time) {
            LOG_F(INFO, "Check after GetUp");
            if (is_fallen(imu_joint_state.imu)) {
                LOG_F(INFO, "GetUp FAILED");
                current_fall_down_state.to_failed(get_fall_down_side(imu_joint_state.imu));
            } else {
                LOG_F(INFO, "GetUp SUCCEEDED");
                current_fall_down_state.to_succeeded();
            }
            fallen_channel.publish(current_fall_down_state);
        }
    }
}

void Sensor::update_fall_down_state_booster(const void* msg) {
    const auto* booster_fall_state = static_cast<const booster_interface::msg::FallDownState*>(msg);
    htwk::FallDownState current_fall_state = fallen_subscriber.latest();
    if (booster_fall_state->fall_down_state() == 2 &&
        current_fall_state.type != htwk::FallDownStateType::GETTING_UP) {
        last_getup_started = time_us();
        LOG_F(INFO, "Set to GETTING_UP");
        current_fall_state.type = htwk::FallDownStateType::GETTING_UP;
        fallen_channel.publish(current_fall_state);
        return;
    }
    if (booster_fall_state->fall_down_state() == 0 &&
        current_fall_state.type != htwk::FallDownStateType::READY) {
        LOG_F(INFO, "Set to READY");
        current_fall_state.type = htwk::FallDownStateType::READY;
        fallen_channel.publish(current_fall_state);
        return;
    }
}

Sensor::Sensor() {
    channel_subscriber_low =
            std::make_unique<booster::robot::ChannelSubscriber<booster_interface::msg::LowState>>(
                    booster::robot::b1::kTopicLowState, std::bind_front(&Sensor::lowHandler, this));
    channel_subscriber_low->InitChannel();
#ifdef STUDIO_SIM_CAMERA
    const char* sdk_odo_env = std::getenv("HYWK_USE_SDK_ODOM");
    // Default ON in Booster Studio simulation: booster-motion's RL odometer
    // matches MuJoCo body velocity within ~2%, whereas open-loop WalkRequest
    // integration drifts >2x during acceleration/turning.
    if (!sdk_odo_env || std::atoi(sdk_odo_env) != 0) {
        use_sdk_odom_ = true;
        channel_subscriber_odo =
                std::make_unique<booster::robot::ChannelSubscriber<booster_interface::msg::Odometer>>(
                        booster::robot::b1::kTopicOdometerState,
                        std::bind_front(&Sensor::odoHandler, this));
        channel_subscriber_odo->InitChannel();
        LOG_F(INFO, "Sensor: using differential SDK odometer (rt/odometer_state)");
    }
#else
    /* enable if you take the booster odometer as source
    channel_subscriber_odo =
            std::make_unique<booster::robot::ChannelSubscriber<booster_interface::msg::Odometer>>(
                    booster::robot::b1::kTopicOdometerState,
                    std::bind_front(&Sensor::odoHandler, this));
    channel_subscriber_odo->InitChannel();
     */
#endif

    channel_subscriber_fall_down = std::make_unique<
            booster::robot::ChannelSubscriber<booster_interface::msg::FallDownState>>(
            booster::robot::b1::kTopicFallDown,
            std::bind_front(&Sensor::update_fall_down_state_booster, this));
    channel_subscriber_fall_down->InitChannel();

    LOG_F(INFO, "Sensor initialized");
}

Sensor::~Sensor() {
    if (channel_subscriber_low) {
        channel_subscriber_low->CloseChannel();
    }
    // Only created when the SDK odometer is used as source (see constructor);
    // dereferencing it unconditionally crashed on shutdown.
    if (channel_subscriber_odo) {
        channel_subscriber_odo->CloseChannel();
    }
    if (channel_subscriber_fall_down) {
        channel_subscriber_fall_down->CloseChannel();
    }
}
}  // namespace htwk
