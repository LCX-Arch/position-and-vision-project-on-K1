#include <camera.h>
#include <signal.h>

#include <atomic>
#include <boost/filesystem.hpp>
#include <cmath>
#include <boost/program_options.hpp>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <thread>

#include "agent_runner.h"
#include "always_play_gc.h"
#include "async.h"
#include "ball_tracker.h"
#include "camera_pub_sub.h"
#include "game_controller.h"
#include "image.h"
#include "localization.h"
#include "logging.h"
#include "multi_target_tracker_pub_sub.h"
#include "motion_pub_sub.h"
#include "near_obstacle_tracker.h"
#include "odometer_processor.h"
#include "parameter_tuner/parameter_tuner.h"
#include "sensor/sensor.h"
#include "shootorder.h"
#include "soccerfield/soccerfield.h"
#include "soccerfield/soccerfielddefinitions.h"
#include "tc_network.h"
#include "team_strategy.h"
#include "team_strategy_factory.h"
#include "tts.h"
#include "vision/htwk_vision.h"
#include "vision_pub_sub.h"
#include "walkcustomorder.h"
#include "walkrelativeorder.h"
#include "walktopositionorder.h"

#ifdef SIMULATION_MODE
#include "sim_mock.h"
#endif

#if ROBOT_MODEL_K1
#include "motion_connector_k1.h"
#elif ROBOT_MODEL_T1
#include "motion_connector_t1.h"
#endif

std::atomic<bool> running{true};

extern htwk::Channel<std::shared_ptr<Image>> images;

void signalHandler(int signum) {
    if (signum == SIGINT) {
        running = false;
    }
}

int vision_loop_count = 0;
int64_t last_loop_log_time = time_us();

uint64_t frame_number = 0;

void visionLoop(TeamIdx team_id, PlayerIdx player_id, const std::string& strategy_name) {
    LOG_F(INFO, "Starting vision loop");
    htwk::HTWKVision vision_htwk;
    ThreadPool thread_pool("MainVision");
#if !defined(SIMULATION_MODE) && !defined(STUDIO_SIM_CAMERA)
    htwk::OdometerProcessor odometer_processor;
#endif
    Localization localization(player_id);
    BallTracker ball_tracker;
    htwk::NearObstacleTracker near_obstacle_tracker;
    htwk::RelRobotsTracker robot_tracker;
    std::unique_ptr<TeamStrategy> team_strategy =
            TeamStrategyFactory::create(strategy_name, team_id, player_id);
    AgentRunner agent_runner("competition");

    auto image_subscriber = images.create_subscriber();
    auto opponent_hypotheses_subscriber = opponent_hypotheses_channel.create_subscriber();
    auto rel_ball_subscriber = rel_ball_channel.create_subscriber();

    // Optional per-frame trace for the closed-loop acceptance (docs/07 P6):
    // robot pose (localization) and the tracked ball, one JSON object per line.
    FILE* trace_file = nullptr;
    if (const char* trace_path = getenv("HYWK_TRACE")) {
        trace_file = fopen(trace_path, "a");
        if (trace_file) {
            LOG_F(INFO, "Writing trace to %s", trace_path);
        }
    }

    int64_t image_subscriber_time_acc = 0;
    int64_t vision_htwk_time_acc = 0;
    int64_t near_obstacle_tracker_time_acc = 0;
#ifndef SIMULATION_MODE
    int64_t odometer_processor_time_acc = 0;
#endif
    int64_t localization_time_acc = 0;
    int64_t ball_tracker_time_acc = 0;
    int64_t team_strategy_time_acc = 0;
    int64_t agent_runner_time_acc = 0;
    int64_t motion_connector_time_acc = 0;
    int64_t robot_tracker_time_acc = 0;
    int64_t total_loop_time_acc = 0;

    while (running) {
        TaskScheduler scheduler(&thread_pool);

        int64_t start_time = time_us();
        std::shared_ptr<Image> img = image_subscriber.next();
        if (!running) {
            // Woken by the shutdown sentinel published in main().
            break;
        }
        int64_t image_available_time = time_us();
        image_subscriber_time_acc += image_available_time - start_time;

        auto vision = scheduler.addTask(
                [&]() {
                    int64_t start_time = time_us();
                    vision_htwk.proceed(img);
                    vision_htwk_time_acc += time_us() - start_time;
                },
                {});

        auto near_obstacle = scheduler.addTask(
                [&]() {
                    int64_t start_time = time_us();
                    near_obstacle_tracker.proceed(img->timestamp_us);
                    near_obstacle_tracker_time_acc += time_us() - start_time;
                },
                {vision});

#if !defined(SIMULATION_MODE) && !defined(STUDIO_SIM_CAMERA)
        auto odometer = scheduler.addTask(
                [&]() {
                    int64_t start_time = time_us();
                    odometer_processor.proceed();
                    odometer_processor_time_acc += time_us() - start_time;
                },
                {});
#endif

        auto localization_task = scheduler.addTask(
                [&]() {
                    int64_t start_time = time_us();
                    localization.proceed(*img->cam_pose_ptr, img->timestamp_us);
                    localization_time_acc += time_us() - start_time;
                },
#ifdef SIMULATION_MODE
                {vision}
#else
                {vision, odometer}
#endif
        );

        auto ball_tracker_task = scheduler.addTask(
                [&]() {
                    int64_t start_time = time_us();
                    ball_tracker.proceed(*img);
                    ball_tracker_time_acc += time_us() - start_time;
                },
                {vision});

        auto robot_tracker_task = scheduler.addTask(
                [&]() {
                    int64_t start_time = time_us();
                    std::vector<htwk::TrackedObject> percepts;
                    for (const auto& hypo : opponent_hypotheses_subscriber.latest()) {
                        // TODO: Determine which robot is opponent vs us.
                        if (auto pRobot = CamUtils::project(hypo.point(), *img->cam_pose_ptr)) {
                            // Filter out the left shoulder.
                            if (pRobot->x < 0 && pRobot->y < 0.35)
                                continue;
                            percepts.emplace_back(*pRobot, hypo.prob, 0.5f, 0, hypo.point());
                        }
                    }
                    // TODO: add ready_for_action everywhere.
                    robot_tracker.proceed(percepts, img->timestamp_us, localization.getPosition(),
                                          img->cam_pose_ptr->get_translation().z, true);
                    robot_tracker_time_acc += time_us() - start_time;
                },
                {vision, localization_task});

        auto team_strategy_task = scheduler.addTask(
                [&]() {
                    int64_t start_time = time_us();
                    team_strategy->proceed();
                    team_strategy_time_acc += time_us() - start_time;
                },
                {localization_task, ball_tracker_task, robot_tracker_task});

        auto agent_runner_task = scheduler.addTask(
                [&]() {
                    int64_t start_time = time_us();
#if defined(SIMULATION_MODE) && !defined(STUDIO_SIM_CAMERA)
                    if (strategy_name == "simtest") {
                        static const int64_t simtest_start = time_us();
                        const float t = (time_us() - simtest_start) / 1e6f;
                        auto walk = [](float dx, float dy, float da) {
                            return MotionCommand::Walk({.dx = dx, .dy = dy, .da = da},
                                                       HeadFocus::NOTHING);
                        };
                        MotionCommand cmd = walk(0, 0, 0);
                        if (t >= 2.0f && t < 4.0f) {
                            cmd = walk(0, 0, 0.55f);
                        } else if (t >= 5.5f && t < 7.5f) {
                            cmd = walk(0.45f, 0, 0);
                        } else if (t >= 9.0f && t < 11.0f) {
                            cmd = walk(0, 0, -1.0f);
                        } else if (t >= 12.5f && t < 14.5f) {
                            cmd = walk(0.45f, 0, 0);
                        } else if (t >= 16.0f && t < 18.0f) {
                            cmd = walk(0, 0, -0.5f);
                        } else if (t >= 19.5f && t < 21.5f) {
                            cmd = walk(0.35f, 0, 0);
                        }
                        motion_command_channel.publish(cmd);
                    } else {
                        agent_runner.proceed();
                    }
#else
                    agent_runner.proceed();
#endif
                    agent_runner_time_acc += time_us() - start_time;
                },
                {team_strategy_task});
        scheduler.run();

        if (trace_file) {
            const htwk::Position robot_pos = localization.getPosition();
            const auto rel_ball = rel_ball_subscriber.latest();
            float ball_x = NAN, ball_y = NAN, rel_x = NAN, rel_y = NAN;
            if (rel_ball.has_value()) {
                rel_x = rel_ball->pos_rel.x;
                rel_y = rel_ball->pos_rel.y;
                const float c = std::cos(robot_pos.a);
                const float s = std::sin(robot_pos.a);
                ball_x = robot_pos.x + c * rel_x - s * rel_y;
                ball_y = robot_pos.y + s * rel_x + c * rel_y;
            }
            // NaN is not valid JSON; emit null for "no ball this frame".
            const bool have_ball = rel_ball.has_value();
            fprintf(trace_file,
                    "{\"t_us\":%lld,\"frame\":%llu,\"robot\":[%.4f,%.4f,%.4f],"
                    "\"ball_rel\":%s,\"ball\":%s}\n",
                    (long long)img->timestamp_us, (unsigned long long)frame_number, robot_pos.x,
                    robot_pos.y, robot_pos.a,
                    have_ball ? (std::string("[") + std::to_string(rel_x) + "," +
                                 std::to_string(rel_y) + "]").c_str() : "null",
                    have_ball ? (std::string("[") + std::to_string(ball_x) + "," +
                                 std::to_string(ball_y) + "]").c_str() : "null");
            fflush(trace_file);
        }

        frame_number++;

        total_loop_time_acc += time_us() - image_available_time;
        {
            vision_loop_count++;
            int64_t now = time_us();
            if (now - last_loop_log_time > 1'000'000) {
                if (vision_loop_count > 0) {
                    LOG_F(1,
                          "avg times (ms): total: %.2f, img: %.2f, vis: %.2f, near_obs: %.2f, loc: "
                          "%.2f, ball: %.2f, robot: %.2f, strat: %.2f, agent: %.2f, fps: %d",
                          total_loop_time_acc / (float)vision_loop_count / 1000.f,
                          image_subscriber_time_acc / (float)vision_loop_count / 1000.f,
                          vision_htwk_time_acc / (float)vision_loop_count / 1000.f,
                          near_obstacle_tracker_time_acc / (float)vision_loop_count / 1000.f,
                          localization_time_acc / (float)vision_loop_count / 1000.f,
                          ball_tracker_time_acc / (float)vision_loop_count / 1000.f,
                          robot_tracker_time_acc / (float)vision_loop_count / 1000.f,
                          team_strategy_time_acc / (float)vision_loop_count / 1000.f,
                          agent_runner_time_acc / (float)vision_loop_count / 1000.f,
                          vision_loop_count);
                }
                last_loop_log_time += 1'000'000;
                vision_loop_count = 0;
                image_subscriber_time_acc = 0;
                vision_htwk_time_acc = 0;
                near_obstacle_tracker_time_acc = 0;
                localization_time_acc = 0;
                ball_tracker_time_acc = 0;
                robot_tracker_time_acc = 0;
                team_strategy_time_acc = 0;
                agent_runner_time_acc = 0;
                motion_connector_time_acc = 0;
                total_loop_time_acc = 0;
            }
        }
    }
    LOG_F(INFO, "Vision loop ended");
}

#if defined(SIMULATION_MODE) && !defined(STUDIO_SIM_CAMERA)
void odometerLoop() {
    htwk::OdometerProcessor odometer_processor;
    int64_t next = time_us();
    while (running) {
        odometer_processor.proceed();
        next += 5_ms;
        while (next < time_us()) {
            next += 5_ms;
        }
        std::this_thread::sleep_until(
                std::chrono::system_clock::time_point(std::chrono::microseconds(next)));
    }
}
#endif

void motionLoop(PlayerIdx player_id) {
    LOG_F(INFO, "Starting motion loop");
    const bool no_motion = []() {
        const char* v = std::getenv("HYWK_NO_MOTION");
        return v && std::atoi(v) != 0;
    }();
    std::unique_ptr<MotionConnector> motion_connector;
    if (!no_motion) {
        motion_connector = std::make_unique<MotionConnector>(player_id);
    } else {
        LOG_F(INFO, "Motion loop running in passive mode (HYWK_NO_MOTION=1)");
    }
#ifdef STUDIO_SIM_CAMERA
    htwk::OdometerProcessor odometer_processor;
    const bool use_sdk_odom = []() {
        const char* v = std::getenv("HYWK_USE_SDK_ODOM");
        return !v || std::atoi(v) != 0;
    }();
#endif
    int64_t time = time_us();
    int64_t missed_loops = 0;
    while (running) {
        if (motion_connector) {
            motion_connector->proceed();
        }
#ifdef STUDIO_SIM_CAMERA
        if (!use_sdk_odom) {
            odometer_processor.proceed();
        }
#endif
        do {
#ifdef ROBOT_MODEL_K1
            time += 5_ms;
#else
            time += 2_ms;
#endif
            missed_loops++;
        } while (time < time_us());
        missed_loops--;
        std::this_thread::sleep_until(
                std::chrono::system_clock::time_point(std::chrono::microseconds(time)));
        if (missed_loops > 100) {
            LOG_F(1, "Missed 100 motion loops");
            missed_loops = 0;
        }
    }
}

int main(int argc, char** argv) {
    // debug log all args
    //  LOG_F(INFO, "Command line arguments:");
    //  for (int i = 0; i < argc; i++) {
    //      LOG_F(INFO, "argv[%d]: %s", i, argv[i]);
    //  }

    // default values
    int team_id = 44;
    int player_id = 1;
    bool real_gc = false;
    std::string strategy_name = "robocup";
    std::string rerun_ip;

    // read jersey number from file if possible
    int jerseyNumber = 2;  // default
    std::string jerseyNumberFile = "/home/booster/jerseynumber.txt";
#ifdef SIMULATION_MODE
    // The simulation container does not have /home/booster; allow overriding
    // both the file and the number through the environment.
    if (const char* env_file = getenv("HYWK_JERSEY_FILE")) {
        jerseyNumberFile = env_file;
    }
    if (const char* env_number = getenv("HYWK_JERSEY")) {
        jerseyNumber = std::atoi(env_number);
    }
#endif
    if (boost::filesystem::exists(jerseyNumberFile)) {
        std::ifstream jerseyNumberStream(jerseyNumberFile);
        jerseyNumberStream >> jerseyNumber;  // set jersey number from file
        jerseyNumberStream.close();

        // switch back to default if none or wrong jersey number found
        if (jerseyNumber < 1) {
            jerseyNumber = 2;
        }
    }

    player_id = jerseyNumber - 1;

    // defined program options
    boost::program_options::options_description desc("Allowed options");
    desc.add_options()("help,h", "shows you this page")(
            "team,t", boost::program_options::value<int>(&team_id)->default_value(team_id),
            "team ID")("player,p",
                       boost::program_options::value<int>(&player_id)->default_value(player_id),
                       "player ID")(
            "real_gamecontroller,gc",
            boost::program_options::value<bool>(&real_gc)->default_value(real_gc),
            "use real game controller")("strategy,s",
                                        boost::program_options::value<std::string>(&strategy_name)
                                                ->default_value(strategy_name),
                                        "name of the strategy to use")(
            "rerun_ip",
            boost::program_options::value<std::string>(&rerun_ip)->default_value(rerun_ip),
            "IP address for rerun stream (empty for local)");

    boost::program_options::variables_map vm;
    try {
        boost::program_options::command_line_parser parser(argc, argv);
        parser.options(desc).style(boost::program_options::command_line_style::default_style);
        boost::program_options::store(parser.run(), vm);
        boost::program_options::notify(vm);
    } catch (const boost::program_options::error& ex) {
        std::cerr << "Error parsing command line arguments: " << ex.what() << "\n";
        return 1;
    }

    if (vm.count("help")) {
        std::cout << desc << "\n";
        return 0;
    }
    LOG_F(INFO, "Hello boosted HTWK");
    say("Starting firmware");

    // log starting parameters
    LOG_F(INFO, "Starting firmware with the following parameters:");
    LOG_F(INFO, "Team ID: %d", team_id);
    LOG_F(INFO, "Player ID: %d", player_id);
    LOG_F(INFO, "Real GameController: %s", real_gc ? "true" : "false");
    LOG_F(INFO, "Strategy: %s", strategy_name.c_str());
    LOG_F(INFO, "Rerun IP: %s", rerun_ip.c_str());

    // change this in salvador
#ifdef STUDIO_SIM_CAMERA
    // Booster Studio's football_pitch_K1 is the 14x9 m adult-size field, which
    // matches getSoccerFieldAdultSize() (docs/07 section 2).
    SoccerFieldInstance soccerfield = SoccerFieldInstance(getSoccerFieldAdultSize(), 0);
#else
    SoccerFieldInstance soccerfield = SoccerFieldInstance(getSoccerFieldSmallMiddleThird(), 0);
#endif
    SoccerField::set_instance(soccerfield);

    LOG_F(INFO,
      "Small field: L=%.3f W=%.3f circle=%.3f border=%.3f",
      SoccerField::length(),
      SoccerField::width(),
      SoccerField::circleDiameter(),
      SoccerField::getParameter().fieldBorder);

    LOG_F(INFO,
      "Small field: ownGoal=(%.3f,%.3f) penalty0=(%.3f,%.3f)",
      SoccerField::ownGoal().x,
      SoccerField::ownGoal().y,
      SoccerField::penaltySpots()[0].x,
      SoccerField::penaltySpots()[0].y);

    LOG_F(INFO,
      "Small field model: lines=%zu L=%zu T=%zu X=%zu",
      SoccerField::getFieldLines().size(),
      SoccerField::get_L().size(),
      SoccerField::get_T().size(),
      SoccerField::get_X().size());

    htwk::log_soccer_field();

#ifdef ROBOT_MODEL_K1
    booster::robot::ChannelFactory::Instance()->Init(0, "127.0.0.1");
#elif ROBOT_MODEL_T1
#if ROBOT_SUBMODEL_T1_ROBOCUP_VERSION
    booster::robot::ChannelFactory::Instance()->Init(0, "127.0.0.1");
#else
    booster::robot::ChannelFactory::Instance()->Init(0, "192.168.10.102");
#endif
#endif
    signal(SIGINT, signalHandler);

#ifndef SIMULATION_MODE
    std::unique_ptr<GCInterface> gc_interface;
    if (real_gc) {
        gc_interface = std::make_unique<GameController>(team_id, player_id);
    } else {
        gc_interface = std::make_unique<AlwaysPlayGC>(team_id, player_id);
    }
    std::unique_ptr<htwk::Camera> camera = htwk::choose_camera();
    camera->start();
    htwk::Sensor sensor;
#elif defined(STUDIO_SIM_CAMERA)
    // Simulation: AlwaysPlayGC reports Play, the Studio simulation camera reads
    // frames from the shared-memory bridge, Sensor subscribes to the SDK topics
    // that booster-physics publishes, and SimMock switches to walking.
    std::unique_ptr<GCInterface> gc_interface =
            std::make_unique<AlwaysPlayGC>(team_id, player_id);
    // Sensor first: Camera::publishFrame needs IMU/head joint states to build
    // the CamPose, otherwise every frame is dropped with a warning.
    htwk::Sensor sensor;

    std::unique_ptr<htwk::Camera> camera = htwk::choose_camera();
    if (!camera) {
        LOG_F(ERROR, "Failed to create the simulation camera");
        return 1;
    }
    camera->start();
#else
    // k1bc shared-memory simulation bridge: GC state comes from AlwaysPlayGC,
    // and SimMock feeds IMU/joint state from /htwk_sensor_shm.
    std::unique_ptr<GCInterface> gc_interface =
            std::make_unique<AlwaysPlayGC>(team_id, player_id);
    std::unique_ptr<htwk::Camera> camera = htwk::choose_camera();
    camera->start();
#endif

#ifdef SIMULATION_MODE
    SimMock sim_mock;
    sim_mock.start();
#endif

    TeamComNetwork team_com_network(team_id);

#if defined(SIMULATION_MODE) && !defined(STUDIO_SIM_CAMERA)
    std::thread odometer_thread = named_thread("odometer", odometerLoop);
#endif
    std::thread vision_thread =
            named_thread("vision", visionLoop, team_id, player_id, strategy_name);
    std::thread motion_thread;
#if defined(SIMULATION_MODE) && !defined(STUDIO_SIM_CAMERA)
    if (strategy_name == "stay") {
        LOG_F(INFO, "Simulation motion output disabled for stay strategy");
    } else {
        motion_thread = named_thread("motion", motionLoop, player_id);
    }
#else
    motion_thread = named_thread("motion", motionLoop, player_id);
#endif

    // Wait for Ctrl+C
    while (running) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    LOG_F(INFO, "Starting shutdown sequence");

    // First stop the camera to prevent threads from blocking on new images.
    if (camera) {
        camera->stop();
    }

#ifdef SIMULATION_MODE
    sim_mock.stop();
#endif

    // The vision loop blocks in image_subscriber.next(); with the camera stopped
    // nothing would ever wake it and join() would hang (part of the original
    // shutdown bug).  Publish an empty sentinel: the loop checks `running`
    // right after next() and breaks.
    images.publish(std::make_shared<Image>());

#if defined(SIMULATION_MODE) && !defined(STUDIO_SIM_CAMERA)
    odometer_thread.join();
    LOG_F(INFO, "Odometer thread joined");
#endif
    vision_thread.join();
    LOG_F(INFO, "Vision thread joined");
    if (motion_thread.joinable()) {
        motion_thread.join();
        LOG_F(INFO, "Motion thread joined");
    }
    LOG_F(INFO, "All threads joined");
    return 0;
}
