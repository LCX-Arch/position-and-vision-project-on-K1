#pragma once

#include <fcntl.h>
#include <semaphore.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <chrono>
#include <cstring>
#include <stdexcept>
#include <thread>

#include "ipc/booster_motion_shm.h"

class SimMotionClient {
public:
    static void move(float vx, float vy, float vyaw) {
        send(booster_motion::MOVE, vx, vy, vyaw);
    }

    static void rotate_head(float pitch, float yaw) {
        send(booster_motion::ROTATE_HEAD, pitch, yaw, 0.0f);
    }

    static void change_mode(int mode) {
        send(booster_motion::CHANGE_MODE, static_cast<float>(mode), 0.0f, 0.0f);
    }

    static void get_up() {
        send(booster_motion::GET_UP, 0.0f, 0.0f, 0.0f);
    }

private:
    struct Context {
        int fd = -1;
        void* ptr = MAP_FAILED;
        sem_t* sem = SEM_FAILED;
        uint64_t sequence = 0;
    };

    static Context& context() {
        static Context ctx = [] {
            Context value;
            value.fd = shm_open(booster_motion::SHM_NAME, O_CREAT | O_RDWR, 0666);
            if (value.fd == -1) {
                throw std::runtime_error("motion shm_open failed");
            }
            if (ftruncate(value.fd, sizeof(booster_motion::MotionFrame)) == -1) {
                throw std::runtime_error("motion ftruncate failed");
            }
            value.ptr = mmap(0, sizeof(booster_motion::MotionFrame), PROT_WRITE, MAP_SHARED,
                             value.fd, 0);
            if (value.ptr == MAP_FAILED) {
                throw std::runtime_error("motion mmap failed");
            }
            value.sem = sem_open(booster_motion::SEM_NAME, O_CREAT, 0666, 0);
            if (value.sem == SEM_FAILED) {
                throw std::runtime_error("motion sem_open failed");
            }
            return value;
        }();
        return ctx;
    }

    static void send(uint32_t api_id, float p0, float p1, float p2) {
        auto& ctx = context();
        auto* shm = static_cast<booster_motion::MotionFrame*>(ctx.ptr);
        for (int i = 0; i < 20 && shm->ack_sequence < ctx.sequence; ++i) {
            std::this_thread::sleep_for(std::chrono::microseconds(100));
        }
        booster_motion::MotionFrame frame{};
        frame.sequence = ++ctx.sequence;
        frame.api_id = api_id;
        frame.params[0] = p0;
        frame.params[1] = p1;
        frame.params[2] = p2;
        std::memcpy(ctx.ptr, &frame, sizeof(frame));
        sem_post(ctx.sem);
    }
};
