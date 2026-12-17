cmake_minimum_required(VERSION 3.22)

project(motion_connector)

if (ROBOT_MODEL STREQUAL "k1")
  set(MOTION_CONNECTOR_SOURCES motion_connector_k1.cpp)
elseif(ROBOT_MODEL STREQUAL "t1")
  set(MOTION_CONNECTOR_SOURCES motion_connector_t1.cpp)
else()
  message(FATAL_ERROR "Unsupported robot model: ${ROBOT_MODEL}")
endif()

add_library(motion_connector
    motion_connector_t1.h
    motion_connector_k1.h
    ${MOTION_CONNECTOR_SOURCES}
)
target_include_directories(motion_connector
    PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}
)
target_link_libraries(motion_connector
    PUBLIC motion_pub_sub utils fluxlog sensor_pub_sub booster_robotics_sdk time policy_executor parameter_tuner)

target_compile_features(motion_connector INTERFACE cxx_std_17)
