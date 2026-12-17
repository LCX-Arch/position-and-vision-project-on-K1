cmake_minimum_required(VERSION 3.5)
project(studio_camera_shm_publisher)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(booster_interface REQUIRED)
find_package(booster_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(OpenCV REQUIRED)

add_executable(publisher src/publisher.cpp)

target_include_directories(publisher
  PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/../utils
    ${CMAKE_CURRENT_SOURCE_DIR}/../../utils
    ${OpenCV_INCLUDE_DIRS}
)

ament_target_dependencies(publisher
  "rclcpp"
  "booster_interface"
  "booster_msgs"
  "sensor_msgs"
  "vision_msgs"
)

target_link_libraries(publisher
  ${OpenCV_LIBS}
  rt
)

install(TARGETS
  publisher
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
