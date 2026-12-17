cmake_minimum_required(VERSION 3.22)

project(vision_booster_vision)

find_package(OpenCV REQUIRED)

if(DETECTOR_BACKEND STREQUAL "ort")
  # x86 / Booster Studio: ONNX Runtime CPU backend, no CUDA and no TensorRT.
  add_subdirectory(ort)
  set(DETECT_LIB ort_detect)
elseif (NOT SIMULATION_MODE)
  if (${ROBOT_MODEL} STREQUAL "k1")
    add_subdirectory(trt_6.2)
  elseif(${ROBOT_MODEL} STREQUAL "t1")
    add_subdirectory(trt_6.2)
  elseif(${ROBOT_MODEL} STREQUAL "k1d")
    add_subdirectory(trt_6.2)
  elseif(${ROBOT_MODEL} STREQUAL "k1z")
    add_subdirectory(trt_6.2)
  endif()
  set(DETECT_LIB trt_detect)
else()
  set(DETECT_LIB "")
endif()

add_library(vision_booster_vision
  config.h
  detector.cpp
  detector.h
)

target_include_directories(vision_booster_vision PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}
  ${CMAKE_SOURCE_DIR}/utils
  ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(vision_booster_vision PUBLIC
  ${DETECT_LIB}
  ${OpenCV_LIBS}
)

if (SIMULATION_MODE)
  target_link_libraries(vision_booster_vision PUBLIC rt pthread)
endif()

if(DETECTOR_BACKEND STREQUAL "ort")
  target_compile_definitions(vision_booster_vision PUBLIC DETECTOR_BACKEND_ORT)
elseif (NOT SIMULATION_MODE)
  if (${ROBOT_MODEL} STREQUAL "k1")
    target_compile_definitions(vision_booster_vision PUBLIC TRT_6_2)
  elseif(${ROBOT_MODEL} STREQUAL "t1")
    target_compile_definitions(vision_booster_vision PUBLIC TRT_6_2)
  endif()
endif()
