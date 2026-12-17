add_library(sim_mock STATIC sim_mock.cpp)

target_include_directories(sim_mock PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}
  ${CMAKE_SOURCE_DIR}/utils
)

target_link_libraries(sim_mock PUBLIC
  booster_robotics_sdk
  sensor_pub_sub
  utils
  fluxlog
  loguru
  time
  rt
  pthread
)

target_compile_features(sim_mock PRIVATE cxx_std_20)

#install(TARGETS sim_mock)
