# Booster SDK against the x86 simulation sysroot.
#
# Differences from the original file:
#  * the foonathan memory archive name is discovered instead of hard-coding
#    0.7.3 (the virtual-robot image ships 0.7.1, the ROS 2 Humble build);
#  * FastDDS/fastcdr/foonathan headers come from the sysroot include dir.

set(BOOSTER_SDK_DIR ${CMAKE_PREFIX_PATH})

add_library(booster_robotics_sdk STATIC IMPORTED)

target_include_directories(booster_robotics_sdk INTERFACE
  ${BOOSTER_SDK_DIR}/include/
)

add_library(fastcdr SHARED IMPORTED)
add_library(fastrtps SHARED IMPORTED)

set_target_properties(booster_robotics_sdk PROPERTIES
  IMPORTED_LOCATION ${BOOSTER_SDK_DIR}/lib/libbooster_robotics_sdk.a
)

set_target_properties(fastcdr PROPERTIES
  IMPORTED_LOCATION ${BOOSTER_SDK_DIR}/lib/libfastcdr.so
)

set_target_properties(fastrtps PROPERTIES
  IMPORTED_LOCATION ${BOOSTER_SDK_DIR}/lib/libfastrtps.so
)

file(GLOB _foonathan_archives "${BOOSTER_SDK_DIR}/lib/libfoonathan_memory-*.a")
list(GET _foonathan_archives 0 _foonathan_archive)

add_library(foonathan_memory STATIC IMPORTED)
set_target_properties(foonathan_memory PROPERTIES IMPORTED_LOCATION ${_foonathan_archive})

if(SIMULATION_MODE AND NOT CAMERA_MODEL STREQUAL "studio_sim")
  target_link_libraries(booster_robotics_sdk INTERFACE
    fastcdr
    fastrtps
    foonathan_memory
  )
endif()

message(STATUS "Booster-SDK is ${BOOSTER_SDK_DIR}/lib/libbooster_robotics_sdk.a")
message(STATUS "foonathan memory: ${_foonathan_archive}")

install(FILES
  ${BOOSTER_SDK_DIR}/lib/libfastcdr.so
  ${BOOSTER_SDK_DIR}/lib/libfastrtps.so
  ${_foonathan_archive}
  DESTINATION lib/)
