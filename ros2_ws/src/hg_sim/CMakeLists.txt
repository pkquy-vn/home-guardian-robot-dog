cmake_minimum_required(VERSION 3.8)
project(hg_sim LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(hg_msgs REQUIRED)

# The firmware's posture, joint motion, kinematics and gait code, compiled unchanged from this
# repository, so that the simulation runs exactly what the Teensy runs.
get_filename_component(HG_REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../.." ABSOLUTE)
set(HG_FIRMWARE_SRC "${HG_REPO_ROOT}/firmware/src")
if(NOT EXISTS "${HG_FIRMWARE_SRC}/gait.cpp")
  message(FATAL_ERROR "hg_sim needs the firmware sources at ${HG_FIRMWARE_SRC}")
endif()

add_library(hg_firmware_core STATIC
  ${HG_FIRMWARE_SRC}/posture.cpp
  ${HG_FIRMWARE_SRC}/joint_motion.cpp
  ${HG_FIRMWARE_SRC}/kinematics.cpp
  ${HG_FIRMWARE_SRC}/gait.cpp
  src/sim_controller.cpp
)
target_include_directories(hg_firmware_core PUBLIC
  ${HG_FIRMWARE_SRC}
  ${HG_REPO_ROOT}/common/include
  ${CMAKE_CURRENT_SOURCE_DIR}/src
)
target_compile_options(hg_firmware_core PRIVATE -Wall -Wextra -Wpedantic)

add_executable(sim_teensy src/sim_teensy_node.cpp)
target_compile_options(sim_teensy PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(sim_teensy
  hg_firmware_core
  rclcpp::rclcpp
  ${geometry_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${hg_msgs_TARGETS}
)

install(TARGETS sim_teensy DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch urdf worlds DESTINATION share/${PROJECT_NAME})

ament_package()
