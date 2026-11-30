cmake_minimum_required(VERSION 3.5)
project(qdrone2_hardware)

# Bridge between ROS 2 topics and the QUARC model QD2_DroneStack_PID_2021a on the QDrone 2.
# Target: Ubuntu 18.04 + ROS 2 Eloquent on the drone (C++14, CMake 3.10); also builds on newer distros.

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

# ---------------------------------------------------------------------------
# Quanser SDK. On the QDrone 2 the headers are in /usr/include/quanser and the libraries
# (quanser_communications, quanser_runtime, quanser_common) in the default linker path.
# Override QUANSER_INCLUDE_DIR / QUANSER_LIBRARY_DIR for other installs.
# ---------------------------------------------------------------------------
set(QUANSER_INCLUDE_DIR "" CACHE PATH "Directory containing quanser/quanser_persistent_stream.h")
set(QUANSER_LIBRARY_DIR "" CACHE PATH "Directory containing libquanser_communications")

find_path(QUANSER_PSTREAM_INCLUDE
  NAMES quanser/quanser_persistent_stream.h quanser_persistent_stream.h
  HINTS ${QUANSER_INCLUDE_DIR} $ENV{QSDK_DIR}/include
  PATHS /usr/include /usr/local/include)
find_library(QUANSER_COMMUNICATIONS_LIB NAMES quanser_communications
  HINTS ${QUANSER_LIBRARY_DIR} $ENV{QSDK_DIR}/lib PATHS /usr/lib /usr/local/lib)
find_library(QUANSER_RUNTIME_LIB NAMES quanser_runtime
  HINTS ${QUANSER_LIBRARY_DIR} $ENV{QSDK_DIR}/lib PATHS /usr/lib /usr/local/lib)
find_library(QUANSER_COMMON_LIB NAMES quanser_common
  HINTS ${QUANSER_LIBRARY_DIR} $ENV{QSDK_DIR}/lib PATHS /usr/lib /usr/local/lib)

if(NOT QUANSER_PSTREAM_INCLUDE OR NOT QUANSER_COMMUNICATIONS_LIB)
  message(FATAL_ERROR
    "Quanser SDK not found (quanser_persistent_stream.h / libquanser_communications). "
    "Build on the QDrone 2, or set QUANSER_INCLUDE_DIR and QUANSER_LIBRARY_DIR.")
endif()
set(QUANSER_LIBS ${QUANSER_COMMUNICATIONS_LIB})
foreach(lib QUANSER_RUNTIME_LIB QUANSER_COMMON_LIB)
  if(${lib})
    list(APPEND QUANSER_LIBS ${${lib}})
  endif()
endforeach()
message(STATUS "Quanser include: ${QUANSER_PSTREAM_INCLUDE}")
message(STATUS "Quanser libraries: ${QUANSER_LIBS}")

add_executable(qdrone2_hardware_node
  src/hardware_node.cpp
  src/stream_interface.cpp)
target_include_directories(qdrone2_hardware_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${QUANSER_PSTREAM_INCLUDE})
# Platform macro used by the Quanser headers on the QDrone 2 (NVIDIA Jetson).
target_compile_definitions(qdrone2_hardware_node PRIVATE _NVIDIA)
target_link_libraries(qdrone2_hardware_node ${QUANSER_LIBS} pthread)
ament_target_dependencies(qdrone2_hardware_node rclcpp std_msgs)

install(TARGETS qdrone2_hardware_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
# rt/ holds the built model when present (plus its README and a placeholder note)
install(DIRECTORY launch config rt docs DESTINATION share/${PROJECT_NAME}/)

if(BUILD_TESTING)
  # Protocol and trigger-gate tests: no Quanser SDK or running model needed.
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_stream_protocol test/test_stream_protocol.cpp)
  target_include_directories(test_stream_protocol PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
endif()

ament_package()
