cmake_minimum_required(VERSION 3.5)
project(qdrone2_vision)

# AprilTag mapping example for the QDrone 2: builds a map of the AprilTags (36h11) in a room from the
# drone's own cameras by bundle adjustment, without motion capture. A starting point for a tag based
# localization. Independent of the flight stacks.
#   qdrone2_tag_mapping   tag map by bundle adjustment (online from the cameras, or offline from a log)
#   qdrone2_tag_print     printable tags (no ROS)
#   transform_tag_map.py  moves a map into the studio frame (x, y on the floor, z up)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

# Quanser SDK (headers in /usr/include/quanser): the Media API reads the cameras. _NVIDIA selects the
# Orin build of the SDK headers.
add_definitions(-D_NVIDIA)
set(QUANSER_MEDIA_LIBS -lquanser_media -lquanser_runtime -lquanser_common)

# ------------------------------------------------------------------ dependencies
find_package(OpenCV QUIET COMPONENTS core imgproc imgcodecs calib3d highgui)
# AprilRobotics apriltag C library (v3.1 to v3.3 build with the CMake 3.10 of Ubuntu 18.04):
#   git clone -b v3.3.0 https://github.com/AprilRobotics/apriltag.git
#   cd apriltag && cmake -B build -DCMAKE_BUILD_TYPE=Release -DBUILD_PYTHON_WRAPPER=OFF
#   sudo cmake --build build --target install && sudo ldconfig
find_package(apriltag QUIET)
if(TARGET apriltag::apriltag)
  set(APRILTAG_LIBS apriltag::apriltag)
else()
  find_library(APRILTAG_LIBRARY NAMES apriltag)
  find_path(APRILTAG_INCLUDE_DIR NAMES apriltag/apriltag.h)
  if(APRILTAG_LIBRARY AND APRILTAG_INCLUDE_DIR)
    set(APRILTAG_LIBS ${APRILTAG_LIBRARY})
    include_directories(${APRILTAG_INCLUDE_DIR})
  endif()
endif()
find_package(yaml-cpp QUIET)
if(TARGET yaml-cpp)
  set(YAMLCPP_LIBS yaml-cpp)
elseif(YAML_CPP_LIBRARIES)
  set(YAMLCPP_LIBS ${YAML_CPP_LIBRARIES})
  include_directories(${YAML_CPP_INCLUDE_DIR})
else()
  find_package(PkgConfig QUIET)
  if(PKG_CONFIG_FOUND)
    pkg_check_modules(YAMLCPP_PC QUIET yaml-cpp)
    if(YAMLCPP_PC_FOUND)
      set(YAMLCPP_LIBS ${YAMLCPP_PC_LIBRARIES})
      include_directories(${YAMLCPP_PC_INCLUDE_DIRS})
      link_directories(${YAMLCPP_PC_LIBRARY_DIRS})
    endif()
  endif()
endif()
if(NOT OpenCV_FOUND)
  message(FATAL_ERROR "OpenCV (core imgproc imgcodecs calib3d highgui) not found: qdrone2_vision needs it")
endif()
message(STATUS "qdrone2_vision: OpenCV ${OpenCV_VERSION}, apriltag: ${APRILTAG_LIBS}, yaml-cpp: ${YAMLCPP_LIBS}")
set(INC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> ${OpenCV_INCLUDE_DIRS})

if(NOT APRILTAG_LIBS OR NOT YAMLCPP_LIBS)
  message(FATAL_ERROR "apriltag or yaml-cpp not found: qdrone2_vision needs both "
                      "(see docs/QDrone2_Tag_Mapping.md, section Installation)")
endif()

# ------------------------------------------------------------------ mapping node and tag printer
set(VISION_LIBS ${APRILTAG_LIBS} ${YAMLCPP_LIBS} ${OpenCV_LIBS} pthread)
add_executable(qdrone2_tag_mapping src/qdrone2_tag_mapping.cpp)
target_include_directories(qdrone2_tag_mapping PUBLIC ${INC})
target_link_libraries(qdrone2_tag_mapping ${VISION_LIBS} ${QUANSER_MEDIA_LIBS})
ament_target_dependencies(qdrone2_tag_mapping rclcpp rcl_interfaces std_msgs sensor_msgs)

add_executable(qdrone2_tag_print src/qdrone2_tag_print.cpp)
target_include_directories(qdrone2_tag_print PUBLIC ${INC})
target_link_libraries(qdrone2_tag_print ${VISION_LIBS})

install(TARGETS qdrone2_tag_mapping qdrone2_tag_print DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/transform_tag_map.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME}/)

ament_package()
