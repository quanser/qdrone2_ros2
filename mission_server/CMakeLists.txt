cmake_minimum_required(VERSION 3.8)
project(qdrone2_mission_server)

# Ground-station package for the QDrone 2 (port of rt_models/QD2_MissionCtrl_2021a.slx):
#   joytsick_node.py  host game controller -> mission signals (+ Quanser stream server)
#   vrpn_server.py    VRPN motion capture -> 6 DOF pose and tracking status
#   vrpn_probe.py     lists the devices a VRPN server publishes (diagnostics)
#   circle_trajectory.py  desired pose for a circle at a fixed height (parameter motion)
#   flight_joystick_node.py  sticks + switches for the simple flight stack (qdrone2_flight)
# The joystick and VRPN nodes use the Quanser Python API (quanser.devices,
# quanser.communications), installed separately with pip.
#
# The C++ sources in src/ are copies of the drone-side nodes from the qdrone_2
# package and are not built here; build them from qdrone_2 on the drone.

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  Mission_Server/joytsick_node.py
  Mission_Server/vrpn_server.py
  Mission_Server/vrpn_probe.py
  Mission_Server/circle_trajectory.py
  Mission_Server/flight_joystick_node.py
  DESTINATION lib/${PROJECT_NAME})

install(FILES
  launch/mission_server_launch.py
  launch/flight_ground_launch.py
  DESTINATION share/${PROJECT_NAME}/launch)

install(FILES
  config/flight_joystick.yaml
  DESTINATION share/${PROJECT_NAME}/config)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
