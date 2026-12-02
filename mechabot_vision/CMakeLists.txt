cmake_minimum_required(VERSION 3.8)
project(mechabot_vision)
find_package(ament_cmake REQUIRED)
install(PROGRAMS
  scripts/monocular_motion.py
  scripts/sim_stereo_relay.py
  scripts/stereo_vision.py
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch urdf DESTINATION share/${PROJECT_NAME})
install(FILES README.md LICENSE NOTICE DESTINATION share/${PROJECT_NAME})
ament_package()
