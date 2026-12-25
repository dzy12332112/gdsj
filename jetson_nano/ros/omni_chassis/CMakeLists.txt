cmake_minimum_required(VERSION 3.0.2)
project(omni_chassis)
find_package(catkin REQUIRED)
catkin_package()
catkin_install_python(PROGRAMS scripts/chassis_node.py scripts/navigation.py DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY config launch DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
install(PROGRAMS scripts/dwa_bound.py DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/scripts)

