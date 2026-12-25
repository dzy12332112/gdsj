cmake_minimum_required(VERSION 3.0.2)
project(omni_navigation)
find_package(catkin REQUIRED)
catkin_package()
catkin_install_python(PROGRAMS scripts/navigation.py DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY config launch maps rviz DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
# The launcher resolves this helper via $(find omni_navigation) in both workspaces.
install(PROGRAMS scripts/dwa_bound.py scripts/nav_map.py DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/scripts)
