cmake_minimum_required(VERSION 3.10)
project(swarm_bringup)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

# Launch / config / markers must be installed here. setuptools data_files
# in setup.py resolve globs from the *build* directory during
# ament_python_install_package, so glob('launch/*.launch.py') often matches
# nothing — leaving share/swarm_bringup/ without launch/ (ros2 launch fails).
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(FILES resource/${PROJECT_NAME}
  DESTINATION share/ament_index/resource_index/packages)
install(FILES package.xml DESTINATION share/${PROJECT_NAME})

# Plain scripts — no setuptools console_scripts wrapper (avoids
# PackageNotFoundError('swarm-bringup') with symlink / editable installs).
install(PROGRAMS
  scripts/tf_bridge_node
  scripts/tf_audit
  scripts/swarm_health
  DESTINATION lib/${PROJECT_NAME})

ament_package()
