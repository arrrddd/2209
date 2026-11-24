cmake_minimum_required(VERSION 3.8)
project(umpi_control)

if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(action_msgs REQUIRED)

# Generate ROS 2 Action Interfaces
rosidl_generate_interfaces(${PROJECT_NAME}
  "action/UmpiDock.action"
  DEPENDENCIES action_msgs
)

install(PROGRAMS
  umpi_control/umpi_control_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME umpi_control_node
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_umpi_control_node test/test_umpi_control_node.py
    TIMEOUT 60
    ENV PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
  )
endif()

ament_package()
