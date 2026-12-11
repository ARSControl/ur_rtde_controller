cmake_minimum_required(VERSION 3.5)
project(ur_rtde_controller)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -O3")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O3")

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find Dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)

# Find Messages Dependencies
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(std_srvs REQUIRED)

# Find Messages Generation Dependencies
find_package(rosidl_default_generators REQUIRED)

# Eigen3 Dependencies
find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)

# UR_RTDE Dependencies
find_package(ur_rtde REQUIRED)

# Identified Dynamic Model (Pinocchio, Parameter Files in YAML)
find_package(pinocchio REQUIRED)
find_package(yaml-cpp REQUIRED)
if(TARGET yaml-cpp::yaml-cpp)
  set(YAML_CPP_TARGET yaml-cpp::yaml-cpp)
else()
  set(YAML_CPP_TARGET yaml-cpp)
endif()

# Set Cusom Messages
set(msg_files
  "msg/CartesianPoint.msg"
  "msg/RobotDynamics.msg"
)

# Set Custom Services
set(srv_files
  "srv/RobotiQGripperControl.srv"
  "srv/GetForwardKinematic.srv"
  "srv/GetInverseKinematic.srv"
  "srv/StartFreedriveMode.srv"
  "srv/GetRobotStatus.srv"
  "srv/GetGripperPosition.srv"
)

# Generate Messages, Services and Actions
rosidl_generate_interfaces(${PROJECT_NAME}
  ${msg_files}
  ${srv_files}
  DEPENDENCIES  std_msgs sensor_msgs geometry_msgs trajectory_msgs std_srvs
)

# add_definitions(${EIGEN3_DEFINITIONS})

# Include C++ Directories
include_directories(
  include
  ${rclcpp_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
  ${${PROJECT_NAME}_INCLUDE_DIRS}
)

# Joint Trajectory Sampler Library
add_library(joint_trajectory_sampler STATIC src/trajectory/joint_trajectory_sampler.cpp)
target_include_directories(joint_trajectory_sampler PUBLIC include)
target_link_libraries(joint_trajectory_sampler Eigen3::Eigen)

ament_export_dependencies(rosidl_default_runtime)

# UR Dynamic Model Library (Identified Parameter Files)
add_library(ur_dynamic_model STATIC src/dynamics/ur_dynamic_model.cpp)
target_include_directories(ur_dynamic_model PUBLIC include)
target_link_libraries(ur_dynamic_model PUBLIC pinocchio::pinocchio Eigen3::Eigen PRIVATE ${YAML_CPP_TARGET})
set_target_properties(ur_dynamic_model PROPERTIES POSITION_INDEPENDENT_CODE ON)

# RTDE Controller - C++ Executables
add_executable(rtde_controller src/rtde_controller/rtde_controller.cpp)
ament_target_dependencies(rtde_controller rclcpp std_msgs sensor_msgs geometry_msgs trajectory_msgs std_srvs)
rosidl_get_typesupport_target(rtde_controller ${PROJECT_NAME} rosidl_typesupport_cpp)
target_link_libraries(rtde_controller ${PROJECT_NAME}__rosidl_typesupport_cpp "${cpp_typesupport_target}" ur_rtde::rtde joint_trajectory_sampler ur_dynamic_model)

# Install C++ Executables
install(TARGETS
  rtde_controller
  DESTINATION lib/${PROJECT_NAME}
)

# Install Python Modules
ament_python_install_package(scripts)

# Install Python Scripts
install(PROGRAMS
  scripts/joint_command_publisher.py
  scripts/generate_trajectory.py
  scripts/move_robot.py
  DESTINATION lib/${PROJECT_NAME}
)

# Install Launch Files
install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}/
  PATTERN "robots" EXCLUDE
)

# Robot Profiles: share/<pkg>/config/robots is a link to the source folder, so that new profiles and identification
# results (written by ur_dynamics_identification) land in this repository without a rebuild.
# -DUR_ROBOTS_INSTALL_COPY=ON installs a copy instead (deployment without the sources)
option(UR_ROBOTS_INSTALL_COPY "Install a copy of config/robots instead of a link to the source folder" OFF)
if(UR_ROBOTS_INSTALL_COPY)
  install(DIRECTORY config/robots DESTINATION share/${PROJECT_NAME}/config)
else()
  install(CODE "
    set(link \"\$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/config/robots\")
    if(EXISTS \"\${link}\" AND NOT IS_SYMLINK \"\${link}\")
      file(REMOVE_RECURSE \"\${link}\")
    endif()
    file(MAKE_DIRECTORY \"\$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/config\")
    file(CREATE_LINK \"${CMAKE_CURRENT_SOURCE_DIR}/config/robots\" \"\${link}\" SYMBOLIC)
    message(STATUS \"Robot profiles: \${link} -> ${CMAKE_CURRENT_SOURCE_DIR}/config/robots\")
  ")
endif()

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  #set(ament_cmake_copyright_FOUND TRUE)
  #set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
