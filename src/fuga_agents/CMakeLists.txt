cmake_minimum_required(VERSION 3.16)
project(fuga_agents LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()


# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(fuga_cpp_navigate_to_pose REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(fuga_interfaces REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(Eigen3 REQUIRED)

# Deteccion de fronteras: sin dependencias de ROS, en su propia libreria para poder testearla
add_library(fuga_frontiers STATIC src/frontiers.cpp)
target_include_directories(fuga_frontiers PUBLIC include)

add_executable(fuga_agents
  src/main.cpp
  src/fuga_agent.cpp
  src/wall_following_agent.cpp
  src/wall_follower.cpp
  src/pledge.cpp
  src/frontier_explorer.cpp
  src/graph_explorer.cpp)
target_include_directories(fuga_agents PUBLIC include)
target_link_libraries(fuga_agents PUBLIC
  rclcpp::rclcpp
  sensor_msgs::sensor_msgs
  geometry_msgs::geometry_msgs
  nav_msgs::nav_msgs
  fuga_cpp_navigate_to_pose::navigate_to_pose
  fuga_frontiers
  tf2::tf2
  tf2_ros::tf2_ros
  ${fuga_interfaces_TARGETS})

# Observation of the learned policy: no ROS, no ONNX Runtime, always built and tested
add_library(fuga_policy_observation STATIC src/policy_observation.cpp)
target_include_directories(fuga_policy_observation PUBLIC include)
target_link_libraries(fuga_agents PUBLIC fuga_policy_observation)

# Explorer on the cell grid (graph_explorer): pure too
add_library(fuga_graph_driver STATIC src/graph_driver.cpp)
target_include_directories(fuga_graph_driver PUBLIC include)
target_link_libraries(fuga_graph_driver PUBLIC fuga_policy_observation PRIVATE Eigen3::Eigen)
target_link_libraries(fuga_agents PUBLIC fuga_graph_driver)

# policy_agent (N9) needs ONNX Runtime, which is not in apt nor rosdep: unpack the
# release tarball (onnxruntime-linux-x64-<v>.tgz) and point ONNXRUNTIME_ROOT at it.
# Without it the rest builds as before (CI) and policy_agent is left out
set(ONNXRUNTIME_ROOT "$ENV{HOME}/.local/onnxruntime" CACHE PATH "Unpacked ONNX Runtime")
find_path(ONNXRUNTIME_INCLUDE_DIR onnxruntime_cxx_api.h HINTS ${ONNXRUNTIME_ROOT}/include)
find_library(ONNXRUNTIME_LIBRARY onnxruntime HINTS ${ONNXRUNTIME_ROOT}/lib)
if(ONNXRUNTIME_INCLUDE_DIR AND ONNXRUNTIME_LIBRARY)
  add_library(fuga_policy_model STATIC src/policy_model.cpp)
  target_include_directories(fuga_policy_model PUBLIC include ${ONNXRUNTIME_INCLUDE_DIR})
  target_link_libraries(fuga_policy_model PUBLIC ${ONNXRUNTIME_LIBRARY} fuga_policy_observation)
  target_sources(fuga_agents PRIVATE src/policy_agent.cpp)
  target_compile_definitions(fuga_agents PRIVATE FUGA_HAS_ONNXRUNTIME)
  target_link_libraries(fuga_agents PUBLIC fuga_policy_model ament_index_cpp::ament_index_cpp)
  # libonnxruntime.so lives outside /usr: keep its folder in the installed binary's RPATH
  set_target_properties(fuga_agents PROPERTIES INSTALL_RPATH_USE_LINK_PATH TRUE)
  install(DIRECTORY models DESTINATION share/${PROJECT_NAME})
else()
  message(WARNING "ONNX Runtime not found in ONNXRUNTIME_ROOT=${ONNXRUNTIME_ROOT}: "
    "building without policy_agent")
endif()

install(TARGETS fuga_agents RUNTIME DESTINATION lib/${PROJECT_NAME})


if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_frontiers test/test_frontiers.cpp)
  target_link_libraries(test_frontiers fuga_frontiers)
  ament_add_gtest(test_policy_observation test/test_policy_observation.cpp)
  target_link_libraries(test_policy_observation fuga_policy_observation)
  # Links the nodes: the logic of the wall agents lives in them
  ament_add_gtest(test_wall_agents test/test_wall_agents.cpp
    src/fuga_agent.cpp src/wall_following_agent.cpp src/wall_follower.cpp src/pledge.cpp)
  target_include_directories(test_wall_agents PRIVATE include)
  target_link_libraries(test_wall_agents
    rclcpp::rclcpp
    sensor_msgs::sensor_msgs
    geometry_msgs::geometry_msgs
    nav_msgs::nav_msgs
    tf2::tf2
    tf2_ros::tf2_ros
    ${fuga_interfaces_TARGETS})
  ament_add_gtest(test_graph_driver test/test_graph_driver.cpp)
  target_link_libraries(test_graph_driver fuga_graph_driver)
  target_compile_definitions(test_graph_driver PRIVATE
    FUGA_TEST_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test")
  if(TARGET fuga_policy_model)
    # The C++ model against the PyTorch logits written by export_onnx.py
    ament_add_gtest(test_policy_parity test/test_policy_parity.cpp)
    target_link_libraries(test_policy_parity fuga_policy_model)
    target_compile_definitions(test_policy_parity PRIVATE
      FUGA_MODELS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/models")
  endif()
endif()

ament_package()
