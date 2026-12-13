cmake_minimum_required(VERSION 3.8)
project(fuga_bringup)

find_package(ament_cmake REQUIRED)

# Paquete sin C++: instala los launch files y los scripts del benchmark
install(DIRECTORY launch rviz DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/benchmark.py scripts/plot_benchmark.py
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_plot_benchmark test/test_plot_benchmark.py)
endif()

ament_package()
