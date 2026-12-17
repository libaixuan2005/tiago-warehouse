cmake_minimum_required(VERSION 3.8)
project(warehouse_planning)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME})
install(DIRECTORY models DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(${PROJECT_NAME}_test test TIMEOUT 90
    ENV PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1)
endif()
ament_package()
