cmake_minimum_required(VERSION 3.8)
project(warehouse_simulation)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)

# ros2 launch 从安装目录中定位地图、模型、启动文件和节点。
install(DIRECTORY config launch models worlds
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
)
install(PROGRAMS scripts/crossing_controller.py scripts/navigate.py scripts/delivery.py
  scripts/fleet.py scripts/patrol.py
  DESTINATION lib/${PROJECT_NAME}
)
install(FILES scripts/warehouse_map.py scripts/laser_pose.py scripts/delivery_scene.py
  scripts/box_vision.py scripts/box_yolo.py scripts/dispatch.py scripts/semantic_orders.py
  scripts/local_control.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(warehouse_navigation test
    ENV PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
  )
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
