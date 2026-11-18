cmake_minimum_required(VERSION 3.8)
project(safe_drive_scenario)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(gazebo_dev REQUIRED)

add_library(safe_drive_pedestrian_gait SHARED src/pedestrian_gait_plugin.cpp)
target_include_directories(safe_drive_pedestrian_gait PRIVATE ${gazebo_dev_INCLUDE_DIRS})
target_link_libraries(safe_drive_pedestrian_gait ${gazebo_dev_LIBRARIES})
target_compile_features(safe_drive_pedestrian_gait PRIVATE cxx_std_17)
add_library(safe_drive_pedestrian_appearance SHARED src/pedestrian_appearance_plugin.cpp)
target_include_directories(safe_drive_pedestrian_appearance PRIVATE ${gazebo_dev_INCLUDE_DIRS})
target_link_libraries(safe_drive_pedestrian_appearance ${gazebo_dev_LIBRARIES})

install(TARGETS safe_drive_pedestrian_gait safe_drive_pedestrian_appearance
        LIBRARY DESTINATION lib)

ament_python_install_package(${PROJECT_NAME})

install(
  PROGRAMS scripts/scenario_manager scripts/traffic_signal scripts/signal_crossing
           scripts/unsignalized_yield
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY launch models
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
)

install(
  FILES config/sudden_pedestrian.yaml config/traffic_signal.yaml config/signal_crossing.yaml
        config/unsignalized_crossing.yaml config/unsignalized_crossing_southbound.yaml
        config/unsignalized_crossing_occluded.yaml
        config/late_green_crossing.yaml
        config/late_crossing_demo.yaml config/late_crossing_demo_contact.yaml
  DESTINATION share/${PROJECT_NAME}/config
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_sudden_pedestrian test/test_sudden_pedestrian.py)
  ament_add_pytest_test(test_traffic_signal test/test_traffic_signal.py)
  ament_add_pytest_test(test_signal_crossing test/test_signal_crossing.py)
  ament_add_pytest_test(test_unsignalized_yield test/test_unsignalized_yield.py)
endif()

ament_package()
