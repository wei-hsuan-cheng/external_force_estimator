cmake_minimum_required(VERSION 3.14)
project(external_force_estimator LANGUAGES CXX)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(pinocchio REQUIRED)
set(DEPENDENCIES
  controller_interface
  generate_parameter_library
  geometry_msgs
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  realtime_tools
)
foreach(dependency IN LISTS DEPENDENCIES)
  find_package(${dependency} REQUIRED)
endforeach()

generate_parameter_library(momentum_observer_parameters config/momentum_observer_parameter.yaml)

add_library(${PROJECT_NAME} SHARED
  src/joint_friction.cpp
  src/joint_space_model.cpp
  src/momentum_observer.cpp
  src/momentum_observer_estimator.cpp
  src/external_force_estimator.cpp
  src/external_force_estimator_controller.cpp
)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME} PUBLIC
  Eigen3::Eigen
  pinocchio::pinocchio
  momentum_observer_parameters
)
ament_target_dependencies(${PROJECT_NAME} PUBLIC ${DEPENDENCIES})
target_compile_definitions(${PROJECT_NAME} PUBLIC PLUGINLIB__DISABLE_BOOST_FUNCTIONS)
pluginlib_export_plugin_description_file(controller_interface external_force_estimator_plugin.xml)

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(FILES README.md external_force_estimator_plugin.xml DESTINATION share/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME} momentum_observer_parameters
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(momentum_observer_test test/momentum_observer_test.cpp)
  target_link_libraries(momentum_observer_test ${PROJECT_NAME})
  target_compile_definitions(momentum_observer_test PRIVATE
    TEST_URDF="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/six_dof_arm.urdf"
  )
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3 pinocchio ${DEPENDENCIES})
ament_package()
