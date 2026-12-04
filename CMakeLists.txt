cmake_minimum_required(VERSION 3.8)
project(sonar_msgs_translators)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
find_package(rclcpp REQUIRED)
find_package(norbit_wbms_interfaces REQUIRED)
find_package(marine_acoustic_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

# ------------------ norbit conversions lib -----------------
add_library(norbit_wbms_conversions SHARED
  src/norbit_wbms_conversions.cpp
)

target_include_directories(norbit_wbms_conversions PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(norbit_wbms_conversions
  builtin_interfaces
  norbit_wbms_interfaces
  marine_acoustic_msgs
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  TARGETS norbit_wbms_conversions
  EXPORT export_norbit_wbms_conversions
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

ament_export_targets(
  export_norbit_wbms_conversions
  HAS_LIBRARY_TARGET
)

ament_export_dependencies(
  builtin_interfaces
  norbit_wbms_interfaces
  marine_acoustic_msgs
)


# ------------------ norbit watercolumn node -----------------
add_executable(norbit_watercolumn_translator_node
  src/norbit_watercolumn_translator_node.cpp
)

target_link_libraries(norbit_watercolumn_translator_node
  norbit_wbms_conversions
)

ament_target_dependencies(norbit_watercolumn_translator_node
  rclcpp
  norbit_wbms_interfaces
  marine_acoustic_msgs
)

install(TARGETS norbit_watercolumn_translator_node
  DESTINATION lib/${PROJECT_NAME}
)

# ------------------ norbit bathymetry node -----------------
add_executable(norbit_bathymetry_translator_node
  src/norbit_bathymetry_translator_node.cpp
)

target_link_libraries(norbit_bathymetry_translator_node
  norbit_wbms_conversions
)

ament_target_dependencies(norbit_bathymetry_translator_node
  rclcpp
  norbit_wbms_interfaces
  marine_acoustic_msgs
)

install(TARGETS norbit_bathymetry_translator_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_norbit_wbms_conversions
    test/test_norbit_wbms_conversions.cpp
  )
  if(TARGET test_norbit_wbms_conversions)
    target_link_libraries(test_norbit_wbms_conversions
      norbit_wbms_conversions
    )
    ament_target_dependencies(test_norbit_wbms_conversions
      builtin_interfaces
      norbit_wbms_interfaces
      marine_acoustic_msgs
    )
  endif()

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
