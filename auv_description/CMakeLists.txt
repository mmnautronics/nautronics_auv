cmake_minimum_required(VERSION 3.10)
project(auv_description)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/${PROJECT_NAME}.dsv.in")

# Table-driven thruster model (src/TableThruster.cc: CubeMars W30, T200), a
# gz-sim system loaded by the vehicle's xacro. Optional: machines without the Gazebo Harmonic development
# packages (CI, the Jetson) still build the package, and the xacro falls back
# to the stock gz Thruster with thruster_model:=gz.
find_package(gz-sim8 QUIET)
find_package(gz-plugin2 QUIET COMPONENTS register)
if(gz-sim8_FOUND AND gz-plugin2_FOUND)
  add_library(table_thruster_system SHARED src/TableThruster.cc)
  set_property(TARGET table_thruster_system PROPERTY CXX_STANDARD 17)
  target_link_libraries(table_thruster_system
    gz-sim8::gz-sim8
    gz-plugin2::register
  )
  install(TARGETS table_thruster_system LIBRARY DESTINATION lib)
else()
  message(WARNING "gz-sim8 development files not found: skipping table_thruster_system "
                  "(launch the sim with thruster_model:=gz)")
endif()

# xacro -> SDF with fluid added mass and collide bitmasks; launch/gazebo.launch.py
install(PROGRAMS scripts/urdf_to_sdf.py DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY
  launch
  config
  models
  worlds
  DESTINATION share/${PROJECT_NAME}
)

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
endif()

ament_package()
