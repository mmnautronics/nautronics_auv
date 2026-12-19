cmake_minimum_required(VERSION 3.8)
project(auv_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# --- DEPENDENCIES ---
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

# --- LIST OF MESSAGES AND SERVICES ---
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/SetVehicleMode.srv"   
  "msg/VehicleStatus.msg"    
  "msg/TorpedoTarget.msg"
  "msg/DetectedObject.msg"
  "msg/DetectionArray.msg"
  "action/VisualServoing.action"
  "action/YawAndScan.action"
  "action/BlindPush.action"
  "action/ReturnLoop.action"
  "action/Roll.action"
  "action/CenterTarget.action"
  "action/FollowPath.action"
  "msg/DetectedPipe.msg"
  "msg/PositionYawTarget.msg"
  "msg/AxisDemand.msg"
  "msg/MotionReference.msg"
  "msg/SlalomPipe.msg"
  "msg/SlalomLayer.msg"
  "msg/SlalomLayers.msg"

  DEPENDENCIES std_msgs geometry_msgs builtin_interfaces
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
