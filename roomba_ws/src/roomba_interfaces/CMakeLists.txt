cmake_minimum_required(VERSION 3.8)
project(roomba_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# Force CMake to find Python inside the active conda/mamba env
if(DEFINED ENV{CONDA_PREFIX})
  set(Python_EXECUTABLE "$ENV{CONDA_PREFIX}/bin/python" CACHE FILEPATH "" FORCE)
  set(Python_ROOT_DIR   "$ENV{CONDA_PREFIX}"             CACHE PATH   "" FORCE)
  set(Python3_EXECUTABLE "$ENV{CONDA_PREFIX}/bin/python" CACHE FILEPATH "" FORCE)
  set(Python3_ROOT_DIR   "$ENV{CONDA_PREFIX}"             CACHE PATH   "" FORCE)
endif()

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/SendOI.srv"
  "srv/Drive.srv"
  "srv/DriveDirect.srv"
  "srv/Motors.srv"
  "srv/LEDs.srv"
  "srv/Song.srv"
  "srv/SetDayTime.srv"
  "msg/BumpState.msg"
)

# --- CRITICAL: MUST EXPORT THE GENERATED RUNTIME DEPENDENCIES ---
ament_export_dependencies(rosidl_default_runtime)

ament_package()