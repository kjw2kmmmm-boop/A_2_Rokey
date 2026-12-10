cmake_minimum_required(VERSION 3.8)
project(solvent_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# msg/, srv/, action/ 폴더의 인터페이스 파일을 자동으로 수집
# (새 파일 추가 후에는 colcon build 를 다시 실행하면 반영됨)
file(GLOB _msg_files    RELATIVE ${CMAKE_CURRENT_SOURCE_DIR} CONFIGURE_DEPENDS msg/*.msg)
file(GLOB _srv_files    RELATIVE ${CMAKE_CURRENT_SOURCE_DIR} CONFIGURE_DEPENDS srv/*.srv)
file(GLOB _action_files RELATIVE ${CMAKE_CURRENT_SOURCE_DIR} CONFIGURE_DEPENDS action/*.action)
set(_interface_files ${_msg_files} ${_srv_files} ${_action_files})

if(_interface_files)
  rosidl_generate_interfaces(${PROJECT_NAME}
    ${_interface_files}
    DEPENDENCIES std_msgs geometry_msgs builtin_interfaces
  )
else()
  message(WARNING "solvent_interfaces: msg/srv/action 폴더에 인터페이스 파일이 없습니다.")
endif()

ament_export_dependencies(rosidl_default_runtime)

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
