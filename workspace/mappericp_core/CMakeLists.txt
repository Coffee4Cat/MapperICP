cmake_minimum_required(VERSION 3.20)
project(mappericp_core)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)

add_library(mappericp_core
  src/MathUtils.cpp
)
add_library(mappericp_core::mappericp_core ALIAS mappericp_core)

target_compile_features(mappericp_core PUBLIC cxx_std_20)
target_include_directories(mappericp_core PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>   
)
target_link_libraries(mappericp_core PUBLIC Eigen3::Eigen)
target_compile_options(mappericp_core PRIVATE -Wall -Wextra -Wpedantic)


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
