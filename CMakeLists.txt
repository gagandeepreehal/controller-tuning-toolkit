cmake_minimum_required(VERSION 3.16)
project(controller_tuning_toolkit VERSION 0.1.0 LANGUAGES CXX)

include(CTest)
include(GNUInstallDirs)

add_library(controller_pid src/longitudinal_pid_controller.cpp)
target_compile_features(controller_pid PUBLIC cxx_std_20)
target_include_directories(controller_pid PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/controller_tuning>"
)

add_library(controller_pure_pursuit src/pure_pursuit.cpp)
target_compile_features(controller_pure_pursuit PUBLIC cxx_std_20)
target_include_directories(controller_pure_pursuit PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/controller_tuning>"
)

add_executable(controller-pursuit src/pursuit_main.cpp)
target_link_libraries(controller-pursuit PRIVATE controller_pure_pursuit)

add_executable(controller src/main.cpp)
target_link_libraries(controller PRIVATE controller_pid)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(controller_pid PRIVATE -Wall -Wextra -Wpedantic)
  target_compile_options(controller_pure_pursuit PRIVATE -Wall -Wextra -Wpedantic)
  target_compile_options(controller-pursuit PRIVATE -Wall -Wextra -Wpedantic)
  target_compile_options(controller PRIVATE -Wall -Wextra -Wpedantic)
endif()

if(BUILD_TESTING)
  add_test(NAME controller-pid-stdin
    COMMAND "${CMAKE_COMMAND}"
      "-DCONTROLLER=$<TARGET_FILE:controller>"
      "-DTEST_INPUT=${CMAKE_CURRENT_SOURCE_DIR}/tests/pid_samples.csv"
      "-DINVALID_INPUT=${CMAKE_CURRENT_SOURCE_DIR}/tests/pid_invalid_sample.csv"
      -P "${CMAKE_CURRENT_SOURCE_DIR}/tests/native_controller.cmake")
  add_test(NAME controller-pure-pursuit-stdin
    COMMAND "${CMAKE_COMMAND}"
      "-DPURSUIT=$<TARGET_FILE:controller-pursuit>"
      "-DTEST_INPUT=${CMAKE_CURRENT_SOURCE_DIR}/tests/steering_samples.csv"
      -P "${CMAKE_CURRENT_SOURCE_DIR}/tests/pure_pursuit.cmake")
endif()

install(TARGETS controller controller_pid controller-pursuit controller_pure_pursuit)
install(FILES include/longitudinal_pid_controller.hpp include/pure_pursuit.hpp
        DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/controller_tuning")
