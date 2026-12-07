cmake_minimum_required(VERSION 3.16)
project(sts_servo_sdk VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()

option(STS_BUILD_TESTS "Build the GoogleTest unit tests" ON)

find_package(Threads REQUIRED)

add_library(sts_servo_sdk
  src/protocol.cpp
  src/servo_bus.cpp
  src/state_machine.cpp
  src/fake_servo_bus.cpp
  src/posix_serial.cpp
)
add_library(sts_servo_sdk::sts_servo_sdk ALIAS sts_servo_sdk)
target_include_directories(sts_servo_sdk PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_options(sts_servo_sdk PRIVATE -Wall -Wextra -Wpedantic -Werror)
target_link_libraries(sts_servo_sdk PUBLIC Threads::Threads)
set_target_properties(sts_servo_sdk PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(sts_cli tools/sts_cli.cpp)
target_link_libraries(sts_cli PRIVATE sts_servo_sdk)
target_compile_options(sts_cli PRIVATE -Wall -Wextra -Wpedantic -Werror)

# ---- install + CMake package config, so find_package(sts_servo_sdk) works ----
include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

install(TARGETS sts_servo_sdk EXPORT sts_servo_sdkTargets
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  INCLUDES DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(TARGETS sts_cli RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(EXPORT sts_servo_sdkTargets
  NAMESPACE sts_servo_sdk::
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/sts_servo_sdk)

configure_package_config_file(cmake/sts_servo_sdkConfig.cmake.in
  ${CMAKE_CURRENT_BINARY_DIR}/sts_servo_sdkConfig.cmake
  INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/sts_servo_sdk)
write_basic_package_version_file(${CMAKE_CURRENT_BINARY_DIR}/sts_servo_sdkConfigVersion.cmake
  COMPATIBILITY SameMinorVersion)
install(FILES
  ${CMAKE_CURRENT_BINARY_DIR}/sts_servo_sdkConfig.cmake
  ${CMAKE_CURRENT_BINARY_DIR}/sts_servo_sdkConfigVersion.cmake
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/sts_servo_sdk)

# ---- tests ----
if(STS_BUILD_TESTS)
  enable_testing()
  find_package(GTest REQUIRED)
  add_executable(sts_servo_sdk_tests
    tests/test_protocol.cpp
    tests/test_servo_bus.cpp
    tests/test_state_machine.cpp)
  target_link_libraries(sts_servo_sdk_tests PRIVATE sts_servo_sdk GTest::gtest_main)
  include(GoogleTest)
  gtest_discover_tests(sts_servo_sdk_tests)
endif()

# ---- Debian package: cpack -G DEB ----
set(CPACK_GENERATOR DEB)
set(CPACK_PACKAGE_NAME libsts-servo-sdk-dev)
set(CPACK_PACKAGE_VERSION ${PROJECT_VERSION})
set(CPACK_PACKAGE_DESCRIPTION_SUMMARY "Feetech STS3215 serial protocol library and CLI")
set(CPACK_PACKAGE_CONTACT "Hyungjoo Jeon")
set(CPACK_DEBIAN_PACKAGE_MAINTAINER "Hyungjoo Jeon")
set(CPACK_DEBIAN_PACKAGE_SECTION devel)
set(CPACK_DEBIAN_PACKAGE_SHLIBDEPS ON)
set(CPACK_DEBIAN_FILE_NAME DEB-DEFAULT)
set(CPACK_PACKAGING_INSTALL_PREFIX /usr)
include(CPack)
