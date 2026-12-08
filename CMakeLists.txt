cmake_minimum_required(VERSION 3.16)
project(gz_battery_plugin VERSION 0.2.0 LANGUAGES CXX)

include(GNUInstallDirs)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
add_compile_options($<$<CXX_COMPILER_ID:GNU,Clang>:-Wall>
                    $<$<CXX_COMPILER_ID:GNU,Clang>:-Wextra>
                    $<$<CXX_COMPILER_ID:GNU,Clang>:-Wpedantic>)

set(GZ_DISTRO harmonic CACHE STRING "Gazebo release")
set_property(CACHE GZ_DISTRO PROPERTY STRINGS harmonic jetty)
if(NOT GZ_DISTRO MATCHES "^(harmonic|jetty)$")
  message(FATAL_ERROR "Choose -DGZ_DISTRO=harmonic or -DGZ_DISTRO=jetty")
endif()
if(DEFINED BATTERY_DISTRO AND NOT BATTERY_DISTRO STREQUAL GZ_DISTRO)
  message(FATAL_ERROR "Use a separate build directory for each Gazebo major version")
endif()
set(BATTERY_DISTRO "${GZ_DISTRO}" CACHE INTERNAL "Configured Gazebo release")

add_library(battery_core STATIC src/Battery.cc)
set_target_properties(battery_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(battery_core PUBLIC include)

add_library(gazebo_api INTERFACE)
if(GZ_DISTRO STREQUAL harmonic)
  find_package(gz-sim8 8 REQUIRED)
  find_package(gz-plugin2 2 REQUIRED COMPONENTS register)
  find_package(gz-transport13 13 REQUIRED)
  find_package(gz-msgs10 10 REQUIRED)
  target_link_libraries(gazebo_api INTERFACE gz-sim8::gz-sim8 gz-plugin2::register
    gz-transport13::gz-transport13 gz-msgs10::gz-msgs10)
else()
  find_package(gz-sim 10 REQUIRED)
  find_package(gz-plugin 4 REQUIRED COMPONENTS register)
  find_package(gz-transport 15 REQUIRED)
  find_package(gz-msgs 12 REQUIRED)
  target_link_libraries(gazebo_api INTERFACE gz-sim::gz-sim gz-plugin::register
    gz-transport::gz-transport gz-msgs::gz-msgs)
endif()

add_library(DroneBatterySystem SHARED src/DroneBatterySystem.cc)
target_link_libraries(DroneBatterySystem PRIVATE battery_core gazebo_api)
install(TARGETS DroneBatterySystem LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR})
install(FILES LICENSE README.md DESTINATION ${CMAKE_INSTALL_DATADIR}/${PROJECT_NAME})

# GitHub source downloads omit tests, examples and CI.
set(tests_available OFF)
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/tests/CMakeLists.txt")
  set(tests_available ON)
endif()
option(BUILD_TESTING "Build unit and simulator tests" ${tests_available})
if(BUILD_TESTING)
  enable_testing()
  add_subdirectory(tests)
endif()
