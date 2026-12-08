add_executable(pack_test PackTest.cc)
target_link_libraries(pack_test PRIVATE battery_core)
add_test(NAME pack COMMAND pack_test)

add_executable(flight_test FlightTest.cc)
target_link_libraries(flight_test PRIVATE gazebo_api)
add_dependencies(flight_test DroneBatterySystem)
add_test(NAME flight COMMAND flight_test "${PROJECT_SOURCE_DIR}/examples/flight.sdf")
add_test(NAME protection COMMAND flight_test "${PROJECT_SOURCE_DIR}/examples/flight.sdf" --limits)
add_test(NAME calibrated COMMAND flight_test "${PROJECT_SOURCE_DIR}/examples/flight.sdf" --calibrated)
add_test(NAME hover COMMAND flight_test "${PROJECT_SOURCE_DIR}/examples/flight.sdf" --hover)
set_tests_properties(flight protection calibrated hover PROPERTIES TIMEOUT 180
  ENVIRONMENT "GZ_SIM_SYSTEM_PLUGIN_PATH=$<TARGET_FILE_DIR:DroneBatterySystem>;GZ_IP=127.0.0.1")
