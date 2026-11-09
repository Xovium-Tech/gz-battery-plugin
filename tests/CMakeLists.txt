add_executable(pack_test PackTest.cc)
target_link_libraries(pack_test PRIVATE battery_core)
add_test(NAME pack COMMAND pack_test)
