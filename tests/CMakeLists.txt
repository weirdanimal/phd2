add_executable(MotionLimitTests guide_motion_limit_test.cpp pulse_policy_test.cpp motion_limiter_test.cpp settle_gate_test.cpp ${CMAKE_SOURCE_DIR}/src/motion_limiter.cpp)
target_include_directories(MotionLimitTests PRIVATE ${CMAKE_SOURCE_DIR}/src)
target_link_libraries(MotionLimitTests GTest::gtest_main)
add_test(NAME MotionLimitTests COMMAND MotionLimitTests)
