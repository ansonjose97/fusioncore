include(GoogleTest)

# Helper function to add a test
function(fc_add_test TEST_NAME)
    add_executable(${TEST_NAME} ${TEST_NAME}.cpp)
    target_link_libraries(${TEST_NAME} PRIVATE
        fusioncore_fusion
        fusioncore_transport
        fusioncore_pipeline
        GTest::gtest_main
    )
    gtest_discover_tests(${TEST_NAME})
endfunction()

fc_add_test(test_kalman)
fc_add_test(test_association)
fc_add_test(test_time_sync)
fc_add_test(test_track_manager)
fc_add_test(test_bounded_queue)
fc_add_test(test_dds_roundtrip)
