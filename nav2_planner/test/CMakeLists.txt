# Test dynamic parameters
ament_add_gtest(test_dynamic_parameters
  test_dynamic_parameters.cpp
)
ament_target_dependencies(test_dynamic_parameters
  ${dependencies}
)
target_link_libraries(test_dynamic_parameters
  ${library_name}
)

ament_add_gtest(test_terminal_segment test_terminal_segment.cpp TIMEOUT 90)
ament_target_dependencies(test_terminal_segment ${dependencies})
target_link_libraries(test_terminal_segment ${library_name})
