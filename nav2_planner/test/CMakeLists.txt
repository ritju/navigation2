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

ament_add_gtest(test_fast_path_corridor test_fast_path_corridor.cpp)
ament_target_dependencies(test_fast_path_corridor ${dependencies})
target_link_libraries(test_fast_path_corridor ${library_name})
