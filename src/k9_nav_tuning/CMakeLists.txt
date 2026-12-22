cmake_minimum_required(VERSION 3.16)
project(k9_nav_tuning)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    tools/nav_eval.py
    tools/nav_sweep.py
    tools/doorway_world.py
    tools/follow_target_sim.py
    tools/follow_gt_eval.py
    tools/follow_safety_eval.py
    tools/sim_safety_inputs.py
    tools/sim_safety_ready.py
    tools/sim_spin_server.py
  DESTINATION lib/${PROJECT_NAME}
)

install(
  FILES
    tools/nav_geometry.py
    tools/nav_overlay.py
    tools/follow_scenario.py
    tools/uwb_sim_model.py
  DESTINATION lib/${PROJECT_NAME}
)

install(FILES README.md DESTINATION share/${PROJECT_NAME})

install(
  DIRECTORY test
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_nav_tools test/test_nav_tools.py
    TIMEOUT 60
  )
  ament_add_pytest_test(test_follow_scenario test/test_follow_scenario.py
    TIMEOUT 60
  )
endif()

ament_package()
