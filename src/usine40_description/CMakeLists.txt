cmake_minimum_required(VERSION 3.16)
project(usine40_description)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config models worlds
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE
)

ament_environment_hooks(
  "${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/usine40_description.dsv.in"
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(
    test_usine40_world
    test/test_usine40_world.py
  )
endif()

ament_package()
