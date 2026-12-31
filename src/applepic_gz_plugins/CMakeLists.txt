cmake_minimum_required(VERSION 3.8)
project(applepic_gz_plugins)

set(CMAKE_CXX_STANDARD 17)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(gz_plugin_vendor REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register)
find_package(gz_sim_vendor REQUIRED)
find_package(gz-sim8 REQUIRED)

add_library(applepic_rolling_resistance SHARED src/rolling_resistance.cc)
target_link_libraries(applepic_rolling_resistance PRIVATE gz-sim8::gz-sim8 gz-plugin2::register)

install(TARGETS applepic_rolling_resistance LIBRARY DESTINATION lib/${PROJECT_NAME})
ament_package()
