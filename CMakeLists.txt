cmake_minimum_required(VERSION 3.16)
project(track LANGUAGES CXX)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

add_library(track INTERFACE)
target_include_directories(track INTERFACE track/include)
target_compile_features(track INTERFACE cxx_std_17)

foreach(app replay experiments)
  add_executable(${app} apps/${app}.cpp)
  target_link_libraries(${app} PRIVATE track)
  target_compile_options(${app} PRIVATE -Wall -Wextra -Wpedantic -Wshadow -Werror -ffp-contract=off)
endforeach()
