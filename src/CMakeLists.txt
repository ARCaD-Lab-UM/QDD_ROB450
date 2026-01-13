cmake_minimum_required(VERSION 3.10)
project(set_pid_example LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

include(FetchContent)

# --- Fetch moteus from GitHub ---
FetchContent_Declare(
  moteus
  GIT_REPOSITORY https://github.com/mjbots/moteus.git
  GIT_TAG main
)

FetchContent_MakeAvailable(moteus)

# --- Build your executable ---

add_executable(hopping_circle hopping_circle.cc)
target_link_libraries(hopping_circle moteus::cpp)

add_executable(single_hop single_hop.cc)
target_link_libraries(single_hop moteus::cpp)

# --- Force sensor (GPIO) ---
add_executable(force_sensor force_sensor.cpp)
target_link_libraries(force_sensor gpiod)
