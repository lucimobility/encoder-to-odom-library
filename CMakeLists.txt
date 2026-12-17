# Copyright 2025 LUCI Mobility, Inc
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#    https://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

cmake_minimum_required(VERSION 3.8)
project(encoder_to_odom_library CXX)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

add_library(encoder_to_odom_library 
    src/odometry.cpp
)

target_include_directories(encoder_to_odom_library PUBLIC include
)

set_target_properties(encoder_to_odom_library PROPERTIES PUBLIC_HEADER "include/odometry.h")

install (TARGETS encoder_to_odom_library)

# Tests
if(NOT DEFINED NO_TESTS OR NOT NO_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()