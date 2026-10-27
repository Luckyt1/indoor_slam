# Copyright 2026 The small_gicp_relocalization contributors
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

# Require the existing system dependency before upstream can try downloading it.
find_package(Eigen3 CONFIG REQUIRED)
include(FetchContent)

if(FETCHCONTENT_SOURCE_DIR_SMALL_GICP)
  if(NOT EXISTS "${FETCHCONTENT_SOURCE_DIR_SMALL_GICP}/CMakeLists.txt")
    message(FATAL_ERROR
      "Invalid FETCHCONTENT_SOURCE_DIR_SMALL_GICP: expected a small_gicp source directory")
  endif()
  message(STATUS "Using local small_gicp source: ${FETCHCONTENT_SOURCE_DIR_SMALL_GICP}")
  FetchContent_Declare(small_gicp SOURCE_DIR "${FETCHCONTENT_SOURCE_DIR_SMALL_GICP}")
else()
  set(small_gicp_archive "${CMAKE_CURRENT_LIST_DIR}/../vendor/small_gicp-v1.0.1.tar.gz")
  if(NOT EXISTS "${small_gicp_archive}" OR NOT EXISTS "${small_gicp_archive}.sha256")
    message(FATAL_ERROR
      "Bundled small_gicp archive/checksum missing. Copy the complete vendor directory "
      "or set FETCHCONTENT_SOURCE_DIR_SMALL_GICP to a local source directory. "
      "The build does not download dependencies.")
  endif()
  file(STRINGS "${small_gicp_archive}.sha256" small_gicp_checksum LIMIT_COUNT 1)
  string(REGEX MATCH "^[0-9a-fA-F]+" small_gicp_sha256 "${small_gicp_checksum}")
  string(LENGTH "${small_gicp_sha256}" small_gicp_sha256_length)
  if(NOT small_gicp_sha256_length EQUAL 64)
    message(FATAL_ERROR "Invalid bundled small_gicp SHA256 checksum")
  endif()
  # Re-extract with current timestamps when supported by newer developer CMake.
  if(POLICY CMP0135)
    cmake_policy(SET CMP0135 NEW)
  endif()
  message(STATUS "Using bundled small_gicp v1.0.1 (offline)")
  FetchContent_Declare(small_gicp
    URL "${small_gicp_archive}"
    URL_HASH "SHA256=${small_gicp_sha256}"
  )
endif()

FetchContent_MakeAvailable(small_gicp)
