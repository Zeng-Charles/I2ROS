# Distributed under the OSI-approved BSD 3-Clause License.  See accompanying
# file Copyright.txt or https://cmake.org/licensing for details.

cmake_minimum_required(VERSION 3.5)

file(MAKE_DIRECTORY
  "/home/jiaweihe/i2ros/build/simulation/libsocket-prefix/src/libsocket"
  "/home/jiaweihe/i2ros/build/simulation/libsocket-prefix/src/libsocket-build"
  "/home/jiaweihe/i2ros/build/simulation/libsocket-prefix"
  "/home/jiaweihe/i2ros/build/simulation/libsocket-prefix/tmp"
  "/home/jiaweihe/i2ros/build/simulation/libsocket-prefix/src/libsocket-stamp"
  "/home/jiaweihe/i2ros/build/simulation/libsocket-prefix/src"
  "/home/jiaweihe/i2ros/build/simulation/libsocket-prefix/src/libsocket-stamp"
)

set(configSubDirs )
foreach(subDir IN LISTS configSubDirs)
    file(MAKE_DIRECTORY "/home/jiaweihe/i2ros/build/simulation/libsocket-prefix/src/libsocket-stamp/${subDir}")
endforeach()
