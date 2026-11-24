# The following lines of boilerplate have to be in your project's
# CMakeLists in this exact order for cmake to work correctly
cmake_minimum_required(VERSION 3.16)

# Firmware version reported by the web app (/ws "hello", export "fw" field).
set(PROJECT_VER "0.3.0")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(skate-sense)
