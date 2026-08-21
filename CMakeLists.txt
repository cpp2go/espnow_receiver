cmake_minimum_required(VERSION 3.16.0)
# Project is not a git repository - provide an explicit version so
# ESP-IDF does not attempt `git describe` (which fails on non-git builds).
set(PROJECT_VER "1.0.0")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(espnow_1)
