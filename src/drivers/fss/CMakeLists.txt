# SPDX-License-Identifier: GPL-3.0
# Copyright (C) 2026 dgldgl

add_library(fss_imu STATIC
    fss_dec.c
    fss_imu_driver.cpp
)
target_include_directories(fss_imu
  PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/src>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(fss_imu PUBLIC ${PUBLIC_DEPENDENCIES} imu_protocol)