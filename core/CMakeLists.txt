# SPDX-License-Identifier: MIT OR LicenseRef-CISST
# Copyright (c) 2012-2026 Johns Hopkins University

cmake_minimum_required (VERSION 3.16)
project (sawControllersCore VERSION 2.4.0)

find_package (cisst 1.5 REQUIRED COMPONENTS cisstCommon)
cisst_cpack_settings (
  VENDOR "JHU"
  MAINTAINER "anton.deguet@jhu.edu")

add_subdirectory (components)

set (sawControllers_DIR "${sawControllersCore_BINARY_DIR}/components")
add_subdirectory (examples)

include (CPack)
cpack_add_component (sawControllers)
cpack_add_component (sawControllers-Examples
                     DEPENDS sawControllers sawControllers-Qt)
