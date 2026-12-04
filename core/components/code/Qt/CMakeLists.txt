# SPDX-License-Identifier: MIT OR LicenseRef-CISST
# Copyright (c) 2013-2026 Johns Hopkins University

set (REQUIRED_CISST_LIBRARIES
     cisstCommon
     cisstVector
     cisstVectorQt
     cisstNumerical
     cisstOSAbstraction
     cisstMultiTask
     cisstMultiTaskQt
     cisstParameterTypes
)

# cisst
find_package (cisst 1.5 REQUIRED COMPONENTS ${REQUIRED_CISST_LIBRARIES})

# for Qt generated header files
include_directories (${CMAKE_CURRENT_BINARY_DIR})
set (CMAKE_AUTOMOC ON)

add_library (sawControllersQt
             ${sawControllers_HEADER_DIR}/mtsPIDQtWidget.h
             mtsPIDQtWidget.cpp)
set_target_properties (sawControllersQt PROPERTIES
                       VERSION ${sawControllers_VERSION}
                       FOLDER "sawControllers")
target_link_libraries (sawControllersQt PUBLIC
  ${cisst_LIBRARIES}
  ${sawControllers_LIBRARIES}
)
 
install (TARGETS sawControllersQt COMPONENT sawControllers-Qt
         RUNTIME DESTINATION bin
         LIBRARY DESTINATION lib
         ARCHIVE DESTINATION lib)
