# SPDX-License-Identifier: MIT OR LicenseRef-CISST
# Copyright (c) 2021 Johns Hopkins University

cmake_minimum_required (VERSION 3.10)
project (sawNDITrackerShare VERSION 1.2.0)

install (DIRECTORY
         "${sawNDITrackerShare_SOURCE_DIR}"
         DESTINATION share/sawNDITracker
         COMPONENT sawNDITracker-Share
         PATTERN "CMakeLists.txt" EXCLUDE)
