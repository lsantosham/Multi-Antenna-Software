cmake_minimum_required(VERSION 3.16)

# The CSI test packet format comes from "CSI Testing" (the same access point
# firmware is used for this test).
set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../../CSI Testing/common")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(multi_ant_xcvr_pll_relock_test)
