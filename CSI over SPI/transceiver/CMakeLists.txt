cmake_minimum_required(VERSION 3.16)

# Shared pieces: the link protocol (this folder) and the CSI test packet
# format from "CSI Testing" (same access point firmware is used).
set(EXTRA_COMPONENT_DIRS
    "${CMAKE_CURRENT_LIST_DIR}/../common"
    "${CMAKE_CURRENT_LIST_DIR}/../../CSI Testing/common")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(multi_ant_xcvr_csi_over_spi)
