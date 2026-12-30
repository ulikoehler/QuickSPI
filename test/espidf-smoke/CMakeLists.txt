cmake_minimum_required(VERSION 3.16)
set(CMAKE_C_COMPILER_LAUNCHER "/home/uli/.local/bin/sccache-metexon")
set(CMAKE_CXX_COMPILER_LAUNCHER "/home/uli/.local/bin/sccache-metexon")
set(CMAKE_ASM_COMPILER_LAUNCHER "/home/uli/.local/bin/sccache-metexon")

set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../..")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(quicksppi_espidf_smoke)
