cmake_minimum_required(VERSION 3.16.0)

get_filename_component(LOVYANHAL_ROOT "${CMAKE_CURRENT_LIST_DIR}/../.." ABSOLUTE)
set(EXTRA_COMPONENT_DIRS "${LOVYANHAL_ROOT}")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(lovyanhal_idf_build_check)
