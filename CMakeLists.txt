# For more information about build system see
# https://docs.espressif.com/projects/esp-idf/en/latest/api-guides/build-system.html
# The following five lines of boilerplate have to be in your project's
# CMakeLists in this exact order for cmake to work correctly
cmake_minimum_required(VERSION 3.5)

# Register nested ESP-IDF component directories under components/
# so that modules like crazyflie, drivers/*, lib/*, and platform/* are discovered.
if(EXISTS "${CMAKE_SOURCE_DIR}/components")
    file(GLOB_RECURSE NESTED_COMPONENT_CMAKELISTS
         RELATIVE "${CMAKE_SOURCE_DIR}"
         "${CMAKE_SOURCE_DIR}/components/**/CMakeLists.txt")
    set(EXTRA_COMPONENT_DIRS "")
    foreach(component_file ${NESTED_COMPONENT_CMAKELISTS})
        get_filename_component(component_dir ${component_file} DIRECTORY)
        list(APPEND EXTRA_COMPONENT_DIRS "${component_dir}")
    endforeach()
    list(REMOVE_DUPLICATES EXTRA_COMPONENT_DIRS)
endif()

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(f450_motor_test)

# Force device type to EP20 to ensure platform initialization succeeds
target_compile_definitions(${CMAKE_PROJECT_NAME}.elf PUBLIC DEVICE_TYPE_STRING_FORCE=EP20)
