cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME basic_framework)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Helper function to recursively collect include directories
function(collect_include_dirs result_var root_dir)
    if(IS_DIRECTORY "${root_dir}")
        list(APPEND _dirs "${root_dir}")
        file(GLOB_RECURSE _subitems LIST_DIRECTORIES true "${root_dir}/*")
        foreach(_item ${_subitems})
            if(IS_DIRECTORY "${_item}")
                list(APPEND _dirs "${_item}")
            endif()
        endforeach()
    endif()
    set(${result_var} ${${result_var}} ${_dirs} PARENT_SCOPE)
endfunction()

set(USER_INCLUDE_DIRS "")
collect_include_dirs(USER_INCLUDE_DIRS "${CMAKE_CURRENT_SOURCE_DIR}/bsp")
collect_include_dirs(USER_INCLUDE_DIRS "${CMAKE_CURRENT_SOURCE_DIR}/modules")
collect_include_dirs(USER_INCLUDE_DIRS "${CMAKE_CURRENT_SOURCE_DIR}/application")
collect_include_dirs(USER_INCLUDE_DIRS "${CMAKE_CURRENT_SOURCE_DIR}/Middlewares/Third_Party/SEGGER")

file(GLOB_RECURSE USER_C_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/*.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/modules/*.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/application/*.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Middlewares/Third_Party/SEGGER/*.c"
)

set(USER_ASM_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/Middlewares/Third_Party/SEGGER/RTT/SEGGER_RTT_ASM_ARMv7M.s"
)
set_source_files_properties(${USER_ASM_SOURCES} PROPERTIES COMPILE_FLAGS "-x assembler-with-cpp")

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    ${USER_C_SOURCES}
    ${USER_ASM_SOURCES}
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${USER_INCLUDE_DIRS}
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    ARM_MATH_CM4
    $<$<CONFIG:Debug>:ESC_DEBUG>
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)
