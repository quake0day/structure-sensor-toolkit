cmake_minimum_required(VERSION 3.20)
project(StructureSensorViewer LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# OpenNI2 - local SDK
set(OPENNI2_SDK_DIR "${CMAKE_SOURCE_DIR}/deps/OpenNI2/OpenNI2")
set(OPENNI2_INCLUDE_DIR "${OPENNI2_SDK_DIR}/Include")
set(OPENNI2_LIBRARY "${OPENNI2_SDK_DIR}/Lib/OpenNI2.lib")
set(OPENNI2_REDIST_DIR "${OPENNI2_SDK_DIR}/Redist")

if(NOT EXISTS ${OPENNI2_INCLUDE_DIR}/OpenNI.h)
    message(FATAL_ERROR "OpenNI2 not found at ${OPENNI2_SDK_DIR}")
endif()

# OpenCV via vcpkg
find_package(OpenCV REQUIRED COMPONENTS core highgui imgproc)

add_executable(depth_viewer src/main.cpp)

target_include_directories(depth_viewer PRIVATE ${OPENNI2_INCLUDE_DIR})
target_link_libraries(depth_viewer PRIVATE ${OPENNI2_LIBRARY} ${OpenCV_LIBS})

# Copy OpenNI2 runtime files next to executable
add_custom_command(TARGET depth_viewer POST_BUILD
    # Copy OpenNI2.dll
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "${OPENNI2_REDIST_DIR}/OpenNI2.dll"
        "$<TARGET_FILE_DIR:depth_viewer>/OpenNI2.dll"
    # Copy OpenNI2 driver plugins
    COMMAND ${CMAKE_COMMAND} -E copy_directory
        "${OPENNI2_REDIST_DIR}/OpenNI2"
        "$<TARGET_FILE_DIR:depth_viewer>/OpenNI2"
)
