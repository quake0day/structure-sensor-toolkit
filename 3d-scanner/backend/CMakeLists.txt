cmake_minimum_required(VERSION 3.20)
project(ScanServer LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# vcpkg packages
find_package(OpenCV REQUIRED COMPONENTS core highgui imgproc)
find_package(nlohmann_json CONFIG REQUIRED)
find_package(unofficial-usockets CONFIG REQUIRED)

find_path(UWEBSOCKETS_INCLUDE_DIR uWebSockets/App.h)

# OpenNI2 from local SDK
set(OPENNI2_SDK_DIR "${CMAKE_SOURCE_DIR}/../deps/OpenNI2/OpenNI2")
if(EXISTS "${OPENNI2_SDK_DIR}/Include/OpenNI.h")
    set(OPENNI2_INCLUDE_DIR "${OPENNI2_SDK_DIR}/Include")
    set(OPENNI2_LIBRARY "${OPENNI2_SDK_DIR}/Lib/OpenNI2.lib")
    set(OPENNI2_REDIST_DIR "${OPENNI2_SDK_DIR}/Redist")
elseif(EXISTS "C:/Program Files/OpenNI2/Include/OpenNI.h")
    set(OPENNI2_INCLUDE_DIR "C:/Program Files/OpenNI2/Include")
    set(OPENNI2_LIBRARY "C:/Program Files/OpenNI2/Lib/OpenNI2.lib")
    set(OPENNI2_REDIST_DIR "C:/Program Files/OpenNI2/Redist")
else()
    message(FATAL_ERROR "OpenNI2 not found")
endif()

add_executable(scan_server src/main.cpp)

target_include_directories(scan_server PRIVATE
    ${OPENNI2_INCLUDE_DIR}
    ${UWEBSOCKETS_INCLUDE_DIR}
)

target_link_libraries(scan_server PRIVATE
    ${OPENNI2_LIBRARY}
    ${OpenCV_LIBS}
    nlohmann_json::nlohmann_json
    unofficial::usockets::usockets
)

# ZLIB needed by uSockets
find_package(ZLIB REQUIRED)
target_link_libraries(scan_server PRIVATE ZLIB::ZLIB)

# Copy OpenNI2 runtime
add_custom_command(TARGET scan_server POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "${OPENNI2_REDIST_DIR}/OpenNI2.dll"
        "$<TARGET_FILE_DIR:scan_server>/OpenNI2.dll"
)

# Copy driver plugins from the source-built version
set(BUILT_DRIVERS "${CMAKE_SOURCE_DIR}/../deps/OpenNI2_src/Bin/x64-Release/OpenNI2/Drivers")
if(EXISTS "${BUILT_DRIVERS}/PS1080.dll")
    add_custom_command(TARGET scan_server POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E make_directory "$<TARGET_FILE_DIR:scan_server>/OpenNI2/Drivers"
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${BUILT_DRIVERS}/PS1080.dll"
            "$<TARGET_FILE_DIR:scan_server>/OpenNI2/Drivers/PS1080.dll"
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${BUILT_DRIVERS}/PSLink.dll"
            "$<TARGET_FILE_DIR:scan_server>/OpenNI2/Drivers/PSLink.dll"
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${BUILT_DRIVERS}/OniFile.dll"
            "$<TARGET_FILE_DIR:scan_server>/OpenNI2/Drivers/OniFile.dll"
    )
endif()

# Copy PS1080.ini
set(PS1080_INI "${CMAKE_SOURCE_DIR}/../deps/OpenNI2_src/Config/OpenNI2/Drivers/PS1080.ini")
if(EXISTS "${PS1080_INI}")
    add_custom_command(TARGET scan_server POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${PS1080_INI}"
            "$<TARGET_FILE_DIR:scan_server>/OpenNI2/Drivers/PS1080.ini"
    )
endif()

# Copy frontend files
add_custom_command(TARGET scan_server POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_directory
        "${CMAKE_SOURCE_DIR}/../frontend"
        "$<TARGET_FILE_DIR:scan_server>/www"
)
