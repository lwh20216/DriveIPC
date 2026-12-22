cmake_minimum_required(VERSION 3.16)
project(DriveIPC VERSION 3.4.0 LANGUAGES CXX)

option(DRIVE_QT "Build the optional Qt engineering console" OFF)
option(DRIVE_VISION "Enable NanoDet CPU inference via ONNX Runtime" ON)
include(CTest)
find_package(iceoryx_posh 2.0.8 EXACT CONFIG REQUIRED)
find_package(ZLIB REQUIRED)
find_package(PNG REQUIRED)
find_package(JPEG REQUIRED)
find_package(Threads REQUIRED)

# Keep the daemon paired with the selected Classic installation, also for the Python CLI.
find_program(DRIVE_ROUDI_EXECUTABLE iox-roudi)
if(DRIVE_ROUDI_EXECUTABLE)
    file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/roudi-path.txt" "${DRIVE_ROUDI_EXECUTABLE}\n")
else()
    set(DRIVE_ROUDI_EXECUTABLE iox-roudi)
    file(REMOVE "${CMAKE_CURRENT_BINARY_DIR}/roudi-path.txt")
endif()

function(drive_target target standard)
    set_target_properties(${target} PROPERTIES CXX_STANDARD ${standard} CXX_STANDARD_REQUIRED ON CXX_EXTENSIONS OFF)
    target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
endfunction()

add_library(drive-core STATIC src/core.cpp src/capture.cpp src/workload.cpp)
drive_target(drive-core 14)
target_include_directories(drive-core PUBLIC include)
target_compile_features(drive-core PUBLIC cxx_std_14)
target_link_libraries(drive-core PUBLIC iceoryx_posh::iceoryx_posh ZLIB::ZLIB Threads::Threads)

add_library(drive-vision STATIC src/vision.cpp src/camera.cpp)
drive_target(drive-vision 17)
target_link_libraries(drive-vision PRIVATE drive-core PNG::PNG JPEG::JPEG)
if(DRIVE_VISION)
    find_path(DRIVE_ORT_INCLUDE onnxruntime_cxx_api.h PATH_SUFFIXES onnxruntime)
    find_library(DRIVE_ORT_LIBRARY NAMES onnxruntime)
    if(NOT DRIVE_ORT_INCLUDE OR NOT DRIVE_ORT_LIBRARY)
        message(FATAL_ERROR "ONNX Runtime CPU SDK is needed. Use tools/build.sh to prepare version 1.22.0.")
    endif()
    target_compile_definitions(drive-vision PRIVATE DRIVE_VISION)
    target_include_directories(drive-vision SYSTEM PRIVATE "${DRIVE_ORT_INCLUDE}")
    target_link_libraries(drive-vision PRIVATE "${DRIVE_ORT_LIBRARY}")
endif()

add_executable(driveipc src/node.cpp src/inspect.cpp src/scene.cpp src/processing.cpp src/fusion.cpp)
drive_target(driveipc 14)
target_link_libraries(driveipc PRIVATE drive-core drive-vision)

foreach(tool bench continuous)
    add_executable(drive-${tool} src/${tool}.cpp)
    drive_target(drive-${tool} 14)
    target_link_libraries(drive-${tool} PRIVATE drive-core)
endforeach()

# Deliberately isolated from drive-core and the default build. Uses Classic internals.
add_executable(drive-chunk-bench EXCLUDE_FROM_ALL tools/chunk_bench.cpp)
drive_target(drive-chunk-bench 14)
target_link_libraries(drive-chunk-bench PRIVATE iceoryx_posh::iceoryx_posh)

if(DRIVE_QT)
    find_package(Qt6 6.4 REQUIRED COMPONENTS Widgets)
    add_library(drive-views STATIC src/console_views.cpp src/run_storage.cpp src/bev_view.cpp src/vision_view.cpp src/route_view.cpp src/monitor_charts.cpp src/telemetry_table.cpp src/trace_index.cpp)
    drive_target(drive-views 17)
    target_include_directories(drive-views PUBLIC src)
    target_link_libraries(drive-views PUBLIC drive-core Qt6::Widgets)

    add_executable(drive-console src/console.cpp)
    drive_target(drive-console 17)
    target_compile_definitions(drive-console PRIVATE $<$<BOOL:${DRIVE_VISION}>:DRIVE_VISION>
        DRIVE_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
        DRIVE_ROUDI="${DRIVE_ROUDI_EXECUTABLE}")
    target_link_libraries(drive-console PRIVATE drive-views)
endif()

if(BUILD_TESTING)
    add_executable(drive-unit tests/unit.cpp src/fusion.cpp src/processing.cpp)
    drive_target(drive-unit 14)
    target_link_libraries(drive-unit PRIVATE drive-core drive-vision)
    add_test(NAME drive-unit COMMAND drive-unit)

    if(DRIVE_QT)
        add_executable(drive-qt-test tests/qt_trace.cpp)
        drive_target(drive-qt-test 17)
        target_link_libraries(drive-qt-test PRIVATE drive-views)
        add_test(NAME drive-qt-trace COMMAND drive-qt-test "${CMAKE_CURRENT_SOURCE_DIR}/docs/lidar-196.tsv")
        set_tests_properties(drive-qt-trace PROPERTIES ENVIRONMENT "QT_QPA_PLATFORM=offscreen" TIMEOUT 20)
    endif()

    find_package(Python3 REQUIRED COMPONENTS Interpreter)
    find_program(DRIVE_TEST_ROUDI iox-roudi)
    if(DRIVE_TEST_ROUDI)
        add_test(NAME drive-ipc-integration
            COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tests/integration.py"
                --bin "$<TARGET_FILE_DIR:driveipc>" --roudi "${DRIVE_TEST_ROUDI}")
        set_tests_properties(drive-ipc-integration PROPERTIES RUN_SERIAL TRUE TIMEOUT 150)
    endif()
endif()
