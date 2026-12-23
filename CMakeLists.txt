cmake_minimum_required(VERSION 3.15)
project(ulllas VERSION 2.0.20 LANGUAGES C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

set(CORE_SOURCES
    src/main.c
    src/sender.c
    src/receiver.c
    src/rx_stream.c
    src/tx_clock.c
    src/jitter_buf.c
    src/status.c
    src/platform.c
    src/audio.c
    src/config.c
    src/ringbuffer.c
    src/pcm_proto.c
    src/udp_tx.c
    src/udp_rx.c
    src/plc.c
    src/fec.c
    src/rt_thread.c
    src/drift_ctl.c
    src/drift_src.c
    src/rate_est.c
)

set(SOURCES ${CORE_SOURCES})

set(HEADERS
    src/audio.h
    src/stream.h
    src/receiver.h
    src/rx_stream.h
    src/tx_clock.h
    src/jitter_buf.h
    src/status.h
    src/platform.h
    src/peak.h
    src/config.h
    src/network.h
    src/pcm_proto.h
    src/plc.h
    src/fec.h
    src/ringbuffer.h
    src/rt_thread.h
    src/udp_chunk.h
    src/atomics.h
    src/burst_est.h
    src/rate_est.h
    src/rx_seq.h
    src/sample_conv.h
    src/asio_backend.h
    src/jack_backend.h
    src/drift_ctl.h
    src/drift_src.h
)

set(ULLLAS_BACKEND_DEFS)

if(WIN32)
    if(EXISTS "${CMAKE_SOURCE_DIR}/asio/asio.h")
        list(APPEND SOURCES src/asio_backend.cpp asio/asio.cpp asio/asiodrivers.cpp asio/asiolist.cpp)
        list(APPEND ULLLAS_BACKEND_DEFS HAS_ASIO)
        message(STATUS "ASIO SDK found, building with ASIO support")
    else()
        message(WARNING "ASIO SDK not found in asio/ directory. Place asio.h, asiodrivers.h, asiodrivers.cpp, asiosys.h, asio.cpp there for Windows ASIO support.")
        list(APPEND ULLLAS_BACKEND_DEFS NO_ASIO)
    endif()
elseif(APPLE)
    list(APPEND SOURCES src/coreaudio_backend.cpp)
    list(APPEND HEADERS src/coreaudio_backend.h)
    list(APPEND ULLLAS_BACKEND_DEFS HAS_COREAUDIO)
    message(STATUS "CoreAudio support enabled (macOS)")

    find_package(PkgConfig)
    if(PkgConfig_FOUND)
        pkg_check_modules(JACK jack)
    endif()
    if(JACK_FOUND)
        list(APPEND SOURCES src/jack_backend.cpp)
        list(APPEND ULLLAS_BACKEND_DEFS HAS_JACK)
        message(STATUS "JACK found, building with JACK support")
    else()
        list(APPEND ULLLAS_BACKEND_DEFS NO_JACK)
    endif()
else()
    find_package(PkgConfig)
    if(PkgConfig_FOUND)
        pkg_check_modules(JACK jack)
    endif()
    if(JACK_FOUND)
        list(APPEND SOURCES src/jack_backend.cpp)
        list(APPEND ULLLAS_BACKEND_DEFS HAS_JACK)
        message(STATUS "JACK found, building with JACK support")
    else()
        message(WARNING "JACK development headers not found. Install libjack-dev or jack2-devel for Linux JACK support.")
        list(APPEND ULLLAS_BACKEND_DEFS NO_JACK)
    endif()
endif()

find_package(Threads)

add_executable(ulllas MACOSX_BUNDLE ${SOURCES} ${HEADERS})

target_include_directories(ulllas PRIVATE src)
target_compile_definitions(ulllas PRIVATE ${ULLLAS_BACKEND_DEFS})

if(APPLE)
    set_target_properties(ulllas PROPERTIES
        MACOSX_BUNDLE TRUE
        MACOSX_BUNDLE_INFO_PLIST "${CMAKE_SOURCE_DIR}/Info.plist"
        MACOSX_BUNDLE_GUI_IDENTIFIER "com.ulllas.audio"
        MACOSX_BUNDLE_BUNDLE_NAME "ULLLAS"
        MACOSX_BUNDLE_BUNDLE_VERSION "2.0.20"
    )
endif()

if(WIN32)
    target_include_directories(ulllas PRIVATE asio)
    # iphlpapi is pulled in by ws2tcpip.h indirectly on some toolchains.
    target_link_libraries(ulllas PRIVATE ws2_32 winmm ole32)
elseif(APPLE)
    find_library(COREAUDIO_LIB CoreAudio REQUIRED)
    find_library(AUDIOTOOLBOX_LIB AudioToolbox REQUIRED)
    find_library(COREFOUNDATION_LIB CoreFoundation REQUIRED)
    target_link_libraries(ulllas PRIVATE
        ${COREAUDIO_LIB}
        ${AUDIOTOOLBOX_LIB}
        ${COREFOUNDATION_LIB}
    )
    if(Threads_FOUND)
        target_link_libraries(ulllas PRIVATE Threads::Threads)
    endif()
    if(JACK_FOUND)
        target_include_directories(ulllas PRIVATE ${JACK_INCLUDE_DIRS})
        target_link_libraries(ulllas PRIVATE ${JACK_LIBRARIES})
    endif()
else()
    # _GNU_SOURCE for pthread_setschedparam, strcasestr, mlockall, etc.
    target_compile_definitions(ulllas PRIVATE _GNU_SOURCE)
    target_link_libraries(ulllas PRIVATE m)
    if(Threads_FOUND)
        target_link_libraries(ulllas PRIVATE Threads::Threads)
    endif()
    if(JACK_FOUND)
        target_include_directories(ulllas PRIVATE ${JACK_INCLUDE_DIRS})
        target_link_libraries(ulllas PRIVATE ${JACK_LIBRARIES})
    endif()
endif()

if(MSVC)
    target_compile_options(ulllas PRIVATE /W4 /O2)
else()
    target_compile_options(ulllas PRIVATE -Wall -Wextra -O3)
    if(WIN32 AND NOT MSVC)
        target_link_options(ulllas PRIVATE -static)
    endif()
endif()

# ---------------------------------------------------------------------------
# Test harness
#
# The test binary links the real program, network and DSP code but replaces the OS
# audio backend with a deterministic, file-based "null" backend.  This lets the
# full sender -> network -> receiver pipeline run on headless CI machines and
# inside network emulators without ASIO/CoreAudio/JACK hardware.
# ---------------------------------------------------------------------------
option(ULLLAS_BUILD_TESTS "Build headless test binaries" OFF)
option(ULLLAS_BUILD_FUZZERS "Build libFuzzer targets (requires Clang)" OFF)

if(ULLLAS_BUILD_TESTS)
    enable_testing()

    add_executable(ulllas_test ${CORE_SOURCES} tests/test_backend.c tests/test_report.c)
    target_include_directories(ulllas_test PRIVATE src tests)
    target_compile_definitions(ulllas_test PRIVATE ULLLAS_TEST_BACKEND)
    target_link_libraries(ulllas_test PRIVATE Threads::Threads)
    if(WIN32)
        target_link_libraries(ulllas_test PRIVATE ws2_32 winmm ole32)
        if(NOT MSVC)
            target_link_options(ulllas_test PRIVATE -static)
        endif()
    else()
        target_link_libraries(ulllas_test PRIVATE m)
        if(NOT APPLE)
            target_compile_definitions(ulllas_test PRIVATE _GNU_SOURCE)
        endif()
    endif()
    if(NOT MSVC)
        target_compile_options(ulllas_test PRIVATE -Wall -Wextra)
    endif()

    add_executable(ulllas_unit
        tests/unit_tests.c
        src/config.c
        src/ringbuffer.c
        src/pcm_proto.c
        src/fec.c
        src/plc.c
        src/drift_ctl.c
        src/drift_src.c
        src/rate_est.c
    )
    target_include_directories(ulllas_unit PRIVATE src tests)
    if(NOT MSVC)
        target_link_libraries(ulllas_unit PRIVATE m)
        target_compile_options(ulllas_unit PRIVATE -Wall -Wextra)
    endif()

    # The real receiver under a virtual clock.
    set(STREAM_TEST_SOURCES ${CORE_SOURCES})
    list(REMOVE_ITEM STREAM_TEST_SOURCES src/main.c)
    add_executable(ulllas_stream_test tests/stream_tests.c ${STREAM_TEST_SOURCES})
    target_include_directories(ulllas_stream_test PRIVATE src)
    target_compile_definitions(ulllas_stream_test PRIVATE ULLLAS_TEST_VIRTUAL_TIME)
    target_link_libraries(ulllas_stream_test PRIVATE Threads::Threads)
    if(WIN32)
        target_link_libraries(ulllas_stream_test PRIVATE ws2_32 winmm)
        if(NOT MSVC)
            target_link_options(ulllas_stream_test PRIVATE -static)
        endif()
    else()
        target_link_libraries(ulllas_stream_test PRIVATE m)
        if(NOT APPLE)
            target_compile_definitions(ulllas_stream_test PRIVATE _GNU_SOURCE)
        endif()
    endif()
    if(NOT MSVC)
        target_compile_options(ulllas_stream_test PRIVATE -Wall -Wextra)
    endif()

    add_test(NAME ulllas_unit COMMAND ulllas_unit)
    add_test(NAME ulllas_stream COMMAND ulllas_stream_test)

    if(WIN32 AND "HAS_ASIO" IN_LIST ULLLAS_BACKEND_DEFS)
        # The real backend against a scripted driver.
        add_executable(ulllas_asio_test tests/asio_backend_tests.cpp src/asio_backend.cpp)
        target_include_directories(ulllas_asio_test PRIVATE src asio)
        target_compile_definitions(ulllas_asio_test PRIVATE HAS_ASIO)
        target_link_libraries(ulllas_asio_test PRIVATE ole32)
        if(NOT MSVC)
            target_link_options(ulllas_asio_test PRIVATE -static)
        endif()
        add_test(NAME ulllas_asio COMMAND ulllas_asio_test)
    endif()

    if(ULLLAS_BUILD_FUZZERS)
        if(NOT CMAKE_C_COMPILER_ID MATCHES "Clang")
            message(FATAL_ERROR "ULLLAS_BUILD_FUZZERS requires Clang (found ${CMAKE_C_COMPILER_ID})")
        endif()
        add_executable(ulllas_fuzz_protocol
            tests/fuzz/fuzz_protocol.c
            src/pcm_proto.c
            src/fec.c
            src/plc.c
            src/drift_src.c
        )
        target_include_directories(ulllas_fuzz_protocol PRIVATE src)
        target_compile_options(ulllas_fuzz_protocol PRIVATE
            -g -O1 -fsanitize=fuzzer,address,undefined -fno-omit-frame-pointer)
        target_link_options(ulllas_fuzz_protocol PRIVATE
            -fsanitize=fuzzer,address,undefined)
        target_link_libraries(ulllas_fuzz_protocol PRIVATE m)
    endif()
endif()

install(TARGETS ulllas
    RUNTIME DESTINATION bin
    BUNDLE  DESTINATION .
)
