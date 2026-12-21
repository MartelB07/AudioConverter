cmake_minimum_required(VERSION 3.20)

# macOS: build one "universal" binary that runs on both Apple Silicon and Intel Macs.
if(APPLE AND NOT CMAKE_OSX_ARCHITECTURES)
    set(CMAKE_OSX_ARCHITECTURES "arm64;x86_64" CACHE STRING "macOS architectures")
endif()
set(CMAKE_OSX_DEPLOYMENT_TARGET "11.0" CACHE STRING "Minimum macOS version")

# MSVC: link the C++ runtime statically so the .exe needs no extra DLLs.
set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")

project(AudioConverter VERSION 1.0.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

if(MINGW)
    # Link the GCC and C++ runtimes into the .exe. The only MinGW DLL left is
    # libwinpthread-1.dll, which the "dist" target copies next to the .exe.
    # (A fully -static link fails with CLion's bundled MinGW because its static
    # winpthread library targets a different C runtime.)
    add_link_options(-static-libgcc -static-libstdc++)
endif()

add_subdirectory(third_party)

# ---- core library: everything except the command-line front end ----
add_library(audioconv_core STATIC
    src/core/Types.cpp
    src/core/Path.cpp
    src/core/FileReader.cpp
    src/demux/Demuxer.cpp
    src/demux/WaveFormat.cpp
    src/demux/WavDemuxer.cpp
    src/demux/AviDemuxer.cpp
    src/demux/Mp4Demuxer.cpp
    src/demux/MkvDemuxer.cpp
    src/demux/TsDemuxer.cpp
    src/demux/FlvDemuxer.cpp
    src/demux/OggDemuxer.cpp
    src/demux/ElementaryDemuxer.cpp
    src/decode/Decoder.cpp
    src/decode/PcmDecoder.cpp
    src/decode/aac/AacDecoder.cpp
    src/decode/aac/AacHuffmanTables.cpp
    src/decode/aac/AacTables.cpp
    src/decode/MpegAudioDecoder.cpp
    src/decode/FlacDecoder.cpp
    src/decode/VorbisDecoder.cpp
    src/decode/OpusDecoder.cpp
    src/decode/Ac3Decoder.cpp
    src/dsp/Mdct.cpp
    src/dsp/Resampler.cpp
    src/encode/AudioSinks.cpp
    src/encode/aac/AacEncoder.cpp
    src/mux/M4aWriter.cpp
    src/dsp/ChannelMix.cpp
    src/encode/WavWriter.cpp
    src/encode/mp3/Mp3Encoder.cpp
    src/encode/mp3/Mp3Tables.cpp
    src/app/Converter.cpp
)
target_include_directories(audioconv_core PUBLIC src)
target_link_libraries(audioconv_core PRIVATE ac_opus ac_stb_vorbis ac_minimp3)

if(MSVC)
    target_compile_options(audioconv_core PUBLIC /W4 /utf-8 /permissive-)
else()
    target_compile_options(audioconv_core PUBLIC -Wall -Wextra)
endif()

# ---- the program users run ----
add_executable(audioconv src/main.cpp)
target_link_libraries(audioconv PRIVATE audioconv_core)
target_compile_definitions(audioconv PRIVATE AUDIOCONV_VERSION="${PROJECT_VERSION}")

if(WIN32)
    target_link_libraries(audioconv PRIVATE shell32)
endif()

# ---- tests ----
option(AUDIOCONV_BUILD_TESTS "Build the test suite" ON)
if(AUDIOCONV_BUILD_TESTS)
    enable_testing()
    add_executable(audioconv_tests tests/test_main.cpp tests/SampleFiles.cpp)
    target_link_libraries(audioconv_tests PRIVATE audioconv_core)
    target_compile_definitions(audioconv_tests PRIVATE AUDIOCONV_TEST_MEDIA_DIR="${CMAKE_SOURCE_DIR}/tests/media")
    add_test(NAME unit_tests COMMAND audioconv_tests)
endif()

# ---- "dist" target: copies the built program into bin/<platform>/ for the launchers ----
if(WIN32)
    set(AUDIOCONV_DIST_DIR "${CMAKE_SOURCE_DIR}/bin/windows-x64")
elseif(APPLE)
    set(AUDIOCONV_DIST_DIR "${CMAKE_SOURCE_DIR}/bin/macos-universal")
else()
    set(AUDIOCONV_DIST_DIR "${CMAKE_SOURCE_DIR}/bin/linux-x64")
endif()
set(AUDIOCONV_DIST_EXTRA "")
if(MINGW)
    get_filename_component(_mingw_bin "${CMAKE_CXX_COMPILER}" DIRECTORY)
    find_file(AUDIOCONV_WINPTHREAD_DLL libwinpthread-1.dll HINTS "${_mingw_bin}" NO_DEFAULT_PATH)
    if(AUDIOCONV_WINPTHREAD_DLL)
        set(AUDIOCONV_DIST_EXTRA COMMAND ${CMAKE_COMMAND} -E copy "${AUDIOCONV_WINPTHREAD_DLL}" "${AUDIOCONV_DIST_DIR}/")
    endif()
endif()
add_custom_target(dist
    COMMAND ${CMAKE_COMMAND} -E make_directory "${AUDIOCONV_DIST_DIR}"
    COMMAND ${CMAKE_COMMAND} -E copy "$<TARGET_FILE:audioconv>" "${AUDIOCONV_DIST_DIR}/"
    ${AUDIOCONV_DIST_EXTRA}
    DEPENDS audioconv
    COMMENT "Copying audioconv to ${AUDIOCONV_DIST_DIR}"
)
