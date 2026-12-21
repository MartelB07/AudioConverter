# Vendored third-party code, compiled into the program (no system libraries needed).
#   opus/        libopus 1.4         BSD-3-Clause  (opus/COPYING)
#   minimp3/     minimp3             CC0           (minimp3/LICENSE)   - compiled via src/decode/MpegAudioDecoder.cpp
#   stb_vorbis/  stb_vorbis          MIT / public domain (end of stb_vorbis.c)

# ---- libopus: portable C build (no SIMD, so one source tree works for every CPU,
#      including macOS universal binaries). Source lists come from the *.mk files. ----
function(ac_read_mk_list mkfile var out)
    file(READ "${mkfile}" content)
    string(REPLACE "\\\n" " " content "${content}")   # join "\"-continued lines
    string(REGEX MATCH "(^|\n)${var} =([^\n]*)" _m "${content}")
    if(NOT _m)
        message(FATAL_ERROR "${var} not found in ${mkfile}")
    endif()
    string(REGEX REPLACE "[ \t]+" ";" items "${CMAKE_MATCH_2}")
    set(result "")
    foreach(item IN LISTS items)
        if(item MATCHES "\\.c$")
            list(APPEND result "${CMAKE_CURRENT_SOURCE_DIR}/opus/${item}")
        endif()
    endforeach()
    set(${out} "${result}" PARENT_SCOPE)
endfunction()

set(_opus "${CMAKE_CURRENT_SOURCE_DIR}/opus")
ac_read_mk_list("${_opus}/celt_sources.mk" CELT_SOURCES celt_src)
ac_read_mk_list("${_opus}/silk_sources.mk" SILK_SOURCES silk_src)
ac_read_mk_list("${_opus}/silk_sources.mk" SILK_SOURCES_FLOAT silk_float_src)
ac_read_mk_list("${_opus}/opus_sources.mk" OPUS_SOURCES opus_src)
ac_read_mk_list("${_opus}/opus_sources.mk" OPUS_SOURCES_FLOAT opus_float_src)

add_library(ac_opus STATIC ${celt_src} ${silk_src} ${silk_float_src} ${opus_src} ${opus_float_src})
target_include_directories(ac_opus
    PUBLIC  "${_opus}/include"
    PRIVATE "${_opus}" "${_opus}/celt" "${_opus}/silk" "${_opus}/silk/float")
target_compile_definitions(ac_opus PRIVATE OPUS_BUILD USE_ALLOCA HAVE_LRINT HAVE_LRINTF)
if(NOT WIN32)
    target_compile_definitions(ac_opus PRIVATE HAVE_ALLOCA_H)
endif()
if(MSVC)
    target_compile_options(ac_opus PRIVATE /W0)
else()
    target_compile_options(ac_opus PRIVATE -w)
endif()

# ---- stb_vorbis (C) ----
add_library(ac_stb_vorbis STATIC stb_vorbis/stb_vorbis.c)
target_include_directories(ac_stb_vorbis PUBLIC stb_vorbis)
target_compile_definitions(ac_stb_vorbis PRIVATE STB_VORBIS_NO_STDIO)
if(MSVC)
    target_compile_options(ac_stb_vorbis PRIVATE /W0)
else()
    target_compile_options(ac_stb_vorbis PRIVATE -w)
endif()

# ---- minimp3 (header-only) ----
add_library(ac_minimp3 INTERFACE)
target_include_directories(ac_minimp3 SYSTEM INTERFACE minimp3)
