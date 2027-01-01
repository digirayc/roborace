# SPDX-License-Identifier: MIT
cmake_minimum_required(VERSION 3.20)
project(race_core LANGUAGES C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(RC_SANITIZE_ADDRESS "Enable AddressSanitizer and UndefinedBehaviorSanitizer" OFF)
option(RC_SANITIZE_MEMORY "Enable MemorySanitizer" OFF)
option(RC_COVERAGE "Enable llvm-cov instrumentation" OFF)

option(RC_CONTRACT_FAST "Build the library with contracted floating point for the self-test negative check" OFF)

if(RC_CONTRACT_FAST)
    set(RC_FP_FLAGS -ffp-contract=fast)
    if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|AMD64|amd64")
        list(APPEND RC_FP_FLAGS -mfma)
    endif()
else()
    set(RC_FP_FLAGS -ffp-contract=off -fno-fast-math)
endif()
set(RC_WARN_FLAGS
    -Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion -Wshadow
    -Wdouble-promotion -Wstrict-prototypes -Wmissing-prototypes -Wvla -Werror)

add_library(race_core STATIC)
set_target_properties(race_core PROPERTIES
    C_VISIBILITY_PRESET hidden
    OUTPUT_NAME race_core
    POSITION_INDEPENDENT_CODE ON)

target_sources(race_core PRIVATE
    core/src/rc_contact.c
    core/src/rc_event.c
    core/src/rc_params.c
    core/src/rc_race.c
    core/src/rc_selftest.c
    core/src/rc_track.c
    core/src/rc_vehicle.c
    third_party/openlibm/src/e_atan2.c
    third_party/openlibm/src/e_rem_pio2.c
    third_party/openlibm/src/e_sqrt.c
    third_party/openlibm/src/k_cos.c
    third_party/openlibm/src/k_rem_pio2.c
    third_party/openlibm/src/k_sin.c
    third_party/openlibm/src/k_tan.c
    third_party/openlibm/src/s_atan.c
    third_party/openlibm/src/s_copysign.c
    third_party/openlibm/src/s_cos.c
    third_party/openlibm/src/s_expm1.c
    third_party/openlibm/src/s_fabs.c
    third_party/openlibm/src/s_floor.c
    third_party/openlibm/src/s_scalbn.c
    third_party/openlibm/src/s_sin.c
    third_party/openlibm/src/s_tan.c
    third_party/openlibm/src/s_tanh.c)

target_include_directories(race_core
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/core/include
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/core/src
        ${CMAKE_CURRENT_SOURCE_DIR}/third_party/openlibm/include
        ${CMAKE_CURRENT_SOURCE_DIR}/third_party/openlibm/src)

target_compile_options(race_core PRIVATE ${RC_FP_FLAGS} -fno-builtin)

add_library(yyjson STATIC third_party/yyjson/src/yyjson.c)
target_include_directories(yyjson PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/third_party/yyjson/src)
target_compile_definitions(yyjson PRIVATE YYJSON_DISABLE_WRITER YYJSON_DISABLE_NON_STANDARD)
target_compile_options(yyjson PRIVATE ${RC_FP_FLAGS})
set_target_properties(yyjson PROPERTIES C_VISIBILITY_PRESET hidden POSITION_INDEPENDENT_CODE ON)

add_library(race_track_json STATIC cli/track_json.c)
target_include_directories(race_track_json
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/cli
        ${CMAKE_CURRENT_SOURCE_DIR}/core/include)
target_compile_options(race_track_json PRIVATE ${RC_FP_FLAGS} ${RC_WARN_FLAGS})
target_link_libraries(race_track_json PUBLIC race_core PRIVATE yyjson)
set_target_properties(race_track_json PROPERTIES C_VISIBILITY_PRESET hidden POSITION_INDEPENDENT_CODE ON)
if(RC_SANITIZE_ADDRESS)
    target_compile_options(yyjson PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer)
    target_compile_options(race_track_json PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer)
endif()
if(RC_SANITIZE_MEMORY)
    target_compile_options(yyjson PRIVATE -fsanitize=memory -fno-omit-frame-pointer -fsanitize-memory-track-origins)
    target_compile_options(race_track_json PRIVATE -fsanitize=memory -fno-omit-frame-pointer -fsanitize-memory-track-origins)
endif()
if(RC_COVERAGE)
    target_compile_options(race_track_json PRIVATE -fprofile-instr-generate -fcoverage-mapping)
    target_link_options(race_track_json PUBLIC -fprofile-instr-generate -fcoverage-mapping)
endif()

add_executable(generate_tracks tools/tracks/generate_tracks.c)
target_include_directories(generate_tracks PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/openlibm/include)
target_compile_options(generate_tracks PRIVATE ${RC_FP_FLAGS} ${RC_WARN_FLAGS})
target_link_libraries(generate_tracks PRIVATE race_core m)

foreach(src
    core/src/rc_contact.c
    core/src/rc_event.c
    core/src/rc_params.c
    core/src/rc_race.c
    core/src/rc_selftest.c
    core/src/rc_track.c
    core/src/rc_vehicle.c)
    set_source_files_properties(${src} PROPERTIES COMPILE_OPTIONS "${RC_WARN_FLAGS}")
endforeach()

if(RC_SANITIZE_ADDRESS)
    target_compile_options(race_core PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer)
    target_link_options(race_core PUBLIC -fsanitize=address,undefined)
endif()
if(RC_SANITIZE_MEMORY)
    target_compile_options(race_core PRIVATE -fsanitize=memory -fno-omit-frame-pointer -fsanitize-memory-track-origins)
    target_link_options(race_core PUBLIC -fsanitize=memory -fsanitize-memory-track-origins)
endif()
if(RC_COVERAGE)
    target_compile_options(race_core PRIVATE -fprofile-instr-generate -fcoverage-mapping)
    target_link_options(race_core PUBLIC -fprofile-instr-generate -fcoverage-mapping)
endif()

enable_testing()

function(rc_add_c_test name)
    add_executable(${name} ${ARGN})
    target_include_directories(${name} PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/core/include
        ${CMAKE_CURRENT_SOURCE_DIR}/core/src
        ${CMAKE_CURRENT_SOURCE_DIR}/cli
        ${CMAKE_CURRENT_SOURCE_DIR}/tests)
    target_compile_options(${name} PRIVATE ${RC_FP_FLAGS} ${RC_WARN_FLAGS})
    target_link_libraries(${name} PRIVATE race_track_json m)
    if(RC_SANITIZE_ADDRESS)
        target_compile_options(${name} PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer)
        target_link_options(${name} PRIVATE -fsanitize=address,undefined)
    endif()
    if(RC_SANITIZE_MEMORY)
        target_compile_options(${name} PRIVATE -fsanitize=memory -fno-omit-frame-pointer -fsanitize-memory-track-origins)
        target_link_options(${name} PRIVATE -fsanitize=memory -fsanitize-memory-track-origins)
    endif()
    if(RC_COVERAGE)
        target_compile_options(${name} PRIVATE -fprofile-instr-generate -fcoverage-mapping)
        target_link_options(${name} PRIVATE -fprofile-instr-generate -fcoverage-mapping)
    endif()
    add_test(NAME ${name} COMMAND ${name})
    set_tests_properties(${name} PROPERTIES WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
endfunction()

rc_add_c_test(test_api tests/test_api.c)
rc_add_c_test(test_property tests/test_property.c)
rc_add_c_test(test_reference tests/test_reference.c)
rc_add_c_test(test_trajectory tests/test_trajectory.c)
rc_add_c_test(test_selftest tests/test_selftest.c)
rc_add_c_test(test_track tests/test_track.c)
rc_add_c_test(test_track_locale tests/test_track_locale.c)
rc_add_c_test(test_events tests/test_events.c)
rc_add_c_test(test_race_bits tests/test_race_bits.c)
add_executable(test_contact tests/test_contact.c)
target_include_directories(test_contact PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/core/include
    ${CMAKE_CURRENT_SOURCE_DIR}/core/src
    ${CMAKE_CURRENT_SOURCE_DIR}/cli
    ${CMAKE_CURRENT_SOURCE_DIR}/tests)
target_compile_options(test_contact PRIVATE ${RC_FP_FLAGS} ${RC_WARN_FLAGS})
target_link_libraries(test_contact PRIVATE race_track_json m)
if(RC_SANITIZE_ADDRESS)
    target_compile_options(test_contact PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer)
    target_link_options(test_contact PRIVATE -fsanitize=address,undefined)
endif()
if(RC_SANITIZE_MEMORY)
    target_compile_options(test_contact PRIVATE -fsanitize=memory -fno-omit-frame-pointer -fsanitize-memory-track-origins)
    target_link_options(test_contact PRIVATE -fsanitize=memory -fsanitize-memory-track-origins)
endif()
if(RC_COVERAGE)
    target_compile_options(test_contact PRIVATE -fprofile-instr-generate -fcoverage-mapping)
    target_link_options(test_contact PRIVATE -fprofile-instr-generate -fcoverage-mapping)
endif()
add_test(NAME test_contact COMMAND test_contact)
set_tests_properties(test_contact PROPERTIES WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(test_track_locale PROPERTIES SKIP_RETURN_CODE 77)

add_test(NAME test_generate_tracks COMMAND generate_tracks
    ${CMAKE_CURRENT_BINARY_DIR}/oval.json ${CMAKE_CURRENT_BINARY_DIR}/course.json)
set_tests_properties(test_generate_tracks PROPERTIES WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
add_test(NAME test_compare_oval COMMAND ${CMAKE_COMMAND} -E compare_files
    ${CMAKE_CURRENT_BINARY_DIR}/oval.json ${CMAKE_SOURCE_DIR}/tracks/oval.json)
add_test(NAME test_compare_course COMMAND ${CMAKE_COMMAND} -E compare_files
    ${CMAKE_CURRENT_BINARY_DIR}/course.json ${CMAKE_SOURCE_DIR}/tracks/course.json)
set_tests_properties(test_compare_oval test_compare_course PROPERTIES
    DEPENDS test_generate_tracks)

add_executable(test_fma_reject tests/test_fma_reject.c)
target_include_directories(test_fma_reject PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/core/include
    ${CMAKE_CURRENT_SOURCE_DIR}/tests)
target_compile_options(test_fma_reject PRIVATE ${RC_FP_FLAGS} ${RC_WARN_FLAGS})
target_link_libraries(test_fma_reject PRIVATE race_core m)

add_executable(test_cpp_header tests/cpp/test_cpp_header.cpp)
target_include_directories(test_cpp_header PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/core/include)
target_compile_options(test_cpp_header PRIVATE -Wall -Wextra -Wpedantic -Werror ${RC_FP_FLAGS})
target_link_libraries(test_cpp_header PRIVATE race_core m)
if(RC_SANITIZE_ADDRESS)
    target_compile_options(test_cpp_header PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer)
    target_link_options(test_cpp_header PRIVATE -fsanitize=address,undefined)
endif()
if(RC_SANITIZE_MEMORY)
    target_compile_options(test_cpp_header PRIVATE -fsanitize=memory -fno-omit-frame-pointer)
    target_link_options(test_cpp_header PRIVATE -fsanitize=memory)
endif()
add_test(NAME test_cpp_header COMMAND test_cpp_header)
set_tests_properties(test_cpp_header PROPERTIES WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
