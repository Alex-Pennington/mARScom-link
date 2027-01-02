# SPDX-License-Identifier: GPL-3.0-or-later
cmake_minimum_required(VERSION 3.16)
project(mARScom_link CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(Threads REQUIRED)


set(MARSCOM_MODEM "${CMAKE_CURRENT_SOURCE_DIR}/../mARScom-modem" CACHE PATH "Modem source directory")
if(NOT EXISTS "${MARSCOM_MODEM}/src/s5066_appa.h")
  message(FATAL_ERROR "Set MARSCOM_MODEM to the mARScom-modem checkout")
endif()
include_directories("${MARSCOM_MODEM}/src")
# openALE receive path, vendored unchanged (MIT). See third_party/openALE/README.md.
file(GLOB_RECURSE OPENALE_SRC CONFIGURE_DEPENDS third_party/openALE/src/*.cpp)
add_library(openale_rx STATIC ${OPENALE_SRC})
target_include_directories(openale_rx PUBLIC third_party/openALE/include)
target_link_libraries(openale_rx PUBLIC Threads::Threads)

add_executable(ale-rx src/ale_rx.cpp)
target_compile_options(ale-rx PRIVATE -Wall -Wextra)
target_link_libraries(ale-rx PRIVATE openale_rx)

# Many channels from one wideband I/Q stream (std::barrier needs C++20).
add_executable(ale-multi src/ale_multi.cpp)
set_target_properties(ale-multi PROPERTIES CXX_STANDARD 20)
target_compile_options(ale-multi PRIVATE -Wall -Wextra)
target_link_libraries(ale-multi PRIVATE openale_rx Threads::Threads)

add_executable(s5066-node src/s5066_node.cpp)
target_compile_options(s5066-node PRIVATE -Wall -Wextra)

# Two-way simulated HF channel between two s5066-node instances (docs/s5066-node.md).
add_executable(s5066-channel src/s5066_channel.cpp)
target_compile_options(s5066-channel PRIVATE -Wall -Wextra)

# The D_PDU codec and the ARQ engine alone (tests/s5066_dts_test.cpp).
add_executable(s5066_dts_test tests/s5066_dts_test.cpp)
target_include_directories(s5066_dts_test PRIVATE src)
target_compile_options(s5066_dts_test PRIVATE -Wall -Wextra)

# Its MIL-STD-188-110D Appendix A DTE alone, against hand-written byte vectors and a scripted
# modem (tests/s5066_appa_test.cpp).
add_executable(s5066_sis_test tests/s5066_sis_test.cpp)
target_include_directories(s5066_sis_test PRIVATE src)
target_compile_options(s5066_sis_test PRIVATE -Wall -Wextra)

# 3G ALE burst recognition, offline (docs/ale3g.md); not wired into ale-scan yet.
add_executable(ale3g-detect src/ale3g_detect.cpp)
target_compile_options(ale3g-detect PRIVATE -Wall -Wextra)
# 3G ALE burst decoding, offline (docs/ale3g.md, step 2): the detector, then each burst decoded and checked.
add_executable(ale3g-decode src/ale3g_decode.cpp)
target_compile_options(ale3g-decode PRIVATE -Wall -Wextra)
# 3G ALE burst generator, offline (docs/ale3g.md, step 3): fields to an 8 kHz WAV; keys no radio.
add_executable(ale3g-gen src/ale3g_gen.cpp)
target_compile_options(ale3g-gen PRIVATE -Wall -Wextra)

# 2G ALE link controller: call, response, acknowledgment, linked state, termination, LQA,
# on audio in and out, with a local control socket (docs/ale-link.md).
add_executable(ale-link src/ale_link.cpp)
target_compile_options(ale-link PRIVATE -Wall -Wextra)
target_link_libraries(ale-link PRIVATE openale_rx)

# The link controller alone, in virtual time (tests/ale_link_test.cpp).
add_executable(ale_link_test tests/ale_link_test.cpp)
target_include_directories(ale_link_test PRIVATE src)
target_compile_options(ale_link_test PRIVATE -Wall -Wextra)
target_link_libraries(ale_link_test PRIVATE openale_rx)

# Listen before transmit: the channel detector and the operator's override, made signals (tests/ale_busy_test.cpp).
add_executable(ale_busy_test tests/ale_busy_test.cpp)
target_include_directories(ale_busy_test PRIVATE src)
target_compile_options(ale_busy_test PRIVATE -Wall -Wextra)
target_link_libraries(ale_busy_test PRIVATE openale_rx)

# MIL-STD-188-110B Appendix C / STANAG 4539 modem (3200-12800 bit/s), with a whole-buffer
# receiver. Vendored as a git subtree from feat/m110b-appc, with notes under third_party/m110b-appc.
# gale-rx runs appc_rx on recordings and live-110a streams the same audio into it.

add_executable(make_ale_wav tests/make_ale_wav.cpp)
target_include_directories(make_ale_wav PRIVATE src)
target_link_libraries(make_ale_wav PRIVATE openale_rx)
include(CTest)
if(BUILD_TESTING)
  add_executable(ale_stage1_test tests/ale_stage1_test.cpp)
  target_link_libraries(ale_stage1_test PRIVATE openale_rx)
  add_test(NAME ale_stage1 COMMAND ale_stage1_test)
  add_executable(ale_aqc_test tests/ale_aqc_test.cpp)
  target_include_directories(ale_aqc_test PRIVATE src)
  target_compile_options(ale_aqc_test PRIVATE -Wall -Wextra)
  add_test(NAME ale_aqc_address COMMAND ale_aqc_test)
  add_executable(ale_aqc_audio_test tests/ale_aqc_audio_test.cpp)
  target_include_directories(ale_aqc_audio_test PRIVATE src)
  target_link_libraries(ale_aqc_audio_test PRIVATE openale_rx)
  add_test(NAME ale_aqc_audio COMMAND ale_aqc_audio_test)
  add_test(NAME ale_aqc_handshake COMMAND ale_link_test --aqc)
  add_test(NAME ale_lqa_poll COMMAND ale_link_test --lqa-poll)
  add_test(NAME ale_round_visit COMMAND ale_link_test --visit)
  add_test(NAME ale_collective COMMAND ale_link_test --collective)
  add_test(NAME ale_busy COMMAND ale_busy_test)
  add_executable(ale_goertzel_test tests/ale_goertzel_test.cpp)
  target_link_libraries(ale_goertzel_test PRIVATE openale_rx)
  add_test(NAME ale_goertzel COMMAND ale_goertzel_test)
  add_executable(ale_signal_sinad_test tests/ale_signal_sinad_test.cpp)
  target_include_directories(ale_signal_sinad_test PRIVATE src)
  target_link_libraries(ale_signal_sinad_test PRIVATE openale_rx)
  foreach(case whole-signal lower-clamp upper-clamp invalid scanning-sound)
    add_test(NAME ale_signal_sinad_${case} COMMAND ale_signal_sinad_test ${case})
  endforeach()
  add_test(NAME sis COMMAND s5066_sis_test)
  add_test(NAME dts COMMAND s5066_dts_test)
endif()
if(BUILD_TESTING)
  find_package(Python3 COMPONENTS Interpreter REQUIRED)
  add_test(NAME ale_rx_timing COMMAND "${Python3_EXECUTABLE}" -IB
    "${CMAKE_CURRENT_SOURCE_DIR}/tests/ale_rx_timing_test.py"
    $<TARGET_FILE:make_ale_wav> $<TARGET_FILE:ale-rx>)
  add_test(NAME ale3g_pipe COMMAND "${Python3_EXECUTABLE}" -IB
    "${CMAKE_CURRENT_SOURCE_DIR}/tests/ale3g_pipe_test.py"
    $<TARGET_FILE:ale3g-gen> $<TARGET_FILE:ale3g-decode>)
  foreach(test sis lqa_days s5066_node)
    add_test(NAME python_${test} COMMAND "${Python3_EXECUTABLE}" -IB
      "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_${test}.py")
    set_tests_properties(python_${test} PROPERTIES ENVIRONMENT
      "TMPDIR=${CMAKE_CURRENT_BINARY_DIR};S5066_NODE=$<TARGET_FILE:s5066-node>;S5066_CHANNEL=$<TARGET_FILE:s5066-channel>")
  endforeach()
endif()
