# Host-side unit tests.
#
# These are compiled with the system compiler and linked against nothing from
# the firmware, so they can test header-only logic (packet framing, metadata
# encoding) without an STM32 or a simulator.  Configured from the repository
# root via -DTNC_BUILD_TESTS=ON; see the HostTests preset in CMakePresets.json.
#
# Host prerequisite: Boost headers (Boost.Intrusive) are required for
# hdlc_frame_refcount_test and are checked at configure time.

add_executable(m17_packet_framing_test m17_packet_framing_test.cpp)

target_include_directories(m17_packet_framing_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../Core/TNC
)

target_compile_features(m17_packet_framing_test PRIVATE cxx_std_17)
target_compile_options(m17_packet_framing_test PRIVATE -Wall -Wextra)

add_test(NAME m17_packet_framing COMMAND m17_packet_framing_test)

add_executable(hdlc_frame_refcount_test hdlc_frame_refcount_test.cpp)

target_include_directories(hdlc_frame_refcount_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/stubs
    ${CMAKE_CURRENT_SOURCE_DIR}/../Core/TNC
)

find_package(Boost REQUIRED)
target_link_libraries(hdlc_frame_refcount_test PRIVATE Boost::boost)

target_compile_features(hdlc_frame_refcount_test PRIVATE cxx_std_17)
target_compile_options(hdlc_frame_refcount_test PRIVATE -Wall -Wextra)
target_compile_definitions(hdlc_frame_refcount_test PRIVATE EXCLUDE_CRC)

add_test(NAME hdlc_frame_refcount COMMAND hdlc_frame_refcount_test)

add_executable(serial_number_test serial_number_test.cpp)

target_include_directories(serial_number_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../Core/Inc
)

target_compile_features(serial_number_test PRIVATE cxx_std_17)
target_compile_options(serial_number_test PRIVATE -Wall -Wextra)

add_test(NAME serial_number COMMAND serial_number_test)

add_executable(clock_gate_test clock_gate_test.cpp)

target_include_directories(clock_gate_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../Core/TNC
)

target_compile_features(clock_gate_test PRIVATE cxx_std_17)
target_compile_options(clock_gate_test PRIVATE -Wall -Wextra)

add_test(NAME clock_gate COMMAND clock_gate_test)

add_executable(audio_request_state_test audio_request_state_test.cpp)

target_include_directories(audio_request_state_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../Core/TNC
)

target_compile_features(audio_request_state_test PRIVATE cxx_std_17)
target_compile_options(audio_request_state_test PRIVATE -Wall -Wextra)

add_test(NAME audio_request_state COMMAND audio_request_state_test)

add_executable(tx_abort_state_test tx_abort_state_test.cpp)

target_include_directories(tx_abort_state_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../Core/TNC
)

target_compile_features(tx_abort_state_test PRIVATE cxx_std_17)
target_compile_options(tx_abort_state_test PRIVATE -Wall -Wextra)

add_test(NAME tx_abort_state COMMAND tx_abort_state_test)
