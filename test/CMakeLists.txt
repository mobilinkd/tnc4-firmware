# Host-side unit tests.
#
# These are compiled with the system compiler and linked against nothing from
# the firmware, so they can test header-only logic (packet framing, metadata
# encoding) without an STM32 or a simulator.  Configured from the repository
# root via -DTNC_BUILD_TESTS=ON; see the HostTests preset in CMakePresets.json.

add_executable(m17_packet_framing_test m17_packet_framing_test.cpp)

target_include_directories(m17_packet_framing_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../Core/TNC
)

target_compile_features(m17_packet_framing_test PRIVATE cxx_std_17)
target_compile_options(m17_packet_framing_test PRIVATE -Wall -Wextra)

add_test(NAME m17_packet_framing COMMAND m17_packet_framing_test)
