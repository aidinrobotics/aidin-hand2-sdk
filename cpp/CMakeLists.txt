cmake_minimum_required(VERSION 3.16)
project(aidin_hand2 VERSION 1.0.0 LANGUAGES CXX)

# A printf format that no longer matches its argument is otherwise silent.
add_compile_options(-Wall -Wextra)

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)
include(GenerateExportHeader)

# version.hpp comes from project(VERSION)
set(AIDIN_HAND2_GENERATED_INCLUDE_DIR ${CMAKE_CURRENT_BINARY_DIR}/generated/include)
configure_file(
  ${CMAKE_CURRENT_SOURCE_DIR}/cmake/version.hpp.in
  ${AIDIN_HAND2_GENERATED_INCLUDE_DIR}/aidin_hand2/version.hpp
  @ONLY
)

find_package(Threads REQUIRED)

# spdlog with its own fmt, header-only and compiled into the library (third_party/spdlog/VERSION)
set(AIDIN_HAND2_SPDLOG_INCLUDE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/third_party/spdlog/include)

# ── Kinematics ────────────────────────────────────────────────────────────────
# Prebuilt archives from the private aidin-hand2-kinematics repository, one per hand model, with a
# C boundary. Both go into libaidin_hand2.so, and HandConfig::hand_model picks one at run time.

set(_kin_dir ${CMAKE_CURRENT_SOURCE_DIR}/prebuilt/${CMAKE_SYSTEM_PROCESSOR})
set(_kin_archives libaidin_hand2_kinematics_type_a.a libaidin_hand2_kinematics_type_b.a)

foreach(_kin_archive IN LISTS _kin_archives)
  if(NOT EXISTS ${_kin_dir}/${_kin_archive})
    # Nothing local fixes this, so name what is shipped
    file(GLOB _kin_shipped RELATIVE ${CMAKE_CURRENT_SOURCE_DIR}/prebuilt
         ${CMAKE_CURRENT_SOURCE_DIR}/prebuilt/*)
    message(FATAL_ERROR
      "this SDK release does not ship kinematics for ${CMAKE_SYSTEM_PROCESSOR}.\n"
      "  Shipped architectures: ${_kin_shipped}\n"
      "  To request another, open an issue at\n"
      "  https://github.com/aidinrobotics/aidin-hand2-sdk/issues")
  endif()
endforeach()

add_library(aidin_hand2_kinematics_type_a STATIC IMPORTED)
set_target_properties(aidin_hand2_kinematics_type_a PROPERTIES
  IMPORTED_LOCATION ${_kin_dir}/libaidin_hand2_kinematics_type_a.a)
add_library(aidin_hand2_kinematics_type_b STATIC IMPORTED)
set_target_properties(aidin_hand2_kinematics_type_b PROPERTIES
  IMPORTED_LOCATION ${_kin_dir}/libaidin_hand2_kinematics_type_b.a)

# Both archives under one name
add_library(aidin_hand2_kinematics INTERFACE)
target_link_libraries(aidin_hand2_kinematics INTERFACE
  aidin_hand2_kinematics_type_a aidin_hand2_kinematics_type_b)
message(STATUS "aidin_hand2: kinematics = ${_kin_dir} (hand models Gen2 and Gen2B)")

# ── Library ───────────────────────────────────────────────────────────────────
# The sources compile once, into the shared library and into the tests that reach src/

add_library(aidin_hand2_objects OBJECT
  src/hand/hand.cpp
  src/hand/hand_manager.cpp
  src/hand_core/hand_core.cpp
  src/hand_core/threads/hand_core_control_thread.cpp
  src/hand_core/threads/hand_core_event_logging_thread.cpp
  src/hand_core/lifecycle/action_check.cpp
  src/hand_core/util/realtime_setup.cpp
  src/hand_core/util/exit_guard.cpp
  src/hand_core/controllers/joint_position_controller.cpp
  src/hand_core/controllers/joint_impedance_controller.cpp
  src/hand_core/comms/hand_comms.cpp
  src/hand_core/comms/tick_sync.cpp
  src/hand_core/comms/canfd/protocol.cpp
  src/hand_core/comms/canfd/transport.cpp
  src/hand_core/comms/state_machine/homing_sequence.cpp
  src/hand_core/kinematics/kinematics.cpp
  src/hand_core/kinematics/gen2/kinematics.cpp
  src/hand_core/kinematics/gen2b/kinematics.cpp
  src/hand_core/kinematics/hand_kinematics_public.cpp
  src/hand_core/kinematics/joint_clamp.cpp
  src/hand_core/model/model_composition.cpp
  src/hand_core/model/gen2/gen2.cpp
  src/hand_core/model/gen2b/gen2b.cpp
  src/logging/logging.cpp
)

target_compile_features(aidin_hand2_objects PUBLIC cxx_std_17)

target_include_directories(aidin_hand2_objects
  PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${AIDIN_HAND2_GENERATED_INCLUDE_DIR}
  PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
)

# SYSTEM keeps spdlog's warnings out of the build, PUBLIC reaches the tests that include src/
target_include_directories(aidin_hand2_objects SYSTEM PUBLIC ${AIDIN_HAND2_SPDLOG_INCLUDE_DIR})

# PUBLIC so that a test linking the objects links what they need
target_link_libraries(aidin_hand2_objects
  PUBLIC aidin_hand2_kinematics Threads::Threads)

# Hidden unless a public header marks it AIDIN_HAND2_EXPORT
set_target_properties(aidin_hand2_objects PROPERTIES
  POSITION_INDEPENDENT_CODE ON
  CXX_VISIBILITY_PRESET hidden
  VISIBILITY_INLINES_HIDDEN ON)

generate_export_header(aidin_hand2_objects
  BASE_NAME aidin_hand2
  EXPORT_FILE_NAME ${AIDIN_HAND2_GENERATED_INCLUDE_DIR}/aidin_hand2/export.hpp)

# As objects rather than a link, so that the object library stays out of the install export
add_library(aidin_hand2 SHARED $<TARGET_OBJECTS:aidin_hand2_objects>)

target_compile_features(aidin_hand2 PUBLIC cxx_std_17)

target_include_directories(aidin_hand2
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<BUILD_INTERFACE:${AIDIN_HAND2_GENERATED_INCLUDE_DIR}>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)

target_link_libraries(aidin_hand2
  PRIVATE aidin_hand2_kinematics  # absent from the public headers
  PUBLIC Threads::Threads)

# Unresolved symbols fail here, and the archives' symbols stay local to this library
string(REPLACE ";" ":" _kin_exclude_libs "${_kin_archives}")
target_link_options(aidin_hand2 PRIVATE
  "-Wl,--no-undefined"
  "-Wl,--exclude-libs,${_kin_exclude_libs}")

# The soname moves with the major, as SameMajorVersion below
set_target_properties(aidin_hand2 PROPERTIES
  VERSION ${PROJECT_VERSION}
  SOVERSION ${PROJECT_VERSION_MAJOR})

add_library(aidin_hand2::aidin_hand2 ALIAS aidin_hand2)

option(AIDIN_HAND2_BUILD_TESTS "Build aidin_hand2 unit tests" ON)
if(AIDIN_HAND2_BUILD_TESTS)
  enable_testing()

  # Tests that link the objects and include src/
  set(AIDIN_HAND2_TESTS
    canfd/byte_order
    canfd/protocol
    canfd/transport_open
    controllers/joint_impedance_controller
    controllers/joint_position_controller
    hand_core/alert
    hand_core/clear_fault_reset
    hand_core/command_echo
    hand_core/command_to_frames
    hand_core/command_validators
    hand_core/connection_info
    hand_core/failure_messages
    hand_core/fault_robustness
    hand_core/homing_request
    hand_core/tactile_bias
    hand_core/test_layout
    kinematics/joint_clamp
    kinematics/joint_vel_eff
    kinematics/kinematics_public
    lifecycle/action_check
    logging/logging
    state_machine/control_word
    state_machine/homing_sequence
    state_machine/homing_sequence_extra
    types/error
    types/hand_description
    types/hand_snapshot
    types/realtime_buffer
    types/realtime_event_ring
    types/sized_command
    types/sized_state
    types/to_string
  )
  foreach(test_path IN LISTS AIDIN_HAND2_TESTS)
    get_filename_component(test_name ${test_path} NAME)
    add_executable(${test_name}_test tests/${test_path}_test.cpp)
    target_link_libraries(${test_name}_test PRIVATE aidin_hand2_objects)
    target_include_directories(${test_name}_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
    add_test(NAME ${test_name} COMMAND ${test_name}_test)
  endforeach()

  # Skipped where unprivileged user namespaces are restricted
  set_tests_properties(transport_open PROPERTIES SKIP_RETURN_CODE 77)

  # Fails at build time when code written against a released minor no longer compiles or links,
  # one file per minor, built together against the public headers only
  add_executable(public_api_test tests/compat/public_api_1_0_test.cpp)
  target_link_libraries(public_api_test PRIVATE aidin_hand2)
  add_test(NAME public_api COMMAND public_api_test)

  # The shared library only, so that the catch is outside the library
  add_executable(exception_boundary_test tests/abi/exception_boundary_test.cpp)
  target_link_libraries(exception_boundary_test PRIVATE aidin_hand2)
  add_test(NAME exception_boundary COMMAND exception_boundary_test)

  # Fails when the library exports more than the public API
  add_test(NAME exported_symbols
    COMMAND ${CMAKE_COMMAND}
      -DLIB=$<TARGET_FILE:aidin_hand2>
      -DALLOWED=${CMAKE_CURRENT_SOURCE_DIR}/tests/abi/public_symbols.txt
      -P ${CMAKE_CURRENT_SOURCE_DIR}/tests/abi/exported_symbols.cmake)

  # Fails when a public header names a count constant
  add_test(NAME public_headers
    COMMAND ${CMAKE_COMMAND}
      -DINCLUDE_DIR=${CMAKE_CURRENT_SOURCE_DIR}/include
      -P ${CMAKE_CURRENT_SOURCE_DIR}/tests/abi/public_headers.cmake)

  # spdlog and fmt are compiled in, so that one build runs on every supported distribution
  add_test(NAME needed_libraries
    COMMAND ${CMAKE_COMMAND}
      -DLIB=$<TARGET_FILE:aidin_hand2>
      -DFORBIDDEN=spdlog,fmt
      -P ${CMAKE_CURRENT_SOURCE_DIR}/tests/abi/needed_libraries.cmake)

  # The archives through each model's kinematics.cpp only, without the rest of the SDK
  add_executable(kinematics_core_test tests/kinematics/kinematics_core_test.cpp
    src/hand_core/kinematics/gen2/kinematics.cpp
    src/hand_core/kinematics/gen2b/kinematics.cpp)
  target_compile_features(kinematics_core_test PRIVATE cxx_std_17)
  target_link_libraries(kinematics_core_test PRIVATE aidin_hand2_kinematics)
  target_include_directories(kinematics_core_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${AIDIN_HAND2_GENERATED_INCLUDE_DIR})
  add_test(NAME kinematics_core COMMAND kinematics_core_test)

  # Built from source so that mock_transport.cpp takes the place of transport.cpp
  set(AIDIN_HAND2_MOCK_SOURCES
    tests/liveness/mock_transport.cpp
    src/hand/hand.cpp
    src/hand/hand_manager.cpp
    src/hand_core/hand_core.cpp
    src/hand_core/threads/hand_core_control_thread.cpp
    src/hand_core/threads/hand_core_event_logging_thread.cpp
    src/hand_core/lifecycle/action_check.cpp
    src/hand_core/util/realtime_setup.cpp
    src/hand_core/util/exit_guard.cpp
    src/hand_core/controllers/joint_position_controller.cpp
    src/hand_core/controllers/joint_impedance_controller.cpp
    src/hand_core/comms/hand_comms.cpp
    src/hand_core/comms/tick_sync.cpp
    src/hand_core/comms/canfd/protocol.cpp
    src/hand_core/comms/state_machine/homing_sequence.cpp
    src/hand_core/kinematics/kinematics.cpp
    src/hand_core/kinematics/gen2/kinematics.cpp
    src/hand_core/kinematics/gen2b/kinematics.cpp
    src/hand_core/kinematics/hand_kinematics_public.cpp
    src/hand_core/kinematics/joint_clamp.cpp
    src/hand_core/model/model_composition.cpp
    src/hand_core/model/gen2/gen2.cpp
    src/hand_core/model/gen2b/gen2b.cpp
    src/logging/logging.cpp
  )
  foreach(test_name IN ITEMS liveness concurrency no_allocation workspace_clamp)
    add_executable(${test_name}_test tests/liveness/${test_name}_test.cpp ${AIDIN_HAND2_MOCK_SOURCES})
    target_compile_features(${test_name}_test PRIVATE cxx_std_17)
    target_include_directories(${test_name}_test PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/include
      ${CMAKE_CURRENT_SOURCE_DIR}/src
      ${CMAKE_CURRENT_SOURCE_DIR}          # for tests/liveness/mock_transport.hpp
      ${AIDIN_HAND2_GENERATED_INCLUDE_DIR}
    )
    target_include_directories(${test_name}_test SYSTEM PRIVATE ${AIDIN_HAND2_SPDLOG_INCLUDE_DIR})
    target_link_libraries(${test_name}_test PRIVATE
      aidin_hand2_kinematics Threads::Threads)
    if(NOT test_name STREQUAL "liveness")
      add_test(NAME ${test_name} COMMAND ${test_name}_test)
    endif()
  endforeach()

  # One ctest per liveness scenario so ctest -j runs them side by side; the names match liveness_test.cpp
  set(AIDIN_HAND2_LIVENESS_SCENARIOS
    full_lifecycle_bounded destroy_while_running_bounded silence_connect_bounded
    unconfirmed_stop_faults host_allocation_while_running no_quick_stop_after_link_loss
    realtime_setup_in_connection_info_only missing_tactile_frames_refuse_connect
    loose_tactile_connects_without_tactile silent_actuator_is_no_response
    tactile_lost_while_running tactile_only_reads_what_comes tactile_loss_repeats_are_counted
    tactile_lost_while_connected
    start_checks error_limit homing_failure_marks_actuators other_master transmit_health
    transmit_frames cst_position_target status_word_loss_window frame_gap_schedule abrupt_end_stops_first
  )
  foreach(scenario IN LISTS AIDIN_HAND2_LIVENESS_SCENARIOS)
    add_test(NAME liveness.${scenario} COMMAND liveness_test ${scenario})
  endforeach()
  add_test(NAME liveness.registered COMMAND liveness_test --expect ${AIDIN_HAND2_LIVENESS_SCENARIOS})

  # On a real hand only: HAND_TEST_CAN=can0 ctest -L hardware, a pass without HAND_TEST_CAN
  add_executable(hand_smoke_test tests/hardware/hand_smoke_test.cpp)
  target_link_libraries(hand_smoke_test PRIVATE aidin_hand2)
  add_test(NAME hand_smoke COMMAND hand_smoke_test)
  set_tests_properties(hand_smoke PROPERTIES LABELS hardware)

  # The log file is on by default, so the tests write theirs under the build tree
  get_property(AIDIN_HAND2_TEST_NAMES DIRECTORY PROPERTY TESTS)
  set_tests_properties(${AIDIN_HAND2_TEST_NAMES} PROPERTIES
    ENVIRONMENT "HOME=${CMAKE_CURRENT_BINARY_DIR}/test_home")
endif()

# Examples use the public headers only
option(AIDIN_HAND2_BUILD_EXAMPLES "Build aidin_hand2 examples" ON)
if(AIDIN_HAND2_BUILD_EXAMPLES)
  # In the order of the C++ guide chapters
  set(AIDIN_HAND2_EXAMPLES
    01_create_and_destroy       # 1. HandManager and Hand
    02_two_hands
    03_lifecycle_walkthrough    # 2. Lifecycle
    04_homing                   # 3. Homing
    05_max_effort               # 4. Control settings
    09_joint_position           # 5. Command
    10_joint_impedance
    11_actuator_position
    12_actuator_effort
    13_kinematics               # 6. Kinematics
    14_read_state               # 7. HandState
    15_tactile
    16_diagnostics              # 8. Diagnostics
    17_fault_recovery           # 9. Error handling
    18_self_managed
    19_external_server
    19_external_client
    20_exit_on_failure
    21_motion_sequence
    22_hand_console             # All chapters on one screen
    basic_control
  )
  foreach(example IN LISTS AIDIN_HAND2_EXAMPLES)
    add_executable(${example} examples/${example}.cpp)
    target_link_libraries(${example} PRIVATE aidin_hand2)
  endforeach()
endif()

install(
  TARGETS aidin_hand2
  EXPORT aidin_hand2Targets
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)

install(
  DIRECTORY include/
  DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
)

# Generated, so not in include/
install(
  FILES
    ${AIDIN_HAND2_GENERATED_INCLUDE_DIR}/aidin_hand2/version.hpp
    ${AIDIN_HAND2_GENERATED_INCLUDE_DIR}/aidin_hand2/export.hpp
  DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/aidin_hand2
)

# The notices that travel with a binary that carries spdlog and fmt
install(
  FILES
    ${CMAKE_CURRENT_SOURCE_DIR}/../LICENSE
    ${CMAKE_CURRENT_SOURCE_DIR}/../NOTICE
    ${CMAKE_CURRENT_SOURCE_DIR}/../THIRD_PARTY_NOTICES.md
  DESTINATION ${CMAKE_INSTALL_DOCDIR}
)
install(
  DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../licenses
  DESTINATION ${CMAKE_INSTALL_DOCDIR}
)

install(
  EXPORT aidin_hand2Targets
  NAMESPACE aidin_hand2::
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/aidin_hand2
)

configure_package_config_file(
  ${CMAKE_CURRENT_SOURCE_DIR}/cmake/aidin_hand2Config.cmake.in
  ${CMAKE_CURRENT_BINARY_DIR}/aidin_hand2Config.cmake
  INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/aidin_hand2
)

# From 1.0 only a major bump is breaking
write_basic_package_version_file(
  ${CMAKE_CURRENT_BINARY_DIR}/aidin_hand2ConfigVersion.cmake
  VERSION ${PROJECT_VERSION}
  COMPATIBILITY SameMajorVersion
)

install(
  FILES
    ${CMAKE_CURRENT_BINARY_DIR}/aidin_hand2Config.cmake
    ${CMAKE_CURRENT_BINARY_DIR}/aidin_hand2ConfigVersion.cmake
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/aidin_hand2
)
