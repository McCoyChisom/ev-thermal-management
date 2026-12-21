cmake_minimum_required(VERSION 3.16)
project(ev_thermal_management C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(TMS_WERROR "Treat warnings as errors" ON)
option(TMS_SANITIZE "Build with ASan + UBSan" OFF)
option(TMS_FREERTOS "Build tms-ecu-freertos on the FreeRTOS POSIX simulator port" OFF)
set(TMS_FREERTOS_KERNEL_DIR "" CACHE PATH "Checkout of FreeRTOS-Kernel (empty: fetch the pinned commit)")

if(CMAKE_SYSTEM_NAME STREQUAL "QNX")
  set(TMS_QNX ON)
  add_compile_definitions(_QNX_SOURCE)
else()
  set(TMS_QNX OFF)
endif()

set(TMS_WARN -Wall -Wextra -Wpedantic -Wshadow -Wstrict-prototypes -Wmissing-prototypes
             -Wdouble-promotion -Wfloat-conversion -Wcast-qual -Wundef)
if(TMS_WERROR)
  list(APPEND TMS_WARN -Werror)
endif()
if(TMS_SANITIZE)
  add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer -fno-sanitize-recover=all)
  add_link_options(-fsanitize=address,undefined)
endif()

# --- ECU code: what would run on the target ------------------------------
add_library(tms_ecu_core STATIC
  src/can/tms_can.c
  src/ctrl/controller.c
  src/app/tms_app.c)
target_include_directories(tms_ecu_core PUBLIC src/can src/ctrl src/app)
target_compile_options(tms_ecu_core PRIVATE ${TMS_WARN})
if(NOT TMS_QNX)
  target_link_libraries(tms_ecu_core PUBLIC m)
else()
  target_link_libraries(tms_ecu_core PUBLIC m)
endif()

# --- Simulated vehicle (SIL only, double precision) -------------------------
add_library(tms_plant STATIC
  src/plant/plant.c
  src/plant/scenario.c
  src/plant/plantnode.c)
target_include_directories(tms_plant PUBLIC src/plant)
target_link_libraries(tms_plant PUBLIC tms_ecu_core m)
# The plant is double precision by design; float rules apply to ECU code only.
target_compile_options(tms_plant PRIVATE ${TMS_WARN} -Wno-double-promotion)

add_executable(sil_run src/tools/sil_run.c)
target_link_libraries(sil_run PRIVATE tms_plant tms_ecu_core)
target_compile_options(sil_run PRIVATE ${TMS_WARN} -Wno-double-promotion)

# --- Real-time processes (POSIX: Linux, QNX) --------------------------------
add_library(tms_canbus STATIC src/can/can_bus.c)
target_include_directories(tms_canbus PUBLIC src/can)
target_compile_options(tms_canbus PRIVATE ${TMS_WARN})
if(NOT TMS_QNX)
  target_compile_definitions(tms_canbus PRIVATE TMS_HAVE_SOCKETCAN)
else()
  set(TMS_QNX_SOCKETCAN_DIR "" CACHE PATH "Checkout of github.com/qnx/socketcan (for <hw/socketcan.h>)")
  find_path(TMS_QNX_SOCKETCAN_INCLUDE hw/socketcan.h
            PATHS "${TMS_QNX_SOCKETCAN_DIR}/lib/can/public" NO_DEFAULT_PATH NO_CMAKE_FIND_ROOT_PATH)
  if(TMS_QNX_SOCKETCAN_INCLUDE)
    target_compile_definitions(tms_canbus PRIVATE TMS_HAVE_SOCKETCAN)
    target_include_directories(tms_canbus SYSTEM PRIVATE ${TMS_QNX_SOCKETCAN_INCLUDE})
  else()
    message(WARNING "hw/socketcan.h not found: QNX build has the UDP bus only (set TMS_QNX_SOCKETCAN_DIR)")
  endif()
  target_link_libraries(tms_canbus PUBLIC socket) # QNX keeps socket calls in libsocket
endif()

add_executable(tms-ecu src/tools/tms_ecu_posix_main.c src/app/tms_ecu.c src/os/os_posix.c)
target_include_directories(tms-ecu PRIVATE src/os src/app)
target_link_libraries(tms-ecu PRIVATE tms_ecu_core tms_canbus)
target_compile_options(tms-ecu PRIVATE ${TMS_WARN})
if(NOT TMS_QNX)
  find_package(Threads REQUIRED)
  target_link_libraries(tms-ecu PRIVATE Threads::Threads)
endif()

add_executable(plant-node src/tools/plant_node_main.c)
target_link_libraries(plant-node PRIVATE tms_plant tms_canbus)
target_compile_options(plant-node PRIVATE ${TMS_WARN} -Wno-double-promotion)

# --- FreeRTOS build of the same ECU (POSIX simulator port) ------------------
if(TMS_FREERTOS)
  if(TMS_FREERTOS_KERNEL_DIR STREQUAL "")
    include(FetchContent)
    # Pinned: FreeRTOS-Kernel main @ c47de1b5 (2026-11-30). See README "Selected versions".
    FetchContent_Declare(freertos_kernel
      GIT_REPOSITORY https://github.com/FreeRTOS/FreeRTOS-Kernel.git
      GIT_TAG c47de1b5fa835d94dca33d393ff0cd9a24fa4945)
    FetchContent_Populate(freertos_kernel)
    set(FRK ${freertos_kernel_SOURCE_DIR})
  else()
    set(FRK ${TMS_FREERTOS_KERNEL_DIR})
  endif()
  set(FRK_PORT ${FRK}/portable/ThirdParty/GCC/Posix)
  add_library(freertos_sim STATIC
    ${FRK}/tasks.c ${FRK}/list.c ${FRK}/queue.c
    ${FRK_PORT}/port.c ${FRK_PORT}/utils/wait_for_event.c
    ${FRK}/portable/MemMang/heap_3.c)
  target_include_directories(freertos_sim PUBLIC ${FRK}/include ${FRK_PORT} ${FRK_PORT}/utils src/os/freertos)
  set_target_properties(freertos_sim PROPERTIES C_EXTENSIONS ON)
  find_package(Threads REQUIRED)
  target_link_libraries(freertos_sim PUBLIC Threads::Threads)

  add_executable(tms-ecu-freertos src/tools/tms_ecu_freertos_main.c src/app/tms_ecu.c src/os/os_freertos.c)
  target_include_directories(tms-ecu-freertos PRIVATE src/os src/app)
  target_compile_definitions(tms-ecu-freertos PRIVATE TMS_FREERTOS_SIM)
  target_link_libraries(tms-ecu-freertos PRIVATE tms_ecu_core tms_canbus freertos_sim)
  # FreeRTOS headers trip -Wpedantic/-Wcast-qual; warnings stay on, errors off for this target.
  target_compile_options(tms-ecu-freertos PRIVATE -Wall -Wextra)
endif()

# --- Tests -------------------------------------------------------------------
enable_testing()
add_executable(tms_tests tests/test_main.c tests/test_can.c tests/test_ctrl.c tests/test_app.c
                         tests/test_plant_sil.c)
target_include_directories(tms_tests PRIVATE tests)
target_link_libraries(tms_tests PRIVATE tms_plant tms_ecu_core)
target_compile_options(tms_tests PRIVATE ${TMS_WARN} -Wno-double-promotion -Wno-missing-prototypes)
add_test(NAME unit_and_sil COMMAND tms_tests)
set_tests_properties(unit_and_sil PROPERTIES LABELS unit)

find_package(Python3 COMPONENTS Interpreter)
if(Python3_FOUND)
  add_executable(plant_trace src/tools/plant_trace.c)
  target_link_libraries(plant_trace PRIVATE tms_plant)
  target_compile_options(plant_trace PRIVATE ${TMS_WARN} -Wno-double-promotion)
  add_test(NAME plant_equivalence_c_vs_python
           COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tests/check_plant_equivalence.py $<TARGET_FILE:plant_trace>)
  set_tests_properties(plant_equivalence_c_vs_python PROPERTIES LABELS unit)
  add_executable(can_vectors src/tools/can_vectors.c)
  target_link_libraries(can_vectors PRIVATE tms_ecu_core)
  target_compile_options(can_vectors PRIVATE ${TMS_WARN})
  execute_process(COMMAND ${Python3_EXECUTABLE} -c "import cantools" RESULT_VARIABLE TMS_NO_CANTOOLS OUTPUT_QUIET ERROR_QUIET)
  if(TMS_NO_CANTOOLS EQUAL 0)
    add_test(NAME dbc_matches_codec COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tests/check_dbc.py $<TARGET_FILE:can_vectors>)
    set_tests_properties(dbc_matches_codec PROPERTIES LABELS unit)
  else()
    message(STATUS "python cantools not installed: DBC check skipped (pip install cantools)")
  endif()
  add_test(NAME simulink_block_equations COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tests/check_simulink_block.py)
  set_tests_properties(simulink_block_equations PROPERTIES LABELS unit)
  add_test(NAME generated_headers_up_to_date
           COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tests/check_generated.py)
  set_tests_properties(generated_headers_up_to_date PROPERTIES LABELS unit)
endif()
add_test(NAME rt_sil_udp COMMAND ${CMAKE_SOURCE_DIR}/scripts/rt_sil_check.sh ${CMAKE_BINARY_DIR} udp)
set_tests_properties(rt_sil_udp PROPERTIES LABELS integration TIMEOUT 120)
