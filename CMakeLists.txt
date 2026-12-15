cmake_minimum_required(VERSION 3.20)
project(c2000-pelib LANGUAGES C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(PELIB_ENABLE_F64 "Enable binary64 public numerical APIs" ON)

add_library(pelib STATIC
    source/pelib_util.c
    source/pelib_limit.c
    source/pelib_filter.c
    source/pelib_sensor.c
    source/pelib_ramp.c
    source/pelib_pid.c
    source/pelib_svpwm.c
    source/pelib_pwm.c
    source/pelib_pll.c
    source/pelib_frame.c
)
add_library(pelib::pelib ALIAS pelib)
target_include_directories(pelib PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_compile_features(pelib PUBLIC c_std_11)
target_compile_definitions(pelib PUBLIC PELIB_ENABLE_F64=$<BOOL:${PELIB_ENABLE_F64}>)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(pelib PRIVATE -Wall -Wextra -Wpedantic -Werror -ffp-contract=off)
    if(NOT WIN32)
        target_link_libraries(pelib PUBLIC m)
    endif()
endif()

include(CTest)
if(BUILD_TESTING)
    find_package(Python3 3.9 REQUIRED COMPONENTS Interpreter)

    foreach(header IN ITEMS pelib_status pelib_util pelib_limit pelib_filter pelib_sensor pelib_ramp pelib_pid pelib_frame pelib_pll pelib_svpwm pelib_pwm)
        file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/${header}_header.c"
            "#include \"pelib/${header}.h\"\n#include \"pelib/${header}.h\"\n")
        add_library(${header}_header OBJECT "${CMAKE_CURRENT_BINARY_DIR}/${header}_header.c")
        target_link_libraries(${header}_header PRIVATE pelib::pelib)
    endforeach()

    set(CONTROL_TESTS util limit limit_variants lpf1 sensor ramp pi pid_terms pid filter sogi fll sogi_fll frame frame_extended angle sequence dsogi_fll pll sync_pll dsrf_pll svpwm pwm precision sensor_calibration ntc adc_decode first_order biquad_design)
    if(PELIB_ENABLE_F64)
        list(APPEND CONTROL_TESTS limit_f64 limit_variants_f64 first_order_f64 biquad_design_f64 fll_f64 sogi_f64 sogi_fll_f64 filter_f64 lpf1_f64 sensor_f64 sensor_calibration_f64 ntc_f64 pid_terms_f64 pid_f64 pi_f64 ramp_f64 frame_f64 frame_extended_f64 angle_f64 sequence_f64 dsogi_fll_f64 pll_f64 sync_pll_f64 dsrf_pll_f64 svpwm_f64 pwm_f64)
    endif()
    foreach(module IN LISTS CONTROL_TESTS)
        add_executable(test_${module} tests/test_${module}.c)
        target_link_libraries(test_${module} PRIVATE pelib::pelib)
        target_compile_definitions(test_${module} PRIVATE
            CONTROL_REFERENCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/tests/reference")
        add_test(NAME ${module} COMMAND test_${module})
        if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
            target_compile_options(test_${module} PRIVATE -Wall -Wextra -Wpedantic -Werror)
        endif()
    endforeach()

    add_executable(test_frequency_tracking tests/test_frequency_tracking.c examples/frequency_tracking.c)
    target_include_directories(test_frequency_tracking PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/examples")
    target_link_libraries(test_frequency_tracking PRIVATE pelib::pelib)
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(test_frequency_tracking PRIVATE -Wall -Wextra -Wpedantic -Werror)
    endif()
    add_test(NAME frequency_tracking COMMAND test_frequency_tracking)

    add_executable(control_loop_example examples/main.c examples/control_loop.c)
    add_executable(test_example tests/test_example.c examples/control_loop.c)
    foreach(target IN ITEMS control_loop_example test_example)
        target_include_directories(${target} PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/examples")
        target_link_libraries(${target} PRIVATE pelib::pelib)
        if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
            target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic -Werror)
        endif()
    endforeach()
    add_test(NAME example COMMAND test_example)
    add_test(NAME example_executable COMMAND control_loop_example)

    add_executable(test_headers tests/test_headers.c)
    target_link_libraries(test_headers PRIVATE pelib::pelib)
    add_test(NAME public_headers COMMAND test_headers)

    add_executable(test_support tests/test_support.c)
    add_executable(test_support_ndebug tests/test_support.c)
    target_compile_definitions(test_support_ndebug PRIVATE NDEBUG)

    add_executable(test_precision_ndebug tests/test_precision.c)
    target_link_libraries(test_precision_ndebug PRIVATE pelib::pelib)
    target_compile_definitions(test_precision_ndebug PRIVATE NDEBUG)
    add_test(NAME precision_ndebug COMMAND test_precision_ndebug)
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        add_test(NAME precision_build
            COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tests/check_precision_build.py"
                "${CMAKE_C_COMPILER}" "${CMAKE_CURRENT_SOURCE_DIR}/include")
    endif()

    foreach(target IN ITEMS test_headers test_support test_support_ndebug test_precision_ndebug)
        if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
            target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic -Werror)
            if(NOT WIN32)
                target_link_libraries(${target} PRIVATE m)
            endif()
        endif()
    endforeach()

    foreach(target IN ITEMS test_support test_support_ndebug)
        add_test(NAME ${target} COMMAND ${target})
        foreach(failure IN ITEMS condition nan mismatch)
            add_test(NAME ${target}_reject_${failure} COMMAND ${target} ${failure})
            set_tests_properties(${target}_reject_${failure} PROPERTIES WILL_FAIL TRUE)
        endforeach()
    endforeach()

    add_test(NAME core_dependencies
        COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tools/check_core_dependencies.py")
    add_test(NAME dependency_scanner
        COMMAND "${Python3_EXECUTABLE}" -m unittest discover
            -s "${CMAKE_CURRENT_SOURCE_DIR}/tests" -p "test_*.py" -v)
endif()

find_program(CLANG_FORMAT NAMES clang-format
    HINTS "${CMAKE_CURRENT_SOURCE_DIR}/.venv/bin")
if(CLANG_FORMAT)
    file(GLOB_RECURSE FORMAT_FILES CONFIGURE_DEPENDS
        "${CMAKE_CURRENT_SOURCE_DIR}/include/*.h"
        "${CMAKE_CURRENT_SOURCE_DIR}/source/*.c"
        "${CMAKE_CURRENT_SOURCE_DIR}/source/*.h"
        "${CMAKE_CURRENT_SOURCE_DIR}/tests/*.c"
        "${CMAKE_CURRENT_SOURCE_DIR}/tests/*.h"
        "${CMAKE_CURRENT_SOURCE_DIR}/examples/*.c"
        "${CMAKE_CURRENT_SOURCE_DIR}/examples/*.h")
    add_custom_target(format-check
        COMMAND "${CLANG_FORMAT}" --dry-run --Werror ${FORMAT_FILES}
        VERBATIM)
endif()
