# Off by default: hardware binary64 is several times faster.  SOFT reproduces
# the original x87 results where they matter, such as replaying recordings.
option(IVP_ENABLE_X87_EMULATION
       "Reproduce x87 rounding and write-back rules when IVP_X87_ARITHMETIC is unset" OFF)
set(IVP_X87_ARITHMETIC "${IVP_X87_ARITHMETIC}" CACHE STRING
    "Restored x87 arithmetic: OFF, SOFT or HARD. Empty follows IVP_ENABLE_X87_EMULATION")
set(IVP_X87_ARITHMETIC_TRANSCENDENTAL "${IVP_X87_ARITHMETIC_TRANSCENDENTAL}" CACHE STRING
    "IVP transcendentals: OFF, SOFT or HARD. Empty follows IVP_X87_ARITHMETIC")
set_property(CACHE IVP_X87_ARITHMETIC PROPERTY STRINGS "" OFF SOFT HARD)
set_property(CACHE IVP_X87_ARITHMETIC_TRANSCENDENTAL PROPERTY STRINGS "" OFF SOFT HARD)

set(_ivp_x87_arithmetic "${IVP_X87_ARITHMETIC}")
if (_ivp_x87_arithmetic STREQUAL "")
    if (IVP_ENABLE_X87_EMULATION)
        set(_ivp_x87_arithmetic SOFT)
    else ()
        set(_ivp_x87_arithmetic OFF)
    endif ()
endif ()
set(_ivp_x87_transcendental "${IVP_X87_ARITHMETIC_TRANSCENDENTAL}")
if (_ivp_x87_transcendental STREQUAL "")
    set(_ivp_x87_transcendental "${_ivp_x87_arithmetic}")
endif ()
string(TOUPPER "${_ivp_x87_arithmetic}" _ivp_x87_arithmetic)
string(TOUPPER "${_ivp_x87_transcendental}" _ivp_x87_transcendental)
set(_ivp_x87_modes OFF SOFT HARD)
list(FIND _ivp_x87_modes "${_ivp_x87_arithmetic}" IVP_X87_ARITHMETIC_VALUE)
list(FIND _ivp_x87_modes "${_ivp_x87_transcendental}" IVP_X87_ARITHMETIC_TRANSCENDENTAL_VALUE)
if (IVP_X87_ARITHMETIC_VALUE LESS 0)
    message(FATAL_ERROR "IVP_X87_ARITHMETIC=${IVP_X87_ARITHMETIC}: expected OFF, SOFT or HARD")
endif ()
if (IVP_X87_ARITHMETIC_TRANSCENDENTAL_VALUE LESS 0)
    message(FATAL_ERROR
            "IVP_X87_ARITHMETIC_TRANSCENDENTAL=${IVP_X87_ARITHMETIC_TRANSCENDENTAL}: expected OFF, SOFT or HARD")
endif ()
# The resolved mode, for tools that read the cache: the verification suites
# pin it, since test_x87_certified exists only in a SOFT build.
set(IVP_X87_ARITHMETIC_MODE "${_ivp_x87_arithmetic}" CACHE INTERNAL
    "Resolved IVP_X87_ARITHMETIC: OFF, SOFT or HARD")
if (IVP_X87_ARITHMETIC_VALUE EQUAL 2 OR IVP_X87_ARITHMETIC_TRANSCENDENTAL_VALUE EQUAL 2)
    include(CheckCSourceCompiles)
    check_c_source_compiles("
#if !(defined(_M_IX86) || defined(__i386__))
#error not a 32-bit x86 target
#endif
int main(void) { return 0; }" IVP_X87_TARGET_IS_X86_32)
    if (NOT IVP_X87_TARGET_IS_X86_32)
        message(FATAL_ERROR
                "IVP_X87_ARITHMETIC=${_ivp_x87_arithmetic}, IVP_X87_ARITHMETIC_TRANSCENDENTAL=${_ivp_x87_transcendental}: HARD requires a 32-bit x86 target")
    endif ()
endif ()

set(IVP_ENABLE_X87_EMULATION OFF)
if (IVP_X87_ARITHMETIC_VALUE)
    set(IVP_ENABLE_X87_EMULATION ON)
endif ()
set(IVP_X87_LIBRARY OFF)
if (IVP_X87_ARITHMETIC_VALUE OR IVP_X87_ARITHMETIC_TRANSCENDENTAL_VALUE)
    set(IVP_X87_LIBRARY ON)
endif ()

set(IVP_LIBX87_SOURCE_DIR "" CACHE PATH
    "Optional local source directory for libx87 (c branch); bypasses find_package and FetchContent")

function(ivp_configure_x87 target)
    set(ivp_x87_definitions
            IVP_ENABLE_X87_EMULATION=$<BOOL:${IVP_ENABLE_X87_EMULATION}>
            IVP_X87_ARITHMETIC=${IVP_X87_ARITHMETIC_VALUE}
            IVP_X87_ARITHMETIC_TRANSCENDENTAL=${IVP_X87_ARITHMETIC_TRANSCENDENTAL_VALUE})
    target_compile_definitions(${target} PUBLIC ${ivp_x87_definitions})
    if (NOT IVP_X87_LIBRARY)
        return()
    endif ()

    if (NOT TARGET libx87::x87)
        if (IVP_ENABLE_ASAN OR IVP_ENABLE_UBSAN OR IVP_ENABLE_TSAN)
            set(LIBX87_ENABLE_LTO OFF CACHE BOOL "" FORCE)
        endif ()
        set(LIBX87_BUILD_TESTS OFF CACHE BOOL "" FORCE)
        set(LIBX87_INSTALL OFF CACHE BOOL "" FORCE)
        if (IVP_LIBX87_SOURCE_DIR)
            add_subdirectory("${IVP_LIBX87_SOURCE_DIR}"
                    "${CMAKE_CURRENT_BINARY_DIR}/libx87" EXCLUDE_FROM_ALL)
        else ()
            find_package(libx87 QUIET CONFIG)
            if (NOT TARGET libx87::x87)
                include(FetchContent)
                FetchContent_Declare(
                        libx87
                        GIT_REPOSITORY https://github.com/doyaGu/libx87.git
                        GIT_TAG c
                        GIT_SHALLOW TRUE
                )
                FetchContent_MakeAvailable(libx87)
            endif ()
        endif ()
    endif ()

    # The IVP x87 arithmetic and transcendental backend (src/math/ivp_x87.c)
    # on top of libx87::x87 (<libx87/x87.h>, <libx87/cert.h>).
    add_library(ivp_x87_backend STATIC src/math/ivp_x87.c)
    set_target_properties(ivp_x87_backend PROPERTIES POSITION_INDEPENDENT_CODE ON)
    target_include_directories(ivp_x87_backend PRIVATE include src)
    target_compile_definitions(ivp_x87_backend PRIVATE ${ivp_x87_definitions})
    # Certified double-double fast paths require unfused IEEE-754 arithmetic
    # (-ffp-contract=off -fno-fast-math / /fp:strict) and explicitly verify
    # FE_TONEAREST via hardware FPCR/MXCSR before executing.  Do not apply
    # -frounding-math here: LLVM lowers it to constrained FP intrinsics that
    # scalarize NEON/SSE2 comparisons and inhibit constant folding/inlining.
    if (MSVC)
        target_compile_options(ivp_x87_backend PRIVATE /fp:strict)
    else ()
        target_compile_options(ivp_x87_backend PRIVATE -ffp-contract=off -fno-fast-math)
    endif ()
    ivp_apply_project_warnings(ivp_x87_backend)
    target_link_libraries(ivp_x87_backend PRIVATE libx87::x87)
    target_link_libraries(${target} PRIVATE ivp_x87_backend)
    # Let the engine inline the backend's small entry points.  Only where the
    # linker reads the LTO objects of these archives when it links a program
    # built without LTO (ld64, MSVC link): elsewhere, such as clang with GNU
    # ld, the tests and every consumer would need LTO at link time too.
    if ((APPLE OR MSVC) AND
        NOT IVP_ENABLE_ASAN AND NOT IVP_ENABLE_UBSAN AND NOT IVP_ENABLE_TSAN)
        include(CheckIPOSupported)
        check_ipo_supported(RESULT ivp_x87_ipo_supported LANGUAGES C)
        if (ivp_x87_ipo_supported)
            set_target_properties(${target} ivp_x87_backend
                    PROPERTIES INTERPROCEDURAL_OPTIMIZATION_RELEASE ON)
        endif ()
    endif ()
endfunction()
