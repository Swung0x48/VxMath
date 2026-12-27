# =============================================================================
# VxMath - Virtools Math Library
# =============================================================================
cmake_minimum_required(VERSION 3.25)

project(VxMath
        VERSION 0.1.0
        DESCRIPTION "Virtools Math Library"
        HOMEPAGE_URL "https://github.com/doyaGu/VxMath"
        LANGUAGES C CXX
)

# =============================================================================
# Determine if top-level project
# =============================================================================
if (CMAKE_VERSION VERSION_GREATER_EQUAL "3.21")
    if (PROJECT_IS_TOP_LEVEL)
        set(VXMATH_IS_TOP_LEVEL ON)
    else ()
        set(VXMATH_IS_TOP_LEVEL OFF)
    endif ()
else ()
    if (CMAKE_CURRENT_SOURCE_DIR STREQUAL CMAKE_SOURCE_DIR)
        set(VXMATH_IS_TOP_LEVEL ON)
    else ()
        set(VXMATH_IS_TOP_LEVEL OFF)
    endif ()
endif ()

# =============================================================================
# Platform and build checks
# =============================================================================
if (VXMATH_IS_TOP_LEVEL AND PROJECT_SOURCE_DIR STREQUAL PROJECT_BINARY_DIR)
    message(FATAL_ERROR "In-source builds not allowed. Run CMake from a separate directory: cmake -B build")
endif ()

set(VXMATH_PLATFORM "SDL3")

# =============================================================================
# C++ standard
# =============================================================================
if (NOT CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 17)
endif ()
if (NOT DEFINED CMAKE_CXX_STANDARD_REQUIRED)
    set(CMAKE_CXX_STANDARD_REQUIRED YES)
endif ()
if (NOT DEFINED CMAKE_CXX_EXTENSIONS)
    set(CMAKE_CXX_EXTENSIONS NO)
endif ()

# =============================================================================
# Project options
# =============================================================================
include(cmake/VxScalar.cmake)
if (DEFINED NEMO_X87 AND NOT NEMO_X87 STREQUAL "AUTO")
    # HARD selects host arithmetic in IVP. VxMath uses its portable model.
    if (NEMO_X87 STREQUAL "OFF")
        set(VXMATH_ENABLE_X87_EMULATION OFF)
    else ()
        set(VXMATH_ENABLE_X87_EMULATION ON)
    endif ()
endif ()

option(VXMATH_BUILD_TESTS "Build the test suite" OFF)
option(VXMATH_BUILD_PERF "Build VxMath performance tools" OFF)
option(VXMATH_ENABLE_PERF_GATES "Enable VxMath performance gate tests" OFF)
option(VXMATH_BUILD_SHARED "Build shared library" ON)
option(VXMATH_BUILD_STATIC "Build static library" OFF)
option(VXMATH_HOST_FPU_CONTROL_WORD "The program defines VxGetFPUControlWord and the two setters; static library only" OFF)
option(VXMATH_INSTALL "Generate install target" ${VXMATH_IS_TOP_LEVEL})

# Bitmap allocation-failure tests replace the implementation's operator new[].
# Build their static dependency even when the runtime uses the shared library.
if (VXMATH_BUILD_TESTS AND NOT VXMATH_BUILD_STATIC)
    message(STATUS "[VxMath] Enabling VxMathStatic for bitmap allocation tests")
    set(VXMATH_BUILD_STATIC ON CACHE BOOL "Build static library" FORCE)
endif ()

if (VXMATH_HOST_FPU_CONTROL_WORD AND VXMATH_BUILD_SHARED)
    message(FATAL_ERROR "VXMATH_HOST_FPU_CONTROL_WORD needs VXMATH_BUILD_SHARED=OFF")
endif ()

# =============================================================================
# SIMD options
# =============================================================================
option(VXMATH_ENABLE_SIMD "Enable SIMD optimizations" ON)
set(VXMATH_SIMD_LEVEL "AUTO" CACHE STRING "SIMD instruction set level")
set_property(CACHE VXMATH_SIMD_LEVEL PROPERTY STRINGS
        AUTO NONE SSE2 SSSE3 SSE4_1 AVX AVX2)
set(VXMATH_SIMD_PROVIDER "AUTO" CACHE STRING "SIMD implementation provider")
set_property(CACHE VXMATH_SIMD_PROVIDER PROPERTY STRINGS
        AUTO NATIVE SIMDE)

set(_vx_simd_level_allowed
        AUTO
        NONE
        SSE2
        SSSE3
        SSE4_1
        AVX
        AVX2
)
if (NOT VXMATH_SIMD_LEVEL IN_LIST _vx_simd_level_allowed)
    message(FATAL_ERROR
            "Invalid VXMATH_SIMD_LEVEL='${VXMATH_SIMD_LEVEL}'. "
            "Expected one of: AUTO, NONE, SSE2, SSSE3, SSE4_1, AVX, AVX2.")
endif ()

set(_vx_simd_provider_allowed
        AUTO
        NATIVE
        SIMDE
)
if (NOT VXMATH_SIMD_PROVIDER IN_LIST _vx_simd_provider_allowed)
    message(FATAL_ERROR
            "Invalid VXMATH_SIMD_PROVIDER='${VXMATH_SIMD_PROVIDER}'. "
            "Expected one of: AUTO, NATIVE, SIMDE.")
endif ()

if (APPLE AND CMAKE_OSX_ARCHITECTURES)
    set(_vxmath_target_architectures ${CMAKE_OSX_ARCHITECTURES})
elseif (CMAKE_GENERATOR_PLATFORM)
    set(_vxmath_target_architectures ${CMAKE_GENERATOR_PLATFORM})
elseif (CMAKE_VS_PLATFORM_NAME)
    set(_vxmath_target_architectures ${CMAKE_VS_PLATFORM_NAME})
elseif (CMAKE_CXX_COMPILER_ARCHITECTURE_ID)
    set(_vxmath_target_architectures ${CMAKE_CXX_COMPILER_ARCHITECTURE_ID})
else ()
    set(_vxmath_target_architectures ${CMAKE_SYSTEM_PROCESSOR})
endif ()
list(JOIN _vxmath_target_architectures ", " VXMATH_TARGET_ARCHITECTURES)

set(VXMATH_TARGET_IS_X86 ON)
foreach (_vxmath_arch IN LISTS _vxmath_target_architectures)
    string(TOLOWER "${_vxmath_arch}" _vxmath_arch_lc)
    if (NOT _vxmath_arch_lc MATCHES "^(x86_64|amd64|x64|i[3-6]86|x86|win32)$")
        set(VXMATH_TARGET_IS_X86 OFF)
    endif ()
endforeach ()
if (NOT _vxmath_target_architectures)
    set(VXMATH_TARGET_IS_X86 OFF)
endif ()

set(VXMATH_EFFECTIVE_SIMD_PROVIDER "${VXMATH_SIMD_PROVIDER}")
if (VXMATH_EFFECTIVE_SIMD_PROVIDER STREQUAL "AUTO")
    if (VXMATH_TARGET_IS_X86)
        set(VXMATH_EFFECTIVE_SIMD_PROVIDER "NATIVE")
    else ()
        set(VXMATH_EFFECTIVE_SIMD_PROVIDER "SIMDE")
    endif ()
endif ()

if (VXMATH_ENABLE_SIMD AND NOT VXMATH_SIMD_LEVEL STREQUAL "NONE" AND
        VXMATH_EFFECTIVE_SIMD_PROVIDER STREQUAL "NATIVE" AND NOT VXMATH_TARGET_IS_X86)
    message(FATAL_ERROR
            "VXMATH_SIMD_PROVIDER=NATIVE requires an x86/x64 target; "
            "use AUTO or SIMDE for '${VXMATH_TARGET_ARCHITECTURES}'.")
endif ()

set(VXMATH_EFFECTIVE_SIMD_LEVEL "${VXMATH_SIMD_LEVEL}")
if (NOT VXMATH_ENABLE_SIMD OR VXMATH_SIMD_LEVEL STREQUAL "NONE")
    set(VXMATH_EFFECTIVE_SIMD_LEVEL "NONE")
elseif (VXMATH_SIMD_LEVEL STREQUAL "AUTO")
    if (VXMATH_EFFECTIVE_SIMD_PROVIDER STREQUAL "SIMDE")
        set(VXMATH_EFFECTIVE_SIMD_LEVEL "SSE2")
    elseif (MINGW)
        set(VXMATH_EFFECTIVE_SIMD_LEVEL "SSSE3")
    else ()
        set(VXMATH_EFFECTIVE_SIMD_LEVEL "SSE2")
    endif ()
endif ()

set(VXMATH_TARGET_IS_X86 ${VXMATH_TARGET_IS_X86} CACHE INTERNAL "Whether VxMath target architecture is x86/x64")
set(VXMATH_EFFECTIVE_SIMD_PROVIDER ${VXMATH_EFFECTIVE_SIMD_PROVIDER} CACHE INTERNAL "Resolved SIMD implementation provider")
set(VXMATH_EFFECTIVE_SIMD_LEVEL ${VXMATH_EFFECTIVE_SIMD_LEVEL} CACHE INTERNAL "Resolved SIMD instruction set level")
set(VXMATH_EFFECTIVE_SIMD_IMPL "${VXMATH_EFFECTIVE_SIMD_PROVIDER}")
if (VXMATH_EFFECTIVE_SIMD_LEVEL STREQUAL "NONE")
    set(VXMATH_EFFECTIVE_SIMD_IMPL "NONE")
endif ()

if (NOT VXMATH_BUILD_SHARED AND NOT VXMATH_BUILD_STATIC)
    message(FATAL_ERROR "At least one of VXMATH_BUILD_SHARED or VXMATH_BUILD_STATIC must be enabled")
endif ()

# =============================================================================
# CMake modules
# =============================================================================
list(PREPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")

include(GenerateExportHeader)
include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

if (NOT TARGET SDL3::SDL3)
    find_package(SDL3 CONFIG REQUIRED)
endif ()

function(vx_copy_runtime_dependencies TARGET_NAME)
    if (NOT WIN32)
        return()
    endif ()

    if (CMAKE_VERSION VERSION_GREATER_EQUAL "3.21")
        # The list is empty when every dependency is static (SDL3 as a static library), and
        # copy_if_different fails without a file to copy.
        set(_runtime_dlls "$<TARGET_RUNTIME_DLLS:${TARGET_NAME}>")
        set(_copy_dlls "copy_if_different;${_runtime_dlls};$<TARGET_FILE_DIR:${TARGET_NAME}>")
        add_custom_command(TARGET ${TARGET_NAME} POST_BUILD
                COMMAND ${CMAKE_COMMAND} -E "$<IF:$<BOOL:${_runtime_dlls}>,${_copy_dlls},true>"
                COMMAND_EXPAND_LISTS
        )
        return()
    endif ()

    if (TARGET SDL3::SDL3)
        add_custom_command(TARGET ${TARGET_NAME} POST_BUILD
                COMMAND ${CMAKE_COMMAND} -E copy_if_different
                $<TARGET_FILE:SDL3::SDL3>
                $<TARGET_FILE_DIR:${TARGET_NAME}>
        )
    endif ()
endfunction()

# =============================================================================
# Top-level project settings
# =============================================================================
if (VXMATH_IS_TOP_LEVEL)
    set_property(GLOBAL PROPERTY USE_FOLDERS ON)
    set_property(GLOBAL PROPERTY PREDEFINED_TARGETS_FOLDER "CMakeTargets")

    get_property(IS_MULTI_CONFIG GLOBAL PROPERTY GENERATOR_IS_MULTI_CONFIG)
    if (NOT IS_MULTI_CONFIG AND NOT CMAKE_BUILD_TYPE)
        message(STATUS "[VxMath] Setting build type to 'Release'")
        set(CMAKE_BUILD_TYPE Release CACHE STRING "Choose the build type" FORCE)
        set_property(CACHE CMAKE_BUILD_TYPE PROPERTY STRINGS "Debug" "Release" "RelWithDebInfo" "MinSizeRel")
    endif ()

    if (CMAKE_INSTALL_PREFIX_INITIALIZED_TO_DEFAULT)
        set(CMAKE_INSTALL_PREFIX "${PROJECT_SOURCE_DIR}/install" CACHE PATH "Installation directory" FORCE)
        message(STATUS "[VxMath] Setting install directory to ${CMAKE_INSTALL_PREFIX}")
    endif ()

    set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
endif ()

# =============================================================================
# Compiler settings
# =============================================================================
if (MSVC)
    add_compile_definitions(
            _CRT_SECURE_NO_WARNINGS
            _CRT_NONSTDC_NO_WARNINGS
            _CRT_SECURE_NO_DEPRECATE
            _CRT_NONSTDC_NO_DEPRECATE
    )
endif ()

# =============================================================================
# Cache internal variables
# =============================================================================
set(VXMATH_INCLUDE_DIR "${PROJECT_SOURCE_DIR}/include" CACHE INTERNAL "VxMath include directory")
set(VXMATH_SOURCE_DIR "${PROJECT_SOURCE_DIR}/src" CACHE INTERNAL "VxMath source directory")

# Backward compatibility
set(VX_INCLUDE_DIR "${VXMATH_INCLUDE_DIR}" CACHE INTERNAL "")
set(VX_SOURCE_DIR "${VXMATH_SOURCE_DIR}" CACHE INTERNAL "")

# =============================================================================
# Subdirectories
# =============================================================================
if (CMAKE_CXX_COMPILER_ID STREQUAL "MSVC" AND VXMATH_TARGET_IS_X86 AND CMAKE_SIZEOF_VOID_P EQUAL 8)
    enable_language(ASM_MASM)
endif()

add_subdirectory(deps)
add_subdirectory(src)
include(cmake/VxFontAssets.cmake)
if (VXMATH_INSTALL)
    vx_prepare_font_assets(_vx_font_directory _vx_font_files)
    install(FILES ${_vx_font_files} DESTINATION Fonts COMPONENT Runtime)
endif ()

set(VXMATH_SIMDE_ENABLED ${VXMATH_SIMDE_ENABLED} CACHE INTERNAL "Whether VxMath configured bundled SIMDe")
set(VXMATH_SIMDE_INCLUDE_DIR "${VXMATH_SIMDE_INCLUDE_DIR}" CACHE INTERNAL "Bundled SIMDe include directory exported by VxMath")

if (VXMATH_BUILD_TESTS OR (VXMATH_BUILD_PERF AND VXMATH_ENABLE_PERF_GATES))
    enable_testing()
endif ()

if (VXMATH_BUILD_TESTS)
    add_subdirectory(tests)
endif ()

if (VXMATH_BUILD_PERF)
    add_subdirectory(perf)
endif ()

# =============================================================================
# Export and packaging
# =============================================================================
if (VXMATH_INSTALL)
    include(GNUInstallDirs)
    include(CMakePackageConfigHelpers)

    export(TARGETS ${VXMATH_EXPORTED_TARGETS}
            NAMESPACE VxMath::
            FILE "${CMAKE_CURRENT_BINARY_DIR}/VxMathTargets.cmake"
    )

    install(EXPORT VxMathTargets
            NAMESPACE VxMath::
            FILE VxMathTargets.cmake
            DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/VxMath
            COMPONENT Development
    )

    set(VXMATH_LIBX87_PACKAGE_HINT "HINTS \"${libx87_BINARY_DIR}\"")
    configure_package_config_file(
            "${CMAKE_CURRENT_SOURCE_DIR}/cmake/VxMathConfig.cmake.in"
            "${CMAKE_CURRENT_BINARY_DIR}/VxMathConfig.cmake"
            INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/VxMath
    )

    set(VXMATH_LIBX87_PACKAGE_HINT "")
    configure_package_config_file(
            "${CMAKE_CURRENT_SOURCE_DIR}/cmake/VxMathConfig.cmake.in"
            "${CMAKE_CURRENT_BINARY_DIR}/install/VxMathConfig.cmake"
            INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/VxMath
    )

    write_basic_package_version_file(
            "${CMAKE_CURRENT_BINARY_DIR}/VxMathConfigVersion.cmake"
            VERSION ${PROJECT_VERSION}
            COMPATIBILITY SameMajorVersion
    )

    install(FILES
            "${CMAKE_CURRENT_BINARY_DIR}/install/VxMathConfig.cmake"
            "${CMAKE_CURRENT_BINARY_DIR}/VxMathConfigVersion.cmake"
            DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/VxMath
            COMPONENT Development
    )

    if (VXMATH_IS_TOP_LEVEL)
        export(PACKAGE VxMath)
    endif ()
endif ()

# =============================================================================
# Configuration summary
# =============================================================================
if (VXMATH_IS_TOP_LEVEL)
    message(STATUS "")
    message(STATUS "============================================================")
    message(STATUS "VxMath Configuration Summary")
    message(STATUS "============================================================")
    message(STATUS "  Version:              ${PROJECT_VERSION}")
    message(STATUS "  Build Type:           ${CMAKE_BUILD_TYPE}")
    message(STATUS "  Build Shared:         ${VXMATH_BUILD_SHARED}")
    message(STATUS "  Build Static:         ${VXMATH_BUILD_STATIC}")
    message(STATUS "  Build Tests:          ${VXMATH_BUILD_TESTS}")
    message(STATUS "  Build Perf Tools:     ${VXMATH_BUILD_PERF}")
    message(STATUS "  Enable Perf Gates:    ${VXMATH_ENABLE_PERF_GATES}")
    message(STATUS "  SIMD Enabled:         ${VXMATH_ENABLE_SIMD}")
    message(STATUS "  SIMD Level:           ${VXMATH_SIMD_LEVEL}")
    message(STATUS "  SIMD Provider:        ${VXMATH_SIMD_PROVIDER}")
    message(STATUS "  SIMD Effective Level: ${VXMATH_EFFECTIVE_SIMD_LEVEL}")
    message(STATUS "  SIMD Effective Impl:  ${VXMATH_EFFECTIVE_SIMD_IMPL}")
    message(STATUS "  Platform:             ${VXMATH_PLATFORM}")
    message(STATUS "  Install:              ${VXMATH_INSTALL}")
    message(STATUS "  Install Prefix:       ${CMAKE_INSTALL_PREFIX}")
    message(STATUS "============================================================")
    message(STATUS "")
endif ()
