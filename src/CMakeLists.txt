include(CheckCXXCompilerFlag)

set(VXMATH_PUBLIC_HEADERS
        ${VX_INCLUDE_DIR}/VxMathCompiler.h
        ${VX_INCLUDE_DIR}/FixedSizeAllocator.h
        ${VX_INCLUDE_DIR}/VxMemory.h
        ${VX_INCLUDE_DIR}/VxMathDefines.h
        ${VX_INCLUDE_DIR}/VxFloat80.h
        ${VX_INCLUDE_DIR}/VxParameterMath.h
        ${VX_INCLUDE_DIR}/VxScalar.h
        ${VX_INCLUDE_DIR}/VxScalar.inl
        ${VX_INCLUDE_DIR}/VxFPUControlWord.h
        ${VX_INCLUDE_DIR}/VxMath.h
        ${VX_INCLUDE_DIR}/VxDefines.h
        ${VX_INCLUDE_DIR}/XUtil.h
        ${VX_INCLUDE_DIR}/XP.h
        ${VX_INCLUDE_DIR}/XSmartPtr.h
        ${VX_INCLUDE_DIR}/XString.h
        ${VX_INCLUDE_DIR}/XArray.h
        ${VX_INCLUDE_DIR}/XBuffer.h
        ${VX_INCLUDE_DIR}/XPathText.h
        ${VX_INCLUDE_DIR}/XSort.h
        ${VX_INCLUDE_DIR}/XSortedArray.h
        ${VX_INCLUDE_DIR}/XText.h
        ${VX_INCLUDE_DIR}/XTextStream.h
        ${VX_INCLUDE_DIR}/XBitArray.h
        ${VX_INCLUDE_DIR}/XSArray.h
        ${VX_INCLUDE_DIR}/XClassArray.h
        ${VX_INCLUDE_DIR}/XList.h
        ${VX_INCLUDE_DIR}/XHashFun.h
        ${VX_INCLUDE_DIR}/XHashTable.h
        ${VX_INCLUDE_DIR}/XSHashTable.h
        ${VX_INCLUDE_DIR}/XNHashTable.h
        ${VX_INCLUDE_DIR}/XMatrix.h
        ${VX_INCLUDE_DIR}/VxSharedLibrary.h
        ${VX_INCLUDE_DIR}/VxMemoryMappedFile.h
        ${VX_INCLUDE_DIR}/VxMemoryPool.h
        ${VX_INCLUDE_DIR}/CKPathSplitter.h
        ${VX_INCLUDE_DIR}/CKDirectoryParser.h
        ${VX_INCLUDE_DIR}/VxWindowFunctions.h
        ${VX_INCLUDE_DIR}/VxUserConfig.h
        ${VX_INCLUDE_DIR}/VxMessageBox.h
        ${VX_INCLUDE_DIR}/VxVector.h
        ${VX_INCLUDE_DIR}/Vx2dVector.h
        ${VX_INCLUDE_DIR}/VxMatrix.h
        ${VX_INCLUDE_DIR}/VxBbox.h
        ${VX_INCLUDE_DIR}/VxConfiguration.h
        ${VX_INCLUDE_DIR}/VxQuaternion.h
        ${VX_INCLUDE_DIR}/VxRect.h
        ${VX_INCLUDE_DIR}/VxOBB.h
        ${VX_INCLUDE_DIR}/VxRay.h
        ${VX_INCLUDE_DIR}/VxSphere.h
        ${VX_INCLUDE_DIR}/VxPlane.h
        ${VX_INCLUDE_DIR}/VxIntersect.h
        ${VX_INCLUDE_DIR}/VxDistance.h
        ${VX_INCLUDE_DIR}/VxFrustum.h
        ${VX_INCLUDE_DIR}/VxSIMD.h
        ${VX_INCLUDE_DIR}/VxSIMDMode.h
        ${VX_INCLUDE_DIR}/VxSIMD.inl
        ${VX_INCLUDE_DIR}/VxVector.inl
        ${VX_INCLUDE_DIR}/VxMatrix.inl
        ${VX_INCLUDE_DIR}/VxQuaternion.inl
        ${VX_INCLUDE_DIR}/VxRay.inl
        ${VX_INCLUDE_DIR}/VxPlane.inl
        ${VX_INCLUDE_DIR}/VxRect.inl
        ${VX_INCLUDE_DIR}/VxBbox.inl
        ${VX_INCLUDE_DIR}/VxFrustum.inl
        ${VX_INCLUDE_DIR}/VxColor.h
        ${VX_INCLUDE_DIR}/VxTimeProfiler.h
        ${VX_INCLUDE_DIR}/VxImageDescEx.h
        ${VX_INCLUDE_DIR}/VxAtomic.h
        ${VX_INCLUDE_DIR}/VxMutex.h
        ${VX_INCLUDE_DIR}/VxThread.h
)

set(VXMATH_PRIVATE_HEADERS
        VxPathEncoding.h
        VxEigenMatrix.h
        VxBlitEngine.h
        VxBlitInternal.h
        VxImageKernels.h
        NeuQuant.h
)

set(VXMATH_COMMON_SOURCES
        VxMath.cpp
        VxSIMDDispatch.cpp
        VxBlitDispatchBridge.cpp
        VxGraphicUtils.cpp
        VxImageKernels.cpp
        VxImageKernelsSSE2.cpp
        VxBlitKernels.cpp
        VxBlitEngineSSE2.cpp
        VxBlitEngineSSSE3.cpp
        VxBlitEngineClass.cpp
        VxProcessor.cpp
        CKPathSplitter.cpp
        CKDirectoryParser.cpp
        VxVector.cpp
        VxVectorMath.cpp
        VxConfiguration.cpp
        VxUserConfig.cpp
        VxQuaternion.cpp
        VxIntersect_BoxBox.cpp
        VxIntersect_Plane.cpp
        VxIntersect_FaceFace.cpp
        VxIntersect_Frustum.cpp
        VxIntersect_Sphere.cpp
        VxDistance.cpp
        VxMemory.cpp
        XString.cpp
        EscapeURL.cpp
        NeuQuant.cpp
)

set(VX_SIMD_AVX2 OFF)
set(VXMATH_RUNTIME_DISPATCH_SOURCES)
if (VXMATH_ENABLE_SIMD AND NOT VXMATH_EFFECTIVE_SIMD_LEVEL STREQUAL "NONE")
    if (VXMATH_EFFECTIVE_SIMD_PROVIDER STREQUAL "NATIVE")
        list(APPEND VXMATH_RUNTIME_DISPATCH_SOURCES
                VxBlitEngineAVX2.cpp
        )
        set(VX_SIMD_AVX2 ON)

        if (MSVC)
            set_source_files_properties(
                    VxBlitEngineAVX2.cpp
                    PROPERTIES COMPILE_OPTIONS "/arch:AVX2"
            )
        else ()
            set_source_files_properties(
                    VxBlitEngineAVX2.cpp
                    PROPERTIES COMPILE_OPTIONS "-mavx2"
            )
        endif ()
    elseif (VXMATH_EFFECTIVE_SIMD_LEVEL STREQUAL "AVX2")
        list(APPEND VXMATH_RUNTIME_DISPATCH_SOURCES
                VxBlitEngineAVX2.cpp
        )
        set(VX_SIMD_AVX2 ON)
    endif ()

    # VxBlitEngineSSSE3.cpp uses SSSE3 intrinsics directly.
    # Enable SSSE3 only when:
    #  1) target architecture is x86-family, and
    #  2) the compiler front-end accepts the instruction-set option.
    # Use APPEND so we don't clobber other per-file compile options.
    if (VXMATH_EFFECTIVE_SIMD_PROVIDER STREQUAL "NATIVE" AND
            NOT CMAKE_CXX_COMPILER_ID STREQUAL "MSVC" AND VXMATH_TARGET_IS_X86)
        set(_vx_ssse3_flag "-mssse3")
        if (MSVC)
            set(_vx_ssse3_flag "/clang:-mssse3")
        endif ()
        check_cxx_compiler_flag("${_vx_ssse3_flag}" VXMATH_HAS_MSSSE3_FLAG)
        if (VXMATH_HAS_MSSSE3_FLAG)
            set_property(
                    SOURCE VxBlitEngineSSSE3.cpp VxImageKernelsSSE2.cpp
                    APPEND PROPERTY COMPILE_OPTIONS "${_vx_ssse3_flag}"
            )
        endif ()
    endif ()
endif ()

set(VXMATH_PLATFORM_SOURCES
        VxSharedLibrarySDL3.cpp
        VxMemoryMappedFileSDL3.cpp
        VxWindowFunctionsSDL3.cpp
        VxFontFunctions.cpp
        VxTimeProfilerSDL3.cpp
        VxMutexSDL3.cpp
        VxThreadSDL3.cpp
        VxFPUControlWord.cpp
)

if (WIN32)
    list(APPEND VXMATH_PLATFORM_SOURCES VxMessageBoxWin32.cpp)
else ()
    list(APPEND VXMATH_PLATFORM_SOURCES VxMessageBoxSDL3.cpp)
endif ()

if (VXMATH_HOST_FPU_CONTROL_WORD)
    set_property(SOURCE VxFPUControlWord.cpp APPEND PROPERTY COMPILE_DEFINITIONS VX_HOST_FPU_CONTROL_WORD=1)
elseif (CMAKE_CXX_COMPILER_ID STREQUAL "MSVC" AND VXMATH_TARGET_IS_X86 AND CMAKE_SIZEOF_VOID_P EQUAL 8)
    list(APPEND VXMATH_PLATFORM_SOURCES VxFPUControlWordWin64.asm)
endif()

if (VXMATH_ENABLE_X87_EMULATION)
    list(APPEND VXMATH_COMMON_SOURCES VxFloat80Math.cpp)
endif ()

set(VXMATH_SOURCES
        ${VXMATH_COMMON_SOURCES}
        ${VXMATH_RUNTIME_DISPATCH_SOURCES}
        ${VXMATH_PLATFORM_SOURCES}
)

# Share the private font search rules with the Interface texture-font backend.
function(vx_add_font_search TARGET_NAME)
    if (NOT TARGET SDL3::SDL3)
        find_package(SDL3 CONFIG REQUIRED)
    endif ()
    target_sources(${TARGET_NAME} PRIVATE
            "${VXMATH_SOURCE_DIR}/fonts/VxFontSearch.cpp"
            "${VXMATH_SOURCE_DIR}/fonts/VxFontSearch.h")
    target_include_directories(${TARGET_NAME} PRIVATE "${VXMATH_SOURCE_DIR}/fonts")
    target_link_libraries(${TARGET_NAME} PRIVATE stb SDL3::SDL3)
endfunction()

function(vx_configure_target TARGET_NAME)
    vx_configure_scalar_arithmetic(${TARGET_NAME})
    if (NOT WIN32)
        vx_add_font_search(${TARGET_NAME})
    endif ()
    target_compile_features(${TARGET_NAME} PRIVATE cxx_std_17)

    # Public math headers expose overlapping vector/rectangle/matrix views.
    # Their inline operations require the same aliasing rules in consumers.
    if (NOT MSVC AND CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(${TARGET_NAME} PUBLIC -fno-strict-aliasing)
    endif ()

    target_sources(${TARGET_NAME} PRIVATE
            ${VXMATH_SOURCES}
            ${VXMATH_PUBLIC_HEADERS}
            ${VXMATH_PRIVATE_HEADERS}
    )

    if (MSVC AND VXMATH_TARGET_IS_X86 AND CMAKE_SIZEOF_VOID_P EQUAL 4)
        set(_vx_libm_dir "${VXMATH_SOURCE_DIR}/../deps/sdl-libm")
        set(_vx_libm_sources)
        foreach(_vx_libm_file s_sin s_cos s_fabs s_floor s_scalbn s_copysign
                e_rem_pio2 k_rem_pio2 k_sin k_cos)
            list(APPEND _vx_libm_sources "${_vx_libm_dir}/${_vx_libm_file}.c")
        endforeach()
        target_sources(${TARGET_NAME} PRIVATE ${_vx_libm_sources})
        set_source_files_properties(${_vx_libm_sources} PROPERTIES COMPILE_OPTIONS "/fp:precise;/arch:SSE2")
    endif()

    target_include_directories(${TARGET_NAME}
            PUBLIC
            $<BUILD_INTERFACE:${VXMATH_INCLUDE_DIR}>
            $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
            PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}
    )

    target_link_libraries(${TARGET_NAME}
            PUBLIC
            stb
    )
    if (VXMATH_SIMDE_ENABLED AND TARGET simde)
        target_link_libraries(${TARGET_NAME} PUBLIC simde)
    endif ()

    if (ANDROID)
        # Bionic provides pthread functions in libc, without a libpthread.
        target_link_libraries(${TARGET_NAME} PRIVATE ${CMAKE_DL_LIBS})
    elseif (NOT WIN32)
        target_link_libraries(${TARGET_NAME} PRIVATE ${CMAKE_DL_LIBS} pthread)
    endif ()
    target_link_libraries(${TARGET_NAME} PUBLIC SDL3::SDL3)
    if (WIN32)
        target_link_libraries(${TARGET_NAME} PRIVATE user32 powrprof)
    endif ()
    target_compile_definitions(${TARGET_NAME} PUBLIC VX_BACKEND_SDL3=1)

    set_target_properties(${TARGET_NAME} PROPERTIES
            VERSION ${PROJECT_VERSION}
            SOVERSION ${PROJECT_VERSION_MAJOR}
    )

    # -- SIMD compile flags ----------------------------------------------------
    vx_apply_simd_flags(${TARGET_NAME})

    if (VX_SIMD_AVX2)
        target_compile_definitions(${TARGET_NAME} PRIVATE VX_SIMD_AVX2=1)
    endif ()

endfunction()

# ===========================================================================
# SIMD flag helper - maps VXMATH_ENABLE_SIMD / VXMATH_SIMD_LEVEL /
# VXMATH_SIMD_PROVIDER to compile definitions and native ISA flags.
# ===========================================================================
function(vx_apply_simd_flags TARGET_NAME)
    if (NOT VXMATH_ENABLE_SIMD OR VXMATH_EFFECTIVE_SIMD_LEVEL STREQUAL "NONE")
        target_compile_definitions(${TARGET_NAME} PUBLIC VX_SIMD_NONE=1)
        return()
    endif ()

    set(_level "${VXMATH_EFFECTIVE_SIMD_LEVEL}")
    set(_simd_defs_visibility PRIVATE)
    if (VXMATH_EFFECTIVE_SIMD_PROVIDER STREQUAL "SIMDE")
        target_compile_definitions(${TARGET_NAME} PUBLIC VX_SIMD_USE_SIMDE=1)
        set(_simd_defs_visibility PUBLIC)
        if (NOT MSVC)
            target_compile_options(${TARGET_NAME} PUBLIC -ffp-contract=off)
        endif ()
    endif ()

    # Map level -> MSVC /arch flag, GCC/Clang -m flag, and the cumulative set of
    # VX_SIMD_* feature macros that the build system must advertise when the
    # compiler does not predefine the equivalent __SSEx__ / __FMA__ macros
    # (e.g. MSVC never emits __SSE4_1__ even with /arch:AVX2).
    #
    # Each level promotes all macros from every lower level (cumulative).
    if (_level STREQUAL "AVX2")
        set(_msvc_flag  "/arch:AVX2")
        set(_gcc_flags  "-mavx2")
        # AVX2 implies the full SSE family, but not FMA3.
        target_compile_definitions(${TARGET_NAME} ${_simd_defs_visibility}
                VX_SIMD_AVX=1
                VX_SIMD_SSE3=1
                VX_SIMD_SSSE3=1
                VX_SIMD_SSE4_1=1
                VX_SIMD_SSE4_2=1
        )
    elseif (_level STREQUAL "AVX")
        set(_msvc_flag  "/arch:AVX")
        set(_gcc_flags  "-mavx")
        # AVX implies SSE4.2 and the full SSE family; FMA is a separate extension.
        target_compile_definitions(${TARGET_NAME} ${_simd_defs_visibility}
                VX_SIMD_AVX=1
                VX_SIMD_SSE3=1
                VX_SIMD_SSSE3=1
                VX_SIMD_SSE4_1=1
                VX_SIMD_SSE4_2=1
        )
    elseif (_level STREQUAL "SSE4_1")
        # MSVC has no /arch:SSE4.1 flag; higher /arch or none is needed.
        if (MSVC)
            set(_msvc_flag "")
        endif ()
        set(_gcc_flags  "-msse4.1")
        target_compile_definitions(${TARGET_NAME} ${_simd_defs_visibility}
                VX_SIMD_SSE3=1
                VX_SIMD_SSSE3=1
                VX_SIMD_SSE4_1=1
        )
    elseif (_level STREQUAL "SSSE3")
        # MSVC has no /arch:SSSE3; intrinsic declarations are provided by headers.
        if (MSVC)
            set(_msvc_flag "")
        endif ()
        set(_gcc_flags  "-mssse3")
        target_compile_definitions(${TARGET_NAME} ${_simd_defs_visibility}
                VX_SIMD_SSE3=1
                VX_SIMD_SSSE3=1
        )
    else () # SSE2 (baseline) - no extra definitions; SSE/SSE2 are arch-detected.
        if (MSVC AND NOT CMAKE_SIZEOF_VOID_P EQUAL 8)
            set(_msvc_flag "/arch:SSE2")
        else ()
            set(_msvc_flag "")
        endif ()
        set(_gcc_flags  "-msse2")
    endif ()

    if (VXMATH_EFFECTIVE_SIMD_PROVIDER STREQUAL "SIMDE")
        return()
    endif ()

    # Apply flags (PRIVATE - consumers set their own /arch if they want intrinsics)
    if (MSVC AND CMAKE_CXX_COMPILER_ID MATCHES "Clang")
        foreach (_flag IN LISTS _gcc_flags)
            target_compile_options(${TARGET_NAME} PRIVATE "/clang:${_flag}")
        endforeach ()
    elseif (MSVC AND _msvc_flag)
        target_compile_options(${TARGET_NAME} PRIVATE $<$<COMPILE_LANGUAGE:C,CXX>:${_msvc_flag}>)
    elseif (NOT MSVC)
        target_compile_options(${TARGET_NAME} PRIVATE ${_gcc_flags})
    endif ()
endfunction()

# Track created targets for export
set(VXMATH_TARGETS)

function(vx_configure_version_resource OUT_VAR TARGET_NAME FILE_DESCRIPTION ORIGINAL_FILENAME)
    if (NOT VXMATH_VERSION_OVERRIDE MATCHES "^[0-9]+\\.[0-9]+\\.[0-9]+\\.[0-9]+$")
        message(FATAL_ERROR "VXMATH_VERSION_OVERRIDE must be a numeric four-part version")
    endif ()

    string(REPLACE "." ";" _vx_version_parts "${VXMATH_VERSION_OVERRIDE}")
    list(GET _vx_version_parts 0 VXMATH_RC_VERSION_MAJOR)
    list(GET _vx_version_parts 1 VXMATH_RC_VERSION_MINOR)
    list(GET _vx_version_parts 2 VXMATH_RC_VERSION_PATCH)
    list(GET _vx_version_parts 3 VXMATH_RC_VERSION_TWEAK)

    set(VXMATH_RC_VERSION_STRING "${VXMATH_VERSION_OVERRIDE}")
    set(VXMATH_RC_TARGET "${TARGET_NAME}")
    set(VXMATH_RC_DESCRIPTION "${FILE_DESCRIPTION}")
    set(VXMATH_RC_ORIGINAL_FILENAME "${ORIGINAL_FILENAME}")
    set(_vx_version_resource "${CMAKE_CURRENT_BINARY_DIR}/${TARGET_NAME}Version.generated.rc")

    configure_file(
            "${CMAKE_CURRENT_SOURCE_DIR}/Version.rc.in"
            "${_vx_version_resource}"
            @ONLY
    )

    set(${OUT_VAR} "${_vx_version_resource}" PARENT_SCOPE)
endfunction()

function(vx_configure_shared_target TARGET_NAME)
    vx_configure_target(${TARGET_NAME})
    if (DEFINED VXMATH_VERSION_OVERRIDE)
        vx_configure_version_resource(_vxmath_version_resource ${TARGET_NAME} "VxMath Runtime Library" "VxMath.dll")
        target_sources(${TARGET_NAME} PRIVATE "${_vxmath_version_resource}")
    endif ()

    # Shared library specific settings
    set_target_properties(${TARGET_NAME} PROPERTIES
            OUTPUT_NAME VxMath
            RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin"
            ARCHIVE_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib"
            LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib"
    )

    # Ensure the DLL build is not treated as a static build even if VX_LIB is
    # globally defined by a parent project/toolchain.
    target_compile_definitions(${TARGET_NAME} PRIVATE VX_API)
    target_compile_options(${TARGET_NAME} PRIVATE
            $<$<AND:$<COMPILE_LANGUAGE:C,CXX>,$<CXX_COMPILER_ID:MSVC>>:/UVX_LIB>
            $<$<AND:$<COMPILE_LANGUAGE:C,CXX>,$<NOT:$<CXX_COMPILER_ID:MSVC>>>:-UVX_LIB>
    )
    vx_copy_runtime_dependencies(${TARGET_NAME})
endfunction()

if (VXMATH_BUILD_SHARED)
    add_library(VxMath SHARED)
    vx_configure_shared_target(VxMath)

    list(APPEND VXMATH_TARGETS VxMath)
endif ()

if (VXMATH_BUILD_STATIC)
    add_library(VxMathStatic STATIC)
    vx_configure_target(VxMathStatic)

    # Static library specific settings
    set_target_properties(VxMathStatic PROPERTIES
            ARCHIVE_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib"
            POSITION_INDEPENDENT_CODE ON
    )

    # Static library usage: suppress dllimport/dllexport in headers.
    target_compile_definitions(VxMathStatic PUBLIC VX_LIB)

    list(APPEND VXMATH_TARGETS VxMathStatic)

    if (NOT TARGET VxMath)
        add_library(VxMath ALIAS VxMathStatic)
    endif ()
endif ()

if (WIN32 AND VXMATH_BUILD_TESTS AND NOT VXMATH_BUILD_SHARED)
    # Export-entry tests load this build's DLL even when consumers link static.
    # Keep it out of the runtime target selection and installed libraries.
    add_library(VxMathTestDll SHARED EXCLUDE_FROM_ALL)
    vx_configure_shared_target(VxMathTestDll)
endif ()

# Build the exported-targets list locally *and* propagate to the parent scope.
# The local copy is needed for the install() call below; PARENT_SCOPE alone
# does not set the variable in the current scope.
set(VXMATH_EXPORTED_TARGETS ${VXMATH_TARGETS} ${VXMATH_DEP_EXPORTED_TARGETS})
set(VXMATH_EXPORTED_TARGETS ${VXMATH_EXPORTED_TARGETS} PARENT_SCOPE)

if (VXMATH_INSTALL)
    # Install libraries to Bin directory
    install(TARGETS ${VXMATH_EXPORTED_TARGETS}
            EXPORT VxMathTargets
            RUNTIME DESTINATION Bin COMPONENT Runtime
            LIBRARY DESTINATION Bin COMPONENT Runtime
                    NAMELINK_COMPONENT Development
            ARCHIVE DESTINATION lib COMPONENT Development
    )

    # Install headers to include root
    install(FILES ${VXMATH_PUBLIC_HEADERS} DESTINATION include COMPONENT Development)
endif ()
