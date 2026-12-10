# 설치 · export. 빌드 트리와 설치 트리가 같은 타깃 이름 (Dynamoryta::Physics) 을 쓴다.

set(DYNAMORYTA_CMAKE_INSTALL_DIR "${CMAKE_INSTALL_LIBDIR}/cmake/Dynamoryta")

install(TARGETS DynamorytaPhysics
    EXPORT DynamorytaTargets
    ARCHIVE DESTINATION "${CMAKE_INSTALL_LIBDIR}" COMPONENT Development
    LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}" COMPONENT Development
    RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}" COMPONENT Development
    INCLUDES DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}")
install(DIRECTORY "${PROJECT_SOURCE_DIR}/include/dynamoryta"
    DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}" COMPONENT Development
    FILES_MATCHING PATTERN "*.hpp")
install(FILES "${DYNAMORYTA_GENERATED_INCLUDE_DIR}/dynamoryta/core/Version.hpp"
    DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/dynamoryta/core" COMPONENT Development)
if(MSVC)
    install(DIRECTORY "${PROJECT_BINARY_DIR}/pdb/"
        DESTINATION "${CMAKE_INSTALL_LIBDIR}" COMPONENT Symbols
        FILES_MATCHING PATTERN "*.pdb")
endif()

install(EXPORT DynamorytaTargets
    NAMESPACE Dynamoryta::
    DESTINATION "${DYNAMORYTA_CMAKE_INSTALL_DIR}"
    COMPONENT Development)

list(JOIN DYNAMORYTA_AXIONTELA_COMPONENTS " " DYNAMORYTA_AXIONTELA_COMPONENTS_STR)
configure_package_config_file(cmake/DynamorytaConfig.cmake.in
    "${PROJECT_BINARY_DIR}/DynamorytaConfig.cmake"
    INSTALL_DESTINATION "${DYNAMORYTA_CMAKE_INSTALL_DIR}")
# 0.x: MINOR 가 같아야 호환
write_basic_package_version_file("${PROJECT_BINARY_DIR}/DynamorytaConfigVersion.cmake"
    VERSION ${PROJECT_VERSION}
    COMPATIBILITY SameMinorVersion)
install(FILES
    "${PROJECT_BINARY_DIR}/DynamorytaConfig.cmake"
    "${PROJECT_BINARY_DIR}/DynamorytaConfigVersion.cmake"
    DESTINATION "${DYNAMORYTA_CMAKE_INSTALL_DIR}"
    COMPONENT Development)

install(FILES LICENSE THIRD_PARTY_NOTICES.md DESTINATION "." COMPONENT Development)
install(FILES docs/API.md DESTINATION "docs" COMPONENT Development)
install(FILES packaging/consumer/DynamorytaDependency.cmake cmake/AxiontelaDependency.cmake
    DESTINATION "${DYNAMORYTA_CMAKE_INSTALL_DIR}/consumer" COMPONENT Development)

include(cmake/DynamorytaPlatformId.cmake)
dynamoryta_platform_id(_dyn_platform)
string(REGEX MATCH "^[a-z]+" _dyn_os "${_dyn_platform}")
string(REGEX REPLACE "^[a-z]+-([a-z0-9_]+)-.*$" "\\1" _dyn_arch "${_dyn_platform}")
if(MSVC)
    set(_dyn_is_msvc 1)
else()
    set(_dyn_is_msvc "")
endif()
file(WRITE "${PROJECT_BINARY_DIR}/CMakeFiles/dynamoryta-package-info.txt"
"VERSION=${PROJECT_VERSION}
PLATFORM=${_dyn_platform}
OS=${_dyn_os}
ARCH=${_dyn_arch}
COMPILER_ID=${CMAKE_CXX_COMPILER_ID}
COMPILER_VERSION=${CMAKE_CXX_COMPILER_VERSION}
ABI_TAG=${PROJECT_VERSION_MAJOR}.${PROJECT_VERSION_MINOR}
GIT_COMMIT=${DYNAMORYTA_GIT_COMMIT}
MSVC=${_dyn_is_msvc}
SHARED=${DYNAMORYTA_SHARED}
AXIONTELA_VERSION=${DYNAMORYTA_AXIONTELA_VERSION}
AXIONTELA_MODE=${DYNAMORYTA_AXIONTELA_MODE}
AXIONTELA_COMPONENTS=${DYNAMORYTA_AXIONTELA_COMPONENTS}
")
