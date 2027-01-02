cmake_minimum_required(VERSION 3.20)
project(libmrs VERSION 0.1.0 LANGUAGES CXX)

# New MRS library (spec: MRS_Projects/Spatial3D/spec, especially 07_Build_and_Test.md).
# Built on its own, libmrs builds everything. Added to another project with add_subdirectory or
# FetchContent, it builds only the libraries unless asked for more (spec 07 §6).
if(CMAKE_CURRENT_SOURCE_DIR STREQUAL CMAKE_SOURCE_DIR)
	set(MRS_TOP_LEVEL ON)
else()
	set(MRS_TOP_LEVEL OFF)
endif()
option(MRS_BUILD_TESTS "Build the mrs_tests executable" ${MRS_TOP_LEVEL})
option(MRS_BUILD_TOOLS "Build command-line tools such as mrs_fmt" ${MRS_TOP_LEVEL})
option(MRS_BUILD_SIM "Build mrs_sim and mrs_replay (the test simulator and track files)" ${MRS_TOP_LEVEL})
option(MRS_INSTALL "Install the libraries and headers, and export them for find_package(mrs)" ${MRS_TOP_LEVEL})
option(MRS_WARNINGS_AS_ERRORS "Treat compiler warnings as errors (on in CI)" OFF)
if(DEFINED ENV{WEBOTS_HOME} AND MRS_TOP_LEVEL)
	set(MRS_WEBOTS_DEFAULT ON)
else()
	set(MRS_WEBOTS_DEFAULT OFF)
endif()
option(MRS_BUILD_WEBOTS "Build the Webots platform (needs WEBOTS_HOME)" ${MRS_WEBOTS_DEFAULT})
option(MRS_BUILD_ARDUPILOT "Build the ArduPilot platform (MAVLink, UDP; spec 14)" ${MRS_TOP_LEVEL})
option(MRS_BUILD_LINUX "Build the Linux port scan (spec 16 §4.7; plain C++17, builds everywhere)" ${MRS_TOP_LEVEL})
option(MRS_BUILD_MEDIA "Build the optional media drivers (Linux; gst-launch-1.0 and arecord at run time)" OFF)
option(MRS_BUILD_CAPI "Build the C API (spec 16 §9)" ${MRS_TOP_LEVEL})
option(MRS_BUILD_VIEWER "Build the MRS dot viewer (spec 17; fetches SFML)" OFF)
# The tests, the tools and the viewer use the simulator and the track files.
if(NOT MRS_BUILD_SIM AND (MRS_BUILD_TESTS OR MRS_BUILD_TOOLS OR MRS_BUILD_VIEWER))
	message(STATUS "libmrs: MRS_BUILD_SIM is on, because the tests, tools or viewer need it")
	set(MRS_BUILD_SIM ON)
endif()

# Spec examples: test data and the robot files the Webots controllers copy (spec 07 §4).
get_filename_component(MRS_SPEC_EXAMPLES "${CMAKE_CURRENT_SOURCE_DIR}/../../MRS_Projects/Spatial3D/spec/examples" ABSOLUTE)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

include(cmake/MrsWarnings.cmake)

add_subdirectory(core)
add_subdirectory(algorithms)
add_subdirectory(generators)
if(MRS_BUILD_SIM)
	add_subdirectory(replay)
	add_subdirectory(sim)
endif()

if(MRS_BUILD_CAPI)
	add_subdirectory(capi)
endif()

if(MRS_BUILD_WEBOTS)
	add_subdirectory(platforms/webots)
endif()

if(MRS_BUILD_ARDUPILOT)
	add_subdirectory(platforms/ardupilot)
endif()

if(MRS_BUILD_LINUX)
	add_subdirectory(platforms/linux)
endif()

if(MRS_BUILD_TOOLS)
	add_subdirectory(tools)
endif()

if(MRS_BUILD_TESTS)
	enable_testing()
	add_subdirectory(tests)
endif()

if(MRS_INSTALL)
	include(GNUInstallDirs)
	include(CMakePackageConfigHelpers)
	set(mrs_installed mrs_core mrs_generators mrs_algorithms)
	if(MRS_BUILD_SIM)
		list(APPEND mrs_installed mrs_replay mrs_sim)
	endif()
	install(TARGETS ${mrs_installed} EXPORT mrsTargets
		ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
		LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
		RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
	foreach(part core generators algorithms)
		install(DIRECTORY ${part}/include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
	endforeach()
	if(MRS_BUILD_SIM)
		install(DIRECTORY replay/include/ sim/include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
	endif()
	set(mrs_cmake_dir ${CMAKE_INSTALL_LIBDIR}/cmake/mrs)
	install(EXPORT mrsTargets NAMESPACE mrs:: DESTINATION ${mrs_cmake_dir})
	configure_package_config_file(cmake/mrsConfig.cmake.in ${CMAKE_CURRENT_BINARY_DIR}/mrsConfig.cmake
		INSTALL_DESTINATION ${mrs_cmake_dir})
	write_basic_package_version_file(${CMAKE_CURRENT_BINARY_DIR}/mrsConfigVersion.cmake COMPATIBILITY SameMinorVersion)
	install(FILES ${CMAKE_CURRENT_BINARY_DIR}/mrsConfig.cmake ${CMAKE_CURRENT_BINARY_DIR}/mrsConfigVersion.cmake
		DESTINATION ${mrs_cmake_dir})
endif()
