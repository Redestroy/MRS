# Linux port scan (spec 16 §4.7, BB plan T2): USB, HDMI, CSI and sound from /sys and /proc. Plain C++17,
# so it builds on every system; the tests scan a made-up root.
add_library(mrs_linux src/LinuxScan.cpp)
add_library(mrs::linux ALIAS mrs_linux)
set_target_properties(mrs_linux PROPERTIES EXPORT_NAME linux)
target_include_directories(mrs_linux PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_link_libraries(mrs_linux PUBLIC mrs_core PRIVATE $<BUILD_INTERFACE:mrs_warnings>)

if(MRS_BUILD_TOOLS)
	add_executable(mrs_ports tools/mrs_ports.cpp)
	target_link_libraries(mrs_ports PRIVATE mrs_linux $<BUILD_INTERFACE:mrs_warnings>)
endif()

if(MRS_BUILD_MEDIA)
	if(NOT CMAKE_SYSTEM_NAME STREQUAL "Linux")
		message(FATAL_ERROR "MRS_BUILD_MEDIA needs Linux")
	endif()
	add_subdirectory(media)
endif()
