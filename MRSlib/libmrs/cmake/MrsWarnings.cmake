# The warning flags of libmrs's own targets (spec 07 §2), as the interface target mrs_warnings.
# Included by the top-level CMakeLists.txt and by core/, so that core can also be added on its own.
# A project that defines mrs_warnings first keeps its own. Targets link it as
# $<BUILD_INTERFACE:mrs_warnings>, so it never reaches an installed or exported target.
if(TARGET mrs_warnings)
	return()
endif()
add_library(mrs_warnings INTERFACE)
if(MSVC)
	target_compile_options(mrs_warnings INTERFACE /W4 /permissive- /utf-8)
	if(MRS_WARNINGS_AS_ERRORS)
		target_compile_options(mrs_warnings INTERFACE /WX)
	endif()
else()
	target_compile_options(mrs_warnings INTERFACE -Wall -Wextra -Wpedantic)
	if(MRS_WARNINGS_AS_ERRORS)
		target_compile_options(mrs_warnings INTERFACE -Werror)
	endif()
endif()
