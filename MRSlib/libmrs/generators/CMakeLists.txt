# MRS::Generators (spec 11 §3-4): GeoJSON input and the task generators.
add_library(mrs_generators
	src/GeoJson.cpp
	src/Generators.cpp
)
target_include_directories(mrs_generators PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_link_libraries(mrs_generators PUBLIC mrs_core PRIVATE $<BUILD_INTERFACE:mrs_warnings>)
add_library(mrs::generators ALIAS mrs_generators)
set_target_properties(mrs_generators PROPERTIES EXPORT_NAME generators)
