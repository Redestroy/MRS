# MRS::Replay (spec 17): track files and task markers for the MRS dot viewer. No SFML here, so the
# formats build and are tested everywhere; the viewer itself is the optional tools/dot_viewer target.
add_library(mrs_replay
	src/Track.cpp
	src/TaskMarkers.cpp
)
target_include_directories(mrs_replay PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_link_libraries(mrs_replay PUBLIC mrs_core PRIVATE mrs_algorithms $<BUILD_INTERFACE:mrs_warnings>)
add_library(mrs::replay ALIAS mrs_replay)
set_target_properties(mrs_replay PROPERTIES EXPORT_NAME replay)
