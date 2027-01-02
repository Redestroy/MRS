# Optional media drivers (spec 16 §4.8, BB plan T3): cameras and microphones through gst-launch-1.0 and
# arecord, found at run time, and their processors. Linux only; nothing extra is linked.
add_library(mrs_media src/ProcessStream.cpp src/Media.cpp)
add_library(mrs::media ALIAS mrs_media)
set_target_properties(mrs_media PROPERTIES EXPORT_NAME media)
target_include_directories(mrs_media PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_link_libraries(mrs_media PUBLIC mrs_core mrs_linux PRIVATE $<BUILD_INTERFACE:mrs_warnings>)
