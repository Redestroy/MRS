# mrs_totem (spec 19): GNSS missions re-referenced to mapped landmarks ("totems"), written as MRS
# tasks. A separate tool: it only reads and writes files and links the generators library.
add_library(mrs_totem_lib
	src/Common.cpp
	src/Overlay.cpp
	src/Mission.cpp
	src/Curve.cpp
	src/Task.cpp
)
target_include_directories(mrs_totem_lib PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(mrs_totem_lib PUBLIC mrs_generators PRIVATE mrs_warnings)

add_executable(mrs_totem mrs_totem.cpp)
target_link_libraries(mrs_totem PRIVATE mrs_totem_lib mrs_warnings)

# Flying totem tasks in QuadSim (spec 19 §8): the flight harness and its runner.
add_library(mrs_totem_sim_lib src/Flight.cpp)
target_link_libraries(mrs_totem_sim_lib PUBLIC mrs_totem_lib mrs_sim PRIVATE mrs_warnings)
add_executable(mrs_totem_sim mrs_totem_sim.cpp)
target_link_libraries(mrs_totem_sim PRIVATE mrs_totem_sim_lib mrs_warnings)
target_compile_definitions(mrs_totem_sim PRIVATE MRS_SPEC_EXAMPLES="${MRS_SPEC_EXAMPLES}")
