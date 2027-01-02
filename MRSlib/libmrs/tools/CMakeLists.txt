add_executable(mrs_fmt mrs_fmt.cpp)
target_link_libraries(mrs_fmt PRIVATE mrs_core mrs_warnings)

# Conditions between plain text and records (spec 03 §4.3).
add_executable(mrs_cond mrs_cond.cpp)
target_link_libraries(mrs_cond PRIVATE mrs_core mrs_warnings)

add_executable(mrs_port2021 mrs_port2021.cpp)
target_link_libraries(mrs_port2021 PRIVATE mrs_algorithms mrs_warnings)

# The WP6 batch runner (spec 10 §6).
find_package(Threads REQUIRED)
add_executable(mrs_experiment mrs_experiment.cpp)
target_link_libraries(mrs_experiment PRIVATE mrs_sim Threads::Threads mrs_warnings)
target_compile_definitions(mrs_experiment PRIVATE MRS_SPEC_EXAMPLES="${MRS_SPEC_EXAMPLES}")

# What a robot is aware of (spec 08 §3.6), in the test simulator; tools/awareness shows its JSON.
add_executable(mrs_inspect mrs_inspect.cpp)
target_link_libraries(mrs_inspect PRIVATE mrs_sim mrs_warnings)
target_compile_definitions(mrs_inspect PRIVATE MRS_SPEC_EXAMPLES="${MRS_SPEC_EXAMPLES}")

# GeoJSON to a timeline of generated tasks (spec 11 §4.3).
add_executable(mrs_generate mrs_generate.cpp)
target_link_libraries(mrs_generate PRIVATE mrs_generators mrs_warnings)

# The MRS dot viewer (spec 17 §4), optional because it fetches SFML.
if(MRS_BUILD_VIEWER)
	add_subdirectory(dot_viewer)
endif()

# Totem-referenced missions to MRS tasks (spec 19).
add_subdirectory(mrs_totem)
