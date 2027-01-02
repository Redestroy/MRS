add_library(mrs_algorithms
	src/TaskPool.cpp
	src/Allocator.cpp
	src/MrsLayer.cpp
	src/MrsZones.cpp
	src/MrsDelivery.cpp
	src/MrsSync.cpp
	src/TaskIssuer.cpp
	src/Planner.cpp
	src/TaskTree.cpp
	src/Cbba.cpp
	src/Ldta2.cpp
)
target_include_directories(mrs_algorithms PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_link_libraries(mrs_algorithms PUBLIC mrs_core PRIVATE mrs_generators $<BUILD_INTERFACE:mrs_warnings>)
add_library(mrs::algorithms ALIAS mrs_algorithms)
set_target_properties(mrs_algorithms PROPERTIES EXPORT_NAME algorithms)
