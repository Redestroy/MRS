# A project that uses libmrs (spec 07 §6). CI builds it twice:
#   -DMRS_SOURCE=<MRSlib/libmrs>   add_subdirectory, as a project with a copy of libmrs does
#   -DCMAKE_PREFIX_PATH=<prefix>   find_package(mrs) after `cmake --install`
cmake_minimum_required(VERSION 3.20)
project(mrs_consumer LANGUAGES CXX)

set(MRS_SOURCE "" CACHE PATH "libmrs source folder; empty: find the installed package")
if(MRS_SOURCE)
	add_subdirectory(${MRS_SOURCE} libmrs)
else()
	find_package(mrs 0.1 REQUIRED)
endif()

add_executable(mrs_consumer main.cpp)
target_link_libraries(mrs_consumer PRIVATE mrs::core mrs::algorithms)
enable_testing()
add_test(NAME mrs_consumer COMMAND mrs_consumer)
