include(${CMAKE_CURRENT_LIST_DIR}/../cmake/MrsWarnings.cmake)

add_library(mrs_core STATIC
	src/protocol/Record.cpp
	src/protocol/Parser.cpp
	src/protocol/Writer.cpp
	src/device/Action.cpp
	src/device/Params.cpp
	src/device/Capability.cpp
	src/device/DeviceNode.cpp
	src/device/DeviceRegistry.cpp
	src/device/Identity.cpp
	src/device/Library.cpp
	src/device/DeviceTree.cpp
	src/device/BlockBuilder.cpp
	src/device/SelfModel.cpp
	src/device/Robot.cpp
	src/device/Discovery.cpp
	src/device/Bench.cpp
	src/device/uav/UavDevices.cpp
	src/device/uav/FlightControlUnit.cpp
	src/port/Port.cpp
	src/port/PortManager.cpp
	src/world/Worldview.cpp
	src/world/GeoReference.cpp
	src/world/ProcessorCatalog.cpp
	src/world/View.cpp
	src/world/Processor.cpp
	src/world/ProcessorRegistry.cpp
	src/world/SensorHealth.cpp
	src/world/UavProcessors.cpp
	src/world/TotemProcessor.cpp
	src/world/Neighbours.cpp
	src/world/WorldviewRequirements.cpp
	src/task/Condition.cpp
	src/task/ConditionText.cpp
	src/task/Function.cpp
	src/task/TaskAction.cpp
	src/task/Task.cpp
	src/task/TaskFactory.cpp
	src/task/BehaviourLibrary.cpp
	src/task/TaskExecutor.cpp
	src/robot/Resources.cpp
	src/robot/SafetySupervisor.cpp
	src/robot/TaskJournal.cpp
	src/robot/RobotController.cpp
	src/robot/TaskSelector.cpp
	src/robot/Awareness.cpp
	src/comm/Messenger.cpp
)
target_include_directories(mrs_core PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_compile_features(mrs_core PUBLIC cxx_std_17)
target_link_libraries(mrs_core PRIVATE $<BUILD_INTERFACE:mrs_warnings>)
add_library(mrs::core ALIAS mrs_core)
set_target_properties(mrs_core PROPERTIES EXPORT_NAME core)
target_compile_options(mrs_core PUBLIC $<$<CXX_COMPILER_ID:MSVC>:/utf-8>)  # the headers are UTF-8
