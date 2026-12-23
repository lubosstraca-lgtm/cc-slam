# SLAM ground - ground classification (Classification = 2, HeightAboveGround) shared by all SLAM plugins
option( PLUGIN_STANDARD_QSLAMGROUND "Install qSlamGround plugin" ON )

if( PLUGIN_STANDARD_QSLAMGROUND )
	project( QSLAMGROUND_PLUGIN )

	remove_definitions( -DQT_USE_QSTRINGBUILDER )
	AddPlugin( NAME ${PROJECT_NAME} )

	target_sources( ${PROJECT_NAME}
		PRIVATE
			${CMAKE_CURRENT_SOURCE_DIR}/include/qSlamGround.h
			${CMAKE_CURRENT_SOURCE_DIR}/src/qSlamGround.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/include/GroundDialog.h
			${CMAKE_CURRENT_SOURCE_DIR}/src/GroundDialog.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/core/GroundCore.h
			${CMAKE_CURRENT_SOURCE_DIR}/core/GroundCore.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/core/TerrainLayers.h
			${CMAKE_CURRENT_SOURCE_DIR}/core/TerrainLayers.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/core/DtmExport.h
			${CMAKE_CURRENT_SOURCE_DIR}/core/DtmExport.cpp
			# forest terrain = the terrain of TreeSeg (shared source, one algorithm for both plugins)
			${CMAKE_CURRENT_SOURCE_DIR}/../qTreeSeg/core/TreeSegCore.h
			${CMAKE_CURRENT_SOURCE_DIR}/../qTreeSeg/core/TreeSegCore.cpp
	)
	target_include_directories( ${PROJECT_NAME} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include ${CMAKE_CURRENT_SOURCE_DIR}/core ${CMAKE_CURRENT_SOURCE_DIR}/../qTreeSeg/core )

	include( ${CMAKE_CURRENT_SOURCE_DIR}/../slamkit/slamkit.cmake )
	slamkit_setup( ${PROJECT_NAME} CC CORE Trajectory )
endif()
