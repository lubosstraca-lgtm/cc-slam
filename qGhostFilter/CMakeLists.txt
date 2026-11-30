# Ghost filter - removes reflection ghosts (mirrors, water) from SLAM clouds using the scanner trajectory
option( PLUGIN_STANDARD_QGHOSTFILTER "Install qGhostFilter plugin" ON )

if( PLUGIN_STANDARD_QGHOSTFILTER )
	project( QGHOSTFILTER_PLUGIN )

	remove_definitions( -DQT_USE_QSTRINGBUILDER )
	AddPlugin( NAME ${PROJECT_NAME} )

	target_sources( ${PROJECT_NAME}
		PRIVATE
			${CMAKE_CURRENT_SOURCE_DIR}/include/qGhostFilter.h
			${CMAKE_CURRENT_SOURCE_DIR}/src/qGhostFilter.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/include/GhostTool.h
			${CMAKE_CURRENT_SOURCE_DIR}/src/GhostTool.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/include/CrossMapDialog.h
			${CMAKE_CURRENT_SOURCE_DIR}/src/CrossMapDialog.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/include/GhostUtil.h
			${CMAKE_CURRENT_SOURCE_DIR}/core/GhostCore.h
			${CMAKE_CURRENT_SOURCE_DIR}/core/GhostCore.cpp
	)
	target_include_directories( ${PROJECT_NAME} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include ${CMAKE_CURRENT_SOURCE_DIR}/core )

	include( ${CMAKE_CURRENT_SOURCE_DIR}/../slamkit/slamkit.cmake )
	slamkit_setup( ${PROJECT_NAME} CC CORE Trajectory RunIndex )
endif()
