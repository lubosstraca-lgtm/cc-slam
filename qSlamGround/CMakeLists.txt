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
			${CMAKE_CURRENT_SOURCE_DIR}/core/GroundCore.h
			${CMAKE_CURRENT_SOURCE_DIR}/core/GroundCore.cpp
	)
	target_include_directories( ${PROJECT_NAME} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include ${CMAKE_CURRENT_SOURCE_DIR}/core )

	include( ${CMAKE_CURRENT_SOURCE_DIR}/../slamkit/slamkit.cmake )
	slamkit_setup( ${PROJECT_NAME} CC CORE Trajectory )
endif()
