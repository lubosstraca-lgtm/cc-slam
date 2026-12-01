# SLAM check - control of SLAM clouds on ground control points (GCP)
option( PLUGIN_STANDARD_QSLAMCHECK "Install qSlamCheck plugin" ON )

if( PLUGIN_STANDARD_QSLAMCHECK )
	project( QSLAMCHECK_PLUGIN )

	remove_definitions( -DQT_USE_QSTRINGBUILDER )
	AddPlugin( NAME ${PROJECT_NAME} )

	target_sources( ${PROJECT_NAME}
		PRIVATE
			${CMAKE_CURRENT_SOURCE_DIR}/include/qSlamCheck.h
			${CMAKE_CURRENT_SOURCE_DIR}/src/qSlamCheck.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/include/GcpTool.h
			${CMAKE_CURRENT_SOURCE_DIR}/src/GcpTool.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/include/GcpIO.h
			${CMAKE_CURRENT_SOURCE_DIR}/src/GcpIO.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/core/GcpCore.h
			${CMAKE_CURRENT_SOURCE_DIR}/core/GcpCore.cpp
	)
	target_include_directories( ${PROJECT_NAME} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include ${CMAKE_CURRENT_SOURCE_DIR}/core )

	include( ${CMAKE_CURRENT_SOURCE_DIR}/../slamkit/slamkit.cmake )
	slamkit_setup( ${PROJECT_NAME} CC CORE RunIndex )
endif()
