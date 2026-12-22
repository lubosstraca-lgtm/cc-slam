# TreeSeg V2 (preview) - tree detection: stems from below, tops from above, pairing, reliability
option( PLUGIN_STANDARD_QTREESEGV2 "Install qTreeSegV2 plugin" ON )

if( PLUGIN_STANDARD_QTREESEGV2 )
	project( QTREESEGV2_PLUGIN )

	remove_definitions( -DQT_USE_QSTRINGBUILDER )
	AddPlugin( NAME ${PROJECT_NAME} )

	target_sources( ${PROJECT_NAME}
		PRIVATE
			${CMAKE_CURRENT_SOURCE_DIR}/include/qTreeSegV2.h
			${CMAKE_CURRENT_SOURCE_DIR}/src/qTreeSegV2.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/core/TreeSeg2Core.h
			${CMAKE_CURRENT_SOURCE_DIR}/core/TreeSeg2Core.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/core/TreeGrow.h
			${CMAKE_CURRENT_SOURCE_DIR}/core/TreeGrow.cpp
			# terrain = the SLAM terrain engine (shared source)
			${CMAKE_CURRENT_SOURCE_DIR}/../qSlamGround/core/GroundCore.h
			${CMAKE_CURRENT_SOURCE_DIR}/../qSlamGround/core/GroundCore.cpp
	)
	target_include_directories( ${PROJECT_NAME} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include ${CMAKE_CURRENT_SOURCE_DIR}/core ${CMAKE_CURRENT_SOURCE_DIR}/../qSlamGround/core )

	include( ${CMAKE_CURRENT_SOURCE_DIR}/../slamkit/slamkit.cmake )
	slamkit_setup( ${PROJECT_NAME} CC CORE )
endif()
