# SLAM normals - edge-preserving normals oriented by the scanner trajectory (GPS time)
option( PLUGIN_STANDARD_QSLAMNORMALS "Install qSlamNormals plugin" ON )

if( PLUGIN_STANDARD_QSLAMNORMALS )
	project( QSLAMNORMALS_PLUGIN )

	remove_definitions( -DQT_USE_QSTRINGBUILDER )
	AddPlugin( NAME ${PROJECT_NAME} )

	target_sources( ${PROJECT_NAME}
		PRIVATE
			${CMAKE_CURRENT_SOURCE_DIR}/include/qSlamNormals.h
			${CMAKE_CURRENT_SOURCE_DIR}/src/qSlamNormals.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/include/SlamNormalsDialog.h
			${CMAKE_CURRENT_SOURCE_DIR}/src/SlamNormalsDialog.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/core/SlamNormalsCore.h
			${CMAKE_CURRENT_SOURCE_DIR}/core/SlamNormalsCore.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/core/PyramidNormals.h
			${CMAKE_CURRENT_SOURCE_DIR}/core/PyramidNormals.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/core/ScannerPath.h
			${CMAKE_CURRENT_SOURCE_DIR}/core/ScannerPath.cpp
	)
	target_include_directories( ${PROJECT_NAME} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include ${CMAKE_CURRENT_SOURCE_DIR}/core )

	include( ${CMAKE_CURRENT_SOURCE_DIR}/../slamkit/slamkit.cmake )
	slamkit_setup( ${PROJECT_NAME} CC CORE Voxel Trajectory )
endif()
