# SLAM panoramas - panorama viewer along the trajectory, linked with the 3D view, polylines / DXF in the panorama
option( PLUGIN_STANDARD_QSLAMPANO "Install qSlamPano plugin" ON )

if( PLUGIN_STANDARD_QSLAMPANO )
	project( QSLAMPANO_PLUGIN )

	remove_definitions( -DQT_USE_QSTRINGBUILDER )
	AddPlugin( NAME ${PROJECT_NAME} )

	target_sources( ${PROJECT_NAME}
		PRIVATE
			${CMAKE_CURRENT_SOURCE_DIR}/include/qSlamPano.h
			${CMAKE_CURRENT_SOURCE_DIR}/src/qSlamPano.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/include/PanoDock.h
			${CMAKE_CURRENT_SOURCE_DIR}/src/PanoDock.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/src/PanoTools.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/src/PanoExport.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/include/PanoShared.h
			${CMAKE_CURRENT_SOURCE_DIR}/include/PanoView.h
			${CMAKE_CURRENT_SOURCE_DIR}/src/PanoView.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/core/PanoCore.h
			${CMAKE_CURRENT_SOURCE_DIR}/core/PanoCore.cpp
	)
	target_include_directories( ${PROJECT_NAME} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include ${CMAKE_CURRENT_SOURCE_DIR}/core )

	include( ${CMAKE_CURRENT_SOURCE_DIR}/../slamkit/slamkit.cmake )
	slamkit_setup( ${PROJECT_NAME} CC )
endif()
