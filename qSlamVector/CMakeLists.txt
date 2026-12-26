# SLAM vectorization - edges, shapes, rooms, openings, lines, sections, pipes, deviations, DXF export
option( PLUGIN_STANDARD_QSLAMVECTOR "Install qSlamVector plugin" ON )

if( PLUGIN_STANDARD_QSLAMVECTOR )
	project( QSLAMVECTOR_PLUGIN )

	remove_definitions( -DQT_USE_QSTRINGBUILDER )
	AddPlugin( NAME ${PROJECT_NAME} )

	target_sources( ${PROJECT_NAME}
		PRIVATE
			${CMAKE_CURRENT_SOURCE_DIR}/include/qSlamVector.h
			${CMAKE_CURRENT_SOURCE_DIR}/src/qSlamVector.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/include/EdgeTool.h
			${CMAKE_CURRENT_SOURCE_DIR}/src/EdgeTool.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/include/EdgeExport.h
			${CMAKE_CURRENT_SOURCE_DIR}/src/EdgeExport.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/include/ProfileView.h
			${CMAKE_CURRENT_SOURCE_DIR}/src/ProfileView.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/include/ProfileEditor.h
			${CMAKE_CURRENT_SOURCE_DIR}/src/ProfileEditor.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/include/ArcMeta.h
			${CMAKE_CURRENT_SOURCE_DIR}/core/EdgeCore.h
			${CMAKE_CURRENT_SOURCE_DIR}/core/EdgeCore.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/core/WallFrame.h
			${CMAKE_CURRENT_SOURCE_DIR}/core/WallFrame.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/core/WallHoles.h
			${CMAKE_CURRENT_SOURCE_DIR}/core/WallHoles.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/include/OpeningEditor.h
			${CMAKE_CURRENT_SOURCE_DIR}/src/OpeningEditor.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/core/EdgeDxf.h
			${CMAKE_CURRENT_SOURCE_DIR}/core/EdgeDxf.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/core/LineCore.h
			${CMAKE_CURRENT_SOURCE_DIR}/core/LineCore.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/core/TraceCore.h
			${CMAKE_CURRENT_SOURCE_DIR}/core/TraceCore.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/core/WireCore.h
			${CMAKE_CURRENT_SOURCE_DIR}/core/WireCore.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/core/ProfileCore.h
			${CMAKE_CURRENT_SOURCE_DIR}/core/ProfileCore.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/core/ProfilePresets.h
			${CMAKE_CURRENT_SOURCE_DIR}/core/ProfilePresets.cpp
	)
	target_include_directories( ${PROJECT_NAME} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include ${CMAKE_CURRENT_SOURCE_DIR}/core )

	include( ${CMAKE_CURRENT_SOURCE_DIR}/../slamkit/slamkit.cmake )
	slamkit_setup( ${PROJECT_NAME} CC CORE Voxel RunIndex )
endif()
