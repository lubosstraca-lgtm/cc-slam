# SLAM find - search and drawing by example
option( PLUGIN_STANDARD_QSLAMFIND "Install qSlamFind plugin" ON )

if( PLUGIN_STANDARD_QSLAMFIND )
	project( QSLAMFIND_PLUGIN )

	remove_definitions( -DQT_USE_QSTRINGBUILDER )
	AddPlugin( NAME ${PROJECT_NAME} )

	set( VEC ${CMAKE_CURRENT_SOURCE_DIR}/../qSlamVector )
	target_sources( ${PROJECT_NAME}
		PRIVATE
			${CMAKE_CURRENT_SOURCE_DIR}/include/qSlamFind.h
			${CMAKE_CURRENT_SOURCE_DIR}/src/qSlamFind.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/include/FindTool.h
			${CMAKE_CURRENT_SOURCE_DIR}/src/FindTool.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/include/MarkEditor.h
			${CMAKE_CURRENT_SOURCE_DIR}/src/MarkEditor.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/core/PatternFind.h
			${CMAKE_CURRENT_SOURCE_DIR}/core/PatternFind.cpp
			# layers and DXF export of the vector tool (compiled in again: each DLL stands alone)
			${VEC}/core/EdgeCore.h
			${VEC}/core/EdgeCore.cpp
			${VEC}/core/EdgeDxf.h
			${VEC}/core/EdgeDxf.cpp
			${VEC}/include/EdgeExport.h
			${VEC}/src/EdgeExport.cpp
			${VEC}/include/ArcMeta.h
	)
	target_include_directories( ${PROJECT_NAME} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include ${CMAKE_CURRENT_SOURCE_DIR}/core ${VEC}/include ${VEC}/core )

	include( ${CMAKE_CURRENT_SOURCE_DIR}/../slamkit/slamkit.cmake )
	slamkit_setup( ${PROJECT_NAME} CC CORE Voxel RunIndex )
endif()
