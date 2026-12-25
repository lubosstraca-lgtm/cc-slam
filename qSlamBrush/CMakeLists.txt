# The highlighter: a rough stroke over the cloud, the plugin recognises what is under it (kerb, edge, wire,
# pipe, painted line) and draws its exact line.
option( PLUGIN_STANDARD_QSLAMBRUSH "Install qSlamBrush plugin" ON )

if( PLUGIN_STANDARD_QSLAMBRUSH )
	project( QSLAMBRUSH_PLUGIN )

	remove_definitions( -DQT_USE_QSTRINGBUILDER )
	AddPlugin( NAME ${PROJECT_NAME} )

	set( VEC ${CMAKE_CURRENT_SOURCE_DIR}/../qSlamVector )
	set( TV2 ${CMAKE_CURRENT_SOURCE_DIR}/../qSlamTraceV2 )
	target_sources( ${PROJECT_NAME}
		PRIVATE
			${CMAKE_CURRENT_SOURCE_DIR}/include/qSlamBrush.h
			${CMAKE_CURRENT_SOURCE_DIR}/src/qSlamBrush.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/include/BrushTool.h
			${CMAKE_CURRENT_SOURCE_DIR}/src/BrushTool.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/core/BrushCore.h
			${CMAKE_CURRENT_SOURCE_DIR}/core/BrushCore.cpp
			# engines of the other tools (compiled in again: each DLL stands alone)
			${TV2}/core/TraceV2.h
			${TV2}/core/TraceV2.cpp
			${TV2}/core/WireNet.h
			${TV2}/core/WireNet.cpp
			${VEC}/core/EdgeCore.h
			${VEC}/core/EdgeCore.cpp
			${VEC}/core/EdgeDxf.h
			${VEC}/core/EdgeDxf.cpp
			${VEC}/core/LineCore.h
			${VEC}/core/LineCore.cpp
			${VEC}/core/ProfileCore.h
			${VEC}/core/ProfileCore.cpp
			${VEC}/core/TraceCore.h
			${VEC}/core/TraceCore.cpp
			${VEC}/include/EdgeExport.h
			${VEC}/src/EdgeExport.cpp
			${VEC}/include/ArcMeta.h
	)
	target_include_directories( ${PROJECT_NAME} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include ${CMAKE_CURRENT_SOURCE_DIR}/core ${TV2}/core ${VEC}/include ${VEC}/core )

	include( ${CMAKE_CURRENT_SOURCE_DIR}/../slamkit/slamkit.cmake )
	slamkit_setup( ${PROJECT_NAME} CC CORE Voxel RunIndex )
endif()
