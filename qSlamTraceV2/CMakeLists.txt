# Line tracing V2 - the reworked tracing of lines and drawn profiles (adaptive step, exact ends,
# every property of the cloud weighed at every station). A separate DLL: the original tracing in
# qSlamVector stays as it is.
option( PLUGIN_STANDARD_QSLAMTRACEV2 "Install qSlamTraceV2 plugin" ON )

if( PLUGIN_STANDARD_QSLAMTRACEV2 )
	project( QSLAMTRACEV2_PLUGIN )

	remove_definitions( -DQT_USE_QSTRINGBUILDER )
	AddPlugin( NAME ${PROJECT_NAME} )

	set( VEC ${CMAKE_CURRENT_SOURCE_DIR}/../qSlamVector )
	target_sources( ${PROJECT_NAME}
		PRIVATE
			${CMAKE_CURRENT_SOURCE_DIR}/include/qSlamTraceV2.h
			${CMAKE_CURRENT_SOURCE_DIR}/src/qSlamTraceV2.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/include/TraceV2Tool.h
			${CMAKE_CURRENT_SOURCE_DIR}/src/TraceV2Tool.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/include/HandFit.h
			${CMAKE_CURRENT_SOURCE_DIR}/src/HandFit.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/core/TraceV2.h
			${CMAKE_CURRENT_SOURCE_DIR}/core/TraceV2.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/core/WireNet.h
			${CMAKE_CURRENT_SOURCE_DIR}/core/WireNet.cpp
			# shared with the vector tool (compiled in again: each DLL stands alone)
			${VEC}/core/EdgeCore.h
			${VEC}/core/EdgeCore.cpp
			${VEC}/core/EdgeDxf.h
			${VEC}/core/EdgeDxf.cpp
			${VEC}/core/LineCore.h
			${VEC}/core/LineCore.cpp
			${VEC}/core/ProfileCore.h
			${VEC}/core/ProfileCore.cpp
			${VEC}/core/ProfilePresets.h
			${VEC}/core/ProfilePresets.cpp
			${VEC}/include/EdgeExport.h
			${VEC}/src/EdgeExport.cpp
			${VEC}/include/ProfileEditor.h
			${VEC}/src/ProfileEditor.cpp
			${VEC}/include/ProfileView.h
			${VEC}/src/ProfileView.cpp
			${VEC}/include/ArcMeta.h
	)
	target_include_directories( ${PROJECT_NAME} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include ${CMAKE_CURRENT_SOURCE_DIR}/core ${VEC}/include ${VEC}/core )

	include( ${CMAKE_CURRENT_SOURCE_DIR}/../slamkit/slamkit.cmake )
	slamkit_setup( ${PROJECT_NAME} CC CORE Voxel RunIndex )
endif()
