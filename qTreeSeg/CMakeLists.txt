# TreeSeg - individual tree segmentation plugin for CloudCompare
option( PLUGIN_STANDARD_QTREESEG "Install qTreeSeg plugin" ON )

if( PLUGIN_STANDARD_QTREESEG )
	project( QTREESEG_PLUGIN )

	remove_definitions( -DQT_USE_QSTRINGBUILDER )
	AddPlugin( NAME ${PROJECT_NAME} )

	target_sources( ${PROJECT_NAME}
		PRIVATE
			${CMAKE_CURRENT_SOURCE_DIR}/include/qTreeSeg.h
			${CMAKE_CURRENT_SOURCE_DIR}/include/TreeSegDialog.h
			${CMAKE_CURRENT_SOURCE_DIR}/src/qTreeSeg.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/src/TreeSegDialog.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/include/TreeSegUtils.h
			${CMAKE_CURRENT_SOURCE_DIR}/src/TreeSegUtils.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/include/TreeEditTool.h
			${CMAKE_CURRENT_SOURCE_DIR}/src/TreeEditTool.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/include/TreeSegReport.h
			${CMAKE_CURRENT_SOURCE_DIR}/src/TreeSegReport.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/core/TreeSegCore.h
			${CMAKE_CURRENT_SOURCE_DIR}/core/TreeSegCore.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/core/TreeSegDxf.h
			${CMAKE_CURRENT_SOURCE_DIR}/core/TreeSegDxf.cpp
	)
	target_include_directories( ${PROJECT_NAME} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include ${CMAKE_CURRENT_SOURCE_DIR}/core )

	include( ${CMAKE_CURRENT_SOURCE_DIR}/../slamkit/slamkit.cmake )
	slamkit_setup( ${PROJECT_NAME} CC CORE RunIndex )
endif()
