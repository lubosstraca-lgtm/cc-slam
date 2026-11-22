# TreeSeg - individual tree segmentation plugin for CloudCompare
option( PLUGIN_STANDARD_QTREESEG "Install qTreeSeg plugin" ON )

if( PLUGIN_STANDARD_QTREESEG )
	project( QTREESEG_PLUGIN )

	# CloudCompare 2.14.beta builds with QStringBuilder; the plugin code uses plain QString
	# concatenations (e.g. in ?: expressions that MSVC rejects with QStringBuilder)
	remove_definitions( -DQT_USE_QSTRINGBUILDER )

	AddPlugin( NAME ${PROJECT_NAME} )

	# CloudCompare 2.14.beta (Qt 6) holds scalar fields in shared pointers
	file( READ "${CMAKE_SOURCE_DIR}/libs/qCC_db/include/ccScalarField.h" TREESEG_SF_HEADER )
	if( TREESEG_SF_HEADER MATCHES "using Shared" )
		target_compile_definitions( ${PROJECT_NAME} PRIVATE TREESEG_CC_SHARED_SF )
	endif()

	set( TREESEG_CORE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/core" )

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
			${TREESEG_CORE_DIR}/TreeSegCore.h
			${TREESEG_CORE_DIR}/TreeSegCore.cpp
			${TREESEG_CORE_DIR}/TreeSegDxf.h
			${TREESEG_CORE_DIR}/TreeSegDxf.cpp
	)
	target_include_directories( ${PROJECT_NAME}
		PRIVATE
			${CMAKE_CURRENT_SOURCE_DIR}/include
			${TREESEG_CORE_DIR}
	)
	set_target_properties( ${PROJECT_NAME} PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON )
	if( MSVC )
		target_compile_options( ${PROJECT_NAME} PRIVATE /bigobj /O2 /utf-8 )
		# CloudCompare ships an older msvcp140.dll: avoid the constexpr std::mutex crash (VS 2022 17.10+)
		target_compile_definitions( ${PROJECT_NAME} PRIVATE _DISABLE_CONSTEXPR_MUTEX_CONSTRUCTOR )
	endif()
endif()
