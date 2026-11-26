# Ghost filter - removes reflection ghosts (mirrors, water) from SLAM clouds using the scanner trajectory
option( PLUGIN_STANDARD_QGHOSTFILTER "Install qGhostFilter plugin" ON )

if( PLUGIN_STANDARD_QGHOSTFILTER )
	project( QGHOSTFILTER_PLUGIN )

	# CloudCompare 2.14.beta builds with QStringBuilder; plain QString concatenation is used here
	remove_definitions( -DQT_USE_QSTRINGBUILDER )

	AddPlugin( NAME ${PROJECT_NAME} )

	# CloudCompare 2.14.beta (Qt 6) holds scalar fields in shared pointers, 2.14.alpha (Qt 5) in raw pointers
	file( READ "${CMAKE_SOURCE_DIR}/libs/qCC_db/include/ccScalarField.h" GHOST_SF_HEADER )
	if( GHOST_SF_HEADER MATCHES "using Shared" )
		target_compile_definitions( ${PROJECT_NAME} PRIVATE GHOST_CC_SHARED_SF )
	endif()

	set( GHOST_CORE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/core" )

	target_sources( ${PROJECT_NAME}
		PRIVATE
			${CMAKE_CURRENT_SOURCE_DIR}/include/qGhostFilter.h
			${CMAKE_CURRENT_SOURCE_DIR}/src/qGhostFilter.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/include/GhostTool.h
			${CMAKE_CURRENT_SOURCE_DIR}/src/GhostTool.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/include/CrossMapDialog.h
			${CMAKE_CURRENT_SOURCE_DIR}/src/CrossMapDialog.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/include/GhostUtil.h
			${CMAKE_CURRENT_SOURCE_DIR}/include/CCCompat.h
			${GHOST_CORE_DIR}/GhostCore.h
			${GHOST_CORE_DIR}/GhostCore.cpp
	)
	target_include_directories( ${PROJECT_NAME}
		PRIVATE
			${CMAKE_CURRENT_SOURCE_DIR}/include
			${GHOST_CORE_DIR}
	)
	set_target_properties( ${PROJECT_NAME} PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON )
	if( MSVC )
		target_compile_options( ${PROJECT_NAME} PRIVATE /bigobj /O2 /utf-8 )
		# CloudCompare ships an older msvcp140.dll: avoid the constexpr std::mutex crash (VS 2022 17.10+)
		target_compile_definitions( ${PROJECT_NAME} PRIVATE _DISABLE_CONSTEXPR_MUTEX_CONSTRUCTOR )
	endif()
endif()
