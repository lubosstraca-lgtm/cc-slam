# SLAM normals - edge-preserving normals oriented by the scanner trajectory (GPS time)
option( PLUGIN_STANDARD_QSLAMNORMALS "Install qSlamNormals plugin" ON )

if( PLUGIN_STANDARD_QSLAMNORMALS )
	project( QSLAMNORMALS_PLUGIN )

	# CloudCompare 2.14.beta builds with QStringBuilder; plain QString concatenation is used here
	remove_definitions( -DQT_USE_QSTRINGBUILDER )

	AddPlugin( NAME ${PROJECT_NAME} )

	# CloudCompare 2.14.beta (Qt 6) holds scalar fields in shared pointers, 2.14.alpha (Qt 5) in raw pointers
	file( READ "${CMAKE_SOURCE_DIR}/libs/qCC_db/include/ccScalarField.h" SLAMNRM_SF_HEADER )
	if( SLAMNRM_SF_HEADER MATCHES "using Shared" )
		target_compile_definitions( ${PROJECT_NAME} PRIVATE SLAMNRM_CC_SHARED_SF )
	endif()

	set( SLAMNRM_CORE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/core" )

	target_sources( ${PROJECT_NAME}
		PRIVATE
			${CMAKE_CURRENT_SOURCE_DIR}/include/qSlamNormals.h
			${CMAKE_CURRENT_SOURCE_DIR}/include/CCCompat.h
			${CMAKE_CURRENT_SOURCE_DIR}/src/qSlamNormals.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/include/SlamNormalsDialog.h
			${CMAKE_CURRENT_SOURCE_DIR}/src/SlamNormalsDialog.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/include/EdgeTool.h
			${CMAKE_CURRENT_SOURCE_DIR}/src/EdgeTool.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/include/EdgeExport.h
			${CMAKE_CURRENT_SOURCE_DIR}/src/EdgeExport.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/include/ProfileView.h
			${CMAKE_CURRENT_SOURCE_DIR}/src/ProfileView.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/include/SlamClip.h
			${CMAKE_CURRENT_SOURCE_DIR}/include/ArcMeta.h
			${CMAKE_CURRENT_SOURCE_DIR}/src/SlamClip.cpp
			${SLAMNRM_CORE_DIR}/SlamNormalsCore.h
			${SLAMNRM_CORE_DIR}/SlamNormalsCore.cpp
			${SLAMNRM_CORE_DIR}/SymEigen3.h
			${SLAMNRM_CORE_DIR}/EdgeCore.h
			${SLAMNRM_CORE_DIR}/EdgeCore.cpp
			${SLAMNRM_CORE_DIR}/EdgeDxf.h
			${SLAMNRM_CORE_DIR}/EdgeDxf.cpp
			${SLAMNRM_CORE_DIR}/GroundCore.h
			${SLAMNRM_CORE_DIR}/GroundCore.cpp
			${SLAMNRM_CORE_DIR}/TraceCore.h
			${SLAMNRM_CORE_DIR}/TraceCore.cpp
			${SLAMNRM_CORE_DIR}/LineCore.h
			${SLAMNRM_CORE_DIR}/LineCore.cpp
			${SLAMNRM_CORE_DIR}/WireCore.h
			${SLAMNRM_CORE_DIR}/WireCore.cpp
	)
	target_include_directories( ${PROJECT_NAME}
		PRIVATE
			${CMAKE_CURRENT_SOURCE_DIR}/include
			${SLAMNRM_CORE_DIR}
	)
	set_target_properties( ${PROJECT_NAME} PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON )
	if( MSVC )
		target_compile_options( ${PROJECT_NAME} PRIVATE /bigobj /O2 /utf-8 )
		# CloudCompare ships an older msvcp140.dll: avoid the constexpr std::mutex crash (VS 2022 17.10+)
		target_compile_definitions( ${PROJECT_NAME} PRIVATE _DISABLE_CONSTEXPR_MUTEX_CONSTRUCTOR )
	endif()
endif()
