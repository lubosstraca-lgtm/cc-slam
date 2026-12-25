# slamkit - shared code of the SLAM plugins for CloudCompare.
# Included by the CMakeLists.txt of each plugin (the plugins and slamkit/ are siblings, both in this
# repository and in CloudCompare's plugins/private folder):
#
#   include( ${CMAKE_CURRENT_SOURCE_DIR}/../slamkit/slamkit.cmake )
#   slamkit_setup( ${PROJECT_NAME} [CC] [CORE <names>] )
#
# CORE: sources of slamkit/core to compile in (Voxel, RunIndex, Trajectory; the headers are always
# available). CC: the CloudCompare / Qt helpers (ScreenPick, KeyGuard, SlamClip, ShapeClip, SlamUi, ToolWindow, RunWindow, DGN V8 export).

set( SLAMKIT_DIR "${CMAKE_CURRENT_LIST_DIR}" )

function( slamkit_setup target )
	cmake_parse_arguments( SK "CC" "" "CORE" ${ARGN} )
	target_include_directories( ${target} PRIVATE ${SLAMKIT_DIR}/core ${SLAMKIT_DIR}/cc )
	foreach( name ${SK_CORE} )
		target_sources( ${target} PRIVATE ${SLAMKIT_DIR}/core/${name}.h ${SLAMKIT_DIR}/core/${name}.cpp )
	endforeach()
	if( SK_CC )
		target_sources( ${target} PRIVATE
			${SLAMKIT_DIR}/cc/CCCompat.h
			${SLAMKIT_DIR}/cc/CloudUtil.h
			${SLAMKIT_DIR}/cc/RunProgress.h
			${SLAMKIT_DIR}/cc/BuildInfo.h
			${SLAMKIT_DIR}/cc/JobProfile.h
			${SLAMKIT_DIR}/cc/ScreenPick.h
			${SLAMKIT_DIR}/cc/ScreenPick.cpp
			${SLAMKIT_DIR}/cc/KeyGuard.h
			${SLAMKIT_DIR}/cc/KeyGuard.cpp
			${SLAMKIT_DIR}/cc/SlamClip.h
			${SLAMKIT_DIR}/cc/SlamClip.cpp
			${SLAMKIT_DIR}/cc/ShapeClip.h
			${SLAMKIT_DIR}/cc/ShapeClip.cpp
			${SLAMKIT_DIR}/cc/SlamUi.h
			${SLAMKIT_DIR}/cc/SlamUi.cpp
			${SLAMKIT_DIR}/cc/ToolWindow.h
			${SLAMKIT_DIR}/cc/ToolWindow.cpp
			${SLAMKIT_DIR}/cc/RunWindow.h
			${SLAMKIT_DIR}/cc/RunWindow.cpp
			${SLAMKIT_DIR}/cc/DgnExport.h
			${SLAMKIT_DIR}/cc/DgnExport.cpp
			${SLAMKIT_DIR}/core/DgnV8.h
			${SLAMKIT_DIR}/core/DgnV8.cpp
			${SLAMKIT_DIR}/core/DxfDgn.h
			${SLAMKIT_DIR}/core/DxfDgn.cpp
		)
	endif()

	# CloudCompare 2.14.beta builds with QStringBuilder; the plugins use plain QString concatenation
	remove_definitions( -DQT_USE_QSTRINGBUILDER )
	# CloudCompare 2.14.beta (Qt 6) holds scalar fields in shared pointers, 2.14.alpha (Qt 5) in raw pointers
	file( READ "${CMAKE_SOURCE_DIR}/libs/qCC_db/include/ccScalarField.h" _sk_sf )
	if( _sk_sf MATCHES "using Shared" )
		target_compile_definitions( ${target} PRIVATE SLAMKIT_CC_SHARED_SF )
	endif()
	# commit of the build (CI sets SLAMKIT_GIT_SHA; About / console line of every plugin)
	if( DEFINED ENV{SLAMKIT_GIT_SHA} )
		target_compile_definitions( ${target} PRIVATE SLAMKIT_GIT_SHA="$ENV{SLAMKIT_GIT_SHA}" )
	endif()
	# CloudCompare that the build is for (CI sets SLAMKIT_CC_LABEL; every 2.14 calls itself 2.14.0 in CMake)
	if( NOT "$ENV{SLAMKIT_CC_LABEL}" STREQUAL "" )
		target_compile_definitions( ${target} PRIVATE SLAMKIT_CC_LABEL="$ENV{SLAMKIT_CC_LABEL}" )
	endif()

	set_target_properties( ${target} PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON )
	if( MSVC )
		target_compile_options( ${target} PRIVATE /bigobj /O2 /utf-8 )
		# CloudCompare ships an older msvcp140.dll: avoid the constexpr std::mutex crash (VS 2022 17.10+)
		target_compile_definitions( ${target} PRIVATE _DISABLE_CONSTEXPR_MUTEX_CONSTRUCTOR )
	endif()
endfunction()
