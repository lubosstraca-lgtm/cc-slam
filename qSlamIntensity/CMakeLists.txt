# SLAM intensity - normalisation of the intensity of SLAM clouds over the scanner passes
option( PLUGIN_STANDARD_QSLAMINTENSITY "Install qSlamIntensity plugin" ON )

if( PLUGIN_STANDARD_QSLAMINTENSITY )
	project( QSLAMINTENSITY_PLUGIN )

	remove_definitions( -DQT_USE_QSTRINGBUILDER )
	AddPlugin( NAME ${PROJECT_NAME} )

	target_sources( ${PROJECT_NAME}
		PRIVATE
			${CMAKE_CURRENT_SOURCE_DIR}/include/qSlamIntensity.h
			${CMAKE_CURRENT_SOURCE_DIR}/src/qSlamIntensity.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/include/IntensityWindow.h
			${CMAKE_CURRENT_SOURCE_DIR}/src/IntensityWindow.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/core/HesaiRaw.h
			${CMAKE_CURRENT_SOURCE_DIR}/core/HesaiRaw.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/core/IntensityCore.h
			${CMAKE_CURRENT_SOURCE_DIR}/core/IntensityCore.cpp
	)
	target_include_directories( ${PROJECT_NAME} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include ${CMAKE_CURRENT_SOURCE_DIR}/core )

	include( ${CMAKE_CURRENT_SOURCE_DIR}/../slamkit/slamkit.cmake )
	slamkit_setup( ${PROJECT_NAME} CC CORE Trajectory )
endif()
