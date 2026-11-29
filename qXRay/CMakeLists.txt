# X-ray view as an OpenGL filter (Display > Shaders, next to EDL / SSAO)
option( PLUGIN_GL_QXRAY "Install qXRay GL filter plugin" ON )

if( PLUGIN_GL_QXRAY )
	project( QXRAY_PLUGIN )

	remove_definitions( -DQT_USE_QSTRINGBUILDER )

	AddPlugin( NAME ${PROJECT_NAME} TYPE gl )

	target_sources( ${PROJECT_NAME}
		PRIVATE
			${CMAKE_CURRENT_SOURCE_DIR}/include/qXRay.h
			${CMAKE_CURRENT_SOURCE_DIR}/src/qXRay.cpp
			${CMAKE_CURRENT_SOURCE_DIR}/include/ccXRayFilter.h
			${CMAKE_CURRENT_SOURCE_DIR}/src/ccXRayFilter.cpp
	)
	target_include_directories( ${PROJECT_NAME} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include )
	# CloudCompare 2.14.beta passes a 'silent' flag (and a context callback) to ccGlFilter::init, 2.14.alpha does not
	file( READ "${CMAKE_SOURCE_DIR}/libs/CCFbo/include/ccGlFilter.h" XRAY_FILTER_HEADER )
	if( XRAY_FILTER_HEADER MATCHES "bool[ \t]+silent" )
		target_compile_definitions( ${PROJECT_NAME} PRIVATE XRAY_CC_FILTER_SILENT )
	endif()
	set_target_properties( ${PROJECT_NAME} PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON )
	if( MSVC )
		target_compile_options( ${PROJECT_NAME} PRIVATE /O2 /utf-8 )
		target_compile_definitions( ${PROJECT_NAME} PRIVATE _DISABLE_CONSTEXPR_MUTEX_CONSTRUCTOR )
	endif()
endif()
