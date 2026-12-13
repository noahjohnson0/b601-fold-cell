cmake_minimum_required(VERSION 3.22.1)
project(foldcellteleop CXX C)

find_package(OpenXR REQUIRED CONFIG)

add_library(native_app_glue STATIC ${ANDROID_NDK}/sources/android/native_app_glue/android_native_app_glue.c)
target_include_directories(native_app_glue PUBLIC ${ANDROID_NDK}/sources/android/native_app_glue)

# every .cpp here: main.cpp plus the overlays (overlay.h), which register themselves
file(GLOB FOLDCELL_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/*.cpp)
add_library(foldcellteleop SHARED ${FOLDCELL_SOURCES})
set_target_properties(foldcellteleop PROPERTIES CXX_STANDARD 17)
# Keep ANativeActivity_onCreate from being stripped out of the glue.
set(CMAKE_SHARED_LINKER_FLAGS "${CMAKE_SHARED_LINKER_FLAGS} -u ANativeActivity_onCreate")
target_link_libraries(foldcellteleop native_app_glue OpenXR::openxr_loader android log EGL GLESv3 jnigraphics)
