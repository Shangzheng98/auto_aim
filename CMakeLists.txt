cmake_minimum_required(VERSION 3.16)
project(AutoAim VERSION 2.0.0 LANGUAGES CXX)

include(CTest)
option(AUTOAIM_WITH_REALSENSE "Enable Intel RealSense RGB-D input" OFF)
option(AUTOAIM_WITH_GUI "Enable the OpenCV preview window" OFF)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(opencv_components core imgproc imgcodecs videoio)
if(AUTOAIM_WITH_GUI)
    list(APPEND opencv_components highgui)
endif()
find_package(OpenCV 4 REQUIRED COMPONENTS ${opencv_components})

add_library(autoaim_core
    src/config.cpp
    src/depth.cpp
    src/detector.cpp
    src/matcher.cpp
    src/pipeline.cpp
)
target_include_directories(autoaim_core PUBLIC include)
target_compile_features(autoaim_core PUBLIC cxx_std_17)
target_link_libraries(autoaim_core PUBLIC opencv_core opencv_imgproc)

add_library(autoaim_inputs app/source.cpp)
target_include_directories(autoaim_inputs PUBLIC include)
target_link_libraries(autoaim_inputs PUBLIC opencv_core opencv_imgproc opencv_imgcodecs opencv_videoio)
if(AUTOAIM_WITH_REALSENSE)
    find_package(realsense2 CONFIG REQUIRED)
    target_sources(autoaim_inputs PRIVATE app/realsense.cpp)
    target_compile_definitions(autoaim_inputs PUBLIC AUTOAIM_WITH_REALSENSE=1)
    target_link_libraries(autoaim_inputs PRIVATE realsense2::realsense2)
endif()

add_executable(auto_aim app/main.cpp)
target_link_libraries(auto_aim PRIVATE autoaim_core autoaim_inputs)
if(AUTOAIM_WITH_GUI)
    target_compile_definitions(auto_aim PRIVATE AUTOAIM_WITH_GUI=1)
    target_link_libraries(auto_aim PRIVATE opencv_highgui)
endif()

if(BUILD_TESTING)
    foreach(suite IN ITEMS vision depth config source)
        add_executable(${suite}_test tests/${suite}_test.cpp)
        if(suite STREQUAL "source")
            target_link_libraries(source_test PRIVATE autoaim_inputs)
        else()
            target_link_libraries(${suite}_test PRIVATE autoaim_core)
        endif()
    endforeach()
    set(default_config "${CMAKE_CURRENT_SOURCE_DIR}/config/default.yml")
    add_test(NAME vision COMMAND vision_test)
    add_test(NAME depth COMMAND depth_test)
    add_test(NAME configuration COMMAND config_test "${default_config}")
    add_test(NAME inputs COMMAND source_test)
    add_test(NAME demo COMMAND auto_aim --demo --config "${default_config}" --quiet)
    set_tests_properties(demo PROPERTIES PASS_REGULAR_EXPRESSION "frames=120 detected=120 ")
    add_test(NAME invalid_cli COMMAND auto_aim --demo --camera 0)
    set_tests_properties(invalid_cli PROPERTIES WILL_FAIL TRUE)
endif()
