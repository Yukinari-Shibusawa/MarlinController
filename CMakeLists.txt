cmake_minimum_required(VERSION 3.16)

project(MarlinController LANGUAGES CXX)

add_library(marlincontroller
    src/MotionController.cpp
    src/MarlinTransport.cpp
)

target_include_directories(marlincontroller PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_compile_features(marlincontroller PUBLIC cxx_std_17)

add_executable(MarlinController src/main.cpp)
target_link_libraries(MarlinController PRIVATE marlincontroller)

include(CTest)
if(BUILD_TESTING)
    add_executable(motioncontroller_tests tests/MotionControllerTests.cpp)
    target_link_libraries(motioncontroller_tests PRIVATE marlincontroller)
    add_test(NAME motioncontroller_tests COMMAND motioncontroller_tests)

    find_package(Threads REQUIRED)
    add_executable(marlin_transport_tests tests/MarlinTransportTests.cpp)
    target_link_libraries(marlin_transport_tests PRIVATE marlincontroller Threads::Threads)
    add_test(NAME marlin_transport_tests COMMAND marlin_transport_tests)
endif()

include(GNUInstallDirs)
install(TARGETS marlincontroller
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
)
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
