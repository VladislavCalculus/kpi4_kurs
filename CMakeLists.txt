cmake_minimum_required(VERSION 3.16)
project(trajectory_correction LANGUAGES CXX)

add_subdirectory(core)
add_subdirectory(protocol)
add_subdirectory(mission)
add_subdirectory(state)
add_subdirectory(config)
add_subdirectory(module)

add_library(host_input app/byte_source.cpp)
target_compile_features(host_input PUBLIC cxx_std_17)
target_include_directories(host_input PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/app)

add_library(host_logging app/frame_log.cpp)
target_compile_features(host_logging PUBLIC cxx_std_17)
target_include_directories(host_logging PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/app)
target_link_libraries(host_logging PUBLIC protocol)

add_executable(cli app/main.cpp)
target_compile_features(cli PRIVATE cxx_std_17)
target_link_libraries(cli PRIVATE host_input host_logging)

add_executable(demo app/guidance_demo.cpp app/route_demo.cpp)
target_link_libraries(demo PRIVATE simulated_state mission)

add_executable(runner app/runner.cpp)
target_link_libraries(runner PRIVATE module)

option(BUILD_GUI_SIMULATION "Build the desktop simulation bridge" ON)
if(BUILD_GUI_SIMULATION)
    set_target_properties(core protocol mission state module PROPERTIES POSITION_INDEPENDENT_CODE ON)
    add_library(simulation_bridge SHARED app/gui/simulation.cpp)
    target_compile_features(simulation_bridge PRIVATE cxx_std_17)
    target_link_libraries(simulation_bridge PRIVATE module)
endif()

include(CTest)
if(BUILD_TESTING)
    find_package(Python3 REQUIRED COMPONENTS Interpreter)
    add_executable(test_bridge tools/test_bridge.cpp)
    target_include_directories(test_bridge PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/app)
    target_link_libraries(test_bridge PRIVATE host_logging mission config simulated_state)
    add_executable(module_bridge tools/module_bridge.cpp)
    target_link_libraries(module_bridge PRIVATE module)
    add_executable(module_benchmark tools/module_benchmark.cpp)
    target_link_libraries(module_benchmark PRIVATE module)
    if(BUILD_GUI_SIMULATION)
        add_test(NAME python_simulation COMMAND ${CMAKE_COMMAND} -E env
            TRAJECTORY_SIM_LIB=$<TARGET_FILE:simulation_bridge>
            ${Python3_EXECUTABLE} -m unittest discover
            -s ${CMAKE_CURRENT_SOURCE_DIR}/tests/python -p "test_simulation.py" -v)
    endif()
    add_test(NAME python_module COMMAND ${CMAKE_COMMAND} -E env
        TRAJECTORY_RUNNER=$<TARGET_FILE:runner>
        TRAJECTORY_MODULE_BRIDGE=$<TARGET_FILE:module_bridge>
        ${Python3_EXECUTABLE} -m unittest discover
        -s ${CMAKE_CURRENT_SOURCE_DIR}/tests/python -p "test_module.py" -v)
    add_test(NAME python_route COMMAND ${CMAKE_COMMAND} -E env
        TRAJECTORY_BRIDGE=$<TARGET_FILE:test_bridge>
        TRAJECTORY_DEMO=$<TARGET_FILE:demo>
        ${Python3_EXECUTABLE} -m unittest discover
        -s ${CMAKE_CURRENT_SOURCE_DIR}/tests/python -p "test_route.py" -v)
    add_test(NAME python_guidance COMMAND ${CMAKE_COMMAND} -E env
        TRAJECTORY_BRIDGE=$<TARGET_FILE:test_bridge>
        TRAJECTORY_DEMO=$<TARGET_FILE:demo>
        ${Python3_EXECUTABLE} -m unittest discover
        -s ${CMAKE_CURRENT_SOURCE_DIR}/tests/python -p "test_guidance.py" -v)
    add_test(NAME python_reader COMMAND ${CMAKE_COMMAND} -E env
        TRAJECTORY_BRIDGE=$<TARGET_FILE:test_bridge>
        TRAJECTORY_CLI=$<TARGET_FILE:cli>
        ${Python3_EXECUTABLE} -m unittest discover
        -s ${CMAKE_CURRENT_SOURCE_DIR}/tests/python -p "test_reader.py" -v)

    add_test(NAME python_mission COMMAND ${CMAKE_COMMAND} -E env
        TRAJECTORY_BRIDGE=$<TARGET_FILE:test_bridge>
        TRAJECTORY_CLI=$<TARGET_FILE:cli>
        ${Python3_EXECUTABLE} -m unittest discover
        -s ${CMAKE_CURRENT_SOURCE_DIR}/tests/python -p "test_mission.py" -v)

    add_test(NAME python_state COMMAND ${CMAKE_COMMAND} -E env
        TRAJECTORY_BRIDGE=$<TARGET_FILE:test_bridge>
        TRAJECTORY_CLI=$<TARGET_FILE:cli>
        ${Python3_EXECUTABLE} -m unittest discover
        -s ${CMAKE_CURRENT_SOURCE_DIR}/tests/python -p "test_state.py" -v)

    add_test(NAME python_config COMMAND ${CMAKE_COMMAND} -E env
        TRAJECTORY_BRIDGE=$<TARGET_FILE:test_bridge>
        TRAJECTORY_CLI=$<TARGET_FILE:cli>
        ${Python3_EXECUTABLE} -m unittest discover
        -s ${CMAKE_CURRENT_SOURCE_DIR}/tests/python -p "test_config.py" -v)
endif()
