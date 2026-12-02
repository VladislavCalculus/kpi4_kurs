add_library(state STATIC mavlink_provider.cpp validator.cpp)
target_compile_features(state PUBLIC cxx_std_17)
target_include_directories(state PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(state PUBLIC protocol)

add_library(simulated_state STATIC simulated_provider.cpp)
target_compile_features(simulated_state PUBLIC cxx_std_17)
target_include_directories(simulated_state PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(simulated_state PUBLIC state)
