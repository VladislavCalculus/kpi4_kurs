add_library(config STATIC host_config.cpp)
target_compile_features(config PUBLIC cxx_std_17)
target_include_directories(config PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(config PUBLIC state)
