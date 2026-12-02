add_library(module STATIC module.cpp)
target_compile_features(module PUBLIC cxx_std_17)
target_include_directories(module PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(module PUBLIC mission state)
