add_library(kpi4_module STATIC module.cpp)
target_compile_features(kpi4_module PUBLIC cxx_std_17)
target_include_directories(kpi4_module PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(kpi4_module PUBLIC kpi4_mission kpi4_state)
