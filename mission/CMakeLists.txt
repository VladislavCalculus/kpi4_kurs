add_library(mission STATIC plan_store.cpp route_follower.cpp)
target_compile_features(mission PUBLIC cxx_std_17)
target_include_directories(mission PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(mission PUBLIC protocol)
