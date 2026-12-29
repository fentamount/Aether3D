add_library(engine_core STATIC src/TouchInput.cpp)
target_include_directories(engine_core PUBLIC include)
target_link_libraries(engine_core PUBLIC glm::glm)
target_compile_features(engine_core PUBLIC cxx_std_20)
