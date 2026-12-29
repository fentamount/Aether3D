add_library(engine_ui STATIC src/ThumbZone.cpp)
target_include_directories(engine_ui PUBLIC include)
target_link_libraries(engine_ui PUBLIC glm::glm)
target_compile_features(engine_ui PUBLIC cxx_std_20)
