# SITL — виртуальный дирижабль (только хостовая сборка).
add_executable(blimp_sim
    sitl/main.cpp
    sitl/manual_loop.cpp
    physics/physics.cpp
)
target_include_directories(blimp_sim PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(blimp_sim PRIVATE mavlink_c blimp_core)
target_compile_options(blimp_sim PRIVATE -Wall)
