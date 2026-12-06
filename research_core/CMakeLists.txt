cmake_minimum_required(VERSION 3.20)
project(aerospace_environment_research LANGUAGES CXX)

include(CTest)

add_library(environment_research STATIC
    src/atmosphere.cpp
    src/wind_field.cpp
)
target_include_directories(environment_research PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_features(environment_research PUBLIC cxx_std_17)
set_target_properties(environment_research PROPERTIES CXX_EXTENSIONS OFF)

if(MSVC)
    target_compile_options(environment_research PRIVATE /W4 /permissive-)
else()
    target_compile_options(environment_research PRIVATE -Wall -Wextra -Wpedantic -Wconversion -Wshadow)
endif()

add_executable(environment_tests tests/environment_tests.cpp)
target_link_libraries(environment_tests PRIVATE environment_research)
if(BUILD_TESTING)
    add_test(NAME environment_tests COMMAND environment_tests)
endif()
