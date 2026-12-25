cmake_minimum_required(VERSION 3.22)

set(CMAKE_PROJECT_NAME vblink)
project(${CMAKE_PROJECT_NAME} LANGUAGES C CXX ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Keep debug information and fit the executable into bank 1 in dual-bank mode.
add_compile_options($<$<CONFIG:Debug>:-Os>)

add_executable(${CMAKE_PROJECT_NAME})
add_subdirectory(cmake/stm32cubemx)
add_subdirectory(Drivers/libcxxcanard)

target_compile_definitions(stm32cubemx INTERFACE STM32G STM32G4)
target_link_libraries(libcxxcanard PUBLIC stm32cubemx)
target_sources(${CMAKE_PROJECT_NAME} PRIVATE app/app.cpp app/usb_serial.cpp)
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    app
    Drivers/libvoltbro
    Drivers/libcxxcanard
    Drivers/libcxxcanard/libs
)
target_link_libraries(${CMAKE_PROJECT_NAME} stm32cubemx libcxxcanard)

include(Drivers/libcxxcanard/examples/cyphal_types.cmake)
cyphal_add_dsdl_types(${CMAKE_PROJECT_NAME}
    TYPE_REPOS
        "${CMAKE_CURRENT_SOURCE_DIR}/Drivers/cyphal_types/public_regulated_data_types"
        "${CMAKE_CURRENT_SOURCE_DIR}/Drivers/cyphal_types/voltbro"
)

# Keep the image inside bank 1 of the STM32G474RBT3.
target_link_options(${CMAKE_PROJECT_NAME} PRIVATE "LINKER:-T,${CMAKE_CURRENT_SOURCE_DIR}/cmake/flash-limit.ld")
set_property(TARGET ${CMAKE_PROJECT_NAME} APPEND PROPERTY LINK_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/cmake/flash-limit.ld"
)
add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${CMAKE_PROJECT_NAME}> ${CMAKE_PROJECT_NAME}.hex
    BYPRODUCTS ${CMAKE_PROJECT_NAME}.hex
    VERBATIM
)
