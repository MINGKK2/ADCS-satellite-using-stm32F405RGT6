project(CFE_WIFI_TO_APP C)

set(APP_SRC_FILES
    fsw/src/wifi_to_app.c
)

add_cfe_app(
    wifi_to_app
    ${APP_SRC_FILES}
)

target_include_directories(
    wifi_to_app
    PUBLIC
    fsw/inc
    ${CMAKE_CURRENT_SOURCE_DIR}/../mission_interface
)

find_package(OpenSSL REQUIRED COMPONENTS Crypto)
target_link_libraries(wifi_to_app OpenSSL::Crypto)
