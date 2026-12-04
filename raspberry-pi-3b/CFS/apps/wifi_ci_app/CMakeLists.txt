project(CFE_WIFI_CI_APP C)

set(APP_SRC_FILES
    fsw/src/wifi_ci_app.c
)

add_cfe_app(
    wifi_ci_app
    ${APP_SRC_FILES}
)

target_include_directories(
    wifi_ci_app
    PUBLIC
    fsw/inc
    ${CMAKE_CURRENT_SOURCE_DIR}/../mission_interface
    ${CMAKE_CURRENT_SOURCE_DIR}/../cam_app/fsw/inc
)
