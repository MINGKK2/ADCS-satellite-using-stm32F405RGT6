project(CFE_UART_APP C)

set(APP_SRC_FILES
    fsw/src/uart_app.c
    fsw/src/uart_app_serial.c
)

add_cfe_app(
    uart_app
    ${APP_SRC_FILES}
)

target_include_directories(
    uart_app
    PUBLIC
    fsw/inc
    ${CMAKE_CURRENT_SOURCE_DIR}/../mission_interface
)