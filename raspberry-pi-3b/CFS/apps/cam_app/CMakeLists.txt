project(CAM_APP C)

set(APP_SRC_FILES
    fsw/src/cam_app.c
    fsw/src/cam_app_cmds.c
    fsw/src/cam_packetizer.c
)

add_cfe_app(cam_app ${APP_SRC_FILES})

target_include_directories(cam_app PUBLIC fsw/inc)

target_include_directories(cam_app PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/../mission_interface
)
