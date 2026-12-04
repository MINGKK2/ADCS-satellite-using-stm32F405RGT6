function (generate_cfs_startup_script CFS_INSTALL_DIR)
    set (STARTUP_FILE "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/${CFS_INSTALL_DIR}/cfe_es_startup.scr")

    # These apps should always be present
    file (WRITE ${STARTUP_FILE}
        "CFE_LIB, cfe_assert,  CFE_Assert_LibInit, ASSERT_LIB,    0,   0,     0x0, 0;\n"
        "CFE_APP, sch_lab,     SCH_LAB_AppMain,    SCH_LAB,      35,   32768, 0x0, 0;\n"
        "CFE_APP, uart_app,    UART_APP_Main,      UART_APP,     50,   32768, 0x0, 0;\n"
        "CFE_APP, wifi_ci_app, WIFI_CI_Main,       WIFI_CI_APP,  55,   32768, 0x0, 0;\n"
        "CFE_APP, wifi_to_app, WIFI_TO_Main,       WIFI_TO_APP,  60,   32768, 0x0, 0;\n"
	"CFE_APP, cam_app,     CAM_APP_Main,       CAM_APP,      65,   32768, 0x0, 0;\n"
    )

    # the rest of the apps can vary by config
    set(CFS_APP_STARTUP_ORDER lc cf ds fm hk hs mm sc md cs sbn)
    foreach(APP ${CFS_APP_STARTUP_ORDER})
        list(FIND ARGN ${APP} SHOULD_START)
        if (SHOULD_START GREATER -1)
            string(TOUPPER "${APP}" APP_UPPER)
            file (APPEND ${STARTUP_FILE}
                "CFE_APP, ${APP},  ${APP_UPPER}_AppMain, ${APP_UPPER}, 70,  131072, 0x0, 0;\n"
            )
        endif()
    endforeach()

endfunction(generate_cfs_startup_script)

