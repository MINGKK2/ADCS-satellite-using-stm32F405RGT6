#include "cfe_sb.h"
#include "cfe_tbl_filedef.h"
#include "mission_interface.h"
#include "sch_lab_tbl.h"


SCH_LAB_ScheduleTable_t SCH_TBL_Structure = {
    /*
     * 100 tick mỗi giây.
     *
     * PacketRate = 10:
     *     100 / 10 = 10 Hz
     *
     * PacketRate = 100:
     *     100 / 100 = 1 Hz
     */
    .TickRate = 100,

    .Config = {/*
                * UART_APP_WAKEUP_MID - 10 Hz.
                */
               {CFE_SB_MSGID_WRAP_VALUE(UART_APP_WAKEUP_MID), 1, 0},

               /*
                * WIFI_TO_WAKEUP_MID - 1 Hz.
                */
               {CFE_SB_MSGID_WRAP_VALUE(WIFI_TO_WAKEUP_MID), 10, 0},

               /*
                * Kết thúc các entry đang dùng.
                */
               {CFE_SB_MSGID_RESERVED, 0, 0}}};

CFE_TBL_FILEDEF(
     SCH_TBL_Structure, 
     SCH_LAB.Schedule, 
     Schedule Lab MsgID Table, 
     sch_lab_table.tbl)
