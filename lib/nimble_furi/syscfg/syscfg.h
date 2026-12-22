#pragma once

/* Overrides on top of upstream's generated config, which guards every value with #ifndef. */

/* The companion link plus one central link. */
#define MYNEWT_VAL_BLE_MAX_CONNECTIONS (2)
#define MYNEWT_VAL_BLE_WHITELIST       (0)
#define MYNEWT_VAL_BLE_HCI_VS          (1)

/* NimBLE adds COC_MAX_NUM to the channel pool itself. Two receive buffers per
 * channel: l2cap_coc.c sizes its pool for them. */
#define MYNEWT_VAL_BLE_L2CAP_COC_MAX_NUM        (2)
#define MYNEWT_VAL_BLE_L2CAP_COC_SDU_BUFF_COUNT (2)
/* Per link ATT, SIG, SM and up to 4 fixed CIDs (l2cap_fixed.c) */
#define MYNEWT_VAL_BLE_L2CAP_MAX_CHANS          (7 * MYNEWT_VAL_BLE_MAX_CONNECTIONS)

#define MYNEWT_VAL_BLE_ATT_SVR_READ_MULT    (0)
#define MYNEWT_VAL_BLE_ATT_SVR_SIGNED_WRITE (0)

/* GATT client procedures nothing in the glue calls. */
#define MYNEWT_VAL_BLE_GATT_DISC_CHR_UUID   (0)
#define MYNEWT_VAL_BLE_GATT_DISC_SVC_UUID   (0)
#define MYNEWT_VAL_BLE_GATT_FIND_INC_SVCS   (0)
#define MYNEWT_VAL_BLE_GATT_NOTIFY_MULTIPLE (0)
#define MYNEWT_VAL_BLE_GATT_READ_LONG       (0)
#define MYNEWT_VAL_BLE_GATT_READ_MULT       (0)
#define MYNEWT_VAL_BLE_GATT_READ_MULT_VAR   (0)
#define MYNEWT_VAL_BLE_GATT_READ_UUID       (0)
#define MYNEWT_VAL_BLE_GATT_SIGNED_WRITE    (0)
#define MYNEWT_VAL_BLE_GATT_WRITE_LONG      (0)
#define MYNEWT_VAL_BLE_GATT_WRITE_RELIABLE  (0)

/* Pair like the stock stack: PIN on screen, bonded, SC allowed. */
#define MYNEWT_VAL_BLE_SM_BONDING        (1)
#define MYNEWT_VAL_BLE_SM_MITM           (1)
#define MYNEWT_VAL_BLE_SM_IO_CAP         (BLE_HS_IO_DISPLAY_ONLY)
#define MYNEWT_VAL_BLE_SM_OUR_KEY_DIST   (3)
#define MYNEWT_VAL_BLE_SM_THEIR_KEY_DIST (3)
#define MYNEWT_VAL_BLE_SM_SC             (1)

/* msys_pool.c registers the pool from SRAM2 instead. */
#define MYNEWT_VAL_MSYS_1_BLOCK_COUNT (0)

/* The HCILayer controller has no ISO. */
#define MYNEWT_VAL_BLE_TRANSPORT_EVT_COUNT         (8)
#define MYNEWT_VAL_BLE_TRANSPORT_ISO_COUNT         (0)
#define MYNEWT_VAL_BLE_TRANSPORT_ISO_FROM_HS_COUNT (0)
#define MYNEWT_VAL_BLE_TRANSPORT_ISO_FROM_LL_COUNT (0)

#include "../../nimble/porting/examples/linux/include/syscfg/syscfg.h"
