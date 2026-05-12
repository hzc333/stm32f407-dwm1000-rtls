#include <string.h>
#include <stdio.h>

#include "deca_device_api.h"
#include "deca_regs.h"
#include "dwm1000.h"
#include "node_config.h"
#include "rtls_matrix.h"
#include "rtls_schedule.h"
#include "usart.h"

#define RNG_DELAY_MS RTLS_INITIATOR_POLL_INTERVAL_MS

static dwt_config_t config = {
    2,
    DWT_PRF_64M,
    DWT_PLEN_1024,
    DWT_PAC32,
    9,
    9,
    1,
    DWT_BR_110K,
    DWT_PHRMODE_STD,
    (1025 + 64 - 32)
};

#define TX_ANT_DLY RTLS_LOCAL_TX_ANT_DLY
#define RX_ANT_DLY RTLS_LOCAL_RX_ANT_DLY

#define ALL_MSG_COMMON_LEN 10
#define ALL_MSG_SN_IDX 2
#define FINAL_MSG_POLL_TX_TS_IDX 10
#define FINAL_MSG_RESP_RX_TS_IDX 14
#define FINAL_MSG_FINAL_TX_TS_IDX 18

#define RX_BUF_LEN RTLS_MATRIX_FRAME_LEN_MAX

#define UUS_TO_DWT_TIME 65536
#define POLL_TX_TO_RESP_RX_DLY_UUS 150
#define RESP_RX_TO_FINAL_TX_DLY_UUS 3100
#define RESP_RX_TIMEOUT_UUS 2700
#define RTLS_MATRIX_RX_TIMEOUT_UUS 20000
#define RTLS_MATRIX_RX_RETRIES 3
#define PRE_TIMEOUT 8

#if RTLS_LOCAL_ANCHOR_INDEX < 0 || RTLS_LOCAL_ANCHOR_INDEX >= NUM_ANCHORS
#error "RTLS_LOCAL_ANCHOR_INDEX out of range"
#endif

typedef unsigned long long uint64;

static const uint16 anchor_short_addrs[NUM_ANCHORS] = ANCHOR_SHORT_ADDR_LIST;
static const uint16 tag_short_addrs[NUM_TAGS] = TAG_SHORT_ADDR_LIST;

static uint8 tx_poll_msg[] = {0x41, 0x88, 0, PAN_ID_BYTE0, PAN_ID_BYTE1, 0, 0, 0, 0, MSG_TYPE_POLL, 0, 0};
static uint8 rx_resp_msg[] = {0x41, 0x88, 0, PAN_ID_BYTE0, PAN_ID_BYTE1, 0, 0, 0, 0, MSG_TYPE_RESP, 0x02, 0, 0, 0, 0};
static uint8 tx_final_msg[] = {0x41, 0x88, 0, PAN_ID_BYTE0, PAN_ID_BYTE1, 0, 0, 0, 0, MSG_TYPE_FINAL, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
static uint8 tx_matrix_msg[RTLS_MATRIX_FRAME_LEN_MAX];

static uint8 frame_seq_nb = 0;
static uint8 rx_buffer[RX_BUF_LEN];
static uint32 status_reg = 0;
static uint64 poll_tx_ts;
static uint64 resp_rx_ts;
static uint64 final_tx_ts;
static char rtls_anchor_str[64];

static uint64 get_tx_timestamp_u64(void);
static uint64 get_rx_timestamp_u64(void);
static void final_msg_set_ts(uint8 *ts_field, uint64 ts);
static void write_short_addr(uint8 *frame, int idx, uint16 addr);
static void broadcast_rtls_matrix(void);

static void write_short_addr(uint8 *frame, int idx, uint16 addr)
{
    frame[idx] = SHORT_ADDR_BYTE0(addr);
    frame[idx + 1] = SHORT_ADDR_BYTE1(addr);
}

static void broadcast_rtls_matrix(void)
{
    uint16 frame_len;

    if (!rtls_matrix_should_broadcast())
    {
        return;
    }

    frame_len = rtls_matrix_build_broadcast(tx_matrix_msg, frame_seq_nb, RTLS_LOCAL_ANCHOR_ADDR);
    dwt_writetxdata(frame_len, tx_matrix_msg, 0);
    dwt_writetxfctrl(frame_len, 0, 0);

    if (dwt_starttx(DWT_START_TX_IMMEDIATE) == DWT_SUCCESS)
    {
        while (!(dwt_read32bitreg(SYS_STATUS_ID) & SYS_STATUS_TXFRS))
        { }

        dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS);
        frame_seq_nb++;
    }
}

int ds_twr_anchor_example_application_entry(void)
{
    int remote_target_slot = -1;
    const uint16 local_anchor_addr = RTLS_LOCAL_ANCHOR_ADDR;
    rtls_target_t current_target;

    current_target.slot = -1;
    current_target.is_tag = 0;
    current_target.index = -1;

    remote_target_slot = rtls_schedule_next_initiator_target(
        RTLS_LOCAL_ANCHOR_INDEX,
        RTLS_LOCAL_ANCHOR_INDEX,
        NUM_ANCHORS,
        RTLS_ENABLE_TAG_NODES,
        NUM_TAGS,
        RTLS_TAG_POLL_MASK,
        &current_target
    );

    reset_DW1000();
    spi_set_rate_low();

    if (dwt_initialise(DWT_LOADUCODE) == DWT_ERROR)
    {
        UART_Print("Init Fail\r\n");
        while (1)
        { }
    }

    UART_Print("Init Success\r\n");
    spi_set_rate_high();

    dwt_configure(&config);
    dwt_setrxantennadelay(RX_ANT_DLY);
    dwt_settxantennadelay(TX_ANT_DLY);
    dwt_setrxaftertxdelay(POLL_TX_TO_RESP_RX_DLY_UUS);
    dwt_setrxtimeout(RESP_RX_TIMEOUT_UUS);
    dwt_setpreambledetecttimeout(PRE_TIMEOUT);
    rtls_matrix_init();
    rtls_matrix_set_local_anchor(RTLS_LOCAL_ANCHOR_INDEX);

    while (1)
    {
        uint16 remote_addr;
        int remote_index;
        int remote_is_tag;

        rtls_matrix_check_timeout();

        if (remote_target_slot < 0)
        {
            HAL_Delay(RNG_DELAY_MS);
            continue;
        }

        remote_is_tag = current_target.is_tag;
        remote_index = current_target.index;
        remote_addr = remote_is_tag ? tag_short_addrs[remote_index] : anchor_short_addrs[remote_index];

        write_short_addr(tx_poll_msg, MSG_DEST_ADDR_IDX, remote_addr);
        write_short_addr(tx_poll_msg, MSG_SRC_ADDR_IDX, local_anchor_addr);
        write_short_addr(rx_resp_msg, MSG_DEST_ADDR_IDX, local_anchor_addr);
        write_short_addr(rx_resp_msg, MSG_SRC_ADDR_IDX, remote_addr);
        write_short_addr(tx_final_msg, MSG_DEST_ADDR_IDX, remote_addr);
        write_short_addr(tx_final_msg, MSG_SRC_ADDR_IDX, local_anchor_addr);

        tx_poll_msg[ALL_MSG_SN_IDX] = frame_seq_nb;
        dwt_writetxdata(sizeof(tx_poll_msg), tx_poll_msg, 0);
        dwt_writetxfctrl(sizeof(tx_poll_msg), 0, 1);
        dwt_starttx(DWT_START_TX_IMMEDIATE | DWT_RESPONSE_EXPECTED);

        while (!((status_reg = dwt_read32bitreg(SYS_STATUS_ID)) &
                 (SYS_STATUS_RXFCG | SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR)))
        { }

        frame_seq_nb++;

        if (status_reg & SYS_STATUS_RXFCG)
        {
            uint32 frame_len;

            dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG | SYS_STATUS_TXFRS);

            frame_len = dwt_read32bitreg(RX_FINFO_ID) & RX_FINFO_RXFLEN_MASK;
            if (frame_len <= RX_BUF_LEN)
            {
                dwt_readrxdata(rx_buffer, frame_len, 0);
            }

            rx_buffer[ALL_MSG_SN_IDX] = 0;
            if (memcmp(rx_buffer, rx_resp_msg, ALL_MSG_COMMON_LEN) == 0)
            {
                uint32 final_tx_time;
                int ret;

                poll_tx_ts = get_tx_timestamp_u64();
                resp_rx_ts = get_rx_timestamp_u64();

                final_tx_time = (resp_rx_ts + (RESP_RX_TO_FINAL_TX_DLY_UUS * UUS_TO_DWT_TIME)) >> 8;
                dwt_setdelayedtrxtime(final_tx_time);

                final_tx_ts = (((uint64)(final_tx_time & 0xFFFFFFFEUL)) << 8) + TX_ANT_DLY;

                final_msg_set_ts(&tx_final_msg[FINAL_MSG_POLL_TX_TS_IDX], poll_tx_ts);
                final_msg_set_ts(&tx_final_msg[FINAL_MSG_RESP_RX_TS_IDX], resp_rx_ts);
                final_msg_set_ts(&tx_final_msg[FINAL_MSG_FINAL_TX_TS_IDX], final_tx_ts);

                tx_final_msg[ALL_MSG_SN_IDX] = frame_seq_nb;
                dwt_writetxdata(sizeof(tx_final_msg), tx_final_msg, 0);
                dwt_writetxfctrl(sizeof(tx_final_msg), 0, 1);
                ret = dwt_starttx(DWT_START_TX_DELAYED);

                if (ret == DWT_SUCCESS)
                {
                    uint32 rx_status;
                    uint32 frame_len_rx;
                    int matrix_rx_try;
                    int matrix_rx_ok = 0;

                    while (!(dwt_read32bitreg(SYS_STATUS_ID) & SYS_STATUS_TXFRS))
                    { }

                    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS);
                    frame_seq_nb++;

                    dwt_setrxtimeout(RTLS_MATRIX_RX_TIMEOUT_UUS);
                    dwt_rxenable(DWT_START_RX_IMMEDIATE);

                    sprintf(
                        rtls_anchor_str,
                        remote_is_tag ? "RTLSI A%d->T%d\r\n" : "RTLSI A%d->A%d\r\n",
                        RTLS_LOCAL_ANCHOR_INDEX,
                        remote_index
                    );
                    UART_Print(rtls_anchor_str);

                    for (matrix_rx_try = 0; matrix_rx_try < RTLS_MATRIX_RX_RETRIES && !matrix_rx_ok; matrix_rx_try++)
                    {
                        while (!((rx_status = dwt_read32bitreg(SYS_STATUS_ID)) &
                                 (SYS_STATUS_RXFCG | SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR)))
                        { }

                        if (rx_status & SYS_STATUS_RXFCG)
                        {
                            dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG);
                            frame_len_rx = dwt_read32bitreg(RX_FINFO_ID) & RX_FINFO_RXFL_MASK_1023;
                            if (frame_len_rx <= RX_BUF_LEN)
                            {
                                dwt_readrxdata(rx_buffer, frame_len_rx, 0);
                                if ((rx_buffer[MSG_FUNCTION_CODE_IDX] == RTLS_MSG_MATRIX) &&
                                    (((uint16)rx_buffer[MSG_DEST_ADDR_IDX] |
                                      ((uint16)rx_buffer[MSG_DEST_ADDR_IDX + 1] << 8)) == RTLS_BROADCAST_ADDR))
                                {
                                    if (rtls_matrix_process_broadcast(rx_buffer, (uint16)frame_len_rx) == 0)
                                    {
                                        UART_Print("[RTLS] matrix rx\r\n");
                                        rtls_matrix_output();
                                        broadcast_rtls_matrix();
                                        matrix_rx_ok = 1;
                                    }
                                }
                            }
                        }

                        if (!matrix_rx_ok)
                        {
                            dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);
                            dwt_rxreset();

                            if (matrix_rx_try + 1 < RTLS_MATRIX_RX_RETRIES)
                            {
                                dwt_setrxtimeout(RTLS_MATRIX_RX_TIMEOUT_UUS);
                                dwt_rxenable(DWT_START_RX_IMMEDIATE);
                            }
                        }
                    }
                }
            }
        }
        else
        {
            dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);
            dwt_rxreset();
        }

        dwt_setrxtimeout(RESP_RX_TIMEOUT_UUS);
        remote_target_slot = rtls_schedule_next_initiator_target(
            RTLS_LOCAL_ANCHOR_INDEX,
            remote_target_slot,
            NUM_ANCHORS,
            RTLS_ENABLE_TAG_NODES,
            NUM_TAGS,
            RTLS_TAG_POLL_MASK,
            &current_target
        );
        HAL_Delay(RNG_DELAY_MS);
    }
}

static uint64 get_tx_timestamp_u64(void)
{
    uint8 ts_tab[5];
    uint64 ts = 0;
    int i;

    dwt_readtxtimestamp(ts_tab);
    for (i = 4; i >= 0; i--)
    {
        ts <<= 8;
        ts |= ts_tab[i];
    }
    return ts;
}

static uint64 get_rx_timestamp_u64(void)
{
    uint8 ts_tab[5];
    uint64 ts = 0;
    int i;

    dwt_readrxtimestamp(ts_tab);
    for (i = 4; i >= 0; i--)
    {
        ts <<= 8;
        ts |= ts_tab[i];
    }
    return ts;
}

static void final_msg_set_ts(uint8 *ts_field, uint64 ts)
{
    int i;

    for (i = 0; i < 4; i++)
    {
        ts_field[i] = (uint8)ts;
        ts >>= 8;
    }
}
