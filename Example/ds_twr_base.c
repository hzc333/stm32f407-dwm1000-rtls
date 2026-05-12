/*! ----------------------------------------------------------------------------
 *  @file    main.c
 *  @brief   Double-sided two-way ranging (DS TWR) responder example code
 *
 *           This is a simple code example which acts as the responder in a DS TWR distance measurement exchange. This application waits for a "poll"
 *           message (recording the RX time-stamp of the poll) expected from the "DS TWR initiator" example code (companion to this application), and
 *           then sends a "response" message recording its TX time-stamp, after which it waits for a "final" message from the initiator to complete
 *           the exchange. The final message contains the remote initiator's time-stamps of poll TX, response RX and final TX. With this data and the
 *           local time-stamps, (of poll RX, response TX and final RX), this example application works out a value for the time-of-flight over-the-air
 *           and, thus, the estimated distance between the two devices, which it writes to the LCD.
 *
 * @attention
 *
 * Copyright 2015 (c) Decawave Ltd, Dublin, Ireland.
 *
 * All rights reserved.
 *
 * @author Decawave
 */
#include <stdio.h>
#include <string.h>
#include <math.h>

#include "main.h"
#include "deca_device_api.h"
#include "deca_regs.h"
#include "dwm1000.h"
#include <stdio.h>
#include "usart.h"
#include "node_config.h"
#include "rtls_matrix.h"
#include "rtls_schedule.h"
/* Example application name and version to display on LCD screen. */
#define APP_NAME "DS TWR RESP v1.2"

/* Default communication configuration. We use here EVK1000's default mode (mode 3). */
static dwt_config_t config = {
    2,               /* Channel number. */
    DWT_PRF_64M,     /* Pulse repetition frequency. */
    DWT_PLEN_1024,   /* Preamble length. Used in TX only. */
    DWT_PAC32,       /* Preamble acquisition chunk size. Used in RX only. */
    9,               /* TX preamble code. Used in TX only. */
    9,               /* RX preamble code. Used in RX only. */
    1,               /* 0 to use standard SFD, 1 to use non-standard SFD. */
    DWT_BR_110K,     /* Data rate. */
    DWT_PHRMODE_STD, /* PHY header mode. */
    (1025 + 64 - 32) /* SFD timeout (preamble length + 1 + SFD length - PAC size). Used in RX only. */
};

/* Default antenna delay values for 64 MHz PRF. See NOTE 1 below. */
#define TX_ANT_DLY RTLS_LOCAL_TX_ANT_DLY
#define RX_ANT_DLY RTLS_LOCAL_RX_ANT_DLY

/* Frames used in the ranging process. See NOTE 2 below. */
static uint8 tx_resp_msg[] = {0x41, 0x88, 0, PAN_ID_BYTE0, PAN_ID_BYTE1,
                              0, 0,
                              SHORT_ADDR_BYTE0(RESPONDER_SHORT_ADDR), SHORT_ADDR_BYTE1(RESPONDER_SHORT_ADDR),
                              MSG_TYPE_RESP, 0x02, 0, 0, 0, 0};
static uint8 tx_poll_msg[] = {0x41, 0x88, 0, PAN_ID_BYTE0, PAN_ID_BYTE1,
                              0, 0,
                              SHORT_ADDR_BYTE0(RESPONDER_SHORT_ADDR), SHORT_ADDR_BYTE1(RESPONDER_SHORT_ADDR),
                              MSG_TYPE_POLL, 0, 0};
static uint8 rx_resp_msg[] = {0x41, 0x88, 0, PAN_ID_BYTE0, PAN_ID_BYTE1,
                              SHORT_ADDR_BYTE0(RESPONDER_SHORT_ADDR), SHORT_ADDR_BYTE1(RESPONDER_SHORT_ADDR),
                              0, 0,
                              MSG_TYPE_RESP, 0x02, 0, 0, 0, 0};
static uint8 tx_final_msg[] = {0x41, 0x88, 0, PAN_ID_BYTE0, PAN_ID_BYTE1,
                               0, 0,
                               SHORT_ADDR_BYTE0(RESPONDER_SHORT_ADDR), SHORT_ADDR_BYTE1(RESPONDER_SHORT_ADDR),
                               MSG_TYPE_FINAL, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
static uint8 tx_matrix_msg[RTLS_MATRIX_FRAME_LEN_MAX];
/* Length of the common part of the message (up to and including the function code, see NOTE 2 below). */
#define ALL_MSG_COMMON_LEN 10
/* Index to access some of the fields in the frames involved in the process. */
#define ALL_MSG_SN_IDX 2
#define FINAL_MSG_POLL_TX_TS_IDX 10
#define FINAL_MSG_RESP_RX_TS_IDX 14
#define FINAL_MSG_FINAL_TX_TS_IDX 18
#define FINAL_MSG_TS_LEN 4
/* Frame sequence number, incremented after each transmission. */
static uint8 frame_seq_nb = 0;

/* Buffer to store received messages.
 * Its size is adjusted to longest frame that this example code is supposed to handle. */
#define RX_BUF_LEN RTLS_MATRIX_FRAME_LEN_MAX
static uint8 rx_buffer[RX_BUF_LEN];

/* Hold copy of status register state here for reference so that it can be examined at a debug breakpoint. */
static uint32 status_reg = 0;

/* UWB microsecond (uus) to device time unit (dtu, around 15.65 ps) conversion factor.
 * 1 uus = 512 / 499.2 祍 and 1 祍 = 499.2 * 128 dtu. */
#define UUS_TO_DWT_TIME 65536

/* Delay between frames, in UWB microseconds. See NOTE 4 below. */
/* Responder-side helper uses these initiator timings when it polls Tag. */
#define POLL_TX_TO_RESP_RX_DLY_UUS 150
#define RESP_RX_TO_FINAL_TX_DLY_UUS 3100
#define RESP_RX_TIMEOUT_UUS 2700
/* This is the delay from Frame RX timestamp to TX reply timestamp used for calculating/setting the DW1000's delayed TX function. This includes the
 * frame length of approximately 2.46 ms with above configuration. */
#define POLL_RX_TO_RESP_TX_DLY_UUS 2600
/* This is the delay from the end of the frame transmission to the enable of the receiver, as programmed for the DW1000's wait for response feature. */
#define RESP_TX_TO_FINAL_RX_DLY_UUS 500
/* Receive final timeout. See NOTE 5 below. */
#define FINAL_RX_TIMEOUT_UUS 3300
/* Preamble timeout, in multiple of PAC size. See NOTE 6 below. */
#define PRE_TIMEOUT 8

/* Timestamps of frames transmission/reception.
 * As they are 40-bit wide, we need to define a 64-bit int type to handle them. */
typedef signed long long int64;
typedef unsigned long long uint64;
static uint64 poll_rx_ts;
static uint64 resp_tx_ts;
static uint64 final_rx_ts;
static uint64 poll_tx_ts;
static uint64 resp_rx_ts;
static uint64 final_tx_ts;
static uint32 next_tag_poll_due_ms;
static int next_tag_poll_index = -1;
static uint32 next_anchor_poll_due_ms;
static int next_anchor_poll_slot = -1;

/* Speed of light in air, in metres per second. */
#define SPEED_OF_LIGHT 299702547

/* Hold copies of computed time of flight and distance here for reference so that it can be examined at a debug breakpoint. */
static double tof;
static double distance;

/* String used to display measured distance/position info on UART. */
static char dist_str[32] = {0};
#if RTLS_ENABLE_POSITION
#if NUM_TAGS != NUM_ANCHORS
#error "NUM_TAGS must match NUM_ANCHORS for multilateration"
#endif
#if POSITION_MODE == POS_MODE_3D
#if NUM_ANCHORS < 4
#error "3D solver requires at least 4 anchors"
#endif
#elif POSITION_MODE == POS_MODE_2D
#if NUM_ANCHORS < 3
#error "2D solver requires at least 3 anchors"
#endif
#else
#error "Unsupported POSITION_MODE"
#endif
#endif

static const uint16 tag_short_addrs[NUM_TAGS] = TAG_SHORT_ADDR_LIST;
static const uint16 anchor_short_addrs[NUM_ANCHORS] = ANCHOR_SHORT_ADDR_LIST;
static double tag_distances[NUM_ANCHORS];
static uint8 tag_range_valid[NUM_ANCHORS];
static int local_anchor_index = -1;
#if RTLS_ENABLE_POSITION
typedef struct
{
    double x;
    double y;
    double z;
} anchor_point_t;
static const anchor_point_t anchor_positions[NUM_ANCHORS] = ANCHOR_POSITION_LIST;
#endif
/* Declaration of static functions. */
static uint64 get_tx_timestamp_u64(void);
static uint64 get_rx_timestamp_u64(void);
static void final_msg_set_ts(uint8 *ts_field, uint64 ts);
static void final_msg_get_ts(const uint8 *ts_field, uint32 *ts);
/* 从帧缓存读取16位短地址（小端序）。*/
static uint16 read_short_addr(const uint8 *frame, int idx);
/* 从帧缓存读取16位短地址（小端序）。*/
static void write_short_addr(uint8 *frame, int idx, uint16 addr);
/* 根据短地址返回已知标签的索引，未匹配则返回-1。*/
static int find_tag_index(uint16 short_addr);
static int find_anchor_index(uint16 short_addr);
static int next_enabled_tag_index(int current_idx);
static void poll_tag_once(int tag_index);
static void poll_anchor_once(int anchor_index);
/* 缓存该标签最新距离并快速刷新LCD显示。*/
static void update_tag_distance(int tag_index, double meters);
static void update_anchor_distance(int anchor_index, double meters);
static void broadcast_rtls_matrix(void);
static void broadcast_rtls_matrix_force(void);
static void broadcast_rtls_matrix_force_repeat(uint32 repeat_count, uint32 gap_ms);
static int is_owner_edge_result_for_gateway_retry(int source_anchor_index);
#if RTLS_ENABLE_POSITION
static double det3x3(double a11, double a12, double a13,
                     double a21, double a22, double a23,
                     double a31, double a32, double a33);
static int solve_position_2d(double *x, double *y, double fixed_z);
static int solve_position_3d(double *x, double *y, double *z);
#endif
static void try_output_position(void);

static uint16 read_short_addr(const uint8 *frame, int idx)
{
    return (uint16)frame[idx] | ((uint16)frame[idx + 1] << 8);
}

static void write_short_addr(uint8 *frame, int idx, uint16 addr)
{
    frame[idx] = SHORT_ADDR_BYTE0(addr);
    frame[idx + 1] = SHORT_ADDR_BYTE1(addr);
}

static void final_msg_set_ts(uint8 *ts_field, uint64 ts)
{
    int i;

    for (i = 0; i < FINAL_MSG_TS_LEN; i++)
    {
        ts_field[i] = (uint8)ts;
        ts >>= 8;
    }
}

static int find_tag_index(uint16 short_addr)
{
    int i;
    for (i = 0; i < NUM_TAGS; i++)
    {
        if (tag_short_addrs[i] == short_addr)
        {
            return i;
        }
    }
    return -1;
}

static int find_anchor_index(uint16 short_addr)
{
    int i;
    for (i = 0; i < NUM_ANCHORS; i++)
    {
        if (anchor_short_addrs[i] == short_addr)
        {
            return i;
        }
    }
    return -1;
}

static int next_enabled_tag_index(int current_idx)
{
    int idx;

#if !RTLS_ENABLE_TAG_NODES
    (void)current_idx;
    return -1;
#endif

    for (idx = 1; idx <= NUM_TAGS; idx++)
    {
        int candidate = (current_idx + idx) % NUM_TAGS;
        if ((RTLS_TAG_POLL_MASK & (1U << candidate)) != 0U)
        {
            return candidate;
        }
    }

    return -1;
}

static void update_tag_distance(int tag_index, double meters)
{
    tag_distances[tag_index] = meters;
    tag_range_valid[tag_index] = 1;
    rtls_matrix_update_tag_anchor(tag_index, meters);
    sprintf(dist_str, "TAG%d:%3.2fm\r\n", tag_index, meters);
    UART_Print(dist_str);
	
	  try_output_position();
}

static void update_anchor_distance(int anchor_index, double meters)
{
    if (local_anchor_index < 0)
    {
        return;
    }

    if (anchor_index < 0 || anchor_index >= NUM_ANCHORS)
    {
        return;
    }

    if (anchor_index == local_anchor_index)
    {
        return;
    }

    rtls_matrix_update_anchor_anchor(local_anchor_index, anchor_index, meters);
    sprintf(dist_str, "AA%d-%d:%3.2fm\r\n", local_anchor_index, anchor_index, meters);
    UART_Print(dist_str);
}

static void broadcast_rtls_matrix(void)
{
    uint16 frame_len;

    if (!rtls_matrix_should_broadcast())
    {
        return;
    }

    frame_len = rtls_matrix_build_broadcast(tx_matrix_msg, frame_seq_nb, RESPONDER_SHORT_ADDR);
    dwt_writetxdata(frame_len, tx_matrix_msg, 0);
    dwt_writetxfctrl(frame_len, 0, 0);

    if (dwt_starttx(DWT_START_TX_IMMEDIATE) == DWT_SUCCESS)
    {
        while (!(dwt_read32bitreg(SYS_STATUS_ID) & SYS_STATUS_TXFRS))
        { };

        dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS);
        frame_seq_nb++;
    }
}

static void broadcast_rtls_matrix_force(void)
{
    uint16 frame_len;

    frame_len = rtls_matrix_build_broadcast(tx_matrix_msg, frame_seq_nb, RESPONDER_SHORT_ADDR);
    dwt_forcetrxoff();
    dwt_writetxdata(frame_len, tx_matrix_msg, 0);
    dwt_writetxfctrl(frame_len, 0, 0);

    if (dwt_starttx(DWT_START_TX_IMMEDIATE) == DWT_SUCCESS)
    {
        while (!(dwt_read32bitreg(SYS_STATUS_ID) & SYS_STATUS_TXFRS))
        { };

        dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS);
        frame_seq_nb++;
    }
}

static void broadcast_rtls_matrix_force_repeat(uint32 repeat_count, uint32 gap_ms)
{
    uint32 i;

    for (i = 0; i < repeat_count; i++)
    {
        if (gap_ms > 0U)
        {
            HAL_Delay(gap_ms);
        }

        broadcast_rtls_matrix_force();
    }
}

static int is_owner_edge_result_for_gateway_retry(int source_anchor_index)
{
    if (source_anchor_index < 0 || source_anchor_index >= NUM_ANCHORS)
    {
        return 0;
    }

    if (local_anchor_index < 0 || local_anchor_index >= NUM_ANCHORS)
    {
        return 0;
    }

    if (source_anchor_index == RTLS_GATEWAY_ANCHOR_INDEX)
    {
        return 0;
    }

    /* 非网关边 i-j 的拥有者是较小编号节点 i。这里 local 作为较大编号侧收到测距结果。 */
    return (source_anchor_index < local_anchor_index) ? 1 : 0;
}

static void poll_tag_once(int tag_index)
{
    uint16 tag_addr;
    int ret;
    uint32 frame_len;

    if (tag_index < 0 || tag_index >= NUM_TAGS)
    {
        return;
    }

    tag_addr = tag_short_addrs[tag_index];

    write_short_addr(tx_poll_msg, MSG_DEST_ADDR_IDX, tag_addr);
    write_short_addr(tx_poll_msg, MSG_SRC_ADDR_IDX, RESPONDER_SHORT_ADDR);
    write_short_addr(rx_resp_msg, MSG_DEST_ADDR_IDX, RESPONDER_SHORT_ADDR);
    write_short_addr(rx_resp_msg, MSG_SRC_ADDR_IDX, tag_addr);
    write_short_addr(tx_final_msg, MSG_DEST_ADDR_IDX, tag_addr);
    write_short_addr(tx_final_msg, MSG_SRC_ADDR_IDX, RESPONDER_SHORT_ADDR);

    dwt_setrxaftertxdelay(POLL_TX_TO_RESP_RX_DLY_UUS);
    dwt_setrxtimeout(RESP_RX_TIMEOUT_UUS);

    tx_poll_msg[ALL_MSG_SN_IDX] = frame_seq_nb;
    dwt_writetxdata(sizeof(tx_poll_msg), tx_poll_msg, 0);
    dwt_writetxfctrl(sizeof(tx_poll_msg), 0, 1);
    dwt_starttx(DWT_START_TX_IMMEDIATE | DWT_RESPONSE_EXPECTED);

    while (!((status_reg = dwt_read32bitreg(SYS_STATUS_ID)) &
             (SYS_STATUS_RXFCG | SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR)))
    { }

    frame_seq_nb++;

    if (!(status_reg & SYS_STATUS_RXFCG))
    {
        dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);
        dwt_rxreset();
        return;
    }

    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG | SYS_STATUS_TXFRS);

    frame_len = dwt_read32bitreg(RX_FINFO_ID) & RX_FINFO_RXFLEN_MASK;
    if (frame_len <= RX_BUF_LEN)
    {
        dwt_readrxdata(rx_buffer, frame_len, 0);
    }

    rx_buffer[ALL_MSG_SN_IDX] = 0;
    if (memcmp(rx_buffer, rx_resp_msg, ALL_MSG_COMMON_LEN) != 0)
    {
        return;
    }

    poll_tx_ts = get_tx_timestamp_u64();
    resp_rx_ts = get_rx_timestamp_u64();

    {
        uint32 final_tx_time = (resp_rx_ts + (RESP_RX_TO_FINAL_TX_DLY_UUS * UUS_TO_DWT_TIME)) >> 8;
        final_tx_ts = (((uint64)(final_tx_time & 0xFFFFFFFEUL)) << 8) + TX_ANT_DLY;
        dwt_setdelayedtrxtime(final_tx_time);
        final_msg_set_ts(&tx_final_msg[FINAL_MSG_POLL_TX_TS_IDX], poll_tx_ts);
        final_msg_set_ts(&tx_final_msg[FINAL_MSG_RESP_RX_TS_IDX], resp_rx_ts);
        final_msg_set_ts(&tx_final_msg[FINAL_MSG_FINAL_TX_TS_IDX], final_tx_ts);
    }

    tx_final_msg[ALL_MSG_SN_IDX] = frame_seq_nb;
    dwt_writetxdata(sizeof(tx_final_msg), tx_final_msg, 0);
    dwt_writetxfctrl(sizeof(tx_final_msg), 0, 1);
    ret = dwt_starttx(DWT_START_TX_DELAYED);

    if (ret == DWT_SUCCESS)
    {
        while (!(dwt_read32bitreg(SYS_STATUS_ID) & SYS_STATUS_TXFRS))
        { }

        dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS);
        frame_seq_nb++;

        sprintf(dist_str, "RTLSR A%d->T%d\r\n", local_anchor_index, tag_index);
        UART_Print(dist_str);
    }
}

static void poll_anchor_once(int anchor_index)
{
    uint16 anchor_addr;
    int ret;
    uint32 frame_len;

    if (anchor_index < 0 || anchor_index >= NUM_ANCHORS)
    {
        return;
    }

    if (anchor_index == local_anchor_index)
    {
        return;
    }

    anchor_addr = anchor_short_addrs[anchor_index];

    write_short_addr(tx_poll_msg, MSG_DEST_ADDR_IDX, anchor_addr);
    write_short_addr(tx_poll_msg, MSG_SRC_ADDR_IDX, RESPONDER_SHORT_ADDR);
    write_short_addr(rx_resp_msg, MSG_DEST_ADDR_IDX, RESPONDER_SHORT_ADDR);
    write_short_addr(rx_resp_msg, MSG_SRC_ADDR_IDX, anchor_addr);
    write_short_addr(tx_final_msg, MSG_DEST_ADDR_IDX, anchor_addr);
    write_short_addr(tx_final_msg, MSG_SRC_ADDR_IDX, RESPONDER_SHORT_ADDR);

    dwt_setrxaftertxdelay(POLL_TX_TO_RESP_RX_DLY_UUS);
    dwt_setrxtimeout(RESP_RX_TIMEOUT_UUS);

    tx_poll_msg[ALL_MSG_SN_IDX] = frame_seq_nb;
    dwt_writetxdata(sizeof(tx_poll_msg), tx_poll_msg, 0);
    dwt_writetxfctrl(sizeof(tx_poll_msg), 0, 1);
    dwt_starttx(DWT_START_TX_IMMEDIATE | DWT_RESPONSE_EXPECTED);

    while (!((status_reg = dwt_read32bitreg(SYS_STATUS_ID)) &
             (SYS_STATUS_RXFCG | SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR)))
    { }

    frame_seq_nb++;

    if (!(status_reg & SYS_STATUS_RXFCG))
    {
        dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);
        dwt_rxreset();
        return;
    }

    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG | SYS_STATUS_TXFRS);

    frame_len = dwt_read32bitreg(RX_FINFO_ID) & RX_FINFO_RXFLEN_MASK;
    if (frame_len <= RX_BUF_LEN)
    {
        dwt_readrxdata(rx_buffer, frame_len, 0);
    }

    rx_buffer[ALL_MSG_SN_IDX] = 0;
    if (memcmp(rx_buffer, rx_resp_msg, ALL_MSG_COMMON_LEN) != 0)
    {
        return;
    }

    poll_tx_ts = get_tx_timestamp_u64();
    resp_rx_ts = get_rx_timestamp_u64();

    {
        uint32 final_tx_time = (resp_rx_ts + (RESP_RX_TO_FINAL_TX_DLY_UUS * UUS_TO_DWT_TIME)) >> 8;
        final_tx_ts = (((uint64)(final_tx_time & 0xFFFFFFFEUL)) << 8) + TX_ANT_DLY;
        dwt_setdelayedtrxtime(final_tx_time);
        final_msg_set_ts(&tx_final_msg[FINAL_MSG_POLL_TX_TS_IDX], poll_tx_ts);
        final_msg_set_ts(&tx_final_msg[FINAL_MSG_RESP_RX_TS_IDX], resp_rx_ts);
        final_msg_set_ts(&tx_final_msg[FINAL_MSG_FINAL_TX_TS_IDX], final_tx_ts);
    }

    tx_final_msg[ALL_MSG_SN_IDX] = frame_seq_nb;
    dwt_writetxdata(sizeof(tx_final_msg), tx_final_msg, 0);
    dwt_writetxfctrl(sizeof(tx_final_msg), 0, 1);
    ret = dwt_starttx(DWT_START_TX_DELAYED);

    if (ret == DWT_SUCCESS)
    {
        while (!(dwt_read32bitreg(SYS_STATUS_ID) & SYS_STATUS_TXFRS))
        { }

        dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS);
        frame_seq_nb++;

        sprintf(dist_str, "RTLSR A%d->A%d\r\n", local_anchor_index, anchor_index);
        UART_Print(dist_str);
    }
}
#if RTLS_ENABLE_POSITION
static double det3x3(double a11, double a12, double a13,
                     double a21, double a22, double a23,
                     double a31, double a32, double a33)
{
    return a11 * (a22 * a33 - a23 * a32) -
           a12 * (a21 * a33 - a23 * a31) +
           a13 * (a21 * a32 - a22 * a31);
}

static int solve_position_2d(double *x, double *y, double fixed_z)
{
    const anchor_point_t *A = &anchor_positions[0];
    const anchor_point_t *B = &anchor_positions[1];
    const anchor_point_t *C = &anchor_positions[2];
    double r0 = tag_distances[0];
    double r1 = tag_distances[1];
    double r2 = tag_distances[2];

    double dz0 = fixed_z - A->z;
    double dz1 = fixed_z - B->z;
    double dz2 = fixed_z - C->z;

    double r0_xy_sq = r0 * r0 - dz0 * dz0;
    double r1_xy_sq = r1 * r1 - dz1 * dz1;
    double r2_xy_sq = r2 * r2 - dz2 * dz2;

    if (r0_xy_sq <= 0 || r1_xy_sq <= 0 || r2_xy_sq <= 0)
    {
        return -1;
    }

    double a11 = 2.0 * (B->x - A->x);
    double a12 = 2.0 * (B->y - A->y);
    double b1 = r0_xy_sq - r1_xy_sq -
                (A->x * A->x - B->x * B->x) -
                (A->y * A->y - B->y * B->y);

    double a21 = 2.0 * (C->x - A->x);
    double a22 = 2.0 * (C->y - A->y);
    double b2 = r0_xy_sq - r2_xy_sq -
                (A->x * A->x - C->x * C->x) -
                (A->y * A->y - C->y * C->y);

    double detA = a11 * a22 - a12 * a21;

    if (fabs(detA) < 1e-9)
    {
        return -1;
    }

    *x = (b1 * a22 - b2 * a12) / detA;
    *y = (a11 * b2 - a21 * b1) / detA;

    return 0;
}

static int solve_position_3d(double *x, double *y, double *z)
{
    const anchor_point_t *A = &anchor_positions[0];
    const anchor_point_t *B = &anchor_positions[1];
    const anchor_point_t *C = &anchor_positions[2];
    const anchor_point_t *D = &anchor_positions[3];
    double r0 = tag_distances[0];
    double r1 = tag_distances[1];
    double r2 = tag_distances[2];
    double r3 = tag_distances[3];

    double a11 = 2.0 * (B->x - A->x);
    double a12 = 2.0 * (B->y - A->y);
    double a13 = 2.0 * (B->z - A->z);
    double b1 = r0 * r0 - r1 * r1 -
                (A->x * A->x - B->x * B->x) -
                (A->y * A->y - B->y * B->y) -
                (A->z * A->z - B->z * B->z);

    double a21 = 2.0 * (C->x - A->x);
    double a22 = 2.0 * (C->y - A->y);
    double a23 = 2.0 * (C->z - A->z);
    double b2 = r0 * r0 - r2 * r2 -
                (A->x * A->x - C->x * C->x) -
                (A->y * A->y - C->y * C->y) -
                (A->z * A->z - C->z * C->z);

    double a31 = 2.0 * (D->x - A->x);
    double a32 = 2.0 * (D->y - A->y);
    double a33 = 2.0 * (D->z - A->z);
    double b3 = r0 * r0 - r3 * r3 -
                (A->x * A->x - D->x * D->x) -
                (A->y * A->y - D->y * D->y) -
                (A->z * A->z - D->z * D->z);

    double detA = det3x3(a11, a12, a13,
                         a21, a22, a23,
                         a31, a32, a33);

    if (fabs(detA) < 1e-9)
    {
        return -1;
    }

    double detX = det3x3(b1, a12, a13,
                         b2, a22, a23,
                         b3, a32, a33);
    double detY = det3x3(a11, b1, a13,
                         a21, b2, a23,
                         a31, b3, a33);
    double detZ = det3x3(a11, a12, b1,
                         a21, a22, b2,
                         a31, a32, b3);

    *x = detX / detA;
    *y = detY / detA;
    *z = detZ / detA;

    return 0;
}
static void try_output_position(void)
{
    double x;
    double y;
    double z;
    int i;
#if POSITION_MODE == POS_MODE_2D
    const int required_anchors = 3;
#else
    const int required_anchors = NUM_ANCHORS;
#endif

    for (i = 0; i < required_anchors; i++)
    {
        if (!tag_range_valid[i])
        {
            return;
        }
    }

#if POSITION_MODE == POS_MODE_3D
    if (solve_position_3d(&x, &y, &z) == 0)
    {
        rtls_matrix_update_position(x, y, z);
        snprintf(dist_str, sizeof(dist_str), "POS %4.2f %4.2f %4.2f\r\n", x, y, z);
        UART_Print(dist_str);
        rtls_matrix_output();
    }
#elif POSITION_MODE == POS_MODE_2D
    z = POSITION_2D_FIXED_Z;
    if (solve_position_2d(&x, &y, z) == 0)
    {
        rtls_matrix_update_position(x, y, z);
        snprintf(dist_str, sizeof(dist_str), "POS2D %4.2f %4.2f %4.2f\r\n", x, y, z);
        UART_Print(dist_str);
        rtls_matrix_output();
    }
#else
    (void)x;
    (void)y;
    (void)z;
#endif
}
#else
static double det3x3(double a11, double a12, double a13,
                     double a21, double a22, double a23,
                     double a31, double a32, double a33)
{
    (void)a11;
    (void)a12;
    (void)a13;
    (void)a21;
    (void)a22;
    (void)a23;
    (void)a31;
    (void)a32;
    (void)a33;
    return 0.0;
}

static int solve_position_2d(double *x, double *y, double fixed_z)
{
    (void)x;
    (void)y;
    (void)fixed_z;
    return -1;
}

static int solve_position_3d(double *x, double *y, double *z)
{
    (void)x;
    (void)y;
    (void)z;
    return -1;
}

static void try_output_position(void)
{
    /* Matrix-only mode keeps this hook as a no-op. */
}
#endif
/*! ------------------------------------------------------------------------------------------------------------------
 * @fn main()
 *
 * @brief Application entry point.
 *
 * @param  none
 *
 * @return none
 */
int ds_twr_anchor_responder_example_application_entry(void)
{
    /* Reset and initialise DW1000.
     * For initialisation, DW1000 clocks must be temporarily set to crystal speed. After initialisation SPI rate can be increased for optimum
     * performance. */
    reset_DW1000(); /* Target specific drive of RSTn line into DW1000 low for a period. */
    spi_set_rate_low();
    if (dwt_initialise(DWT_LOADUCODE) == DWT_ERROR)
    {
				UART_Print("Init Fail\r\n");
        while (1)
        { };
    }
		UART_Print("Init Success\r\n");
    spi_set_rate_high();

    /* Configure DW1000. See NOTE 7 below. */
    dwt_configure(&config);

    /* Apply default antenna delay value. See NOTE 1 below. */
    dwt_setrxantennadelay(RX_ANT_DLY);
    dwt_settxantennadelay(TX_ANT_DLY);

    /* Set preamble timeout for expected frames. See NOTE 6 below. */
    dwt_setpreambledetecttimeout(PRE_TIMEOUT);

    rtls_matrix_init();
    local_anchor_index = find_anchor_index(RESPONDER_SHORT_ADDR);
    rtls_matrix_set_local_anchor(local_anchor_index);
    next_tag_poll_index = next_enabled_tag_index(NUM_TAGS - 1);
    next_tag_poll_due_ms = HAL_GetTick() + ((uint32)(local_anchor_index + 1U) * 40U);
    next_anchor_poll_slot = rtls_schedule_next_owned_edge_slot(
        local_anchor_index,
        -1,
        RTLS_GATEWAY_ANCHOR_INDEX,
        NUM_ANCHORS
    );
    next_anchor_poll_due_ms = HAL_GetTick() + 120U + ((uint32)(local_anchor_index + 1U) * 60U);

    /* Loop forever responding to ranging requests. */
    while (1)
    {
        rtls_matrix_check_timeout();

        if ((next_tag_poll_index >= 0) &&
            ((int32_t)(HAL_GetTick() - next_tag_poll_due_ms) >= 0))
        {
            poll_tag_once(next_tag_poll_index);
            next_tag_poll_index = next_enabled_tag_index(next_tag_poll_index);
            next_tag_poll_due_ms = HAL_GetTick() + RTLS_RESPONDER_TAG_POLL_INTERVAL_MS;
        }

        if ((next_anchor_poll_slot >= 0) &&
            ((int32_t)(HAL_GetTick() - next_anchor_poll_due_ms) >= 0))
        {
            int next_anchor_index = rtls_schedule_remote_from_edge_slot(
                local_anchor_index,
                RTLS_GATEWAY_ANCHOR_INDEX,
                NUM_ANCHORS,
                next_anchor_poll_slot
            );

            if (next_anchor_index >= 0)
            {
                poll_anchor_once(next_anchor_index);
            }

            next_anchor_poll_slot = rtls_schedule_next_owned_edge_slot(
                local_anchor_index,
                next_anchor_poll_slot,
                RTLS_GATEWAY_ANCHOR_INDEX,
                NUM_ANCHORS
            );
            next_anchor_poll_due_ms = HAL_GetTick() + RTLS_RESPONDER_ANCHOR_POLL_INTERVAL_MS;
        }

        /* Clear reception timeout to start next ranging process. */
        dwt_setrxtimeout(0);

        /* Activate reception immediately. */
        dwt_rxenable(DWT_START_RX_IMMEDIATE);

        /* Poll for reception of a frame or error/timeout. See NOTE 8 below. */
        while (!((status_reg = dwt_read32bitreg(SYS_STATUS_ID)) & (SYS_STATUS_RXFCG | SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR)))
        { };

        if (status_reg & SYS_STATUS_RXFCG)
        {
            uint32 frame_len;

            /* Clear good RX frame event in the DW1000 status register. */
            dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG);

            /* A frame has been received, read it into the local buffer. */
            frame_len = dwt_read32bitreg(RX_FINFO_ID) & RX_FINFO_RXFL_MASK_1023;
            if (frame_len <= RX_BUFFER_LEN)
            {
                dwt_readrxdata(rx_buffer, frame_len, 0);
            }

            /* Check that the frame is a poll sent by "DS TWR initiator" example.
             * As the sequence number field of the frame is not relevant, it is cleared to simplify the validation of the frame. */
            rx_buffer[ALL_MSG_SN_IDX] = 0;
						uint16 poll_src_addr = read_short_addr(rx_buffer, MSG_SRC_ADDR_IDX);
            uint16 poll_dest_addr = read_short_addr(rx_buffer, MSG_DEST_ADDR_IDX);
            int current_tag_index = -1;
            int current_anchor_index = -1;
            if ((rx_buffer[MSG_FUNCTION_CODE_IDX] == RTLS_MSG_MATRIX) &&
                (poll_dest_addr == RTLS_BROADCAST_ADDR))
            {
                if (rtls_matrix_process_broadcast(rx_buffer, frame_len) == 0)
                {
                    UART_Print("[RTLS] matrix rx\r\n");
                    rtls_matrix_output();
                }
                continue;
            }
            if ((rx_buffer[MSG_FUNCTION_CODE_IDX] == MSG_TYPE_POLL) &&
                (poll_dest_addr == RESPONDER_SHORT_ADDR))
            {
                current_tag_index = find_tag_index(poll_src_addr);
                if (current_tag_index < 0)
                {
                    current_anchor_index = find_anchor_index(poll_src_addr);
                }
            }
            if ((current_tag_index >= 0) || (current_anchor_index >= 0))
            {
                uint32 resp_tx_time;
                int ret;
                uint16 expected_src_addr = poll_src_addr;

                /* 检索轮询接收时间戳。 */
                poll_rx_ts = get_rx_timestamp_u64();

                /* 设置响应发送时间。参见下面的注释9。 */
                resp_tx_time = (poll_rx_ts + (POLL_RX_TO_RESP_TX_DLY_UUS * UUS_TO_DWT_TIME)) >> 8;
                dwt_setdelayedtrxtime(resp_tx_time);

                /* 为最终消息接收设置预期延迟和超时。参见下面的注释4和5。 */
                dwt_setrxaftertxdelay(RESP_TX_TO_FINAL_RX_DLY_UUS);
                dwt_setrxtimeout(FINAL_RX_TIMEOUT_UUS);

                /* 写入并发送响应消息。参见下面的注释10。*/
                /* 用当前标签和基站地址填充响应帧头。*/
                write_short_addr(tx_resp_msg, MSG_DEST_ADDR_IDX, expected_src_addr);
                write_short_addr(tx_resp_msg, MSG_SRC_ADDR_IDX, RESPONDER_SHORT_ADDR);

                tx_resp_msg[ALL_MSG_SN_IDX] = frame_seq_nb;
                dwt_writetxdata(sizeof(tx_resp_msg), tx_resp_msg, 0); /* TX缓冲区中的零偏移。 */
                dwt_writetxfctrl(sizeof(tx_resp_msg), 0, 1); /* TX缓冲区中的零偏移，测距。 */
                ret = dwt_starttx(DWT_START_TX_DELAYED | DWT_RESPONSE_EXPECTED);

                /* 如果dwt_starttx()返回错误，放弃此测距交换并继续下一个。参见下面的注释11。 */
                if (ret == DWT_ERROR)
                {
                    continue;
                }

                /* 轮询预期"最终"帧的接收或错误/超时。参见下面的注释8。 */
                while (!((status_reg = dwt_read32bitreg(SYS_STATUS_ID)) & (SYS_STATUS_RXFCG | SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR)))
                { };

                /* 在响应消息传输后递增帧序列号（模256）。 */
                frame_seq_nb++;

                if (status_reg & SYS_STATUS_RXFCG)
                {
                    /* 清除DW1000状态寄存器中的良好RX帧事件和已发送TX帧。 */
                    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG | SYS_STATUS_TXFRS);

                    /* 已接收到帧，将其读取到本地缓冲区。 */
                    frame_len = dwt_read32bitreg(RX_FINFO_ID) & RX_FINFO_RXFLEN_MASK;
                    if (frame_len <= RX_BUF_LEN)
                    {
                        dwt_readrxdata(rx_buffer, frame_len, 0);
                    }

                    /* 检查该帧是否为"DS TWR发起器"示例发送的最终消息。
                     * 由于此示例中未使用帧的序列号字段，可以将其清零以简化帧验证。 */
                    rx_buffer[ALL_MSG_SN_IDX] = 0;
                    uint16 final_src_addr = read_short_addr(rx_buffer, MSG_SRC_ADDR_IDX);
                    uint16 final_dest_addr = read_short_addr(rx_buffer, MSG_DEST_ADDR_IDX);
                    /* 确认最终帧确实来自刚刚服务的标签。*/
                    if ((rx_buffer[MSG_FUNCTION_CODE_IDX] == MSG_TYPE_FINAL) &&
                        (final_src_addr == expected_src_addr) &&
                        (final_dest_addr == RESPONDER_SHORT_ADDR))
                    {
                        uint32 poll_tx_ts, resp_rx_ts, final_tx_ts;
                        uint32 poll_rx_ts_32, resp_tx_ts_32, final_rx_ts_32;
                        double Ra, Rb, Da, Db;
                        int64 tof_dtu;

                        resp_tx_ts = get_tx_timestamp_u64();
                        final_rx_ts = get_rx_timestamp_u64();

                        final_msg_get_ts(&rx_buffer[FINAL_MSG_POLL_TX_TS_IDX], &poll_tx_ts);
                        final_msg_get_ts(&rx_buffer[FINAL_MSG_RESP_RX_TS_IDX], &resp_rx_ts);
                        final_msg_get_ts(&rx_buffer[FINAL_MSG_FINAL_TX_TS_IDX], &final_tx_ts);

                        poll_rx_ts_32 = (uint32)poll_rx_ts;
                        resp_tx_ts_32 = (uint32)resp_tx_ts;
                        final_rx_ts_32 = (uint32)final_rx_ts;
                        Ra = (double)(resp_rx_ts - poll_tx_ts);
                        Rb = (double)(final_rx_ts_32 - resp_tx_ts_32);
                        Da = (double)(final_tx_ts - resp_rx_ts);
                        Db = (double)(resp_tx_ts_32 - poll_rx_ts_32);
                        tof_dtu = (int64)((Ra * Rb - Da * Db) / (Ra + Rb + Da + Db));

                        tof = tof_dtu * DWT_TIME_UNITS;
                        distance = tof * SPEED_OF_LIGHT;

                        if (current_tag_index >= 0)
                        {
                            update_tag_distance(current_tag_index, distance);
                        }
                        else
                        {
                            update_anchor_distance(current_anchor_index, distance);
                        }

                        if (current_anchor_index == RTLS_GATEWAY_ANCHOR_INDEX)
                        {
                            broadcast_rtls_matrix_force();
                        }
                        else if (is_owner_edge_result_for_gateway_retry(current_anchor_index))
                        {
                            broadcast_rtls_matrix_force();
                            broadcast_rtls_matrix_force_repeat(
                                RTLS_OWNER_EDGE_GATEWAY_RETRY_COUNT,
                                RTLS_OWNER_EDGE_GATEWAY_RETRY_GAP_MS
                            );
                        }
                        else
                        {
                            broadcast_rtls_matrix();
                        }
                        rtls_matrix_output();
                    }
                }
                else
                {
                    /* Clear RX error/timeout events in the DW1000 status register. */
                    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);

                    /* Reset RX to properly reinitialise LDE operation. */
                    dwt_rxreset();
                }
            }
        }
        else
        {
            /* Clear RX error/timeout events in the DW1000 status register. */
            dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);

            /* Reset RX to properly reinitialise LDE operation. */
            dwt_rxreset();
        }
    }
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @fn get_tx_timestamp_u64()
 *
 * @brief Get the TX time-stamp in a 64-bit variable.
 *        /!\ This function assumes that length of time-stamps is 40 bits, for both TX and RX!
 *
 * @param  none
 *
 * @return  64-bit value of the read time-stamp.
 */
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

/*! ------------------------------------------------------------------------------------------------------------------
 * @fn get_rx_timestamp_u64()
 *
 * @brief Get the RX time-stamp in a 64-bit variable.
 *        /!\ This function assumes that length of time-stamps is 40 bits, for both TX and RX!
 *
 * @param  none
 *
 * @return  64-bit value of the read time-stamp.
 */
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

/*! ------------------------------------------------------------------------------------------------------------------
 * @fn final_msg_get_ts()
 *
 * @brief Read a given timestamp value from the final message. In the timestamp fields of the final message, the least
 *        significant byte is at the lower address.
 *
 * @param  ts_field  pointer on the first byte of the timestamp field to read
 *         ts  timestamp value
 *
 * @return none
 */
static void final_msg_get_ts(const uint8 *ts_field, uint32 *ts)
{
    int i;
    *ts = 0;
    for (i = 0; i < FINAL_MSG_TS_LEN; i++)
    {
        *ts += ts_field[i] << (i * 8);
    }
}

/*****************************************************************************************************************************************************
 * NOTES:
 *
 * 1. The sum of the values is the TX to RX antenna delay, experimentally determined by a calibration process. Here we use a hard coded typical value
 *    but, in a real application, each device should have its own antenna delay properly calibrated to get the best possible precision when performing
 *    range measurements.
 * 2. The messages here are similar to those used in the DecaRanging ARM application (shipped with EVK1000 kit). They comply with the IEEE
 *    802.15.4 standard MAC data frame encoding and they are following the ISO/IEC:24730-62:2013 standard. The messages used are:
 *     - a poll message sent by the initiator to trigger the ranging exchange.
 *     - a response message sent by the responder allowing the initiator to go on with the process
 *     - a final message sent by the initiator to complete the exchange and provide all information needed by the responder to compute the
 *       time-of-flight (distance) estimate.
 *    The first 10 bytes of those frame are common and are composed of the following fields:
 *     - byte 0/1: frame control (0x8841 to indicate a data frame using 16-bit addressing).
 *     - byte 2: sequence number, incremented for each new frame.
 *     - byte 3/4: PAN ID (0xDECA).
 *     - byte 5/6: destination address, see NOTE 3 below.
 *     - byte 7/8: source address, see NOTE 3 below.
 *     - byte 9: function code (specific values to indicate which message it is in the ranging process).
 *    The remaining bytes are specific to each message as follows:
 *    Poll message:
 *     - no more data
 *    Response message:
 *     - byte 10: activity code (0x02 to tell the initiator to go on with the ranging exchange).
 *     - byte 11/12: activity parameter, not used for activity code 0x02.
 *    Final message:
 *     - byte 10 -> 13: poll message transmission timestamp.
 *     - byte 14 -> 17: response message reception timestamp.
 *     - byte 18 -> 21: final message transmission timestamp.
 *    All messages end with a 2-byte checksum automatically set by DW1000.
 * 3. Source and destination addresses are hard coded constants in this example to keep it simple but for a real product every device should have a
 *    unique ID. Here, 16-bit addressing is used to keep the messages as short as possible but, in an actual application, this should be done only
 *    after an exchange of specific messages used to define those short addresses for each device participating to the ranging exchange.
 * 4. Delays between frames have been chosen here to ensure proper synchronisation of transmission and reception of the frames between the initiator
 *    and the responder and to ensure a correct accuracy of the computed distance. The user is referred to DecaRanging ARM Source Code Guide for more
 *    details about the timings involved in the ranging process.
 * 5. This timeout is for complete reception of a frame, i.e. timeout duration must take into account the length of the expected frame. Here the value
 *    is arbitrary but chosen large enough to make sure that there is enough time to receive the complete final frame sent by the responder at the
 *    110k data rate used (around 3.5 ms).
 * 6. The preamble timeout allows the receiver to stop listening in situations where preamble is not starting (which might be because the responder is
 *    out of range or did not receive the message to respond to). This saves the power waste of listening for a message that is not coming. We
 *    recommend a minimum preamble timeout of 5 PACs for short range applications and a larger value (e.g. in the range of 50% to 80% of the preamble
 *    length) for more challenging longer range, NLOS or noisy environments.
 * 7. In a real application, for optimum performance within regulatory limits, it may be necessary to set TX pulse bandwidth and TX power, (using
 *    the dwt_configuretxrf API call) to per device calibrated values saved in the target system or the DW1000 OTP memory.
 * 8. We use polled mode of operation here to keep the example as simple as possible but all status events can be used to generate interrupts. Please
 *    refer to DW1000 User Manual for more details on "interrupts". It is also to be noted that STATUS register is 5 bytes long but, as the event we
 *    use are all in the first bytes of the register, we can use the simple dwt_read32bitreg() API call to access it instead of reading the whole 5
 *    bytes.
 * 9. Timestamps and delayed transmission time are both expressed in device time units so we just have to add the desired response delay to poll RX
 *    timestamp to get response transmission time. The delayed transmission time resolution is 512 device time units which means that the lower 9 bits
 *    of the obtained value must be zeroed. This also allows to encode the 40-bit value in a 32-bit words by shifting the all-zero lower 8 bits.
 * 10. dwt_writetxdata() takes the full size of the message as a parameter but only copies (size - 2) bytes as the check-sum at the end of the frame is
 *     automatically appended by the DW1000. This means that our variable could be two bytes shorter without losing any data (but the sizeof would not
 *     work anymore then as we would still have to indicate the full length of the frame to dwt_writetxdata()).
 * 11. When running this example on the EVB1000 platform with the POLL_RX_TO_RESP_TX_DLY response delay provided, the dwt_starttx() is always
 *     successful. However, in cases where the delay is too short (or something else interrupts the code flow), then the dwt_starttx() might be issued
 *     too late for the configured start time. The code below provides an example of how to handle this condition: In this case it abandons the
 *     ranging exchange and simply goes back to awaiting another poll message. If this error handling code was not here, a late dwt_starttx() would
 *     result in the code flow getting stuck waiting subsequent RX event that will will never come. The companion "initiator" example (ex_05a) should
 *     timeout from awaiting the "response" and proceed to send another poll in due course to initiate another ranging exchange.
 * 12. The high order byte of each 40-bit time-stamps is discarded here. This is acceptable as, on each device, those time-stamps are not separated by
 *     more than 2**32 device time units (which is around 67 ms) which means that the calculation of the round-trip delays can be handled by a 32-bit
 *     subtraction.
 * 13. The user is referred to DecaRanging ARM application (distributed with EVK1000 product) for additional practical example of usage, and to the
 *     DW1000 API Guide for more details on the DW1000 driver functions.
 ****************************************************************************************************************************************************/

