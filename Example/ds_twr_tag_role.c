#include <stdio.h>
#include <string.h>
#include <math.h>

#include "main.h"
#include "deca_device_api.h"
#include "deca_regs.h"
#include "dwm1000.h"
#include "node_config.h"
#include "rtls_matrix.h"
#include "usart.h"

/* Tag responder used by the unified RTLS project. */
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

static uint8 tx_resp_msg[] = {0x41, 0x88, 0, PAN_ID_BYTE0, PAN_ID_BYTE1,
                              0, 0,
                              SHORT_ADDR_BYTE0(RESPONDER_SHORT_ADDR), SHORT_ADDR_BYTE1(RESPONDER_SHORT_ADDR),
                              MSG_TYPE_RESP, 0x02, 0, 0, 0, 0};
static uint8 tx_matrix_msg[RTLS_MATRIX_FRAME_LEN_MAX];

#define ALL_MSG_COMMON_LEN 10
#define ALL_MSG_SN_IDX 2
#define FINAL_MSG_POLL_TX_TS_IDX 10
#define FINAL_MSG_RESP_RX_TS_IDX 14
#define FINAL_MSG_FINAL_TX_TS_IDX 18
#define FINAL_MSG_TS_LEN 4

#define RX_BUF_LEN RTLS_MATRIX_FRAME_LEN_MAX
#define UUS_TO_DWT_TIME 65536
#define POLL_RX_TO_RESP_TX_DLY_UUS 2600
#define RESP_TX_TO_FINAL_RX_DLY_UUS 500
#define FINAL_RX_TIMEOUT_UUS 3300
#define PRE_TIMEOUT 8

typedef signed long long int64;
typedef unsigned long long uint64;

static uint8 frame_seq_nb = 0;
static uint8 rx_buffer[RX_BUF_LEN];
static uint32 status_reg = 0;
static uint64 poll_rx_ts;
static uint64 resp_tx_ts;
static uint64 final_rx_ts;

#define SPEED_OF_LIGHT 299702547

static double tof;
static double distance;
static char dist_str[48];

#if RTLS_ENABLE_POSITION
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

typedef struct
{
    double x;
    double y;
    double z;
} anchor_point_t;

static const uint16 anchor_short_addrs[NUM_ANCHORS] = ANCHOR_SHORT_ADDR_LIST;
#if RTLS_ENABLE_POSITION
static const anchor_point_t anchor_positions[NUM_ANCHORS] = ANCHOR_POSITION_LIST;
#endif
static double anchor_distances[NUM_ANCHORS];
static uint8 anchor_range_valid[NUM_ANCHORS];

static uint64 get_tx_timestamp_u64(void);
static uint64 get_rx_timestamp_u64(void);
static void final_msg_get_ts(const uint8 *ts_field, uint32 *ts);
static uint16 read_short_addr(const uint8 *frame, int idx);
static void write_short_addr(uint8 *frame, int idx, uint16 addr);
static int find_anchor_index(uint16 short_addr);
static void update_anchor_distance(int anchor_index, double meters);
static void broadcast_rtls_matrix(void);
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

static void update_anchor_distance(int anchor_index, double meters)
{
    anchor_distances[anchor_index] = meters;
    anchor_range_valid[anchor_index] = 1;
    rtls_matrix_update_tag_anchor(anchor_index, meters);
    sprintf(dist_str, "A%d:%3.2fm\r\n", anchor_index, meters);
    UART_Print(dist_str);

    try_output_position();
    broadcast_rtls_matrix();
    rtls_matrix_output();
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
        { }

        dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS);
        frame_seq_nb++;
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
    double r0 = anchor_distances[0];
    double r1 = anchor_distances[1];
    double r2 = anchor_distances[2];
    double dz0 = fixed_z - A->z;
    double dz1 = fixed_z - B->z;
    double dz2 = fixed_z - C->z;
    double r0_xy_sq = r0 * r0 - dz0 * dz0;
    double r1_xy_sq = r1 * r1 - dz1 * dz1;
    double r2_xy_sq = r2 * r2 - dz2 * dz2;
    double a11;
    double a12;
    double a21;
    double a22;
    double b1;
    double b2;
    double detA;

    if (r0_xy_sq <= 0 || r1_xy_sq <= 0 || r2_xy_sq <= 0)
    {
        return -1;
    }

    a11 = 2.0 * (B->x - A->x);
    a12 = 2.0 * (B->y - A->y);
    b1 = r0_xy_sq - r1_xy_sq -
         (A->x * A->x - B->x * B->x) -
         (A->y * A->y - B->y * B->y);

    a21 = 2.0 * (C->x - A->x);
    a22 = 2.0 * (C->y - A->y);
    b2 = r0_xy_sq - r2_xy_sq -
         (A->x * A->x - C->x * C->x) -
         (A->y * A->y - C->y * C->y);

    detA = a11 * a22 - a12 * a21;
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
    double r0 = anchor_distances[0];
    double r1 = anchor_distances[1];
    double r2 = anchor_distances[2];
    double r3 = anchor_distances[3];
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
    double detX;
    double detY;
    double detZ;

    if (fabs(detA) < 1e-9)
    {
        return -1;
    }

    detX = det3x3(b1, a12, a13,
                  b2, a22, a23,
                  b3, a32, a33);
    detY = det3x3(a11, b1, a13,
                  a21, b2, a23,
                  a31, b3, a33);
    detZ = det3x3(a11, a12, b1,
                  a21, a22, b2,
                  a31, a32, b3);

    *x = detX / detA;
    *y = detY / detA;
    *z = detZ / detA;
    return 0;
}

static void try_output_position(void)
{
    int i;
#if POSITION_MODE == POS_MODE_2D
    const int required_anchors = 3;
#else
    const int required_anchors = NUM_ANCHORS;
#endif
    double x;
    double y;
    double z;

    for (i = 0; i < required_anchors; i++)
    {
        if (!anchor_range_valid[i])
        {
            return;
        }
    }

#if POSITION_MODE == POS_MODE_3D
    if (solve_position_3d(&x, &y, &z) == 0)
    {
        rtls_matrix_update_position(x, y, z);
        sprintf(dist_str, "POS %.3f %.3f %.3f\r\n", x, y, z);
        UART_Print(dist_str);
    }
#else
    z = POSITION_2D_FIXED_Z;
    if (solve_position_2d(&x, &y, z) == 0)
    {
        rtls_matrix_update_position(x, y, z);
        sprintf(dist_str, "POS2D %.3f %.3f %.3f\r\n", x, y, z);
        UART_Print(dist_str);
    }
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

int ds_twr_rtls_tag_example_application_entry(void)
{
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
    dwt_setpreambledetecttimeout(PRE_TIMEOUT);
    rtls_matrix_init();

    while (1)
    {
        rtls_matrix_check_timeout();
        dwt_setrxtimeout(0);
        dwt_rxenable(DWT_START_RX_IMMEDIATE);

        while (!((status_reg = dwt_read32bitreg(SYS_STATUS_ID)) &
                 (SYS_STATUS_RXFCG | SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR)))
        { }

        if (status_reg & SYS_STATUS_RXFCG)
        {
            uint32 frame_len;
            uint16 poll_src_addr;
            uint16 poll_dest_addr;
            int current_anchor_index = -1;

            dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG);

            frame_len = dwt_read32bitreg(RX_FINFO_ID) & RX_FINFO_RXFL_MASK_1023;
            if (frame_len <= RX_BUF_LEN)
            {
                dwt_readrxdata(rx_buffer, frame_len, 0);
            }

            rx_buffer[ALL_MSG_SN_IDX] = 0;
            poll_src_addr = read_short_addr(rx_buffer, MSG_SRC_ADDR_IDX);
            poll_dest_addr = read_short_addr(rx_buffer, MSG_DEST_ADDR_IDX);

            if ((rx_buffer[MSG_FUNCTION_CODE_IDX] == MSG_TYPE_POLL) &&
                (poll_dest_addr == RESPONDER_SHORT_ADDR))
            {
                current_anchor_index = find_anchor_index(poll_src_addr);
            }

            if (current_anchor_index >= 0)
            {
                uint32 resp_tx_time;
                int ret;
                uint16 expected_anchor_addr = poll_src_addr;

                poll_rx_ts = get_rx_timestamp_u64();
                resp_tx_time = (poll_rx_ts + (POLL_RX_TO_RESP_TX_DLY_UUS * UUS_TO_DWT_TIME)) >> 8;
                dwt_setdelayedtrxtime(resp_tx_time);
                dwt_setrxaftertxdelay(RESP_TX_TO_FINAL_RX_DLY_UUS);
                dwt_setrxtimeout(FINAL_RX_TIMEOUT_UUS);

                write_short_addr(tx_resp_msg, MSG_DEST_ADDR_IDX, expected_anchor_addr);
                write_short_addr(tx_resp_msg, MSG_SRC_ADDR_IDX, RESPONDER_SHORT_ADDR);

                tx_resp_msg[ALL_MSG_SN_IDX] = frame_seq_nb;
                dwt_writetxdata(sizeof(tx_resp_msg), tx_resp_msg, 0);
                dwt_writetxfctrl(sizeof(tx_resp_msg), 0, 1);
                ret = dwt_starttx(DWT_START_TX_DELAYED | DWT_RESPONSE_EXPECTED);

                if (ret == DWT_ERROR)
                {
                    continue;
                }

                while (!((status_reg = dwt_read32bitreg(SYS_STATUS_ID)) &
                         (SYS_STATUS_RXFCG | SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR)))
                { }

                frame_seq_nb++;

                if (status_reg & SYS_STATUS_RXFCG)
                {
                    uint32 poll_tx_ts;
                    uint32 resp_rx_ts;
                    uint32 final_tx_ts;
                    uint32 poll_rx_ts_32;
                    uint32 resp_tx_ts_32;
                    uint32 final_rx_ts_32;
                    uint16 final_src_addr;
                    uint16 final_dest_addr;
                    double Ra;
                    double Rb;
                    double Da;
                    double Db;
                    int64 tof_dtu;

                    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG | SYS_STATUS_TXFRS);

                    frame_len = dwt_read32bitreg(RX_FINFO_ID) & RX_FINFO_RXFLEN_MASK;
                    if (frame_len <= RX_BUF_LEN)
                    {
                        dwt_readrxdata(rx_buffer, frame_len, 0);
                    }

                    rx_buffer[ALL_MSG_SN_IDX] = 0;
                    final_src_addr = read_short_addr(rx_buffer, MSG_SRC_ADDR_IDX);
                    final_dest_addr = read_short_addr(rx_buffer, MSG_DEST_ADDR_IDX);

                    if ((rx_buffer[MSG_FUNCTION_CODE_IDX] == MSG_TYPE_FINAL) &&
                        (final_src_addr == expected_anchor_addr) &&
                        (final_dest_addr == RESPONDER_SHORT_ADDR))
                    {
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

                        update_anchor_distance(current_anchor_index, distance);
                    }
                }
                else
                {
                    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);
                    dwt_rxreset();
                }
            }
        }
        else
        {
            dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);
            dwt_rxreset();
        }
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

static void final_msg_get_ts(const uint8 *ts_field, uint32 *ts)
{
    int i;
    *ts = 0;
    for (i = 0; i < FINAL_MSG_TS_LEN; i++)
    {
        *ts += ts_field[i] << (i * 8);
    }
}
