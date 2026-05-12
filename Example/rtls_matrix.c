#include <stdio.h>
#include <string.h>
#include <limits.h>

#include "main.h"
#include "node_config.h"
#include "rtls_matrix.h"
#include "usart.h"

static const uint16 rtls_anchor_short_addrs[NUM_ANCHORS] = ANCHOR_SHORT_ADDR_LIST;
static const uint16 rtls_tag_short_addrs[NUM_TAGS] = TAG_SHORT_ADDR_LIST;
static const uint16 rtls_network_node_addrs[RTLS_NETWORK_NODE_COUNT] = RTLS_NETWORK_NODE_ADDR_LIST;
static const uint8 rtls_matrix_header_prefix[5] = {0x41, 0x88, 0x00, PAN_ID_BYTE0, PAN_ID_BYTE1};

static double tag_anchor_distances[NUM_ANCHORS];
static uint8 tag_anchor_valid[NUM_ANCHORS];
static uint32 tag_anchor_update_ms[NUM_ANCHORS];
static double anchor_anchor_distances[NUM_ANCHORS][NUM_ANCHORS];
static uint8 anchor_anchor_valid[NUM_ANCHORS][NUM_ANCHORS];
static uint32 anchor_anchor_update_ms[NUM_ANCHORS][NUM_ANCHORS];
static int local_anchor_index;
static int local_node_index;
static uint8 position_valid;
static double rtls_pos_x;
static double rtls_pos_y;
static double rtls_pos_z;
static uint32 position_update_ms;
static uint32 last_broadcast_ms;
static double network_distances[RTLS_NETWORK_NODE_COUNT][RTLS_NETWORK_NODE_COUNT];
static uint8 network_valid[RTLS_NETWORK_NODE_COUNT][RTLS_NETWORK_NODE_COUNT];
static uint32 network_update_ms[RTLS_NETWORK_NODE_COUNT][RTLS_NETWORK_NODE_COUNT];
static char rtls_output_buf[768];

static uint16 encode_distance_mm(double distance_m);
static int16 encode_position_mm(double position_m);
static uint16 read_u16_le(const uint8 *buf);
static int16 read_i16_le(const uint8 *buf);
static void write_u16_le(uint8 *buf, uint16 value);
static void write_i16_le(uint8 *buf, int16 value);
static int is_tag_short_addr(uint16 short_addr);
static uint16 get_local_tag_addr(void);
static void update_network_pair_internal(int node_idx_a, int node_idx_b, double distance_m);

void rtls_matrix_init(void)
{
    memset(tag_anchor_distances, 0, sizeof(tag_anchor_distances));
    memset(tag_anchor_valid, 0, sizeof(tag_anchor_valid));
    memset(tag_anchor_update_ms, 0, sizeof(tag_anchor_update_ms));
    memset(anchor_anchor_distances, 0, sizeof(anchor_anchor_distances));
    memset(anchor_anchor_valid, 0, sizeof(anchor_anchor_valid));
    memset(anchor_anchor_update_ms, 0, sizeof(anchor_anchor_update_ms));
    memset(network_distances, 0, sizeof(network_distances));
    memset(network_valid, 0, sizeof(network_valid));
    memset(network_update_ms, 0, sizeof(network_update_ms));

    local_anchor_index = -1;
    local_node_index = -1;
#if RTLS_ROLE == RTLS_ROLE_TAG
#if RTLS_ENABLE_TAG_NODES
    local_node_index = NUM_ANCHORS + RTLS_LOCAL_TAG_INDEX;
#endif
#else
    local_node_index = RTLS_LOCAL_ANCHOR_INDEX;
#endif
    position_valid = 0;
    rtls_pos_x = 0.0;
    rtls_pos_y = 0.0;
    rtls_pos_z = 0.0;
    position_update_ms = 0;
    last_broadcast_ms = 0;
}

static uint16 encode_distance_mm(double distance_m)
{
    long value_mm;

    if (distance_m < 0.0)
    {
        return 0xFFFF;
    }

    value_mm = (long)(distance_m * 1000.0 + 0.5);
    if (value_mm < 0)
    {
        return 0xFFFF;
    }

    if (value_mm > 0xFFFE)
    {
        return 0xFFFE;
    }

    return (uint16)value_mm;
}

static int16 encode_position_mm(double position_m)
{
    long value_mm = (long)(position_m * 1000.0);

    if (value_mm > 32767)
    {
        return 32767;
    }

    if (value_mm < -32768)
    {
        return -32768;
    }

    return (int16)value_mm;
}

static uint16 read_u16_le(const uint8 *buf)
{
    return (uint16)buf[0] | ((uint16)buf[1] << 8);
}

static int16 read_i16_le(const uint8 *buf)
{
    return (int16)read_u16_le(buf);
}

static void write_u16_le(uint8 *buf, uint16 value)
{
    buf[0] = (uint8)(value & 0xFF);
    buf[1] = (uint8)((value >> 8) & 0xFF);
}

static void write_i16_le(uint8 *buf, int16 value)
{
    write_u16_le(buf, (uint16)value);
}

static int is_tag_short_addr(uint16 short_addr)
{
    int i;

    for (i = 0; i < NUM_TAGS; i++)
    {
        if (rtls_tag_short_addrs[i] == short_addr)
        {
            return 1;
        }
    }

    return 0;
}

static uint16 get_local_tag_addr(void)
{
#if RTLS_ROLE == RTLS_ROLE_TAG
    return RTLS_LOCAL_TAG_ADDR;
#else
    return RTLS_PRIMARY_TAG_ADDR;
#endif
}

int rtls_matrix_find_node_index(uint16 short_addr)
{
    int i;

    for (i = 0; i < RTLS_NETWORK_NODE_COUNT; i++)
    {
        if (rtls_network_node_addrs[i] == short_addr)
        {
            return i;
        }
    }

    return -1;
}

static void update_network_pair_internal(int node_idx_a, int node_idx_b, double distance_m)
{
    if (node_idx_a < 0 || node_idx_a >= RTLS_NETWORK_NODE_COUNT)
    {
        return;
    }

    if (node_idx_b < 0 || node_idx_b >= RTLS_NETWORK_NODE_COUNT)
    {
        return;
    }

    if (node_idx_a == node_idx_b)
    {
        return;
    }

    network_distances[node_idx_a][node_idx_b] = distance_m;
    network_distances[node_idx_b][node_idx_a] = distance_m;
    network_valid[node_idx_a][node_idx_b] = 1;
    network_valid[node_idx_b][node_idx_a] = 1;
    network_update_ms[node_idx_a][node_idx_b] = HAL_GetTick();
    network_update_ms[node_idx_b][node_idx_a] = network_update_ms[node_idx_a][node_idx_b];
}

void rtls_matrix_update_node_pair(int node_idx_a, int node_idx_b, double distance_m)
{
    update_network_pair_internal(node_idx_a, node_idx_b, distance_m);
}

void rtls_matrix_update_node_pair_by_addr(uint16 addr_a, uint16 addr_b, double distance_m)
{
    update_network_pair_internal(
        rtls_matrix_find_node_index(addr_a),
        rtls_matrix_find_node_index(addr_b),
        distance_m
    );
}

void rtls_matrix_set_local_anchor(int anchor_idx)
{
    if (anchor_idx < 0 || anchor_idx >= NUM_ANCHORS)
    {
        local_anchor_index = -1;
        return;
    }

    local_anchor_index = anchor_idx;
    local_node_index = anchor_idx;
}

void rtls_matrix_update_tag_anchor(int anchor_idx, double distance_m)
{
    if (anchor_idx < 0 || anchor_idx >= NUM_ANCHORS)
    {
        return;
    }

    tag_anchor_distances[anchor_idx] = distance_m;
    tag_anchor_valid[anchor_idx] = 1;
    tag_anchor_update_ms[anchor_idx] = HAL_GetTick();
    rtls_matrix_update_node_pair_by_addr(get_local_tag_addr(), rtls_anchor_short_addrs[anchor_idx], distance_m);
}

void rtls_matrix_update_anchor_anchor(int local_idx, int remote_idx, double distance_m)
{
    if (local_idx < 0 || local_idx >= NUM_ANCHORS)
    {
        return;
    }

    if (remote_idx < 0 || remote_idx >= NUM_ANCHORS)
    {
        return;
    }

    if (local_idx == remote_idx)
    {
        return;
    }

    anchor_anchor_distances[local_idx][remote_idx] = distance_m;
    anchor_anchor_distances[remote_idx][local_idx] = distance_m;
    anchor_anchor_valid[local_idx][remote_idx] = 1;
    anchor_anchor_valid[remote_idx][local_idx] = 1;
    anchor_anchor_update_ms[local_idx][remote_idx] = HAL_GetTick();
    anchor_anchor_update_ms[remote_idx][local_idx] = anchor_anchor_update_ms[local_idx][remote_idx];
    rtls_matrix_update_node_pair_by_addr(rtls_anchor_short_addrs[local_idx], rtls_anchor_short_addrs[remote_idx], distance_m);
}

void rtls_matrix_update_position(double x, double y, double z)
{
    rtls_pos_x = x;
    rtls_pos_y = y;
    rtls_pos_z = z;
    position_valid = 1;
    position_update_ms = HAL_GetTick();
}

int rtls_matrix_is_complete(void)
{
    int i;
    int j;

#if RTLS_ENABLE_TAG_NODES
    for (i = 0; i < NUM_ANCHORS; i++)
    {
        if (!tag_anchor_valid[i])
        {
            return 0;
        }
    }
#endif

    for (i = 0; i < NUM_ANCHORS; i++)
    {
        for (j = i + 1; j < NUM_ANCHORS; j++)
        {
            if (!anchor_anchor_valid[i][j])
            {
                return 0;
            }
        }
    }

    return 1;
}

void rtls_matrix_check_timeout(void)
{
    uint32 now_ms = HAL_GetTick();
    int i;
    int j;
    int a;
    int b;

    for (i = 0; i < NUM_ANCHORS; i++)
    {
        if (tag_anchor_valid[i] &&
            ((now_ms - tag_anchor_update_ms[i]) > RTLS_MATRIX_TIMEOUT_MS))
        {
            tag_anchor_valid[i] = 0;
        }
    }

    for (i = 0; i < NUM_ANCHORS; i++)
    {
        for (j = i + 1; j < NUM_ANCHORS; j++)
        {
            if (anchor_anchor_valid[i][j] &&
                ((now_ms - anchor_anchor_update_ms[i][j]) > RTLS_MATRIX_TIMEOUT_MS))
            {
                anchor_anchor_valid[i][j] = 0;
                anchor_anchor_valid[j][i] = 0;
            }
        }
    }

    if (position_valid && ((now_ms - position_update_ms) > RTLS_MATRIX_TIMEOUT_MS))
    {
        position_valid = 0;
    }

    for (a = 0; a < RTLS_NETWORK_NODE_COUNT; a++)
    {
        for (b = a + 1; b < RTLS_NETWORK_NODE_COUNT; b++)
        {
            if (network_valid[a][b] &&
                ((now_ms - network_update_ms[a][b]) > RTLS_MATRIX_TIMEOUT_MS))
            {
                network_valid[a][b] = 0;
                network_valid[b][a] = 0;
            }
        }
    }
}

int rtls_matrix_should_broadcast(void)
{
    uint32 now_ms = HAL_GetTick();
    int i;
    int j;
    int has_any_data = 0;

    for (i = 0; i < RTLS_NETWORK_NODE_COUNT && !has_any_data; i++)
    {
        for (j = i + 1; j < RTLS_NETWORK_NODE_COUNT; j++)
        {
            if (network_valid[i][j])
            {
                has_any_data = 1;
                break;
            }
        }
    }

    if (!has_any_data)
    {
        return 0;
    }

    if ((local_anchor_index == RTLS_GATEWAY_ANCHOR_INDEX) &&
        RTLS_REQUIRE_COMPLETE_MATRIX &&
        !rtls_matrix_is_complete())
    {
        return 0;
    }

    if ((now_ms - last_broadcast_ms) < RTLS_BROADCAST_INTERVAL_MS)
    {
        return 0;
    }

    last_broadcast_ms = now_ms;
    return 1;
}

uint16 rtls_matrix_build_broadcast(uint8 *frame, uint8 seq_nb, uint16 src_addr)
{
    int offset = 0;
    int i;
    int j;

    memcpy(frame, rtls_matrix_header_prefix, sizeof(rtls_matrix_header_prefix));
    frame[2] = seq_nb;
    offset = 5;

    write_u16_le(&frame[offset], RTLS_BROADCAST_ADDR);
    offset += 2;
    write_u16_le(&frame[offset], src_addr);
    offset += 2;

    frame[offset++] = RTLS_MSG_MATRIX;
    frame[offset++] = (local_anchor_index >= 0) ? (uint8)local_anchor_index : 0xFF;
    frame[offset++] = position_valid ? 0x01 : 0x00;

    for (i = 0; i < NUM_ANCHORS; i++)
    {
        if (tag_anchor_valid[i])
        {
            write_u16_le(&frame[offset], encode_distance_mm(tag_anchor_distances[i]));
        }
        else
        {
            write_u16_le(&frame[offset], 0xFFFF);
        }
        offset += 2;
    }

    for (i = 0; i < NUM_ANCHORS; i++)
    {
        for (j = i + 1; j < NUM_ANCHORS; j++)
        {
            if (anchor_anchor_valid[i][j])
            {
                write_u16_le(&frame[offset], encode_distance_mm(anchor_anchor_distances[i][j]));
            }
            else
            {
                write_u16_le(&frame[offset], 0xFFFF);
            }
            offset += 2;
        }
    }

    if (position_valid)
    {
        write_i16_le(&frame[offset], encode_position_mm(rtls_pos_x));
        offset += 2;
        write_i16_le(&frame[offset], encode_position_mm(rtls_pos_y));
        offset += 2;
        write_i16_le(&frame[offset], encode_position_mm(rtls_pos_z));
        offset += 2;
    }
    else
    {
        write_i16_le(&frame[offset], INT16_MIN);
        offset += 2;
        write_i16_le(&frame[offset], INT16_MIN);
        offset += 2;
        write_i16_le(&frame[offset], INT16_MIN);
        offset += 2;
    }

    return (uint16)offset;
}

int rtls_matrix_process_broadcast(const uint8 *frame, uint16 frame_len)
{
    int offset = 9;
    int i;
    int j;
    uint16 distance_mm;
    uint16 src_addr;
    uint16 tag_addr_for_frame;
    int accept_position;

    if (frame_len < RTLS_MATRIX_FRAME_LEN_MIN)
    {
        return -1;
    }

    if (memcmp(frame, rtls_matrix_header_prefix, 2) != 0)
    {
        return -1;
    }

    if (read_u16_le(&frame[5]) != RTLS_BROADCAST_ADDR)
    {
        return -1;
    }

    src_addr = read_u16_le(&frame[7]);
    accept_position = is_tag_short_addr(src_addr);
    tag_addr_for_frame = accept_position ? src_addr : RTLS_PRIMARY_TAG_ADDR;

    if (frame[9] != RTLS_MSG_MATRIX)
    {
        return -1;
    }

    offset = 12;
    for (i = 0; i < NUM_ANCHORS; i++)
    {
        distance_mm = read_u16_le(&frame[offset]);
        if (distance_mm != 0xFFFF)
        {
            tag_anchor_distances[i] = ((double)distance_mm) / 1000.0;
            tag_anchor_valid[i] = 1;
            tag_anchor_update_ms[i] = HAL_GetTick();
            rtls_matrix_update_node_pair_by_addr(tag_addr_for_frame, rtls_anchor_short_addrs[i], ((double)distance_mm) / 1000.0);
        }
        offset += 2;
    }

    for (i = 0; i < NUM_ANCHORS; i++)
    {
        for (j = i + 1; j < NUM_ANCHORS; j++)
        {
            distance_mm = read_u16_le(&frame[offset]);
            if (distance_mm != 0xFFFF)
            {
                rtls_matrix_update_anchor_anchor(i, j, ((double)distance_mm) / 1000.0);
            }
            offset += 2;
        }
    }

    if (RTLS_ENABLE_POSITION && (frame[11] & 0x01) && accept_position)
    {
        rtls_pos_x = ((double)read_i16_le(&frame[offset])) / 1000.0;
        offset += 2;
        rtls_pos_y = ((double)read_i16_le(&frame[offset])) / 1000.0;
        offset += 2;
        rtls_pos_z = ((double)read_i16_le(&frame[offset])) / 1000.0;
        offset += 2;
        position_valid = 1;
        position_update_ms = HAL_GetTick();
    }

    return 0;
}

void rtls_matrix_output(void)
{
    int written = 0;
    int i;
    int j;

    if (local_node_index >= 0)
    {
        written += snprintf(
            rtls_output_buf + written,
            sizeof(rtls_output_buf) - written,
            "RTLSN L%d(0x%04X) E",
            local_node_index,
            rtls_network_node_addrs[local_node_index]
        );
    }
    else
    {
        written += snprintf(rtls_output_buf + written, sizeof(rtls_output_buf) - written, "RTLSN E");
    }

    for (i = 0; i < RTLS_NETWORK_NODE_COUNT && written < (int)sizeof(rtls_output_buf); i++)
    {
        for (j = i + 1; j < RTLS_NETWORK_NODE_COUNT && written < (int)sizeof(rtls_output_buf); j++)
        {
            if (network_valid[i][j])
            {
                written += snprintf(
                    rtls_output_buf + written,
                    sizeof(rtls_output_buf) - written,
                    " %d-%d:%.3f",
                    i,
                    j,
                    network_distances[i][j]
                );
            }
        }
    }

    if (RTLS_ENABLE_POSITION && position_valid && written < (int)sizeof(rtls_output_buf))
    {
        written += snprintf(
            rtls_output_buf + written,
            sizeof(rtls_output_buf) - written,
            " POS %.3f %.3f %.3f",
            rtls_pos_x,
            rtls_pos_y,
            rtls_pos_z
        );
    }

    if (written < (int)sizeof(rtls_output_buf) - 2)
    {
        rtls_output_buf[written++] = '\r';
        rtls_output_buf[written++] = '\n';
        rtls_output_buf[written] = '\0';
    }
    else
    {
        rtls_output_buf[sizeof(rtls_output_buf) - 3] = '\r';
        rtls_output_buf[sizeof(rtls_output_buf) - 2] = '\n';
        rtls_output_buf[sizeof(rtls_output_buf) - 1] = '\0';
    }

    UART_Print(rtls_output_buf);
}
