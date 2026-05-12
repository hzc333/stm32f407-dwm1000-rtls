#ifndef RTLS_MATRIX_H
#define RTLS_MATRIX_H

#include "deca_types.h"

#define RTLS_MSG_MATRIX 0x74
#define RTLS_BROADCAST_ADDR 0xFFFF
#define RTLS_MAX_SUPPORTED_ANCHORS 8
#define RTLS_MATRIX_FRAME_LEN_MIN (18 + (NUM_ANCHORS * (NUM_ANCHORS + 1)))
#define RTLS_MATRIX_FRAME_LEN_MAX (18 + (RTLS_MAX_SUPPORTED_ANCHORS * (RTLS_MAX_SUPPORTED_ANCHORS + 1)))

void rtls_matrix_init(void);
void rtls_matrix_set_local_anchor(int anchor_idx);
int rtls_matrix_find_node_index(uint16 short_addr);
void rtls_matrix_update_node_pair(int node_idx_a, int node_idx_b, double distance_m);
void rtls_matrix_update_node_pair_by_addr(uint16 addr_a, uint16 addr_b, double distance_m);
void rtls_matrix_update_tag_anchor(int anchor_idx, double distance_m);
void rtls_matrix_update_anchor_anchor(int local_anchor_idx, int remote_anchor_idx, double distance_m);
void rtls_matrix_update_position(double x, double y, double z);
int rtls_matrix_is_complete(void);
void rtls_matrix_check_timeout(void);
int rtls_matrix_should_broadcast(void);
uint16 rtls_matrix_build_broadcast(uint8 *frame, uint8 seq_nb, uint16 src_addr);
int rtls_matrix_process_broadcast(const uint8 *frame, uint16 frame_len);
void rtls_matrix_output(void);

#endif /* RTLS_MATRIX_H */
