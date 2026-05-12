#ifndef RTLS_SCHEDULE_H
#define RTLS_SCHEDULE_H

#include "deca_types.h"

typedef struct
{
    int slot;
    int left;
    int right;
    int owner;
} rtls_edge_t;

typedef struct
{
    int slot;
    int is_tag;
    int index;
} rtls_target_t;

static int rtls_schedule_edge_count(int num_anchors)
{
    if (num_anchors < 2)
    {
        return 0;
    }

    return (num_anchors * (num_anchors - 1)) / 2;
}

static int rtls_schedule_get_edge_by_slot(
    int gateway_anchor_index,
    int num_anchors,
    int slot,
    rtls_edge_t *edge)
{
    int current_slot = 0;
    int left;
    int right;

    if (edge == 0 || slot < 0 || slot >= rtls_schedule_edge_count(num_anchors))
    {
        return -1;
    }

    for (left = 0; left < num_anchors - 1; left++)
    {
        for (right = left + 1; right < num_anchors; right++)
        {
            if (current_slot == slot)
            {
                edge->slot = slot;
                edge->left = left;
                edge->right = right;
                edge->owner =
                    (left == gateway_anchor_index || right == gateway_anchor_index) ?
                    gateway_anchor_index : left;
                return 0;
            }

            current_slot++;
        }
    }

    return -1;
}

static int rtls_schedule_next_initiator_target(
    int local_anchor_index,
    int current_slot,
    int num_anchors,
    int enable_tag_nodes,
    int num_tags,
    uint32 tag_poll_mask,
    rtls_target_t *target)
{
    int edge_count = rtls_schedule_edge_count(num_anchors);
    int total_slots = edge_count + (enable_tag_nodes ? num_tags : 0);
    int slot = current_slot;
    int tries;

    if (target == 0 || total_slots <= 0)
    {
        return -1;
    }

    for (tries = 0; tries < total_slots; tries++)
    {
        slot++;
        if (slot >= total_slots)
        {
            slot = 0;
        }

        if (slot < edge_count)
        {
            rtls_edge_t edge;

            if (rtls_schedule_get_edge_by_slot(
                    local_anchor_index,
                    num_anchors,
                    slot,
                    &edge) != 0)
            {
                continue;
            }

            if (edge.owner != local_anchor_index)
            {
                continue;
            }

            target->slot = slot;
            target->is_tag = 0;
            target->index = (edge.left == local_anchor_index) ? edge.right : edge.left;
            return slot;
        }

        if (enable_tag_nodes)
        {
            int tag_index = slot - edge_count;
            if ((tag_index >= 0) &&
                (tag_index < num_tags) &&
                ((tag_poll_mask & (1UL << tag_index)) != 0UL))
            {
                target->slot = slot;
                target->is_tag = 1;
                target->index = tag_index;
                return slot;
            }
        }
    }

    target->slot = -1;
    target->is_tag = 0;
    target->index = -1;
    return -1;
}

static int rtls_schedule_next_owned_edge_slot(
    int local_anchor_index,
    int current_slot,
    int gateway_anchor_index,
    int num_anchors)
{
    int edge_count = rtls_schedule_edge_count(num_anchors);
    int slot = current_slot;
    int tries;

    if (local_anchor_index < 0 ||
        local_anchor_index >= num_anchors ||
        edge_count <= 0)
    {
        return -1;
    }

    for (tries = 0; tries < edge_count; tries++)
    {
        rtls_edge_t edge;

        slot++;
        if (slot >= edge_count)
        {
            slot = 0;
        }

        if (rtls_schedule_get_edge_by_slot(
                gateway_anchor_index,
                num_anchors,
                slot,
                &edge) != 0)
        {
            continue;
        }

        if (edge.owner != local_anchor_index)
        {
            continue;
        }

        if (edge.left == gateway_anchor_index || edge.right == gateway_anchor_index)
        {
            continue;
        }

        return slot;
    }

    return -1;
}

static int rtls_schedule_remote_from_edge_slot(
    int local_anchor_index,
    int gateway_anchor_index,
    int num_anchors,
    int edge_slot)
{
    rtls_edge_t edge;

    if (rtls_schedule_get_edge_by_slot(
            gateway_anchor_index,
            num_anchors,
            edge_slot,
            &edge) != 0)
    {
        return -1;
    }

    if (edge.owner != local_anchor_index)
    {
        return -1;
    }

    if (edge.left == local_anchor_index)
    {
        return edge.right;
    }

    if (edge.right == local_anchor_index)
    {
        return edge.left;
    }

    return -1;
}

#endif /* RTLS_SCHEDULE_H */
