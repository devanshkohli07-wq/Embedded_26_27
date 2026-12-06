#pragma once

#include "esp_twai.h"
#include "esp_twai_onchip.h"
#include "pod_can.h"

typedef struct {
    twai_frame_t frame;
    uint8_t data[POD_CAN_LENGTH];
} pod_tx_t;

static inline esp_err_t pod_can_open(int tx, int rx, const twai_event_callbacks_t *callbacks,
                                    twai_node_handle_t *node)
{
    const twai_onchip_node_config_t config = {
        .io_cfg = {.tx = tx, .rx = rx, .quanta_clk_out = -1, .bus_off_indicator = -1},
        .bit_timing.bitrate = POD_CAN_BITRATE,
        .fail_retry_cnt = 3,
        .tx_queue_depth = 1,
        .flags.no_receive_rtr = true,
    };
    esp_err_t err = twai_new_node_onchip(&config, node);
    if (err != ESP_OK) {
        return err;
    }
    if (callbacks != NULL) {
        err = twai_node_register_event_callbacks(*node, callbacks, NULL);
    }
    if (err == ESP_OK) {
        err = twai_node_enable(*node);
    }
    if (err != ESP_OK) {
        twai_node_delete(*node);
        *node = NULL;
    }
    return err;
}

/* A single task owns this storage. Wait before reuse because TWAI queues pointers. */
static inline esp_err_t pod_can_send_frame(twai_node_handle_t node, pod_tx_t *tx, uint32_t id,
                                          bool extended, const uint8_t data[POD_CAN_LENGTH])
{
    twai_node_status_t status;
    esp_err_t err = twai_node_get_info(node, &status, NULL);
    if (err != ESP_OK) {
        return err;
    }
    if (status.state == TWAI_ERROR_BUS_OFF) {
        (void)twai_node_recover(node);
        return ESP_ERR_INVALID_STATE;
    }
    err = twai_node_transmit_wait_all_done(node, 20);
    if (err != ESP_OK) {
        return err;
    }
    memcpy(tx->data, data, sizeof(tx->data));
    tx->frame = (twai_frame_t){
        .header = {.id = id, .ide = extended},
        .buffer = tx->data,
        .buffer_len = sizeof(tx->data),
    };
    return twai_node_transmit(node, &tx->frame, 0);
}

static inline esp_err_t pod_can_send(twai_node_handle_t node, pod_tx_t *tx, uint16_t id,
                                    const uint8_t data[POD_CAN_LENGTH])
{
    return pod_can_send_frame(node, tx, id, false, data);
}
