#include <string.h>
#include "bt_link.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_gap_bt_api.h"
#include "esp_spp_api.h"
#include "freertos/FreeRTOS.h"
#include "freertos/stream_buffer.h"

// based on esp-idf example bluetooth/bluedroid/classic_bt/bt_spp_acceptor

#define DEVICE_NAME "robot_stefan"
#define RX_BUF_SIZE 512

static const char *TAG = "bt_link";

static StreamBufferHandle_t rx_buf;
static volatile uint32_t spp_handle = 0;   // 0 = not connected
static volatile bool connected = false;

static void gap_cb(
    esp_bt_gap_cb_event_t event,
    esp_bt_gap_cb_param_t *param
)
{
    switch (event) {
    case ESP_BT_GAP_AUTH_CMPL_EVT:
        if (param->auth_cmpl.stat == ESP_BT_STATUS_SUCCESS) {
            ESP_LOGI(TAG, "paired with %s", param->auth_cmpl.device_name);
        } else {
            ESP_LOGW(TAG, "pairing failed, status %d", param->auth_cmpl.stat);
        }
        break;
    case ESP_BT_GAP_CFM_REQ_EVT:
        // windows asks "is the number the same?", we just say yes
        esp_bt_gap_ssp_confirm_reply(param->cfm_req.bda, true);
        break;
    case ESP_BT_GAP_PIN_REQ_EVT: {
        // old devices without SSP, pin 1234
        esp_bt_pin_code_t pin = {'1', '2', '3', '4'};
        esp_bt_gap_pin_reply(param->pin_req.bda, true, 4, pin);
        break;
    }
    default:
        break;
    }
}

static void spp_cb(
    esp_spp_cb_event_t event,
    esp_spp_cb_param_t *param
)
{
    switch (event) {
    case ESP_SPP_INIT_EVT:
        // stack ready, set the name and start waiting for the laptop
        esp_bt_gap_set_device_name(DEVICE_NAME);
        esp_spp_start_srv(ESP_SPP_SEC_AUTHENTICATE, ESP_SPP_ROLE_SLAVE, 0, "SPP_SERVER");
        break;
    case ESP_SPP_START_EVT:
        // now the laptop can find us
        esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_GENERAL_DISCOVERABLE);
        ESP_LOGI(TAG, "visible as %s", DEVICE_NAME);
        break;
    case ESP_SPP_SRV_OPEN_EVT:
        spp_handle = param->srv_open.handle;
        connected = true;
        ESP_LOGI(TAG, "app connected");
        break;
    case ESP_SPP_CLOSE_EVT:
        connected = false;
        spp_handle = 0;
        ESP_LOGI(TAG, "app disconnected");
        break;
    case ESP_SPP_DATA_IND_EVT: {
        // runs in the BT task, so only copy the bytes and get out
        size_t n = xStreamBufferSend(rx_buf, param->data_ind.data, param->data_ind.len, 0);
        if (n < param->data_ind.len) {
            ESP_LOGW(TAG, "rx buffer full, lost %d bytes", param->data_ind.len - n);
        }
        break;
    }
    default:
        break;
    }
}

esp_err_t bt_link_init(
    void
)
{
    esp_err_t err;

    rx_buf = xStreamBufferCreate(RX_BUF_SIZE, 1);
    if (rx_buf == NULL) {
        return ESP_ERR_NO_MEM;
    }

    // BT stack keeps pairing keys in NVS
    err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        err = nvs_flash_init();
    }
    if (err != ESP_OK) {
        return err;
    }

    // we dont use BLE, give its memory back
    esp_bt_controller_mem_release(ESP_BT_MODE_BLE);

    esp_bt_controller_config_t ctrl_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    err = esp_bt_controller_init(&ctrl_cfg);
    if (err != ESP_OK) {
        return err;
    }
    err = esp_bt_controller_enable(ESP_BT_MODE_CLASSIC_BT);
    if (err != ESP_OK) {
        return err;
    }

    esp_bluedroid_config_t host_cfg = BT_BLUEDROID_INIT_CONFIG_DEFAULT();
    err = esp_bluedroid_init_with_cfg(&host_cfg);
    if (err != ESP_OK) {
        return err;
    }
    err = esp_bluedroid_enable();
    if (err != ESP_OK) {
        return err;
    }

    err = esp_bt_gap_register_callback(gap_cb);
    if (err != ESP_OK) {
        return err;
    }
    err = esp_spp_register_callback(spp_cb);
    if (err != ESP_OK) {
        return err;
    }

    // "just works" pairing, no pin typing on the laptop
    esp_bt_io_cap_t iocap = ESP_BT_IO_CAP_NONE;
    esp_bt_gap_set_security_param(ESP_BT_SP_IOCAP_MODE, &iocap, sizeof(iocap));

    esp_spp_cfg_t spp_cfg = {
        .mode = ESP_SPP_MODE_CB,
        .enable_l2cap_ertm = true,
        .tx_buffer_size = 0,
    };
    // rest happens in spp_cb after ESP_SPP_INIT_EVT
    return esp_spp_enhanced_init(&spp_cfg);
}

bool bt_link_connected(
    void
)
{
    return connected;
}

size_t bt_link_read(
    uint8_t *buf,
    size_t max_len,
    uint32_t timeout_ms
)
{
    return xStreamBufferReceive(rx_buf, buf, max_len, pdMS_TO_TICKS(timeout_ms));
}

esp_err_t bt_link_write(
    const uint8_t *data,
    size_t len
)
{
    if (!connected) {
        return ESP_ERR_INVALID_STATE;
    }
    // esp_spp_write copies the data, buffer can be reused after this
    return esp_spp_write(spp_handle, len, (uint8_t *)data);
}
