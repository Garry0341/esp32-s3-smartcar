/**
 * @file nvs_config.c
 * @brief 参数持久化：校准数据 + 运行时参数（PID/速度/位移/舵机/补偿脉冲）NVS 存取
 *
 * 存储格式：blob = [magic uint32][runtime_params_t]。
 * 读取时校验 magic，不匹配或读取失败则回退 config.h 默认值。
 */
#include <stdint.h>
#include <stdbool.h>

#include "esp_log.h"
#include "nvs_flash.h"
#include "nvs.h"

#include "config.h"
#include "nvs_config.h"

static const char *TAG = "nvs_config";

#define NVS_NAMESPACE      "smartcar"
#define NVS_KEY_RUNTIME    "runtime"

#define NVS_MAGIC          0x534D4347u   /* "SMCF" v2（结构 mm 化，旧 v1 数据自动失效回默认） */

/* blob 包装：magic + 参数结构（不改 .h，包装结构只在 .c 内部） */
typedef struct {
    uint32_t        magic;
    runtime_params_t params;
} nvs_blob_t;

/**
 * @brief 用 config.h 默认值填充参数
 */
static void fill_defaults(runtime_params_t *p)
{
    if (p == NULL) {
        return;
    }

    p->pid_kp           = PID_KP_DEFAULT;
    p->pid_ki           = PID_KI_DEFAULT;
    p->pid_kd           = PID_KD_DEFAULT;

    p->cruise_speed     = MOTOR_CRUISE_SPEED;
    p->calib_speed      = MOTOR_CALIB_SPEED;
    p->park_speed       = MOTOR_PARK_SPEED;
    p->accel_rate       = MOTOR_ACCEL_RATE;
    p->arc_speed_mms    = ARC_SPEED_MMS_DEFAULT;

    p->branch_pickup_mm = BRANCH_PICKUP_MM_DEFAULT;
    p->branch_dropoff_mm = BRANCH_DROPOFF_MM_DEFAULT;
    p->pickup_offset_mm = PICKUP_OFFSET_MM_DEFAULT;
    p->dropoff_forward_mm = DROPOFF_FORWARD_MM_DEFAULT;
    p->pickup_return_mm = PICKUP_RETURN_MM_DEFAULT;
    p->return_goods_mm  = RETURN_GOODS_MM_DEFAULT;

    p->turn_90          = TURN_90_PULSES;
    p->turn_180         = TURN_180_PULSES;
    p->sensor_axle_comp = SENSOR_TO_AXLE_PULSES;

    p->servo_pickup     = SERVO_PICKUP_ANGLE;
    p->servo_putdown    = SERVO_PUTDOWN_ANGLE;

    p->dropoff_wait_ms  = DROPOFF_WAIT_MS;
    p->loop_wait_ms     = LOOP_WAIT_MS;
}

void nvs_config_init(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        /* NVS 分区损坏/版本不匹配：擦除后重新初始化 */
        ESP_LOGW(TAG, "nvs_flash_init returned %s, erasing...", esp_err_to_name(err));
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    /* 注意：v5.x 中 nvs_flash_init() 重复调用是幂等的（Lock::init 与 init_partition
       对已初始化分区均返回 ESP_OK），且该版本不存在 ESP_ERR_NVS_ALREADY_OPENED 错误码。
       因此这里只需处理真正的错误；如未来升级到含该错误码的版本，需在此加
       "if (err == ESP_ERR_NVS_ALREADY_OPENED) err = ESP_OK;" 防御。 */
    ESP_ERROR_CHECK(err);
    ESP_LOGI(TAG, "nvs init ok");
}

void nvs_config_load(runtime_params_t *out)
{
    if (out == NULL) {
        ESP_LOGE(TAG, "load: out is NULL");
        return;
    }

    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &handle);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "nvs_open(read) failed: %s, use defaults", esp_err_to_name(err));
        fill_defaults(out);
        return;
    }

    nvs_blob_t blob;
    size_t len = sizeof(blob);
    err = nvs_get_blob(handle, NVS_KEY_RUNTIME, &blob, &len);

    if (err != ESP_OK || len != sizeof(blob) || blob.magic != NVS_MAGIC) {
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "nvs_get_blob failed: %s, use defaults", esp_err_to_name(err));
        } else if (len != sizeof(blob)) {
            ESP_LOGW(TAG, "blob size mismatch (%u != %u), use defaults", (unsigned)len, (unsigned)sizeof(blob));
        } else {
            ESP_LOGW(TAG, "magic mismatch, use defaults");
        }
        fill_defaults(out);
    } else {
        *out = blob.params;
        ESP_LOGI(TAG, "runtime params loaded from nvs");
    }

    nvs_close(handle);
}

void nvs_config_save(const runtime_params_t *p)
{
    if (p == NULL) {
        ESP_LOGE(TAG, "save: p is NULL");
        return;
    }

    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nvs_open(write) failed: %s", esp_err_to_name(err));
        return;
    }

    nvs_blob_t blob;
    blob.magic  = NVS_MAGIC;
    blob.params = *p;

    err = nvs_set_blob(handle, NVS_KEY_RUNTIME, &blob, sizeof(blob));
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nvs_set_blob failed: %s", esp_err_to_name(err));
        nvs_close(handle);
        return;
    }

    err = nvs_commit(handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nvs_commit failed: %s", esp_err_to_name(err));
    } else {
        ESP_LOGI(TAG, "runtime params saved to nvs");
    }

    nvs_close(handle);
}

void nvs_config_reset(runtime_params_t *out)
{
    if (out == NULL) {
        ESP_LOGE(TAG, "reset: out is NULL");
        return;
    }
    fill_defaults(out);
    nvs_config_save(out);
    ESP_LOGI(TAG, "runtime params reset to defaults");
}
