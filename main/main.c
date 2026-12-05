#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <stdio.h>

#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "driver/gpio.h"

#include "easy_gpio.h"
#include "lora.h"

#if CONFIG_FREERTOS_HZ < 1000
#error "Atur CONFIG_FREERTOS_HZ=1000 agar polling dan timer millisecond konsisten"
#endif

#if !defined(CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG) || !CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
#error "GPIO20/21 PRS membutuhkan konsol USB Serial JTAG dan UART0 nonaktif"
#endif

static const char *TAG = "PRS_PANTRY";

/* Trial diagnostik ring 1->2->5->1. Semua node memakai format 3 byte.
 * Mode fisik default untuk uji meja tombol GPIO9. Mode 1 menolak gerakan manual/pick.
 * Untuk pengukuran radio murni, pilih mode 1 dan putus suplai aktuator. */
#define RING_DIAG_ONLY        0
#define RING_GUARD_MS         5U
#define RING_TX_TIMEOUT_MS   20U

typedef struct {
    uint32_t rx, accepted, last_ms, max_gap_ms;
    int16_t rssi;
    float snr;
} ring_diag_peer_t;

static portMUX_TYPE s_diag_mux = portMUX_INITIALIZER_UNLOCKED;
static ring_diag_peer_t s_diag_peer[6];
static uint32_t s_diag_crc, s_diag_len, s_diag_other;
static uint32_t s_diag_tx_ok, s_diag_tx_fail, s_diag_tx_last_us, s_diag_tx_max_us;

static bool diag_rx(const lora_packet_t *p)
{
    bool ok = false;
    portENTER_CRITICAL(&s_diag_mux);
    if (!p->crc_ok) s_diag_crc++;
    else if (p->len != 3) s_diag_len++;
    else if (p->data[0] < 1 || p->data[0] > 5) s_diag_other++;
    else {
        ring_diag_peer_t *d = &s_diag_peer[p->data[0]];
        d->rx++;
        d->rssi = p->rssi;
        d->snr = p->snr;
        ok = true;
    }
    portEXIT_CRITICAL(&s_diag_mux);
    return ok;
}

static void diag_accept(uint8_t id)
{
    if (id < 1 || id > 5) return;
    uint32_t now = (uint32_t)(esp_timer_get_time() / 1000);
    portENTER_CRITICAL(&s_diag_mux);
    ring_diag_peer_t *d = &s_diag_peer[id];
    if (d->accepted) {
        uint32_t gap = now - d->last_ms;
        if (gap > d->max_gap_ms) d->max_gap_ms = gap;
    }
    d->accepted++;
    d->last_ms = now;
    portEXIT_CRITICAL(&s_diag_mux);
}

static esp_err_t ring_send(lora_t *radio, const uint8_t *pkt, size_t len)
{
    /* Dipanggil dari mechanism_task (bukan on_rx) agar task RX LoRa tidak terblokir saat guard/TX. */
    if (RING_GUARD_MS) vTaskDelay(pdMS_TO_TICKS(RING_GUARD_MS) + 1);
    int64_t start = esp_timer_get_time();
    esp_err_t err = lora_send(radio, pkt, len, RING_TX_TIMEOUT_MS);
    uint32_t elapsed = (uint32_t)(esp_timer_get_time() - start);
    portENTER_CRITICAL(&s_diag_mux);
    if (err == ESP_OK) s_diag_tx_ok++;
    else s_diag_tx_fail++;
    s_diag_tx_last_us = elapsed;
    if (elapsed > s_diag_tx_max_us) s_diag_tx_max_us = elapsed;
    portEXIT_CRITICAL(&s_diag_mux);
    return err;
}

static void diag_report(uint8_t self)
{
    ring_diag_peer_t peer[6];
    uint32_t crc, len, other, txok, txfail, txlast, txmax;
    portENTER_CRITICAL(&s_diag_mux);
    for (int i = 0; i < 6; i++) peer[i] = s_diag_peer[i];
    crc = s_diag_crc;
    len = s_diag_len;
    other = s_diag_other;
    txok = s_diag_tx_ok;
    txfail = s_diag_tx_fail;
    txlast = s_diag_tx_last_us;
    txmax = s_diag_tx_max_us;
    portEXIT_CRITICAL(&s_diag_mux);

    uint32_t now = (uint32_t)(esp_timer_get_time() / 1000);
    ESP_LOGI(TAG, "RADIO: tx_ok=%lu tx_fail=%lu tx_last=%lu us tx_max=%lu us crc=%lu bad_len=%lu other=%lu",
             (unsigned long)txok, (unsigned long)txfail, (unsigned long)txlast,
             (unsigned long)txmax, (unsigned long)crc, (unsigned long)len, (unsigned long)other);
    const uint8_t ids[] = {1, 2, 5};
    for (unsigned i = 0; i < sizeof(ids) / sizeof(ids[0]); i++) {
        uint8_t id = ids[i];
        if (id == self) continue;
        const ring_diag_peer_t *d = &peer[id];
        if (!d->accepted) {
            ESP_LOGI(TAG, "RX%u: raw=%lu valid=0 age=NA max_gap=NA RSSI=%d SNR=%.1f",
                     (unsigned)id, (unsigned long)d->rx, (int)d->rssi, (double)d->snr);
        } else {
            ESP_LOGI(TAG, "RX%u: raw=%lu valid=%lu age=%lu ms max_gap=%lu ms RSSI=%d SNR=%.1f",
                     (unsigned)id, (unsigned long)d->rx, (unsigned long)d->accepted,
                     (unsigned long)(now - d->last_ms), (unsigned long)d->max_gap_ms,
                     (int)d->rssi, (double)d->snr);
        }
    }
}

typedef enum {
    NODE_MAIN   = 1,
    NODE_PANTRY = 2,
    NODE_ICE    = 3,
    NODE_OVEN   = 4,
    NODE_DRONE  = 5
} node_id_t;

static const uint8_t s_node_id = NODE_PANTRY;

#define PIN_LORA_SCK     4
#define PIN_LORA_MISO    5
#define PIN_LORA_MOSI    6
#define PIN_LORA_NSS     7
#define PIN_LORA_RST     8
#define PIN_LORA_DIO0    2

#define PIN_SR_LATCH     0
#define PIN_SR_CLK       3
#define PIN_SR_DATA      10
#define PIN_EN_MOTOR     1

#define PIN_SERVO        20
#define PIN_SW_DOCK      21
#define PIN_BTN_MANUAL   9

/* Trial integrasi tiga node pada rig diam dan drone terpasang aman. */
#define DOCK_ACTIVE_LEVEL      LOW

/* true: operator mengonfirmasi docking pada rig diam via serial.
 * false: docking dibaca dari limit switch GPIO21 aktif LOW.
 * Mode serial bukan deteksi posisi fisik; jangan digunakan untuk operasi terbang. */
static const bool DOCK_VIA_SERIAL = false;
#define ENABLE_MANUAL_BUTTON  1

#define TOTAL_SLOT       12
#define DOCK_SIDES       6
#define PKT_LEN          3
_Static_assert(PKT_LEN == 3, "Paket LoRa harus 3 byte");
_Static_assert(TOTAL_SLOT == DOCK_SIDES * 2, "Setiap sisi punya 2 jalur stok");

#define LORA_FREQ_HZ     433000000
#define LORA_TX_POWER_MW 9.0f
#define TASK_POLL_MS     5
#define SR_EDGE_DELAY_US 5U
#define STATUS_LOG_MS    5000
#define TX_ERROR_LOG_MS  10000
#define DOCK_DEBOUNCE_MS 30
#define BUTTON_DEBOUNCE_MS 30
#define SERVO_PWM_HZ     50
#define SERVO_PWM_BITS   13
#define SERVO_US_GREEN   2000
#define SERVO_US_RED     2300
#define SERVO_DELAY_MS   100
#define PRS_N20_TRAVEL_MM                  660UL
#define PRS_N20_ASSUMED_OUTPUT_RPM         300UL
#define PRS_N20_ASSUMED_PULLEY_DIAMETER_MM 9UL
#define PRS_N20_PI_SCALED                 3141593ULL
#define PRS_N20_TRAVEL_TIME_MS ((PRS_N20_TRAVEL_MM * 60000000000ULL + (PRS_N20_ASSUMED_OUTPUT_RPM * PRS_N20_ASSUMED_PULLEY_DIAMETER_MM * PRS_N20_PI_SCALED) - 1ULL) / (PRS_N20_ASSUMED_OUTPUT_RPM * PRS_N20_ASSUMED_PULLEY_DIAMETER_MM * PRS_N20_PI_SCALED))
#define PRS_MOTOR_STOP_MARGIN_MS   2000UL
#define PULL_MS                    PRS_N20_TRAVEL_TIME_MS /* Ganti dengan waktu tempuh terukur setelah kalibrasi. */
#define PRS_BACKUP_MS              (PULL_MS + PRS_MOTOR_STOP_MARGIN_MS)
#define DRONE_FRESH_MS             1000U
#define PULL_TELEMETRY_TIMEOUT_MS  8000U

typedef enum {
    CMD_NONE     = 0x0,
    CMD_MAIN1    = 0x1,
    CMD_MAIN2    = 0x2,
    CMD_OPT1     = 0x3,
    CMD_OPT2     = 0x4,
    CMD_SW_DRONE = 0x5,
    CMD_SW_CAM   = 0x6
} command_t;

typedef enum {
    LANE_GREEN = 0,
    LANE_RED   = 1,
    LANE_NONE  = 2
} lane_t;

typedef enum {
    PULL_IDLE = 0,
    PULL_SERVO_SETTLING,
    PULL_MOTOR_ON
} pull_stage_t;

typedef struct {
    pull_stage_t stage;
    lane_t       lane;
    int          stock_slot;
    int          mag_side;
    uint32_t     stage_since_ms;
} pull_state_t;

typedef enum {
    DOCK_CONSOLE_OFF,
    DOCK_CONSOLE_ON,
    DOCK_CONSOLE_STATUS,
    DOCK_CONSOLE_STOP
} dock_console_cmd_t;

typedef struct {
    uint8_t  cmd;
    uint8_t  target;
    uint32_t received_ms;
} pick_cmd_t;

typedef enum {
    MOTOR_RUNNING = 0,
    MOTOR_NORMAL_STOP,
    MOTOR_BACKUP_STOP
} motor_stop_t;

static lora_t *s_radio;
static QueueHandle_t s_cmd_q;
static QueueHandle_t s_dock_console_q;
static TaskHandle_t s_mech_task;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

static bool s_stock_used[TOTAL_SLOT];
static bool s_mag_side_used[DOCK_SIDES];
static bool s_is_docked;
/* Hanya mechanism_task yang membaca/mengubah s_serial_dock, s_motor_mask, dan s_manual_active */
static bool s_serial_dock = false;
static uint16_t s_motor_mask;
static bool s_recovery_required;
static bool s_manual_active;

static const uint8_t s_motor_bit[TOTAL_SLOT] = {
    14, 8, 5, 4, 7, 6, 1, 2, 0, 3, 9, 10
};

static lane_t s_current_lane = LANE_NONE;
static uint32_t s_lane_changed_ms;
static pull_state_t s_pull = {
    .stage = PULL_IDLE,
    .lane = LANE_NONE,
    .stock_slot = -1,
    .mag_side = -1
};

static uint8_t s_active_id;
static uint8_t s_last_seq;
static bool s_seq_seen;
static uint8_t s_event_target;
static uint8_t s_event_toggle;
static uint8_t s_pull_target;
static uint32_t s_last_main_ms;
static bool s_main_seen;

static esp_timer_handle_t s_motor_normal;
static esp_timer_handle_t s_motor_watchdog;
static portMUX_TYPE s_timer_mux = portMUX_INITIALIZER_UNLOCKED;
static bool s_motor_timer_armed;
static int64_t s_normal_deadline_us;
static int64_t s_backup_deadline_us;
static motor_stop_t s_motor_stop_reason;

static uint32_t s_rx_main;
static uint32_t s_tx_count;
static uint32_t s_tx_failed;
static uint32_t s_tx_error_logged_ms;
static bool s_tx_error_active;
static bool s_tx_error_notified;
static bool s_tx_status_pending;

static uint8_t s_event_pending;
static bool s_drone_undocked_since_event;
static bool s_dock_synced;
static uint8_t s_drone_slots[DOCK_SIDES];
static uint8_t s_remote_drone_id;
static uint32_t s_sync_count;
static uint32_t s_last_drone_ms;
static bool s_drone_seen;

static uint16_t motor_bit_mask(int index)
{
    if (index < 0 || index >= TOTAL_SLOT) return 0;
    return (uint16_t)(1U << s_motor_bit[index]);
}

static uint32_t servo_us_to_duty(uint16_t us)
{
    return (uint32_t)(((uint64_t)us * ((1UL << SERVO_PWM_BITS) - 1) + 10000) / 20000);
}

static esp_err_t set_lane(lane_t lane)
{
    lane_t cur;
    portENTER_CRITICAL(&s_mux);
    cur = s_current_lane;
    portEXIT_CRITICAL(&s_mux);

    if (lane == cur) return ESP_OK;
    if (lane != LANE_GREEN && lane != LANE_RED) return ESP_ERR_INVALID_ARG;

    const uint16_t us = (lane == LANE_GREEN) ? SERVO_US_GREEN : SERVO_US_RED;
    esp_err_t err = analogWrite(PIN_SERVO, servo_us_to_duty(us));
    if (err == ESP_OK) {
        portENTER_CRITICAL(&s_mux);
        s_current_lane = lane;
        s_lane_changed_ms = millis();
        portEXIT_CRITICAL(&s_mux);
        ESP_LOGD(TAG, "Jalur servo: %s", lane == LANE_GREEN ? "HIJAU" : "MERAH");
    } else {
        ESP_LOGE(TAG, "Gagal mengatur servo jalur: %s", esp_err_to_name(err));
    }
    return err;
}

static void sr_write(uint16_t value)
{
    digitalWrite(PIN_SR_CLK, LOW);
    digitalWrite(PIN_SR_LATCH, LOW);
    esp_rom_delay_us(SR_EDGE_DELAY_US);
    for (int bit = 15; bit >= 0; --bit) {
        digitalWrite(PIN_SR_DATA, (value >> bit) & 1U);
        esp_rom_delay_us(SR_EDGE_DELAY_US);
        digitalWrite(PIN_SR_CLK, HIGH);
        esp_rom_delay_us(SR_EDGE_DELAY_US);
        digitalWrite(PIN_SR_CLK, LOW);
        esp_rom_delay_us(SR_EDGE_DELAY_US);
    }
    digitalWrite(PIN_SR_LATCH, HIGH);
    esp_rom_delay_us(SR_EDGE_DELAY_US);
    digitalWrite(PIN_SR_LATCH, LOW);
}

static void service_sr_refresh(void)
{
    portENTER_CRITICAL(&s_timer_mux);
    bool active = s_motor_timer_armed && s_motor_stop_reason == MOTOR_RUNNING;
    portEXIT_CRITICAL(&s_timer_mux);
    sr_write(active ? s_motor_mask : 0);
}

static motor_stop_t motor_stop_reason(void)
{
    portENTER_CRITICAL(&s_timer_mux);
    motor_stop_t reason = s_motor_stop_reason;
    portEXIT_CRITICAL(&s_timer_mux);
    return reason;
}

static void motor_timer_expired(motor_stop_t reason)
{
    int64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&s_timer_mux);
    int64_t deadline = (reason == MOTOR_NORMAL_STOP) ? s_normal_deadline_us : s_backup_deadline_us;
    if (s_motor_timer_armed && now >= deadline && s_motor_stop_reason == MOTOR_RUNNING) {
        gpio_set_level((gpio_num_t)PIN_EN_MOTOR, 0);
        s_motor_stop_reason = (now >= s_backup_deadline_us) ? MOTOR_BACKUP_STOP : reason;
        s_motor_timer_armed = false;
    }
    portEXIT_CRITICAL(&s_timer_mux);
}

static void motor_normal_callback(void *arg)
{
    (void)arg;
    motor_timer_expired(MOTOR_NORMAL_STOP);
}

static void motor_watchdog_callback(void *arg)
{
    (void)arg;
    motor_timer_expired(MOTOR_BACKUP_STOP);
}

static void motor_timers_cancel(void)
{
    portENTER_CRITICAL(&s_timer_mux);
    gpio_set_level((gpio_num_t)PIN_EN_MOTOR, 0);
    s_motor_timer_armed = false;
    s_motor_stop_reason = MOTOR_RUNNING;
    portEXIT_CRITICAL(&s_timer_mux);
    if (s_motor_normal) (void)esp_timer_stop(s_motor_normal);
    if (s_motor_watchdog) (void)esp_timer_stop(s_motor_watchdog);
}

static bool dock_physical_active(void)
{
    return digitalRead(PIN_SW_DOCK) == DOCK_ACTIVE_LEVEL;
}

static bool dock_input_active(void)
{
    return DOCK_VIA_SERIAL ? s_serial_dock : dock_physical_active();
}

static bool motor_timers_start(uint32_t duration_ms, uint32_t backup_ms)
{
    motor_timers_cancel();

    pull_stage_t stage;
    bool docked;
    portENTER_CRITICAL(&s_mux);
    stage = s_pull.stage;
    docked = s_is_docked;
    portEXIT_CRITICAL(&s_mux);

    bool motion_allowed = (stage == PULL_SERVO_SETTLING && docked && dock_input_active()) ||
                          (s_manual_active && !docked && !dock_input_active() && !dock_physical_active());
    if (!motion_allowed) return false;

    int64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&s_timer_mux);
    s_normal_deadline_us = now + (int64_t)duration_ms * 1000;
    s_backup_deadline_us = now + (int64_t)backup_ms * 1000;
    s_motor_timer_armed = true;
    portEXIT_CRITICAL(&s_timer_mux);

    esp_err_t err = esp_timer_start_once(s_motor_watchdog, (uint64_t)backup_ms * 1000);
    if (err == ESP_OK) err = esp_timer_start_once(s_motor_normal, (uint64_t)duration_ms * 1000);
    if (err != ESP_OK) {
        motor_timers_cancel();
        ESP_LOGE(TAG, "Motor tidak dijalankan: timer gagal (%s)", esp_err_to_name(err));
        return false;
    }

    portENTER_CRITICAL(&s_timer_mux);
    bool ready = s_motor_timer_armed && s_motor_stop_reason == MOTOR_RUNNING &&
                 esp_timer_get_time() < s_normal_deadline_us;
    if (ready) ready = (gpio_set_level((gpio_num_t)PIN_EN_MOTOR, 1) == ESP_OK);
    portEXIT_CRITICAL(&s_timer_mux);

    if (!ready) motor_timers_cancel();
    return ready;
}

static bool motor_set(int index, bool on)
{
    if (index < 0 || index >= TOTAL_SLOT) return false;
    motor_timers_cancel();
    s_motor_mask = 0;
    sr_write(0);
    if (!on) return true;

    pull_stage_t stage;
    int slot;
    bool docked;
    portENTER_CRITICAL(&s_mux);
    stage = s_pull.stage;
    slot = s_pull.stock_slot;
    docked = s_is_docked;
    portEXIT_CRITICAL(&s_mux);

    if (s_manual_active || !docked || !dock_input_active() ||
        stage != PULL_SERVO_SETTLING || slot != index) {
        ESP_LOGW(TAG, "Motor %d ditolak: kondisi dock/pick tidak valid", index + 1);
        return false;
    }

    s_motor_mask = motor_bit_mask(index);
    sr_write(s_motor_mask); /* EN masih LOW. */
    if (!motor_timers_start((uint32_t)PULL_MS, (uint32_t)PRS_BACKUP_MS)) {
        s_motor_mask = 0;
        sr_write(0);
        return false;
    }
    ESP_LOGI(TAG, "MOTOR %d ON | bit=%u mask=0x%04X | timer=%llu ms",
             index + 1, (unsigned)s_motor_bit[index], (unsigned)s_motor_mask,
             (unsigned long long)PULL_MS);
    return true;
}

static void motors_off(void)
{
    motor_timers_cancel();
    s_motor_mask = 0;
    sr_write(0);
}

static void manual_finish(const char *reason)
{
    motors_off();
    s_manual_active = false;
    portENTER_CRITICAL(&s_mux);
    s_recovery_required = true;
    portEXIT_CRITICAL(&s_mux);
    xQueueReset(s_cmd_q);
    ESP_LOGW(TAG, "MANUAL12 OFF: %s; periksa semua carrier dan rekonsiliasi sebelum pick", reason);
}

static void manual_start(void)
{
    bool docked;
    pull_stage_t stage;
    uint8_t event_pending;
    portENTER_CRITICAL(&s_mux);
    docked = s_is_docked;
    stage = s_pull.stage;
    event_pending = s_event_pending;
    portEXIT_CRITICAL(&s_mux);

    if (RING_DIAG_ONLY || docked || dock_input_active() || dock_physical_active() ||
        stage != PULL_IDLE || event_pending != 0 || s_manual_active) {
        ESP_LOGW(TAG, "MANUAL12 ditolak: mode/posisi dock/pick/event tidak aman");
        return;
    }

    motors_off();
    xQueueReset(s_cmd_q);
    portENTER_CRITICAL(&s_mux);
    s_recovery_required = true;
    portEXIT_CRITICAL(&s_mux);
    s_manual_active = true;
    for (int i = 0; i < TOTAL_SLOT; ++i) s_motor_mask |= motor_bit_mask(i);
    sr_write(s_motor_mask);
    if (!motor_timers_start((uint32_t)PULL_MS, (uint32_t)PRS_BACKUP_MS)) {
        manual_finish("timer gagal");
        return;
    }
    ESP_LOGI(TAG, "MANUAL12 ON mask=0x%04X timer=%llu ms backup=%llu ms",
             (unsigned)s_motor_mask, (unsigned long long)PULL_MS, (unsigned long long)PRS_BACKUP_MS);
}

static void service_manual_run(void)
{
    if (!s_manual_active) return;

    bool docked;
    portENTER_CRITICAL(&s_mux);
    docked = s_is_docked;
    portEXIT_CRITICAL(&s_mux);

    if (docked || dock_input_active() || dock_physical_active()) {
        manual_finish("dock aktif");
        return;
    }
    motor_stop_t reason = motor_stop_reason();
    if (reason == MOTOR_NORMAL_STOP) manual_finish("timer normal selesai; limit switch tidak dibaca MCU");
    else if (reason == MOTOR_BACKUP_STOP) manual_finish("backup timeout");
}

static void reset_pull_state(void)
{
    portENTER_CRITICAL(&s_mux);
    s_pull.stage = PULL_IDLE;
    s_pull.lane = LANE_NONE;
    s_pull.stock_slot = -1;
    s_pull.mag_side = -1;
    portEXIT_CRITICAL(&s_mux);
}

static void abort_pull(void)
{
    pull_stage_t prev_stage;
    portENTER_CRITICAL(&s_mux);
    prev_stage = s_pull.stage;
    portEXIT_CRITICAL(&s_mux);
    if (prev_stage == PULL_IDLE) return;

    bool posisi_tidak_pasti = (prev_stage == PULL_MOTOR_ON);
    motors_off();
    reset_pull_state();
    if (posisi_tidak_pasti) {
        portENTER_CRITICAL(&s_mux);
        s_recovery_required = true;
        portEXIT_CRITICAL(&s_mux);
        ESP_LOGW(TAG, "PICK TERKUNCI: posisi carrier tidak pasti; periksa magazine, siapkan stok dan rekonsiliasi sistem");
    }
    ESP_LOGD(TAG, "Pengambilan dihentikan, motor dimatikan");
}

static void send_status(void)
{
    uint8_t red = 0, green = 0, landed = 0, event = 0, target = 0, toggle = 0;
    portENTER_CRITICAL(&s_mux);
    for (int i = 0; i < DOCK_SIDES; i++) {
        if (!s_stock_used[2 * i])     green++;
        if (!s_stock_used[2 * i + 1]) red++;
    }
    landed = s_is_docked ? 1 : 0;
    target = s_active_id;
    event = (s_event_target == target) ? s_event_pending : 0;
    toggle = s_event_toggle;
    portEXIT_CRITICAL(&s_mux);

    const uint8_t pkt[PKT_LEN] = {
        s_node_id,
        (uint8_t)((red << 4) | green),
        (uint8_t)((toggle << 7) | (target << 5) | (landed << 4) | event)
    };
    esp_err_t err = ring_send(s_radio, pkt, PKT_LEN);
    if (err == ESP_OK) {
        s_tx_count++;
        if (s_tx_error_active && s_tx_error_notified) {
            ESP_LOGI(TAG, "TX Pantry pulih, total gagal=%lu", (unsigned long)s_tx_failed);
            s_tx_error_notified = false;
        }
        s_tx_error_active = false;
    } else {
        s_tx_failed++;
        uint32_t now_ms = millis();
        if (s_tx_failed == 1 || (uint32_t)(now_ms - s_tx_error_logged_ms) >= TX_ERROR_LOG_MS) {
            ESP_LOGE(TAG, "TX Pantry gagal (%s), total=%lu",
                     esp_err_to_name(err), (unsigned long)s_tx_failed);
            s_tx_error_logged_ms = now_ms;
            s_tx_error_notified = true;
        }
        s_tx_error_active = true;
    }
}

static void handle_main_command(uint8_t cmd, uint8_t target, uint8_t seq)
{
    if (cmd == CMD_NONE) {
        if (!s_seq_seen || (uint8_t)(seq - s_last_seq) < 128) {
            s_seq_seen = true;
            s_last_seq = seq;
        }
        return;
    }
    if (!s_seq_seen) {
        ESP_LOGD(TAG, "Perintah Main diabaikan: menunggu sinkronisasi seq (CMD_NONE)");
        return;
    }
    uint8_t delta = (uint8_t)(seq - s_last_seq);
    if (delta == 0 || delta >= 128) return;
    s_last_seq = seq;
    if (cmd != CMD_MAIN1 && cmd != CMD_MAIN2) return;
    if (RING_DIAG_ONLY) return; /* Jangan enqueue picking saat diagnosis radio. */

    ESP_LOGI(TAG, "RX CMD 0x%02X target=%u seq=%u", (unsigned)cmd, (unsigned)target, (unsigned)seq);
    pick_cmd_t item = { cmd, target, millis() };
    if (xQueueSend(s_cmd_q, &item, 0) != pdTRUE) {
        ESP_LOGW(TAG, "Antrean pick penuh");
    }
}

static void on_rx(lora_t *radio, const lora_packet_t *p, void *ctx)
{
    (void)radio;
    (void)ctx;
    if (!diag_rx(p)) return;

    if (p->data[0] == NODE_MAIN) {
        uint8_t target = p->data[1] & 0x0F;
        uint8_t cmd = p->data[1] >> 4;
        if (target < 1 || target > 3 || cmd > CMD_SW_CAM) return;

        portENTER_CRITICAL(&s_mux);
        if (s_active_id != target) {
            s_active_id = target;
            s_dock_synced = false;
            s_drone_seen = false;
            s_last_drone_ms = 0;
        }
        s_main_seen = true;
        s_last_main_ms = millis();
        s_rx_main++;
        s_tx_status_pending = true;
        portEXIT_CRITICAL(&s_mux);

        diag_accept(NODE_MAIN);
        handle_main_command(cmd, target, p->data[2]);
        if (s_mech_task) xTaskNotifyGive(s_mech_task);
        return;
    }

    if (p->data[0] != NODE_DRONE) return;
    uint8_t drone_id = (uint8_t)((p->data[1] >> 4) & 3u);
    bool ack_valid = (p->data[1] & 0x80u) != 0;
    uint8_t ack_toggle = (p->data[1] >> 6) & 1u;
    if (drone_id < 1 || drone_id > 3) return;

    uint16_t slots = (uint16_t)(((p->data[1] & 0x0Fu) << 8) | p->data[2]);
    uint8_t remote[DOCK_SIDES];
    for (int i = 0; i < DOCK_SIDES; ++i) {
        remote[i] = (uint8_t)((slots >> (10 - i * 2)) & 0x03u);
        if (remote[i] > 2) return;
    }

    uint8_t ack = 0;
    uint8_t stale_event = 0;
    uint8_t stale_target = 0;
    uint8_t dropped_cleared_event = 0;
    bool stok_habis = false;

    portENTER_CRITICAL(&s_mux);
    if (drone_id != s_active_id) {
        portEXIT_CRITICAL(&s_mux);
        return;
    }
    s_remote_drone_id = drone_id;
    s_drone_seen = true;
    s_last_drone_ms = millis();
    for (int i = 0; i < DOCK_SIDES; ++i) s_drone_slots[i] = remote[i];
    s_dock_synced = s_is_docked;

    if (s_event_pending != 0 && s_event_target != drone_id &&
        s_is_docked && s_pull.stage == PULL_IDLE) {
        stale_event = s_event_pending;
        stale_target = s_event_target;
        s_event_pending = 0;
        s_drone_undocked_since_event = false;
    }

    if (s_event_pending != 0 && s_event_target == drone_id) {
        uint8_t event = s_event_pending;
        int index = (event - 1) % DOCK_SIDES;
        uint8_t color = (event <= DOCK_SIDES) ? 2 : 1;
        if (ack_valid && ack_toggle == s_event_toggle && remote[index] == color) {
            ack = event;
            s_event_pending = 0;
            s_drone_undocked_since_event = false;
            s_sync_count++;
            stok_habis = true;
            for (int i = 0; i < TOTAL_SLOT; i++) {
                if (!s_stock_used[i]) {
                    stok_habis = false;
                    break;
                }
            }
        } else if (s_is_docked && s_pull.stage == PULL_IDLE &&
                   s_drone_undocked_since_event && remote[index] == 0) {
            dropped_cleared_event = event;
            s_event_pending = 0;
            s_drone_undocked_since_event = false;
        }
    }

    if (s_is_docked && s_pull.stage == PULL_IDLE && s_event_pending == 0) {
        for (int i = 0; i < DOCK_SIDES; ++i) {
            s_mag_side_used[i] = (remote[i] != 0);
        }
    }
    portEXIT_CRITICAL(&s_mux);

    /* Dipanggil di luar s_mux agar tidak nested spinlock dengan s_diag_mux */
    diag_accept(NODE_DRONE);

    if (stale_event) {
        ESP_LOGW(TAG, "Event tertunda (%u) Drone %u dibersihkan: Drone %u aktif di dock",
                 (unsigned)stale_event, (unsigned)stale_target, (unsigned)drone_id);
    }
    if (dropped_cleared_event) {
        ESP_LOGW(TAG, "Event tertunda (%u) Drone %u dibersihkan: slot sudah kosong setelah drop",
                 (unsigned)dropped_cleared_event, (unsigned)drone_id);
    }
    if (ack) {
        ESP_LOGI(TAG, "SINKRON OK: Drone slot %u=%s",
                 (unsigned)((ack - 1) % DOCK_SIDES + 1),
                 (ack <= DOCK_SIDES) ? "HIJAU" : "MERAH");
        if (stok_habis) {
            ESP_LOGW(TAG, "SEMUA STOK HABIS: lepas Drone, kembalikan carrier dan isi ulang 12 payload");
            ESP_LOGW(TAG, "Stok habis: isi ulang dan rekonsiliasi saat seluruh sistem dihentikan");
        }
    }
}

static void start_pull(lane_t lane, uint32_t now, uint8_t target)
{
    if (RING_DIAG_ONLY) return;
    if (s_manual_active) {
        ESP_LOGW(TAG, "Pick ditolak: mode servis manual");
        return;
    }

    bool docked, recovery, dock_synced, drone_seen;
    uint32_t last_drone_ms;
    uint8_t event_pending;
    pull_stage_t stage;

    portENTER_CRITICAL(&s_mux);
    docked = s_is_docked;
    recovery = s_recovery_required;
    dock_synced = s_dock_synced;
    drone_seen = s_drone_seen;
    last_drone_ms = s_last_drone_ms;
    event_pending = s_event_pending;
    stage = s_pull.stage;
    portEXIT_CRITICAL(&s_mux);

    if (!docked || !dock_input_active()) {
        ESP_LOGW(TAG, "Pick ditolak: dock belum aktif (%s)", DOCK_VIA_SERIAL ? "serial" : "GPIO21");
        return;
    }
    if (recovery) {
        ESP_LOGW(TAG, "Picking ditolak: perlu rekonsiliasi carrier dan magazine");
        return;
    }
    if (!dock_synced || !drone_seen ||
        (uint32_t)(now - last_drone_ms) > DRONE_FRESH_MS) {
        ESP_LOGW(TAG, "Picking ditolak: status slot Drone belum sinkron atau kedaluwarsa (sync=%u, ageDrone=%lu ms)",
                 (unsigned)dock_synced,
                 (unsigned long)(drone_seen ? (uint32_t)(now - last_drone_ms) : UINT32_MAX));
        return;
    }
    if (event_pending != 0) {
        ESP_LOGW(TAG, "Picking ditolak: menunggu konfirmasi slot sebelumnya dari Drone");
        return;
    }
    if (stage != PULL_IDLE) {
        ESP_LOGW(TAG, "Picking ditolak: proses sebelumnya masih berlangsung");
        return;
    }

    int stock_slot = -1, side = -1;
    lane_t cur_lane;
    portENTER_CRITICAL(&s_mux);
    if (target != s_active_id || target != s_remote_drone_id || !s_dock_synced) {
        portEXIT_CRITICAL(&s_mux);
        ESP_LOGW(TAG, "Pick ditolak: target Drone belum sinkron");
        return;
    }
    for (int i = 0; i < DOCK_SIDES; ++i) {
        int physical_stock = 2 * i + (int)lane;
        if (!s_mag_side_used[i] && s_drone_slots[i] == 0 &&
            !s_stock_used[physical_stock]) {
            side = i;
            stock_slot = physical_stock;
            break;
        }
    }
    cur_lane = s_current_lane;
    portEXIT_CRITICAL(&s_mux);

    if (side < 0 || stock_slot < 0) {
        ESP_LOGW(TAG, "Picking %s ditolak: magazine penuh atau stok tidak tersedia",
                 lane == LANE_GREEN ? "HIJAU" : "MERAH");
        return;
    }

    bool servo_moves = (cur_lane != lane);
    if (set_lane(lane) != ESP_OK) return;

    uint32_t lane_changed_ms;
    portENTER_CRITICAL(&s_mux);
    lane_changed_ms = s_lane_changed_ms;
    portEXIT_CRITICAL(&s_mux);

    uint32_t settle_now = millis();
    if ((uint32_t)(settle_now - lane_changed_ms) < SERVO_DELAY_MS) {
        servo_moves = true;
    }

    portENTER_CRITICAL(&s_mux);
    s_pull_target = target;
    s_pull.lane = lane;
    s_pull.stock_slot = stock_slot;
    s_pull.mag_side = side;
    s_pull.stage_since_ms = servo_moves ? settle_now : (uint32_t)(settle_now - SERVO_DELAY_MS);
    s_pull.stage = PULL_SERVO_SETTLING;
    portEXIT_CRITICAL(&s_mux);

    ESP_LOGI(TAG, "PICK %s (FISIK): stok %u -> Drone slot %u, lane %s",
             lane == LANE_GREEN ? "HIJAU" : "MERAH",
             (unsigned)(stock_slot + 1), (unsigned)(side + 1),
             servo_moves ? "BERPINDAH" : "TETAP");
}

static bool pull_valid(void)
{
    const char *reason = NULL;
    uint32_t now = millis();
    uint32_t drone_age, main_age;
    unsigned docked, synced, active, remote, target;

    portENTER_CRITICAL(&s_mux);
    int slot = s_pull.stock_slot;
    int side = s_pull.mag_side;
    drone_age = s_drone_seen ? (uint32_t)(now - s_last_drone_ms) : UINT32_MAX;
    main_age  = s_main_seen  ? (uint32_t)(now - s_last_main_ms)  : UINT32_MAX;
    docked = s_is_docked ? 1U : 0U;
    synced = s_dock_synced ? 1U : 0U;
    active = s_active_id;
    remote = s_remote_drone_id;
    target = s_pull_target;

    if (!s_is_docked) reason = "DOCK_DEBOUNCED_OFF";
    else if (!s_dock_synced) reason = "DOCK_NOT_SYNCED";
    else if (s_recovery_required) reason = "RECOVERY_REQUIRED";
    else if (s_active_id != s_pull_target || s_remote_drone_id != s_pull_target) reason = "TARGET_CHANGED";
    else if (!s_drone_seen || drone_age > PULL_TELEMETRY_TIMEOUT_MS) reason = "DRONE_STALE";
    else if (!s_main_seen  || main_age  > PULL_TELEMETRY_TIMEOUT_MS) reason = "MAIN_STALE";
    else if (s_event_pending) reason = "EVENT_PENDING";
    else if (slot < 0 || slot >= TOTAL_SLOT || side < 0 || side >= DOCK_SIDES) reason = "SLOT_INVALID";
    else if (s_stock_used[slot]) reason = "STOCK_USED";
    else if (s_mag_side_used[side] || s_drone_slots[side] != 0) reason = "MAGAZINE_OCCUPIED";
    else if (s_current_lane != s_pull.lane) reason = "LANE_CHANGED";
    portEXIT_CRITICAL(&s_mux);

    bool raw_docked = dock_input_active();
    if (!reason && !raw_docked) reason = "DOCK_RAW_OFF";

    if (reason) {
        ESP_LOGW(TAG, "PICK INVALID: %s | ageDrone=%lu ms ageMain=%lu ms dock=%u raw=%u sync=%u target=%u active=%u remote=%u",
                 reason, (unsigned long)drone_age, (unsigned long)main_age,
                 docked, (unsigned)raw_docked, synced, target, active, remote);
    }
    return reason == NULL;
}

static void service_pull(uint32_t now)
{
    pull_state_t pull_snap;
    portENTER_CRITICAL(&s_mux);
    pull_snap = s_pull;
    portEXIT_CRITICAL(&s_mux);

    if (pull_snap.stage == PULL_IDLE) return;

    if (!pull_valid()) {
        abort_pull();
        ESP_LOGW(TAG, "PICK DIBATALKAN: docking, target, stok atau telemetri berubah");
        return;
    }
    if (motor_stop_reason() == MOTOR_BACKUP_STOP) {
        abort_pull();
        ESP_LOGE(TAG, "Motor dihentikan oleh timer pengaman");
        return;
    }
    if (pull_snap.stage == PULL_SERVO_SETTLING &&
        (uint32_t)(now - pull_snap.stage_since_ms) >= SERVO_DELAY_MS) {
        if (!pull_valid() || !motor_set(pull_snap.stock_slot, true)) {
            motors_off();
            reset_pull_state();
            ESP_LOGE(TAG, "Picking dibatalkan: motor gagal diaktifkan");
            return;
        }
        portENTER_CRITICAL(&s_mux);
        s_pull.stage = PULL_MOTOR_ON;
        s_pull.stage_since_ms = millis();
        portEXIT_CRITICAL(&s_mux);
        return;
    }
    if (pull_snap.stage == PULL_MOTOR_ON &&
        motor_stop_reason() == MOTOR_NORMAL_STOP) {
        int slot = pull_snap.stock_slot;
        int side = pull_snap.mag_side;
        motor_set(slot, false);
        ESP_LOGI(TAG, "MOTOR %d: FISIK OFF OTOMATIS, timer selesai; tanpa sensor posisi",
                 slot + 1);
        portENTER_CRITICAL(&s_mux);
        s_stock_used[slot] = true;
        s_mag_side_used[side] = true;
        s_event_target = s_pull_target;
        s_event_toggle ^= 1u;
        s_event_pending = (uint8_t)(side + 1 + (pull_snap.lane == LANE_RED ? DOCK_SIDES : 0));
        s_drone_undocked_since_event = false;
        portEXIT_CRITICAL(&s_mux);

        ESP_LOGI(TAG, "PICK SELESAI: stok %d -> slot %d; menunggu konfirmasi Drone",
                 slot + 1, side + 1);
        reset_pull_state();
    }
}

static void dock_console_help(void)
{
    puts("\n=== PRS PANTRY DOCK CONSOLE ===");
    puts("dock 1      : MENDARAT (mode serial)");
    puts("dock 0      : LEPAS (mode serial)");
    puts("dock status : mode, status dock dan GPIO21");
    puts("help        : bantuan");
    puts("stop        : hentikan motor dan batalkan picking");
    puts("GPIO9       : mulai uji manual langsung (dock kosong, mode fisik); STOP jika motor/pick aktif");
    puts("Mode serial: konfirmasi dock hanya setelah drone diam dan terpasang aman.");
}

static void dock_console_task(void *arg)
{
    (void)arg;
    char line[64];
    size_t len = 0;
    bool overflow = false;
    for (;;) {
        int c = getchar();
        if (c == EOF) {
            clearerr(stdin);
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
        if (c == '\r' || c == '\n') {
            if (overflow) {
                puts("Perintah terlalu panjang.");
            } else if (len) {
                line[len] = '\0';
                dock_console_cmd_t cmd;
                bool valid = true;
                if (!strcmp(line, "dock 1")) cmd = DOCK_CONSOLE_ON;
                else if (!strcmp(line, "dock 0")) cmd = DOCK_CONSOLE_OFF;
                else if (!strcmp(line, "dock status") || !strcmp(line, "status")) cmd = DOCK_CONSOLE_STATUS;
                else if (!strcmp(line, "stop")) cmd = DOCK_CONSOLE_STOP;
                else if (!strcmp(line, "help") || !strcmp(line, "h")) {
                    dock_console_help();
                    valid = false;
                } else {
                    puts("Perintah tidak valid. Ketik help.");
                    valid = false;
                }
                if (valid && xQueueSend(s_dock_console_q, &cmd, 0) != pdTRUE) {
                    puts("Antrean dock penuh. Ulangi perintah.");
                }
            }
            len = 0;
            overflow = false;
        } else if (c == '\b' || c == 127) {
            if (len) --len;
        } else if (c >= 32 && c <= 126) {
            if (len < sizeof(line) - 1 && !overflow) line[len++] = (char)c;
            else overflow = true;
        }
    }
}

/* Dipanggil oleh mechanism_task; console tidak mengendalikan GPIO motor. */
static void service_dock_console(void)
{
    dock_console_cmd_t cmd;
    while (xQueueReceive(s_dock_console_q, &cmd, 0) == pdTRUE) {
        if (cmd == DOCK_CONSOLE_STOP) {
            if (s_manual_active) manual_finish("STOP serial");
            abort_pull();
            motors_off();
            xQueueReset(s_cmd_q);
            ESP_LOGW(TAG, "STOP: motor OFF; periksa posisi carrier sebelum melanjutkan");
        } else if (cmd == DOCK_CONSOLE_STATUS) {
            bool docked;
            portENTER_CRITICAL(&s_mux);
            docked = s_is_docked;
            portEXIT_CRITICAL(&s_mux);
            ESP_LOGI(TAG, "DOCK STATUS: mode=%s input=%s status=%s GPIO21=%d",
                     DOCK_VIA_SERIAL ? "SERIAL" : "LIMIT SWITCH",
                     dock_input_active() ? "MENDARAT" : "LEPAS",
                     docked ? "MENDARAT" : "LEPAS",
                     digitalRead(PIN_SW_DOCK));
        } else if (!DOCK_VIA_SERIAL) {
            ESP_LOGW(TAG, "Perintah dock ditolak: mode LIMIT SWITCH GPIO21");
        } else {
            s_serial_dock = (cmd == DOCK_CONSOLE_ON);
            if (s_serial_dock && s_manual_active) manual_finish("dock serial aktif");
            if (!s_serial_dock) {
                abort_pull();
                xQueueReset(s_cmd_q);
            }
            ESP_LOGI(TAG, "DOCK SERIAL input=%s (debounce %d ms)",
                     s_serial_dock ? "MENDARAT" : "LEPAS", DOCK_DEBOUNCE_MS);
        }
    }
}

static void service_dock(uint32_t now)
{
    static bool last_raw;
    static bool initialized;
    static uint32_t raw_since;

    bool raw = dock_input_active();
    if (!initialized) {
        initialized = true;
        last_raw = raw;
        raw_since = now;
    }
    if (raw != last_raw) {
        last_raw = raw;
        raw_since = now;
    }
    if ((uint32_t)(now - raw_since) < DOCK_DEBOUNCE_MS) return;

    bool prev_docked;
    pull_stage_t prev_stage;
    portENTER_CRITICAL(&s_mux);
    prev_docked = s_is_docked;
    prev_stage = s_pull.stage;
    if (raw != s_is_docked) {
        s_is_docked = raw;
        if (raw) {
            memset(s_mag_side_used, 0, sizeof(s_mag_side_used));
            s_dock_synced = false;
        } else {
            s_dock_synced = false;
            if (s_event_pending != 0) {
                s_drone_undocked_since_event = true;
            }
        }
    }
    portEXIT_CRITICAL(&s_mux);

    if (raw == prev_docked) return;

    if (raw) {
        ESP_LOGI(TAG, "DOCK: MENDARAT (%s)", DOCK_VIA_SERIAL ? "serial" : "limit switch aktif");
    } else {
        bool sedang_mengambil = (prev_stage != PULL_IDLE);
        abort_pull();
        xQueueReset(s_cmd_q);
        if (sedang_mengambil) {
            ESP_LOGW(TAG, "PICK DIBATALKAN: drone meninggalkan dock");
        }
        ESP_LOGI(TAG, "DOCK: LEPAS (%s)", DOCK_VIA_SERIAL ? "serial" : "limit switch tidak aktif");
    }
}

#if ENABLE_MANUAL_BUTTON
static void service_manual_button(uint32_t now)
{
    static bool initialized, raw_last, stable_down, armed;
    static uint32_t raw_since;
    bool raw_down = (digitalRead(PIN_BTN_MANUAL) == LOW);
    if (!initialized) {
        initialized = true;
        raw_last = stable_down = raw_down;
        armed = !raw_down;
        raw_since = now;
        return;
    }
    if (raw_down != raw_last) {
        raw_last = raw_down;
        raw_since = now;
    }
    if ((uint32_t)(now - raw_since) < BUTTON_DEBOUNCE_MS ||
        raw_down == stable_down) return;

    stable_down = raw_down;
    if (!stable_down) {
        armed = true;
        return;
    }
    if (!armed) return;
    armed = false;

    pull_stage_t stage;
    portENTER_CRITICAL(&s_mux);
    stage = s_pull.stage;
    portEXIT_CRITICAL(&s_mux);

    if (stage != PULL_IDLE) {
        abort_pull();
        xQueueReset(s_cmd_q);
        ESP_LOGW(TAG, "GPIO9 STOP: picking dihentikan");
        return;
    }
    if (s_manual_active) {
        manual_finish("GPIO9 STOP");
        return;
    }
    manual_start();
}
#endif

static void mechanism_task(void *arg)
{
    (void)arg;
    uint32_t last_report = millis();

    for (;;) {
        bool tx_due = false;
        portENTER_CRITICAL(&s_mux);
        if (s_tx_status_pending) {
            s_tx_status_pending = false;
            tx_due = true;
        }
        portEXIT_CRITICAL(&s_mux);

        if (tx_due) {
            motor_timer_expired(MOTOR_NORMAL_STOP);
            service_sr_refresh();
            send_status();
        }

        service_dock_console();

        uint32_t now = millis();
        service_dock(now);
        service_manual_run();
#if ENABLE_MANUAL_BUTTON
        service_manual_button(now);
#endif
        bool docked_now;
        pull_stage_t stage_now;
        portENTER_CRITICAL(&s_mux);
        docked_now = s_is_docked;
        stage_now = s_pull.stage;
        portEXIT_CRITICAL(&s_mux);
        if (!docked_now && stage_now != PULL_IDLE) abort_pull();

        pick_cmd_t cmd;
        while (xQueueReceive(s_cmd_q, &cmd, 0) == pdTRUE) {
            uint8_t active_id;
            portENTER_CRITICAL(&s_mux);
            active_id = s_active_id;
            portEXIT_CRITICAL(&s_mux);

            uint32_t cmd_now = millis();
            if (cmd.target != active_id || (uint32_t)(cmd_now - cmd.received_ms) > DRONE_FRESH_MS) continue;
            if (cmd.cmd == CMD_MAIN1) start_pull(LANE_GREEN, cmd_now, cmd.target);
            else if (cmd.cmd == CMD_MAIN2) start_pull(LANE_RED, cmd_now, cmd.target);
        }

        service_pull(millis());

        if ((uint32_t)(now - last_report) >= STATUS_LOG_MS) {
            last_report = now;
            diag_report(NODE_PANTRY);

            uint8_t red = 0, green = 0;
            char slots[DOCK_SIDES + 1];
            uint8_t pending, active_id;
            uint32_t synced, rx_main;
            bool docked, recovery;
            pull_stage_t pull_stage;

            portENTER_CRITICAL(&s_mux);
            for (int i = 0; i < DOCK_SIDES; ++i) {
                if (!s_stock_used[i * 2])     green++;
                if (!s_stock_used[i * 2 + 1]) red++;
                slots[i] = (s_drone_slots[i] == 1) ? 'R' :
                           (s_drone_slots[i] == 2) ? 'G' : '-';
            }
            slots[DOCK_SIDES] = '\0';
            pending    = s_event_pending;
            active_id  = s_remote_drone_id;
            synced     = s_sync_count;
            rx_main    = s_rx_main;
            docked     = s_is_docked;
            recovery   = s_recovery_required;
            pull_stage = s_pull.stage;
            portEXIT_CRITICAL(&s_mux);

            ESP_LOGI(TAG, "RING: dock=%s stok=R%u/G%u slot=%s sinkron=%lu siap=%s event=%u RX1=%lu TX2=%lu gagal=%lu drone=%u",
                     docked ? "YA" : "TIDAK", (unsigned)red, (unsigned)green,
                     slots, (unsigned long)synced,
                     s_manual_active ? "MANUAL12" :
                     recovery ? "PERIKSA CARRIER" :
                     (!red && !green) ? "STOK HABIS" :
                     pending ? "TUNGGU DRONE" :
                     (pull_stage != PULL_IDLE) ? "MENARIK" :
                     !docked ? "TUNGGU DOCK" : "YA",
                     (unsigned)pending, (unsigned long)rx_main,
                     (unsigned long)s_tx_count, (unsigned long)s_tx_failed,
                     (unsigned)active_id);
        }

        motor_timer_expired(MOTOR_NORMAL_STOP);
        service_sr_refresh();

        bool tx_waiting;
        portENTER_CRITICAL(&s_mux);
        tx_waiting = s_tx_status_pending;
        portEXIT_CRITICAL(&s_mux);
        if (!tx_waiting) {
            (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(TASK_POLL_MS));
        }
    }
}

static esp_err_t init_pins(void)
{
    ESP_RETURN_ON_ERROR(gpio_set_level((gpio_num_t)PIN_EN_MOTOR, 0), TAG, "Gagal menyiapkan enable LOW");
    ESP_RETURN_ON_ERROR(pinMode(PIN_EN_MOTOR, OUTPUT), TAG, "Gagal inisialisasi enable motor");
    digitalWrite(PIN_EN_MOTOR, LOW);

    esp_timer_create_args_t normal_cfg = {
        .callback = motor_normal_callback,
        .arg = NULL,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "prs_n20_normal"
    };
    ESP_RETURN_ON_ERROR(esp_timer_create(&normal_cfg, &s_motor_normal), TAG,
                        "Gagal membuat timer normal motor");

    esp_timer_create_args_t watchdog_cfg = {
        .dispatch_method = ESP_TIMER_TASK,
        .callback = motor_watchdog_callback,
        .arg = NULL,
        .name = "prs_n20_stop"
    };
    ESP_RETURN_ON_ERROR(esp_timer_create(&watchdog_cfg, &s_motor_watchdog), TAG,
                        "Gagal membuat timer pengaman motor");

    ESP_RETURN_ON_ERROR(pinMode(PIN_SW_DOCK, INPUT_PULLUP), TAG, "Gagal inisialisasi input dock");
    ESP_LOGI(TAG, "Sensor dock: %s | GPIO%d aktif LOW pada mode fisik",
             DOCK_VIA_SERIAL ? "SERIAL (awal LEPAS)" : "LIMIT SWITCH", PIN_SW_DOCK);
#if ENABLE_MANUAL_BUTTON
    ESP_RETURN_ON_ERROR(pinMode(PIN_BTN_MANUAL, INPUT_PULLUP), TAG, "Gagal inisialisasi tombol manual");
#endif
    ESP_RETURN_ON_ERROR(pinMode(PIN_SR_DATA, OUTPUT), TAG, "Gagal inisialisasi data register geser");
    ESP_RETURN_ON_ERROR(pinMode(PIN_SR_CLK, OUTPUT), TAG, "Gagal inisialisasi clock register geser");
    ESP_RETURN_ON_ERROR(pinMode(PIN_SR_LATCH, OUTPUT), TAG, "Gagal inisialisasi latch register geser");
    digitalWrite(PIN_EN_MOTOR, LOW);
    digitalWrite(PIN_SR_CLK, LOW);
    digitalWrite(PIN_SR_DATA, LOW);
    motors_off();

    ESP_RETURN_ON_ERROR(analogWriteFrequency(SERVO_PWM_HZ), TAG, "Gagal mengatur frekuensi PWM servo");
    ESP_RETURN_ON_ERROR(analogWriteResolution(SERVO_PWM_BITS), TAG, "Gagal mengatur resolusi PWM servo");
    return set_lane(LANE_RED);
}

static esp_err_t radio_init(void)
{
    lora_config_t cfg = LORA_CONFIG_DEFAULT(PIN_LORA_MOSI, PIN_LORA_MISO, PIN_LORA_SCK,
                                            PIN_LORA_NSS, PIN_LORA_RST, PIN_LORA_DIO0);
    cfg.frequency_hz = LORA_FREQ_HZ;
    cfg.sf = LORA_SF6;
    cfg.bw = LORA_BW_500K;
    cfg.cr = LORA_CR_4_5;
    cfg.preamble_len = 6;
    cfg.crc = true;
    cfg.keep_crc_error_packets = true; /* CRC rusak hanya dihitung, tidak diproses. */
    cfg.header_mode = LORA_HEADER_IMPLICIT;
    cfg.implicit_payload_len = PKT_LEN;
    cfg.ldro = LORA_LDRO_OFF;
    cfg.tx_power_mw = LORA_TX_POWER_MW;

    return lora_begin(&cfg, &s_radio);
}

void app_main(void)
{
    ESP_LOGI(TAG, "RING DIAG=%d guard=%u ms TX timeout=%u ms",
             RING_DIAG_ONLY, (unsigned)RING_GUARD_MS, (unsigned)RING_TX_TIMEOUT_MS);

    ESP_LOGI(TAG, "INIT: GPIO START");
    ESP_ERROR_CHECK(init_pins());
    ESP_LOGI(TAG, "INIT: GPIO OK");

    s_cmd_q = xQueueCreate(4, sizeof(pick_cmd_t));
    configASSERT(s_cmd_q);
    s_dock_console_q = xQueueCreate(4, sizeof(dock_console_cmd_t));
    configASSERT(s_dock_console_q);
    setvbuf(stdin, NULL, _IONBF, 0);

    BaseType_t ok = xTaskCreate(mechanism_task, "pantry_mechanism", 4096, NULL, 5, &s_mech_task);
    configASSERT(ok == pdPASS);
    configASSERT(xTaskCreate(dock_console_task, "dock_console", 3072, NULL, 3, NULL) == pdPASS);

    ESP_LOGI(TAG, "INIT: LORA START");
    ESP_ERROR_CHECK(radio_init());
    ESP_LOGI(TAG, "INIT: LORA OK");
    ESP_ERROR_CHECK(lora_start_receive(s_radio, on_rx, NULL));
    ESP_LOGI(TAG, "INIT: RX OK");

    dock_console_help();
    ESP_LOGI(TAG, "SIAP: Pantry V5.11 RING-DIAG MANUAL12 Node %u, ring 1->2->5->1, motor=FISIK, N20=%u mm",
             (unsigned)s_node_id, (unsigned)PRS_N20_TRAVEL_MM);
    ESP_LOGI(TAG, "PCB: 2x74HC595, 3xL293D, 12 motor aktif; mapping fisik final; SR refresh<=%d ms",
             TASK_POLL_MS);
    ESP_LOGI(TAG, "PICK timer=%llu ms (estimasi, kalibrasi dahulu), backup=%llu ms",
             (unsigned long long)PULL_MS, (unsigned long long)PRS_BACKUP_MS);
    ESP_LOGW(TAG, "TRIAL DIAM: drone diam dan terpasang aman, propeller/ESC nonaktif; pemutus daya fisik siap.");
    ESP_LOGI(TAG, "GPIO9: mulai MANUAL12 langsung (dock kosong); tekan lagi STOP; STOP tetap aktif saat pick.");
}