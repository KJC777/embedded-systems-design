#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_netif.h"
#include "esp_eth.h"
#include "esp_timer.h"
#include "esp_event.h"
#include "esp_log.h"
#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"
#include "lwip/inet.h"
#include "lwip/netdb.h"
#include "lwip/sockets.h"
#include "ping/ping_sock.h"

static const char *TAG = "P4_FAILOVER";
int64_t t0_fault_start = 0;      // T0: 第一次捕捉到異常的時間
int64_t t1_detect_confirm = 0;   // T1: 演算法確認劣化並觸發切換的時間
int64_t t2_recovery_done = 0;    // T2: 新線路正式 Ping 通恢復的時間
int failover_trial_id = 0;       // 實驗編號計數器 (供 CSV 紀錄用)

// =========================================================
// 1. Waveshare ESP32-P4-ETH 外圍控制腳位定義 (對齊實體排針)
// =========================================================
#define RELAY_PIN        GPIO_NUM_4    // 繼電器控制 (Low Trigger: 1=主線 NC, 0=備用 NO)
#define LED_SYS_HEART    GPIO_NUM_5    // 綠燈: 系統運作心跳燈
#define LED_MAIN_LINE    GPIO_NUM_6    // 藍燈: 主線路 (1,2,3,6) 運作燈
#define LED_BACKUP_LINE  GPIO_NUM_2    // 黃燈: 備用線 (4,5,7,8) 運作燈
#define LED_ERROR        GPIO_NUM_3    // 紅燈: 網路劣化 / 全斷線(恆亮)

// ESP32-P4 的 ADC1_CH0 對應 GPIO 16，ADC1_CH1 對應 GPIO 17
#define ADC_MAIN_SENSE   ADC_CHANNEL_0 // 接實體排針 GPIO 16
#define ADC_BACKUP_SENSE ADC_CHANNEL_1 // 接實體排針 GPIO 17
#define LINE_OK_VOLTAGE  2500          // 3.3V 導通時讀值約 3300~4095，設 2500 為門檻

// =========================================================
// 2. Waveshare ESP32-P4-ETH 板載乙太網路 (IP101) 內部腳位
// =========================================================
#define ETH_MDC_GPIO     31
#define ETH_MDIO_GPIO    52
#define ETH_PHY_RST_GPIO 51
#define ETH_PHY_ADDR     1

// 網路測試目標：請將你的 PC 乙太網卡 IPv4 手動設為 192.168.10.1
#define ESP32_STATIC_IP  "192.168.10.2"
#define PC_TARGET_IP     "192.168.10.1"
#define NETMASK_ADDR     "255.255.255.0"

// =========================================================
// 3. 容錯系統參數與狀態機定義
// =========================================================
#define WINDOW_SIZE       5           
#define LATENCY_THRESHOLD 100   
#define DEGRADE_TOLERANCE 3     
#define PING_TIMEOUT      -1         
#define EVAL_MAX_SECONDS  20     // 評估期上限 20 秒 (給足網卡 Auto-Negotiation 與 ARP 時間)

typedef enum {
    STATE_NORMAL,       
    STATE_DEGRADED,     
    STATE_SWITCHING,    
    STATE_EVALUATING,   
    STATE_ALL_DOWN      
} SystemState;

volatile int real_time_latency = PING_TIMEOUT;
volatile SystemState current_state = STATE_SWITCHING; // 開機先進入評估期閃燈等待連線
volatile bool is_using_backup = false;

volatile int64_t t_alldown_linkup = 0; // 全斷狀態下，插回線觸發 PHY Link-Up 的時間

static void eth_event_handler(void *arg, esp_event_base_t event_base,
                              int32_t event_id, void *event_data) {
    if (event_id == ETHERNET_EVENT_CONNECTED && current_state == STATE_ALL_DOWN && t_alldown_linkup == 0) {
        t_alldown_linkup = esp_timer_get_time();
    } else if (event_id == ETHERNET_EVENT_DISCONNECTED) {
        t_alldown_linkup = 0;
    }
}

typedef struct {
    int data[WINDOW_SIZE];
    int index;
} SlidingWindow;

void window_init(SlidingWindow *win) {
    for (int i = 0; i < WINDOW_SIZE; i++) win->data[i] = 0;
    win->index = 0;
}

void window_add(SlidingWindow *win, int latency) {
    win->data[win->index] = latency;
    win->index = (win->index + 1) % WINDOW_SIZE;
}

bool is_network_degraded(SlidingWindow *win) {
    int bad_count = 0;
    for (int i = 0; i < WINDOW_SIZE; i++) {
        if (win->data[i] > LATENCY_THRESHOLD || win->data[i] == PING_TIMEOUT) bad_count++;
    }
    return (bad_count >= DEGRADE_TOLERANCE);
}

const char* state_to_name(SystemState s) {
    switch (s) {
        case STATE_NORMAL:     return "NORMAL";
        case STATE_DEGRADED:   return "DEGRADED";
        case STATE_SWITCHING:  return "SWITCHING";
        case STATE_EVALUATING: return "EVALUATING";
        case STATE_ALL_DOWN:   return "ALL_DOWN";
        default:               return "UNKNOWN";
    }
}

// =========================================================
// 4. 獨立雙頻率燈號控制任務 (每 100ms 更新一次，實現快慢雙頻閃爍)
// =========================================================
void led_indicator_task(void *pvParameters) {
    uint32_t tick_100ms = 0;
    while (1) {
        tick_100ms++;
        // 呼吸綠燈 (慢閃 1Hz): 亮 500ms / 滅 500ms
        bool slow_blink = ((tick_100ms % 10) < 5);
        // 評估線路燈 (快閃 5Hz): 亮 100ms / 滅 100ms
        bool fast_blink = ((tick_100ms % 2) == 0);

        SystemState st = current_state;
        bool backup = is_using_backup;

        switch (st) {
            case STATE_ALL_DOWN:
                // [全斷線] 其他燈全滅，只有紅燈恆亮
                gpio_set_level(LED_SYS_HEART, 0);
                gpio_set_level(LED_MAIN_LINE, 0);
                gpio_set_level(LED_BACKUP_LINE, 0);
                gpio_set_level(LED_ERROR, 1);
                break;

            case STATE_SWITCHING:
            case STATE_EVALUATING:
                // [評估期] 只有呼吸綠燈(慢閃) + 正在評估的線路燈(快閃)，紅燈與另一路燈全滅
                gpio_set_level(LED_SYS_HEART, slow_blink);
                gpio_set_level(LED_ERROR, 0);
                if (backup) {
                    gpio_set_level(LED_MAIN_LINE, 0);
                    gpio_set_level(LED_BACKUP_LINE, fast_blink);
                } else {
                    gpio_set_level(LED_MAIN_LINE, fast_blink);
                    gpio_set_level(LED_BACKUP_LINE, 0);
                }
                break;

            case STATE_DEGRADED:
                // [劣化決策瞬間] 綠燈慢閃、當前線路常亮、紅燈亮起
                gpio_set_level(LED_SYS_HEART, slow_blink);
                gpio_set_level(LED_MAIN_LINE, backup ? 0 : 1);
                gpio_set_level(LED_BACKUP_LINE, backup ? 1 : 0);
                gpio_set_level(LED_ERROR, 1);
                break;

            case STATE_NORMAL:
            default:
                // [評估結束並接通] 呼吸綠燈慢閃，接通的線路燈轉為常亮，紅燈熄滅
                gpio_set_level(LED_SYS_HEART, slow_blink);
                gpio_set_level(LED_MAIN_LINE, backup ? 0 : 1);
                gpio_set_level(LED_BACKUP_LINE, backup ? 1 : 0);
                gpio_set_level(LED_ERROR, 0);
                break;
        }
        vTaskDelay(100 / portTICK_PERIOD_MS);
    }
}

// =========================================================
// 5. ICMP Ping 服務與啟動函式 (修正 ESP_PING_PROF_TIMEGAP)
// =========================================================
static void on_ping_success(esp_ping_handle_t hndl, void *args) {
    uint32_t elapsed_time = 0;
    esp_ping_get_profile(hndl, ESP_PING_PROF_TIMEGAP, &elapsed_time, sizeof(elapsed_time));
    real_time_latency = (int)elapsed_time;
}

static void on_ping_timeout(esp_ping_handle_t hndl, void *args) {
    real_time_latency = PING_TIMEOUT;
}

void start_real_ping_service(const char* target_ip) {
    esp_ping_config_t ping_config = ESP_PING_DEFAULT_CONFIG();
    ip_addr_t target_addr;
    ipaddr_aton(target_ip, &target_addr);
    ping_config.target_addr = target_addr;
    ping_config.count = ESP_PING_COUNT_INFINITE;
    ping_config.interval_ms = 1000;
    ping_config.timeout_ms = 800;

    esp_ping_callbacks_t cbs = {
        .on_ping_success = on_ping_success,
        .on_ping_timeout = on_ping_timeout,
        .on_ping_end = NULL,
        .cb_args = NULL
    };

    esp_ping_handle_t ping_task;
    esp_ping_new_session(&ping_config, &cbs, &ping_task);
    esp_ping_start(ping_task);
    ESP_LOGI(TAG, "ICMP Ping 服務已啟動，目標 PC IP: %s", target_ip);
}

// =========================================================
// 6. Waveshare ESP32-P4-ETH 硬體乙太網路初始化 (含固定 IP)
// =========================================================
void init_waveshare_p4_ethernet(void) {
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    esp_netif_config_t cfg = ESP_NETIF_DEFAULT_ETH();
    esp_netif_t *eth_netif = esp_netif_new(&cfg);

    ESP_ERROR_CHECK(esp_netif_dhcpc_stop(eth_netif));
    esp_netif_ip_info_t ip_info;
    memset(&ip_info, 0, sizeof(esp_netif_ip_info_t));
    ip_info.ip.addr = esp_ip4addr_aton(ESP32_STATIC_IP);
    ip_info.gw.addr = esp_ip4addr_aton(PC_TARGET_IP);
    ip_info.netmask.addr = esp_ip4addr_aton(NETMASK_ADDR);
    ESP_ERROR_CHECK(esp_netif_set_ip_info(eth_netif, &ip_info));

    eth_mac_config_t mac_config = ETH_MAC_DEFAULT_CONFIG();
    eth_esp32_emac_config_t esp32_emac_config = ETH_ESP32_EMAC_DEFAULT_CONFIG();
    esp32_emac_config.smi_gpio.mdc_num = ETH_MDC_GPIO;
    esp32_emac_config.smi_gpio.mdio_num = ETH_MDIO_GPIO;
    esp_eth_mac_t *mac = esp_eth_mac_new_esp32(&esp32_emac_config, &mac_config);

    eth_phy_config_t phy_config = ETH_PHY_DEFAULT_CONFIG();
    phy_config.phy_addr = ETH_PHY_ADDR;
    phy_config.reset_gpio_num = ETH_PHY_RST_GPIO;
    esp_eth_phy_t *phy = esp_eth_phy_new_ip101(&phy_config);

    esp_eth_config_t eth_config = ETH_DEFAULT_CONFIG(mac, phy);
    esp_eth_handle_t eth_handle = NULL;
    ESP_ERROR_CHECK(esp_eth_driver_install(&eth_config, &eth_handle));
    ESP_ERROR_CHECK(esp_netif_attach(eth_netif, esp_eth_new_netif_glue(eth_handle)));
    bool autonego = false; 
    esp_eth_ioctl(eth_handle, ETH_CMD_S_AUTONEGO, &autonego);
    eth_speed_t speed = ETH_SPEED_10M;
    esp_eth_ioctl(eth_handle, ETH_CMD_S_SPEED, &speed);
    ESP_ERROR_CHECK(esp_event_handler_register(ETH_EVENT, ESP_EVENT_ANY_ID, &eth_event_handler, NULL));
    ESP_ERROR_CHECK(esp_eth_start(eth_handle));

    ESP_LOGI(TAG, "Waveshare ESP32-P4-ETH 網卡啟動完成！本機 IP: %s", ESP32_STATIC_IP);
}

// 僅切換硬體繼電器腳位，燈號交給 led_indicator_task 全權負責
void switch_hardware_line(bool to_backup) {
    is_using_backup = to_backup;
    // 低電位觸發 (Low Trigger): 0 = 吸合切至備用線 (NO), 1 = 釋放回主線 (NC)
    gpio_set_level(RELAY_PIN, to_backup ? 0 : 1);
}

// 輔助函式：同時印出報表與 CSV 結構化數據行
static void print_and_reset_metrics(int64_t *t0, int64_t *t1, int64_t *t2, const char *active_line) {
    if (*t0 == 0 || *t1 == 0) {
        *t0 = *t1 = *t2 = 0;
        return; // 若是剛開機初次連線，不印故障切換報表
    }
    *t2 = esp_timer_get_time();
    failover_trial_id++;
    double detect_ms = (*t1 - *t0) / 1000.0;
    double switch_ms = (*t2 - *t1) / 1000.0;
    double total_ms  = (*t2 - *t0) / 1000.0;

    printf("\n==========================================================\n");
    printf("[Performance Metrics] 網路容錯切換效能實測報告 (#%d)\n", failover_trial_id);
    printf("----------------------------------------------------------\n");
    printf(" 1. 故障偵測時間 (Detection Time)     : %8.2f ms\n", detect_ms);
    printf(" 2. 硬體切換與重連 (Switch & Link-Up) : %8.2f ms\n", switch_ms);
    printf(" 3. 總切換時間 (Total Failover Time)  : %8.2f ms\n", total_ms);
    printf("==========================================================\n");
    // 專供電腦自動擷取存成 Excel 的 CSV 標籤行
    printf("CSV_EVENT,%d,%s,%.2f,%.2f,%.2f\n\n",
           failover_trial_id, active_line, detect_ms, switch_ms, total_ms);

    *t0 = *t1 = *t2 = 0;
}

// =========================================================
// 7. 主程式入口
// =========================================================
void app_main(void) {
    printf("\n=== Waveshare ESP32-P4-ETH 智慧網路容錯系統啟動 ===\n");
    printf("CSV_HEADER_TICK,Time_s,State,Active_Line,Ping_ms,ADC_Main,ADC_Backup\n");
    printf("CSV_HEADER_EVENT,Trial_ID,Target_Line,Detect_ms,Switch_ms,Total_ms\n");

    // 1. 初始化 GPIO
    int output_pins[] = {RELAY_PIN, LED_SYS_HEART, LED_MAIN_LINE, LED_BACKUP_LINE, LED_ERROR};
    for (int i = 0; i < 5; i++) {
        gpio_reset_pin(output_pins[i]);
        gpio_set_direction(output_pins[i], GPIO_MODE_OUTPUT);
        gpio_set_level(output_pins[i], 0);
    }
    switch_hardware_line(false); // 預設走主線路 (1,2,3,6)

    // 啟動獨立燈號控制 Task (負責呼吸綠燈慢閃 + 評估線路快閃)
    xTaskCreate(led_indicator_task, "led_task", 2048, NULL, 5, NULL);

    // 2. 初始化雙通道 ADC (GPIO 16 & GPIO 17)
    adc_oneshot_unit_handle_t adc1_handle;
    adc_oneshot_unit_init_cfg_t init_config = { .unit_id = ADC_UNIT_1 };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&init_config, &adc1_handle));
    adc_oneshot_chan_cfg_t config = { .bitwidth = ADC_BITWIDTH_DEFAULT, .atten = ADC_ATTEN_DB_12 };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc1_handle, ADC_MAIN_SENSE, &config));
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc1_handle, ADC_BACKUP_SENSE, &config));

    // 3. 啟動板載 RJ45 乙太網路與 Ping 服務
    init_waveshare_p4_ethernet();
    vTaskDelay(2000 / portTICK_PERIOD_MS);
    start_real_ping_service(PC_TARGET_IP);

    SlidingWindow ping_window;
    window_init(&ping_window);
    SystemState last_printed_state = STATE_NORMAL;
    int eval_wait_seconds = 0;

    // 記錄上一次 ADC 狀態，用於偵測「拔開後重新插回 (Rising Edge)」
    bool prev_main_phy_ok = true;
    bool prev_backup_phy_ok = true;

    while (1) {
        int adc_main = 0, adc_backup = 0;
        adc_oneshot_read(adc1_handle, ADC_MAIN_SENSE, &adc_main);
        adc_oneshot_read(adc1_handle, ADC_BACKUP_SENSE, &adc_backup);

        bool main_phy_ok   = (adc_main > LINE_OK_VOLTAGE);
        bool backup_phy_ok = (adc_backup > LINE_OK_VOLTAGE);

        // 偵測「物理重新插回」的上升緣事件 (由斷變通)
        bool main_just_plugged   = (main_phy_ok && !prev_main_phy_ok);
        bool backup_just_plugged = (backup_phy_ok && !prev_backup_phy_ok);
        prev_main_phy_ok   = main_phy_ok;
        prev_backup_phy_ok = backup_phy_ok;

        int current_latency = real_time_latency;
        double now_sec = esp_timer_get_time() / 1000000.0;
        const char *active_name = is_using_backup ? "BACKUP_4578" : "MAIN_1236";

        // 印出每秒狀態與 CSV_TICK 數據行
        if (current_state != STATE_ALL_DOWN) {
            printf("[Ping:%4dms] [主線GPIO16:%4d(%s)] [備用GPIO17:%4d(%s)] | ",
                   current_latency,
                   adc_main, main_phy_ok ? "通" : "斷",
                   adc_backup, backup_phy_ok ? "通" : "斷");
            printf("CSV_TICK,%.2f,%s,%s,%d,%d,%d | ",
                   now_sec, state_to_name(current_state), active_name,
                   current_latency, adc_main, adc_backup);
        } else {
            printf("CSV_TICK,%.2f,%s,%s,%d,%d,%d\n",
                   now_sec, state_to_name(current_state), active_name,
                   current_latency, adc_main, adc_backup);
        }

        // 自動回切主線路 (Failback)：當運行於備用線，且偵測到主線「重新插回」時觸發
        if (is_using_backup && current_state == STATE_NORMAL && main_just_plugged) {
            printf("\n>> [Failback] 偵測主線路(1,2,3,6)物理插回修復！切回主線路...\n");
            t0_fault_start = esp_timer_get_time();
            t1_detect_confirm = t0_fault_start;
            switch_hardware_line(false);
            current_state = STATE_SWITCHING;
            vTaskDelay(1000 / portTICK_PERIOD_MS);
            continue;
        }

        bool is_sample_bad  = (current_latency == PING_TIMEOUT || current_latency > LATENCY_THRESHOLD);
        bool target_line_ok = is_using_backup ? main_phy_ok : backup_phy_ok;

        SystemState state_before_switch = current_state;
        switch (current_state) {
            case STATE_NORMAL:
                window_add(&ping_window, current_latency);
                bool degraded = is_network_degraded(&ping_window);

                if (is_sample_bad && t0_fault_start == 0) t0_fault_start = esp_timer_get_time();
                if (!is_sample_bad && !degraded)          t0_fault_start = 0;

                if (!is_using_backup && !backup_phy_ok) {
                    printf("[預檢警告: 備用線4578物理斷裂!] ");
                }

                if (!degraded) {
                    printf("狀態: 正常運作 (%s)\n", active_name);
                    break;
                }

                t1_detect_confirm = esp_timer_get_time();
                if (t0_fault_start == 0) t0_fault_start = t1_detect_confirm;

                printf("狀態: %s 劣化！啟動容錯 (偵測耗時: %.2f ms)\n", 
                       active_name, (t1_detect_confirm - t0_fault_start) / 1000.0);
                current_state = STATE_DEGRADED;
                break;

            case STATE_DEGRADED:
                if (!target_line_ok) {
                    printf("狀態: [預檢攔截] 目標備援線路亦為斷線狀態！取消切換，直接進入全斷線警報！\n");
                    t0_fault_start = t1_detect_confirm = t2_recovery_done = 0;
                    t_alldown_linkup = 0;
                    switch_hardware_line(false);
                    current_state = STATE_ALL_DOWN;
                    break;
                }

                printf("狀態: [預檢通過] 觸發繼電器切換 (喀！)\n");
                switch_hardware_line(!is_using_backup);
                current_state = STATE_SWITCHING;
                break;

            case STATE_SWITCHING:
                printf("狀態: 啟動硬體交涉，進入評估期 (目標燈快閃)...\n");
                eval_wait_seconds = 0;
                window_init(&ping_window);
                current_state = STATE_EVALUATING;
                break;

            case STATE_EVALUATING:
                eval_wait_seconds++;

                // 情況 1：收到正常 Ping 封包 -> 評估成功！線路燈由快閃轉為常亮
                if (!is_sample_bad) {
                    printf("狀態: 評估通過！實體連線成功 (%s 轉為常亮)\n", active_name);
                    print_and_reset_metrics(&t0_fault_start, &t1_detect_confirm, &t2_recovery_done, active_name);
                    window_init(&ping_window);
                    current_state = STATE_NORMAL;
                    break;
                }

                // 情況 2：還沒滿 20 秒寬限期 -> 持續快閃等待網卡 Auto-Negotiation
                if (eval_wait_seconds < EVAL_MAX_SECONDS) {
                    printf("狀態: 評估期等待 Link-Up 與封包回應中... (%d/%d秒)\n",
                           eval_wait_seconds, EVAL_MAX_SECONDS);
                    break;
                }

                // 情況 3：滿 20 秒仍無回應 -> 進入全斷線警報 (僅紅燈恆亮)
                printf("狀態: 評估滿 %d 秒仍無法 Ping 通！進入全斷線警報 (紅燈恆亮)\n", EVAL_MAX_SECONDS);
                t0_fault_start = t1_detect_confirm = t2_recovery_done = 0;
                t_alldown_linkup = 0;
                switch_hardware_line(false);
                current_state = STATE_ALL_DOWN;
                break;

            case STATE_ALL_DOWN:
                // 救援條件 A：底層網卡自己交涉完成、收到正常 Ping 封包 -> 直接原地復活！
                if (!is_sample_bad) {
                    if (t_alldown_linkup > 0) {
                        double recover_ms = (esp_timer_get_time() - t_alldown_linkup) / 1000.0;
                        failover_trial_id++;
                        printf("\n>> [自動恢復] 收到正常封包回應 (%dms)！全斷恢復耗時: %.2f ms\n",
                                current_latency, recover_ms);
                        printf("CSV_EVENT,%d,ALLDOWN_RECOVER,0.00,%.2f,%.2f\n",
                                failover_trial_id, recover_ms, recover_ms);
                        t_alldown_linkup = 0;
                    } else {
                        printf("\n>> [自動恢復] 收到正常封包回應 (%dms)！解除全斷線警報，回到 NORMAL\n", current_latency);
                    }
                    window_init(&ping_window);
                    current_state = STATE_NORMAL;
                    break;
                }

                // 救援條件 B：偵測到實體線路「拔開後重新插回 (Rising Edge)」才切繼電器
                if (main_just_plugged) {
                    printf("\n>> [緊急救援] 偵測主線(1,2,3,6)物理重新插回！切回主線評估...\n");
                    t0_fault_start = esp_timer_get_time();
                    t1_detect_confirm = t0_fault_start;
                    switch_hardware_line(false);
                    current_state = STATE_SWITCHING;
                    break;
                }
                if (backup_just_plugged) {
                    printf("\n>> [緊急救援] 偵測備用線(4,5,7,8)物理重新插回！切至備用線評估...\n");
                    t0_fault_start = esp_timer_get_time();
                    t1_detect_confirm = t0_fault_start;
                    switch_hardware_line(true);
                    current_state = STATE_SWITCHING;
                    break;
                }

                if (last_printed_state != STATE_ALL_DOWN) {
                    printf("\n[警報鎖定] 雙線路皆斷！其他燈全滅、紅燈恆亮待命中 (等待封包恢復或重插線路...)\n");
                }
                break;
        }
        last_printed_state = state_before_switch;
        vTaskDelay(1000 / portTICK_PERIOD_MS);
    }
}