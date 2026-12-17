#include "ffb_wheel.h"
#include "motor.h"
#include "adc_input.h"
#include "inputs.h"
#include "encoder.h"
#include "ffb_engine.h"
#include "config.h"
#include "serial_cmd.h"
#include "usb_hid_desc.h"
#include "ffb_timer.h"
#include "failsafe.h"
#include "usbd_composite.h"
#include "hal_compat.h"
#include "app.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"

static uint32_t s_t_hid  = 0;
static uint32_t s_t_live = 0;
static uint32_t s_t_led  = 0;

static void send_hid_report(void)
{
    static HID_InputReport_t rpt;
    rpt.report_id = REPORT_ID_INPUT;

    float angle;
    if (g_cfg.input_mode == INPUT_MODE_ENCODER) {
        angle = Encoder_GetAngle();
    } else {
        angle = ADC_GetWheelAngle();
    }

    float max_ang = (float)g_cfg.wheel_range / 2.0f;
    if (max_ang < 1.0f) max_ang = 1.0f;
    float norm = angle / max_ang;
    if (norm >  1.0f) norm =  1.0f;
    if (norm < -1.0f) norm = -1.0f;
    rpt.steering = (int16_t)(norm * 32767.0f);

    rpt.throttle = ADC_GetAxis(ADC_IDX_THR);
    rpt.brake    = ADC_GetAxis(ADC_IDX_BRAKE);
    rpt.clutch   = ADC_GetAxis(ADC_IDX_CLUTCH);

    rpt.buttons = Inputs_ReadButtons();
    rpt.gear    = (uint8_t)ADC_GetGear();

    HID_SendReport_FS((uint8_t *)&rpt, sizeof(rpt));
    Failsafe_KickHID();
}

static void storage_init(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }
}

void App_Init(void)
{
    storage_init();
    Config_Load();
    Motor_Init();
    ADC_Input_Init();
    Inputs_Init();
    FFB_Init();

    if (g_cfg.input_mode == INPUT_MODE_ENCODER) {
        Encoder_Init(g_cfg.encoder_ppr);
    }

    USB_Device_Init();

    /* Same settle delay as the STM32 build before the FFB loop starts     */
    vTaskDelay(pdMS_TO_TICKS(500));

    FFB_Timer_Init();   /* 1 kHz FFB task (replaces TIM2 ISR)            */
    Failsafe_Init();    /* task watchdog for this (loop) task            */

    s_t_hid  = HAL_GetTick();
    s_t_live = s_t_hid;
    s_t_led  = s_t_hid;
}

void App_Loop(void)
{
    uint32_t now = HAL_GetTick();

    if ((uint32_t)(now - s_t_hid) >= 5) {
        s_t_hid = now;
        ADC_Filter_Update();
        send_hid_report();
    }

    if ((uint32_t)(now - s_t_live) >= 300) {
        s_t_live = now;
        if (CDC_IsConnected()) {
            Serial_SendLive();
        }
    }

    Serial_Task();

    if ((uint32_t)(now - s_t_led) >= 500) {
        s_t_led = now;
        Inputs_ToggleLED();
    }

    Failsafe_KickWDT();
    vTaskDelay(1);   /* yield so the FFB and USB tasks always get CPU */
}

/* Called by usbd_composite.c for every host->device HID OUT / feature report */
void USBD_HID_OutCallback(uint8_t report_id, uint8_t *buf, uint16_t len)
{
    FFB_ProcessReport(report_id, buf, len);
    Failsafe_KickUSB();
}

/* Called by usbd_composite.c for every CDC (COM port) byte batch */
void CDC_ReceiveCallback(uint8_t *buf, uint32_t len)
{
    for (uint32_t i = 0; i < len; i++)
        Serial_ProcessByte(buf[i]);
}
