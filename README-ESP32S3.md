# FFBWheel — ESP32-S3 port

PlatformIO project (Arduino framework) for an ESP32-S3 board. Same firmware
logic and USB identity as the STM32F411 build; the hardware layer is replaced.

## Build (VS Code)

1. Install VS Code and the **PlatformIO IDE** extension.
2. *File → Open Folder…* → select this `esp32s3/` folder.
3. PlatformIO: **Build**, then **Upload** (hold BOOT if your board needs it).

## Layout

    esp32s3/
    ├── platformio.ini
    ├── README-ESP32S3.md
    ├── include/          headers (ffb_wheel.h = pin map + config struct)
    └── src/
        ├── arduino_main.cpp   setup()/loop() entry point
        ├── main.c             app init, HID/CDC loop, callbacks
        ├── ffb_engine.c       PID force-feedback engine   (unchanged)
        ├── serial_cmd.c       JSON/CDC config protocol    (unchanged)
        ├── usb_hid_desc.c     HID report descriptor       (unchanged)
        ├── usbd_composite.c   TinyUSB HID + CDC composite (replaces STM32 USBD)
        ├── ffb_timer.c        1 kHz FFB task on gptimer   (replaces TIM2)
        ├── motor.c            BTS7960 PWM on LEDC        (replaces TIM1)
        ├── encoder.c          PCNT wrapper                (replaces TIM3)
        ├── encoder_hw.cpp     ESP32Encoder quadrature driver
        ├── adc_input.c        pots on ADC1 oneshot        (replaces ADC1+DMA)
        ├── inputs.c           buttons, reverse switch, LED
        ├── failsafe.c         task watchdog + failsafe    (replaces IWDG)
        └── config.c           settings in NVS            (replaces flash sector 7)

## Pin map (ESP32-S3)

| Function            | GPIO            | Note                         |
|---------------------|-----------------|------------------------------|
| Steering pot        | 4  (ADC1_CH3)   |                              |
| Throttle pot        | 5  (ADC1_CH4)   |                              |
| Brake pot           | 6  (ADC1_CH5)   |                              |
| Clutch pot          | 7  (ADC1_CH6)   |                              |
| Shifter X pot       | 8  (ADC1_CH7)   |                              |
| Shifter Y pot       | 9  (ADC1_CH8)   |                              |
| BTS7960 RPWM        | 10              | LEDC ch0, 20 kHz             |
| BTS7960 LPWM        | 11              | LEDC ch1, 20 kHz             |
| Buttons 1–8         | 12,13,14,15,16,17,18,21 | active LOW, internal pull-up |
| Reverse switch      | 38              | active LOW, internal pull-up |
| Encoder A / B       | 39 / 40         | 4x quadrature (PCNT)         |
| Status LED          | 2               | external LED, active HIGH    |
| USB D- / D+         | 19 / 20         | native USB, fixed on S3      |

Pot wiring is the same as the original: 3.3 V – wiper → ADC pin – GND.
Keep 100 nF from each wiper to GND. Don't use GPIO 0, 3, 45, 46 for I/O
(boot strapping pins).

## Things to verify on hardware

- **USB enumeration.** Confirm `CONFIG_TINYUSB_*` HID and CDC are enabled in
  your Arduino-ESP32 core (esp_tinyusb). The VID/PID are kept from the STM32
  build (1155:22352) so the existing Windows utility still finds the device.
  Use your own VID/PID for a product.
- **HID OUT/feature report framing.** `tud_hid_set_report_cb` normalises
  whether the report ID is included. Check that Windows DirectInput creates
  and plays effects.
- **Timing.** The FFB task runs at 1 kHz from a gptimer alarm. Check jitter
  with the serial diagnostics (`GET_STATUS`).
- **Encoder counts.** Turn the wheel a known angle and check `GET_LIVE`.
- **ADC range.** The pot wiper must stay below ~3.1 V at 12 dB attenuation.
- **Motor safety.** Start with `max_torque` at 50% and an E-STOP in the PSU
  line, as in the main README.
