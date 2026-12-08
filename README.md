# fc_sdk

SDK flight controller quadcopter viết bằng C99, chạy được trên nhiều MCU qua lớp HAL `sm_hal_*` (cùng kiểu với `loc_sdk`). Thuật toán lấy từ FC_F405_V1 và đã sửa toàn bộ bảng lỗi của bản đó.

| Platform | Thư mục | SDK hãng | Trạng thái |
| --- | --- | --- | --- |
| STM32F4 (F401/F405/F411), STM32G4 (G431...) | `sdk/platforms/stm32` | STM32Cube HAL (CubeMX) | đã viết, chưa build trên board |
| ESP32-S3 / ESP32-C3 | `sdk/platforms/esp32` | ESP-IDF >= v5.1 | đã viết, chưa build trên board |
| RA4M2 | `sdk/platforms/ra4m2` | FSP >= 4.0 | đã viết, chưa build trên board |
| PC (unit test) | `sdk/platforms/host` | — | 186 test pass (`make -C test -f test.mk`) |

## Cấu trúc

```
fc_sdk/
├── sdk/
│   ├── utils/       sm_types.h, sm_ringbuf
│   ├── hal/         sm_hal_*.h — interface, không phụ thuộc MCU
│   ├── platforms/   <mcu>/hal/sm_hal_*.c — cài đặt cho từng MCU
│   ├── drivers/     icm20602, bmp388 (chỉ gọi sm_hal_spi + sm_hal_sys)
│   ├── fc/          lõi bay: lọc, ước lượng, PID, mixer, RC (PPM + rc_link UART), telemetry, fc.c
│   └── ctrl/        rc_ctrl — firmware phía bộ điều khiển gửi lệnh qua UART
├── examples/        stm32_cubemx, esp32_idf, ra4m2_fsp, uart_controller_esp32
├── test/            unit test + mô phỏng cảm biến (make -C test -f test.mk)
├── fc_sdk.mk        dùng với Makefile CubeMX
└── CMakeLists.txt   component ESP-IDF hoặc thư viện CMake
```

Quy tắc phụ thuộc: `fc` → `drivers` → `hal` → `utils`. Chỉ `platforms/<mcu>` được include header của hãng.

## Tích hợp nhanh

STM32 (Makefile CubeMX):

```make
FC_SDK_DIR      := ../fc_sdk
FC_SDK_PLATFORM := stm32
include $(FC_SDK_DIR)/fc_sdk.mk
C_SOURCES  += $(FC_SDK_SOURCES)
C_INCLUDES += $(FC_SDK_INCLUDES)
```

Rồi chép `examples/stm32_cubemx/fc_app.c` vào project, gọi `fc_app_init()` / `fc_app_loop()` và thêm 5 callback HAL theo `sdk/platforms/stm32/hal/sm_hal_stm32.h`.

ESP32: `examples/esp32_idf` (`idf.py set-target esp32s3 build`).
RA4M2: `examples/ra4m2_fsp/src/hal_entry.c`, thêm các thư mục `sdk/*` vào include path của e² studio.

## ESC DShot

Ngoài PWM, motor có thể chạy DShot150/300/600 (`sm_hal_dshot` + `drivers/esc_dshot`). Tạo object `sm_hal_dshot_t`, add 4 kênh, gán vào `fc_board_t.motor_dshot` và `motor_index`; lõi FC giữ nguyên đơn vị µs, `FC_MOTOR_OFF_US..FC_MOTOR_MAX_US` được ánh xạ sang 0, 48..2047. Khi dùng DShot không cần calib dải ga ESC. Ví dụ bật bằng `APP_MOTOR_DSHOT` (STM32) / `USE_DSHOT` (ESP32).

| Platform | Cài đặt | Ghi chú |
| --- | --- | --- |
| STM32 F4/G4 | timer PWM + DMA burst TIMx_UP | CubeMX: PSC 0, DMA TIMx_UP Word/Word Normal, bật ngắt DMA |
| ESP32-S3 / C3 | RMT TX | S3 đủ 4 motor, C3 chỉ 2 kênh RMT TX |
| RA4M2 | chưa hỗ trợ | `sm_hal_dshot_init` trả NULL, dùng PWM |

## Điều khiển qua UART (rc_link)

FC nhận lệnh bay từ thiết bị thứ hai qua UART (nối chéo TX/RX, hoặc qua module radio UART), song song với PPM: UART ưu tiên, PPM dự phòng.

- Khung: `A5 5A | type | len | seq | payload | crc16-ccitt`. `0x01` RC (8 kênh, 50 Hz) đi tới FC, `0x81` STATUS (20 Hz) đi về bộ điều khiển.
- FC: đặt `fc_board_t.rc_uart` (riêng, hoặc trùng `tlm_uart` để dùng chung). Chỉnh `FC_RC_PRIMARY`, `FC_RC_FALLBACK`, `FC_RCL_STATUS_HZ`.
- Bộ điều khiển: `sdk/ctrl/rc_ctrl` + `FC_SDK_CTRL_SOURCES` trong `fc_sdk.mk`; ví dụ `examples/uart_controller_esp32`.
- Đang bay mà nguồn ưu tiên mất, FC chỉ chuyển sang nguồn dự phòng khi công tắc arm của nó đang bật; nếu không thì vào FAILSAFE (tự hạ), không disarm.

## Lệnh telemetry (UART, dòng kết thúc `\n`)

| Lệnh | Trả về |
| --- | --- |
| `SET,<tên>,<giá trị>` | `OK,<tên>,<giá trị>` hoặc `ERR,<lý do>,<tên>` (UNKNOWN / RANGE / VALUE) |
| `GET,<tên>` | `P,<tên>,<giá trị>` |
| `SAVE` / `DUMP` | mọi tham số dạng `P,...`, kết thúc `P,END` |
| `STATUS[,RESET]` | `S,state,armblock,link,baro,althold,exec_max_us,period_max_us,overruns,rc_err,tlm_drop,bias,hover,rc_source,rcl_frames,rcl_errors` |
| `VIBE[,trục]` | (disarm) phổ `V,<Hz>,<°/s>`... kết thúc `VPEAK,<Hz>,<°/s>` |
| `ACCCAL` | (disarm, nằm phẳng) `ACC,<x>,<y>,<z>,<độ lớn g>` → chép vào `FC_ACC_OFFSET_*_G` |

Dòng bay `T,roll,pitch,yaw,rateR,rateP,rateY,alt,vbat` giữ đúng định dạng V1.

## An toàn

Thử trên bàn luôn THÁO CÁNH. Arm cần công tắc CH6 (gạt xuống rồi lên), ga thấp, tắt alt hold, nghiêng < 25°. Cài failsafe trên tay cầm để ga ra < 950 µs khi mất sóng — FS-iA6B vẫn phát PPM lúc mất sóng nên FC không tự biết.

Tài liệu đầy đủ: doc "FC Portable — kiến trúc, API và hướng dẫn port".
