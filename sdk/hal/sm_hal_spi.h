/*
 * sm_hal_spi.h — SPI master theo THIẾT BỊ (mới, không có trong loc_sdk).
 *
 * Mỗi object = một thiết bị trên bus: bus + chân CS + mode + tốc độ.
 * Nhiều object có thể chung một bus. Giao dịch là blocking (polling),
 * phù hợp gói ngắn (<= 64 byte) trong vòng điều khiển.
 *
 * _bus_handle tuỳ platform:
 *   STM32 : SPI_HandleTypeDef* (đã init bởi CubeMX, NSS = software)
 *   ESP32 : sm_hal_spi_esp32_bus_t* (xem platforms/esp32)
 *   RA4M2 : spi_instance_t* (r_spi, đã cấu hình trong FSP)
 */
#ifndef SDK_HAL_SM_HAL_SPI_H_
#define SDK_HAL_SM_HAL_SPI_H_
#include "sm_types.h"
#include "sm_hal_io.h"

typedef enum {
    SM_HAL_SPI_MODE_0 = 0,   /* CPOL=0 CPHA=0 */
    SM_HAL_SPI_MODE_1,       /* CPOL=0 CPHA=1 */
    SM_HAL_SPI_MODE_2,       /* CPOL=1 CPHA=0 */
    SM_HAL_SPI_MODE_3        /* CPOL=1 CPHA=1 */
} sm_hal_spi_mode_t;

typedef void sm_hal_spi_t;

/* _cs: chân CS (đã sm_hal_io_init), SDK tự open OUTPUT_PP và kéo lên.
 * _max_hz: tốc độ ban đầu; platform chọn tốc độ gần nhất KHÔNG vượt. */
sm_hal_spi_t* sm_hal_spi_init(void* _bus_handle, sm_hal_io_t* _cs,
                              sm_hal_spi_mode_t _mode, uint32_t _max_hz);
int32_t sm_hal_spi_deinit(sm_hal_spi_t* _this);

/* Đổi tốc độ cho các giao dịch sau. SM_ERR_UNSUPPORTED nếu platform
 * không đổi được lúc chạy (giao dịch vẫn chạy ở tốc độ cũ). */
int32_t sm_hal_spi_set_speed(sm_hal_spi_t* _this, uint32_t _max_hz);

/* Full-duplex, CS thấp trong suốt giao dịch. _rx có thể NULL.
 * Trả SM_OK, SM_ERR_TIMEOUT, SM_ERR. */
int32_t sm_hal_spi_transfer(sm_hal_spi_t* _this, const uint8_t* _tx,
                            uint8_t* _rx, uint32_t _len, uint32_t _timeout_ms);

#endif /* SDK_HAL_SM_HAL_SPI_H_ */
