/*
 * sm_types.h — kiểu và macro dùng chung của fc_sdk.
 *
 * Giữ tên macro giống loc_sdk (PI_NUMBER, ARRAY_SIZE, MATH_MIN2,
 * MATH_MAX2, SAT) để code hai SDK đọc giống nhau.
 */
#ifndef SDK_UTILS_SM_TYPES_H_
#define SDK_UTILS_SM_TYPES_H_

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>

#define PI_NUMBER               (3.14159265359f)

#define ARRAY_SIZE(a)           (sizeof(a) / sizeof((a)[0]))

#define MATH_MIN2(a, b)         (((a) < (b)) ? (a) : (b))
#define MATH_MAX2(a, b)         (((a) > (b)) ? (a) : (b))
#define SAT(input, up, down)    (((input) > (up)) ? (up) : (((input) < (down)) ? (down) : (input)))

/* Mã lỗi chung của sm_hal: 0 = OK, âm = lỗi. */
#define SM_OK                   (0)
#define SM_ERR                  (-1)
#define SM_ERR_PARAM            (-2)
#define SM_ERR_TIMEOUT          (-3)
#define SM_ERR_BUSY             (-4)
#define SM_ERR_UNSUPPORTED      (-5)
#define SM_ERR_NO_MEM           (-6)

/* ---------------------------------------------------------------------
 * Pool tĩnh cho object HAL.
 *
 * loc_sdk cấp phát object bằng malloc. fc_sdk dùng pool tĩnh để không
 * phụ thuộc heap (CubeMX mặc định heap 0x200) và không bao giờ trả về
 * object rác khi hết bộ nhớ. Số object mỗi loại chỉnh bằng macro
 * SM_HAL_<LOẠI>_MAX trong từng platform.
 * ------------------------------------------------------------------- */
#define SM_POOL_DEFINE(type, name, count)                                \
    static type name##_pool[(count)];                                    \
    static bool name##_used[(count)];                                    \
    static type *name##_alloc(void)                                      \
    {                                                                    \
        for (size_t i_ = 0; i_ < (size_t)(count); i_++) {                \
            if (!name##_used[i_]) {                                      \
                name##_used[i_] = true;                                  \
                memset(&name##_pool[i_], 0, sizeof(type));               \
                return &name##_pool[i_];                                 \
            }                                                            \
        }                                                                \
        return NULL;                                                     \
    }                                                                    \
    static void name##_free(type *p_)                                    \
    {                                                                    \
        for (size_t i_ = 0; i_ < (size_t)(count); i_++) {                \
            if (&name##_pool[i_] == p_) {                                \
                name##_used[i_] = false;                                 \
                return;                                                  \
            }                                                            \
        }                                                                \
    }

#endif /* SDK_UTILS_SM_TYPES_H_ */
