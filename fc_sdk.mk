# fc_sdk.mk — thêm fc_sdk vào Makefile do CubeMX sinh (hoặc Makefile bất kỳ).
#
# Trong Makefile của project, SAU các khai báo C_SOURCES / C_INCLUDES:
#
#   FC_SDK_DIR      := ../fc_sdk          # đường dẫn tới thư mục này
#   FC_SDK_PLATFORM := stm32              # stm32 | ra4m2 | host
#   include $(FC_SDK_DIR)/fc_sdk.mk
#   C_SOURCES  += $(FC_SDK_SOURCES)
#   C_INCLUDES += $(FC_SDK_INCLUDES)
#
# Ghi đè thông số build-time: C_DEFS += -DFC_LOOP_HZ=500 ...
# hoặc tạo fc_config_user.h trong include path và C_DEFS += -DFC_CONFIG_USER

FC_SDK_DIR      ?= $(dir $(lastword $(MAKEFILE_LIST)))
FC_SDK_PLATFORM ?= stm32

FC_SDK_SOURCES := \
  $(wildcard $(FC_SDK_DIR)/sdk/utils/*.c) \
  $(wildcard $(FC_SDK_DIR)/sdk/fc/*.c) \
  $(wildcard $(FC_SDK_DIR)/sdk/drivers/*.c) \
  $(wildcard $(FC_SDK_DIR)/sdk/platforms/$(FC_SDK_PLATFORM)/hal/*.c)

FC_SDK_INCLUDES := \
  -I$(FC_SDK_DIR)/sdk/utils \
  -I$(FC_SDK_DIR)/sdk/hal \
  -I$(FC_SDK_DIR)/sdk/fc \
  -I$(FC_SDK_DIR)/sdk/ctrl \
  -I$(FC_SDK_DIR)/sdk/drivers \
  -I$(FC_SDK_DIR)/sdk/platforms/$(FC_SDK_PLATFORM)/hal

# Firmware BỘ ĐIỀU KHIỂN (MCU thứ hai gửi lệnh qua UART): chỉ cần
# rc_link + rc_ctrl + HAL, không kéo lõi bay vào.
#   C_SOURCES  += $(FC_SDK_CTRL_SOURCES)
#   C_INCLUDES += $(FC_SDK_INCLUDES)
FC_SDK_CTRL_SOURCES := \
  $(wildcard $(FC_SDK_DIR)/sdk/utils/*.c) \
  $(FC_SDK_DIR)/sdk/fc/rc_link.c \
  $(wildcard $(FC_SDK_DIR)/sdk/ctrl/*.c) \
  $(wildcard $(FC_SDK_DIR)/sdk/platforms/$(FC_SDK_PLATFORM)/hal/*.c)
