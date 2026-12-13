# Activation du bus CAN (communication avec la carte fille Wideband)
EFI_CAN_SUPPORT = yes

ifneq ($(PROJECT_CPU),simulator)
BOARDCPPSRC += \
    $(BOARD_DIR)/board_configuration.cpp
endif