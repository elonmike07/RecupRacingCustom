# Activation du bus CAN (WBO + flash firmware WBO via CAN activé par défaut)
EFI_CAN_SUPPORT = yes

# Cliquetis logiciel (PC1 sur ADC3 via knock_config.h)
DDEFS += -DEFI_SOFTWARE_KNOCK=TRUE
DDEFS += -DSTM32_ADC_USE_ADC3=TRUE

# Libère PD14 (utilisé par stepperDirectionPin dans board_configuration.cpp)
DDEFS += -DLED_CRITICAL_ERROR_BRAIN_PIN=Gpio::Unassigned

ifneq ($(PROJECT_CPU),simulator)
BOARDCPPSRC += \
    $(BOARD_DIR)/board_configuration.cpp
endif