# Activation du bus CAN (WBO + flash firmware WBO via CAN activé par défaut)
EFI_CAN_SUPPORT = yes

# Cliquetis logiciel (PC1 sur ADC3 via knock_config.h)
DDEFS += -DEFI_SOFTWARE_KNOCK=TRUE
DDEFS += -DSTM32_ADC_USE_ADC3=TRUE

# Bus SPI1 pour le MCP23S17 (U16 : PA5=SCK, PA6=MISO, PA7=MOSI, PE3=CS)
DDEFS += -DHAL_USE_SPI=TRUE
DDEFS += -DSTM32_SPI_USE_SPI1=TRUE

# Port série secondaire TunerStudio sur USART3 en mode UART DMA (ESP32 : PC10=TX, PC11=RX)
DDEFS += -DHAL_USE_UART=TRUE
DDEFS += -DSTM32_UART_USE_USART3=TRUE
DDEFS += '-DTS_SECONDARY_UxART_PORT=(&UARTD3)'

# Libère PD14 (utilisé par stepperDirectionPin dans board_configuration.cpp)
DDEFS += -DLED_CRITICAL_ERROR_BRAIN_PIN=Gpio::Unassigned

ifneq ($(PROJECT_CPU),simulator)
BOARDCPPSRC += \
    $(BOARD_DIR)/board_configuration.cpp \
    $(BOARD_DIR)/mcp23s17.cpp
endif