#include "pch.h"
#include "board_overrides.h"
#include "mcp23s17.h"

Gpio getCommsLedPin() { return Gpio::Unassigned; }
Gpio getRunningLedPin() { return Gpio::Unassigned; }
Gpio getWarningLedPin() { return Gpio::Unassigned; }

static void customBoardInitHardware() {
	// Déverrouillage matériel des buffers U8/U14/U19 (PE8 / GLOBAL_ENABLE actif bas)
	palSetPadMode(GPIOE, 8, PAL_MODE_OUTPUT_PUSHPULL);
	palClearPad(GPIOE, 8);

	// Démarrage du pilote MCP23S17 (U16 sur SPI1)
	mcp23s17Start();
}

static void customBoardConfigOverrides() {
	// Verrouillage du bus SPI1 dédié au MCP23S17 (U16)
	engineConfiguration->is_enabled_spi_1 = true;
	engineConfiguration->spi1sckPin = Gpio::A5;
	engineConfiguration->spi1misoPin = Gpio::A6;
	engineConfiguration->spi1mosiPin = Gpio::A7;
}

static void customBoardDefaultConfiguration() {
	// Référence ADC (U26 REF3030 = 3.0 V) et ponts diviseurs matériels
	engineConfiguration->adcVcc = 3.0f;
	engineConfiguration->analogInputDividerCoefficient = 1.705f; // 4.7k / (10k || 20k) sur MAP & TPS
	engineConfiguration->vbattDividerCoeff = (20.0f + 4.7f) / 4.7f; // 20k / 4.7k sur VBAT

	// Capteurs analogiques
	engineConfiguration->map.sensor.hwChannel = EFI_ADC_10; // PC0
	engineConfiguration->tps1_1AdcChannel = EFI_ADC_12;     // PC2
	engineConfiguration->clt.adcChannel = EFI_ADC_9;        // PB1
	engineConfiguration->clt.config.bias_resistor = 2490;   // R36 = 2.49 kOhm
	engineConfiguration->iat.adcChannel = EFI_ADC_15;       // PC5
	engineConfiguration->iat.config.bias_resistor = 2490;   // R35 = 2.49 kOhm
	engineConfiguration->vbattAdcChannel = EFI_ADC_14;      // PC4

	// Bus CAN (carte fille WBO), Vitesse & Flex Fuel
	engineConfiguration->canRxPin = Gpio::D0;
	engineConfiguration->canTxPin = Gpio::D1;
	engineConfiguration->vehicleSpeedSensorInputPin = Gpio::B4;
	engineConfiguration->flexSensorPin = Gpio::E9;

	// Liaison série ESP32 (USART3 : pont TunerStudio Wi-Fi & télémétrie)
	engineConfiguration->binarySerialTxPin = Gpio::C10;
	engineConfiguration->binarySerialRxPin = Gpio::C11;
	engineConfiguration->tunerStudioSerialSpeed = 115200;

	// Alimentation & Auto-maintien (R192 = 10 kOhm sur PB12)
	engineConfiguration->ignitionKeyDigitalPin = Gpio::B12;
	engineConfiguration->ignitionKeyDigitalPinMode = PI_DEFAULT;
	engineConfiguration->mainRelayPin = Gpio::E0;
	engineConfiguration->mainRelayPinMode = OM_DEFAULT;
	engineConfiguration->fuelPumpPin = Gpio::D2;
	engineConfiguration->tachOutputPin = Gpio::A8;

	// Injection & Allumage
	engineConfiguration->injectionPins[0] = Gpio::B8;
	engineConfiguration->injectionPins[1] = Gpio::B9;
	engineConfiguration->ignitionPins[0] = Gpio::C7;
	engineConfiguration->ignitionPins[1] = Gpio::C6;

	// Trigger
	engineConfiguration->triggerInputPins[0] = Gpio::E11;

	// Ralenti (Stepper DRV8825 : NENBL actif bas)
	engineConfiguration->stepperEnablePin = Gpio::D13;
	engineConfiguration->stepperEnablePinMode = OM_INVERTED;
	engineConfiguration->idle.stepperDirectionPin = Gpio::D14;
	engineConfiguration->idle.stepperStepPin = Gpio::D12;

	// Climatisation (AC_CONN voie 50 ponté sur AC_SW voie 5 -> PA4)
	engineConfiguration->acSwitch = Gpio::A4;
	engineConfiguration->acSwitchMode = PI_DEFAULT;
	engineConfiguration->acRelayPin = Gpio::E1;
	engineConfiguration->acRelayPinMode = OM_DEFAULT; // Passer à OM_INVERTED si relais de coupure PSA

	// Purge canister (PE2 -> U19 -> U12 VNLD5090 -> voie 24 X1) via Generic PWM 1
	// La table reste à 0 % par défaut (vanne fermée) tant qu'elle n'est pas réglée dans TunerStudio
	engineConfiguration->gppwm[0].pin = Gpio::E2;
	engineConfiguration->gppwm[0].pwmFrequency = 30;    // ~20-30 Hz typique (0 = tout-ou-rien)
	engineConfiguration->gppwm[0].dutyIfError = 0;      // 0 % (fermée) en cas de défaut capteur
	engineConfiguration->gppwm[0].loadAxis = GPPWM_Map;
}

void setup_custom_board_overrides() {
	custom_board_InitHardware = customBoardInitHardware;
	custom_board_ConfigOverrides = customBoardConfigOverrides;
	custom_board_DefaultConfiguration = customBoardDefaultConfiguration;
}