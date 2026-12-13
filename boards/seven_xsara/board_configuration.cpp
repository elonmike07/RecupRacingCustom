#include "pch.h"
#include "board_overrides.h"

Gpio getCommsLedPin() { return Gpio::Unassigned; }
Gpio getRunningLedPin() { return Gpio::Unassigned; }
Gpio getWarningLedPin() { return Gpio::Unassigned; }

static void customBoardDefaultConfiguration() {
	// Capteurs analogiques
	engineConfiguration->map.sensor.hwChannel = EFI_ADC_10; // PC0
	engineConfiguration->tps1_1AdcChannel = EFI_ADC_12;     // PC2
	engineConfiguration->clt.adcChannel = EFI_ADC_9;        // PB1
	engineConfiguration->iat.adcChannel = EFI_ADC_15;       // PC5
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

	// Alimentation & Démarrage
	engineConfiguration->ignitionKeyDigitalPin = Gpio::B12;
	engineConfiguration->mainRelayPin = Gpio::E0;
	engineConfiguration->fuelPumpPin = Gpio::D2;
	engineConfiguration->tachOutputPin = Gpio::A8;

	// Injection & Allumage
	engineConfiguration->injectionPins[0] = Gpio::B8;
	engineConfiguration->injectionPins[1] = Gpio::B9;
	engineConfiguration->ignitionPins[0] = Gpio::C7;
	engineConfiguration->ignitionPins[1] = Gpio::C6;

	// Trigger
	engineConfiguration->triggerInputPins[0] = Gpio::E11;

	// Ralenti (Stepper)
	engineConfiguration->stepperEnablePin = Gpio::D13;
	engineConfiguration->idle.stepperDirectionPin = Gpio::D14;
	engineConfiguration->idle.stepperStepPin = Gpio::D12;

	// Climatisation
	engineConfiguration->acSwitch = Gpio::A4;
	engineConfiguration->acRelayPin = Gpio::E1;
}

void setup_custom_board_overrides() {
	// Déverrouillage matériel immédiat des buffers (PE8 / GLOBAL_ENABLE)
	palSetPadMode(GPIOE, 8, PAL_MODE_OUTPUT_PUSHPULL);
	palClearPad(GPIOE, 8);

	custom_board_DefaultConfiguration = customBoardDefaultConfiguration;
}