#include "pch.h"
#include "mcp23s17.h"
#include "hardware.h"
#include "engine_controller.h"

#include <ch.h>
#include <hal.h>

// ============================================================================
// Configuration matérielle U16 (MCP23S17-E/SO) sur seven_xsara (Carte mere.pdf)
// ============================================================================
// SPI1 : SCK = PA5, MISO = PA6, MOSI = PA7, CS = PE3 (IO_CS), A0=A1=A2=GND
constexpr uint8_t MCP_OPCODE_WRITE = 0x40;
constexpr uint8_t MCP_OPCODE_READ  = 0x41;

// Registres MCP23S17 (IOCON.BANK = 0)
constexpr uint8_t REG_IODIRA = 0x00;
constexpr uint8_t REG_IODIRB = 0x01;
constexpr uint8_t REG_IOCON  = 0x0A;
constexpr uint8_t REG_GPPUA  = 0x0C;
constexpr uint8_t REG_GPPUB  = 0x0D;
constexpr uint8_t REG_GPIOA  = 0x12;
constexpr uint8_t REG_GPIOB  = 0x13;
constexpr uint8_t REG_OLATB  = 0x15;

// Masques Port A (toutes entrées)
constexpr uint8_t MCP_A_NC              = (1U << 0);
constexpr uint8_t MCP_A_INJ14_STATUS    = (1U << 1);
constexpr uint8_t MCP_A_INJ23_STATUS    = (1U << 2);
constexpr uint8_t MCP_A_NFAULT_STATUS   = (1U << 3);
constexpr uint8_t MCP_A_TACHO_STATUS    = (1U << 4);
constexpr uint8_t MCP_A_DIAGLAMP_STATUS = (1U << 5);
constexpr uint8_t MCP_A_MAINRLY_STATUS  = (1U << 6);
constexpr uint8_t MCP_A_CANISTER_STATUS = (1U << 7);

// Masques Port B (GPB3 = sortie DIAG_LAMP_IN-ESP, tout le reste = entrées)
constexpr uint8_t MCP_B_FUELPUMP_STATUS = (1U << 0);
constexpr uint8_t MCP_B_NHOME_STATUS    = (1U << 1);
constexpr uint8_t MCP_B_ACRELAY_STATUS  = (1U << 2);
constexpr uint8_t MCP_B_DIAG_LAMP_OUT   = (1U << 3);
constexpr uint8_t MCP_B_PRESSOSTAT_DA   = (1U << 4);
constexpr uint8_t MCP_B_AC_CONN         = (1U << 5);
constexpr uint8_t MCP_B_NC6             = (1U << 6);
constexpr uint8_t MCP_B_NC7             = (1U << 7);

// Polarités validées sur le faisceau Xsara 55 voies + PCB modifié
constexpr bool PRESSOSTAT_DA_ACTIVE_HIGH = false; // Contact NO vers GND (R184 retirée, pont R37)
constexpr bool AC_CONN_ACTIVE_HIGH       = true;  // +11.5 V actif haut sur voie 50 (R238 = 10 kΩ)
constexpr bool DIAG_LAMP_ACTIVE_HIGH     = true;  // GPB3=1 -> U21 met voie 9 à la masse
constexpr bool NFAULT_ACTIVE_LOW         = true;
constexpr bool NHOME_ACTIVE_LOW          = true;

// Pull-ups internes MCP23S17 : broches NC + GPB4 (Pressostat_DA contact vers GND)
constexpr uint8_t MCP_GPPUA_MASK = MCP_A_NC;
constexpr uint8_t MCP_GPPUB_MASK = MCP_B_NC6 | MCP_B_NC7 | MCP_B_PRESSOSTAT_DA;

// Anti-rebond : 3 lectures consécutives à 20 ms = 60 ms
constexpr uint8_t DEBOUNCE_TICKS = 3;

// Configuration SPI1 : Mode 0 (CPOL=0, CPHA=0), ~1.3 MHz (APB2=84 MHz / 64)
static const SPIConfig mcpSpiConfig = {
	false,
	nullptr,
	GPIOE,
	3, // IO_CS sur PE3
	SPI_CR1_BR_2 | SPI_CR1_BR_0, // fPCLK / 64
	0
};

static Mcp23s17State g_state = {};
static int g_diagLampOverride = -1; // -1 = auto, 0 = forcé OFF, 1 = forcé ON
static bool g_started = false;

static THD_WORKING_AREA(waMcp23s17Thread, 1024);

static bool mcpWriteReg(uint8_t reg, uint8_t value) {
	uint8_t tx[3] = { MCP_OPCODE_WRITE, reg, value };
	spiAcquireBus(&SPID1);
	spiStart(&SPID1, &mcpSpiConfig);
	spiSelect(&SPID1);
	spiSend(&SPID1, sizeof(tx), tx);
	spiUnselect(&SPID1);
	spiReleaseBus(&SPID1);
	return true;
}

static uint8_t mcpReadReg(uint8_t reg) {
	uint8_t tx[3] = { MCP_OPCODE_READ, reg, 0x00 };
	uint8_t rx[3] = { 0, 0, 0 };
	spiAcquireBus(&SPID1);
	spiStart(&SPID1, &mcpSpiConfig);
	spiSelect(&SPID1);
	spiExchange(&SPID1, sizeof(tx), tx, rx);
	spiUnselect(&SPID1);
	spiReleaseBus(&SPID1);
	return rx[2];
}

static bool mcpInitChip() {
	// IOCON : HAEN=0 (adresse matérielle A0-A2=0), SEQOP=0
	mcpWriteReg(REG_IOCON, 0x00);

	// Port A : toutes entrées ; Port B : GPB3 en sortie (0), reste en entrée (1)
	mcpWriteReg(REG_IODIRA, 0xFF);
	mcpWriteReg(REG_IODIRB, static_cast<uint8_t>(~MCP_B_DIAG_LAMP_OUT));

	// Pull-ups internes
	mcpWriteReg(REG_GPPUA, MCP_GPPUA_MASK);
	mcpWriteReg(REG_GPPUB, MCP_GPPUB_MASK);

	// Relecture de vérification (détection présence puce)
	const uint8_t checkA = mcpReadReg(REG_IODIRA);
	const uint8_t checkB = mcpReadReg(REG_IODIRB);
	return (checkA == 0xFF) && (checkB == static_cast<uint8_t>(~MCP_B_DIAG_LAMP_OUT));
}

static void mcpSetDiagLampHw(bool on) {
	const bool pinHigh = DIAG_LAMP_ACTIVE_HIGH ? on : !on;
	const uint8_t olatb = pinHigh ? MCP_B_DIAG_LAMP_OUT : 0x00;
	mcpWriteReg(REG_OLATB, olatb);
	g_state.diagLampOn = on;
}

static bool computeAutoDiagLamp() {
	// Allume le voyant diagnostic si un code défaut rusEFI est actif
	// ou si un étage de puissance VNLD5090 / DRV8825 remonte un défaut
	if (hasFirmwareError()) {
		return true;
	}
	return g_state.faultInj14 ||
	       g_state.faultInj23 ||
	       g_state.faultStepperNfault ||
	       g_state.faultMainRelay ||
	       g_state.faultFuelPump ||
	       g_state.faultAcRelay;
}

static THD_FUNCTION(mcp23s17Thread, arg) {
	(void)arg;
	chRegSetThreadName("mcp23s17");

	// Configuration CS en sortie haute au repos
	palSetPadMode(GPIOE, 3, PAL_MODE_OUTPUT_PUSHPULL | PAL_STM32_OSPEED_HIGHEST);
	palSetPad(GPIOE, 3);

	// Configuration SPI1 (PA5=SCK, PA6=MISO, PA7=MOSI) en AF5
	palSetPadMode(GPIOA, 5, PAL_MODE_ALTERNATE(5) | PAL_STM32_OSPEED_HIGHEST);
	palSetPadMode(GPIOA, 6, PAL_MODE_ALTERNATE(5) | PAL_STM32_OSPEED_HIGHEST);
	palSetPadMode(GPIOA, 7, PAL_MODE_ALTERNATE(5) | PAL_STM32_OSPEED_HIGHEST);

	g_state.online = mcpInitChip();

	// Test voyant 1 seconde au démarrage
	if (g_state.online) {
		mcpSetDiagLampHw(true);
		chThdSleepMilliseconds(1000);
		mcpSetDiagLampHw(false);
	}

	uint8_t daCounter = 0;
	uint8_t acCounter = 0;
	bool lastDaRaw = false;
	bool lastAcRaw = false;

	while (true) {
		if (!g_state.online) {
			g_state.spiErrors++;
			g_state.online = mcpInitChip();
			chThdSleepMilliseconds(250);
			continue;
		}

		const uint8_t portA = mcpReadReg(REG_GPIOA);
		const uint8_t portB = mcpReadReg(REG_GPIOB);

		g_state.rawPortA = portA;
		g_state.rawPortB = portB;

		// Décodage retours STATUS (VNLD5090 : 1 = OK, 0 = défaut)
		g_state.faultInj14         = (portA & MCP_A_INJ14_STATUS) == 0;
		g_state.faultInj23         = (portA & MCP_A_INJ23_STATUS) == 0;
		g_state.faultStepperNfault = NFAULT_ACTIVE_LOW ? ((portA & MCP_A_NFAULT_STATUS) == 0) : ((portA & MCP_A_NFAULT_STATUS) != 0);
		g_state.faultTacho         = (portA & MCP_A_TACHO_STATUS) == 0;
		g_state.faultDiagLamp      = (portA & MCP_A_DIAGLAMP_STATUS) == 0;
		g_state.faultMainRelay     = (portA & MCP_A_MAINRLY_STATUS) == 0;
		g_state.faultCanister      = (portA & MCP_A_CANISTER_STATUS) == 0;

		g_state.faultFuelPump      = (portB & MCP_B_FUELPUMP_STATUS) == 0;
		g_state.stepperAtHome      = NHOME_ACTIVE_LOW ? ((portB & MCP_B_NHOME_STATUS) == 0) : ((portB & MCP_B_NHOME_STATUS) != 0);
		g_state.faultAcRelay       = (portB & MCP_B_ACRELAY_STATUS) == 0;

		// Anti-rebond Pressostat_DA (GPB4)
		const bool daPinHigh = (portB & MCP_B_PRESSOSTAT_DA) != 0;
		const bool daRawActive = PRESSOSTAT_DA_ACTIVE_HIGH ? daPinHigh : !daPinHigh;
		if (daRawActive == lastDaRaw) {
			if (daCounter < DEBOUNCE_TICKS) {
				daCounter++;
			}
			if (daCounter >= DEBOUNCE_TICKS) {
				g_state.pressostatDaActive = daRawActive;
			}
		} else {
			lastDaRaw = daRawActive;
			daCounter = 0;
		}

		// Anti-rebond AC_CONN (GPB5)
		const bool acPinHigh = (portB & MCP_B_AC_CONN) != 0;
		const bool acRawActive = AC_CONN_ACTIVE_HIGH ? acPinHigh : !acPinHigh;
		if (acRawActive == lastAcRaw) {
			if (acCounter < DEBOUNCE_TICKS) {
				acCounter++;
			}
			if (acCounter >= DEBOUNCE_TICKS) {
				g_state.acConnActive = acRawActive;
			}
		} else {
			lastAcRaw = acRawActive;
			acCounter = 0;
		}

		// Pilotage voyant diagnostic (GPB3)
		bool desiredLamp = false;
		if (g_diagLampOverride == 1) {
			desiredLamp = true;
		} else if (g_diagLampOverride == 0) {
			desiredLamp = false;
		} else {
			desiredLamp = computeAutoDiagLamp();
		}

		if (desiredLamp != g_state.diagLampOn) {
			mcpSetDiagLampHw(desiredLamp);
		}

		chThdSleepMilliseconds(20);
	}
}

static void cmdMcpStatus() {
	const Mcp23s17State s = mcp23s17GetState();
	efiPrintf("MCP23S17: online=%d spiErr=%lu rawA=0x%02X rawB=0x%02X",
		s.online ? 1 : 0, (unsigned long)s.spiErrors, s.rawPortA, s.rawPortB);
	efiPrintf("  Inputs: DA=%d AC_CONN=%d | Lamp(GPB3)=%d (ovr=%d)",
		s.pressostatDaActive ? 1 : 0, s.acConnActive ? 1 : 0,
		s.diagLampOn ? 1 : 0, g_diagLampOverride);
	efiPrintf("  Status(1=OK): INJ14=%d INJ23=%d nFAULT=%d TACHO=%d MIL_ST=%d MRLY=%d CAN=%d FP=%d ACRLY=%d",
		s.faultInj14 ? 0 : 1,
		s.faultInj23 ? 0 : 1,
		s.faultStepperNfault ? 0 : 1,
		s.faultTacho ? 0 : 1,
		s.faultDiagLamp ? 0 : 1,
		s.faultMainRelay ? 0 : 1,
		s.faultCanister ? 0 : 1,
		s.faultFuelPump ? 0 : 1,
		s.faultAcRelay ? 0 : 1);
}

static void cmdMcpLamp(int mode) {
	mcp23s17SetDiagLampOverride(mode);
	efiPrintf("MCP23S17: diagLamp override = %d (-1=auto, 0=OFF, 1=ON)", mode);
}

void mcp23s17Start() {
	if (g_started) {
		return;
	}
	g_started = true;

	addConsoleAction("mcp", cmdMcpStatus);
	addConsoleActionI("mcplamp", cmdMcpLamp);

	chThdCreateStatic(waMcp23s17Thread, sizeof(waMcp23s17Thread), NORMALPRIO, mcp23s17Thread, nullptr);
}

Mcp23s17State mcp23s17GetState() {
	return g_state;
}

bool mcp23s17IsPressostatDaActive() {
	return g_state.pressostatDaActive;
}

bool mcp23s17IsAcConnActive() {
	return g_state.acConnActive;
}

void mcp23s17SetDiagLampOverride(int mode) {
	if (mode < -1 || mode > 1) {
		mode = -1;
	}
	g_diagLampOverride = mode;
}