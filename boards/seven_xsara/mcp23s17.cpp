#include "pch.h"
#include "mcp23s17.h"
#include "hardware.h"
#include "engine_controller.h"

#include <ch.h>
#include <hal.h>
#include <cstddef>
#include <type_traits>
#include <utility>

// ============================================================================
// Configuration matérielle U16 (MCP23S17-E/SO) sur seven_xsara (Carte mere.pdf)
// ============================================================================
// SPI1 : SCK = PA5, MISO = PA6, MOSI = PA7, CS = PE3 (IO_CS), A0=A1=A2=GND
// Contact clé (IGN_KEY_SENSE) : PB12 (PI_DEFAULT, pull-down R48 = 4.7 kΩ)

// Laisser à 0 en usage rusEFI Console (évite d'écraser debugIntField1/2).
// Passer à 1 (ou -DMCP_EXPORT_TO_TS_DEBUG=1 dans board.mk) pour TunerStudio custom.ini.
#ifndef MCP_EXPORT_TO_TS_DEBUG
#define MCP_EXPORT_TO_TS_DEBUG 0
#endif

constexpr uint8_t MCP_OPCODE_WRITE  = 0x40;
constexpr uint8_t MCP_OPCODE_READ   = 0x41;
constexpr size_t  MCP_SPI_FRAME_LEN = 3;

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

// Valeurs de configuration attendues sur U16 (utilisées à l'init et au contrôle périodique)
constexpr uint8_t MCP_IOCON_VAL  = 0x00; // BANK=0, HAEN=0 (A0-A2=GND), SEQOP=0
constexpr uint8_t MCP_IODIRA_VAL = 0xFF; // Port A : toutes entrées
constexpr uint8_t MCP_IODIRB_VAL = static_cast<uint8_t>(~MCP_B_DIAG_LAMP_OUT); // GPB3 sortie, reste entrées
constexpr uint8_t MCP_GPPUA_MASK = MCP_A_NC;
constexpr uint8_t MCP_GPPUB_MASK = MCP_B_NC6 | MCP_B_NC7 | MCP_B_PRESSOSTAT_DA;

// Polarités faisceau (PRESSOSTAT_DA laissé à false pendant ce test ; passer à true après contrôle C66)
constexpr bool PRESSOSTAT_DA_ACTIVE_HIGH = false; // À passer à true si contact NF vers GND confirmé
constexpr bool AC_CONN_ACTIVE_HIGH       = true;  // +11.5 V actif haut sur voie 50 (R238 = 10 kΩ)
constexpr bool DIAG_LAMP_ACTIVE_HIGH     = true;  // GPB3=1 -> U21 met voie 9 à la masse
constexpr bool NFAULT_ACTIVE_LOW         = true;
constexpr bool NHOME_ACTIVE_LOW          = true;

// Cadences, mise en veille sur contact PB12 et anti-rebond
constexpr uint32_t MCP_IGN_SLEEP_MS     = 100;  // Surveillance de PB12 contact coupé
constexpr uint8_t  MCP_IGN_ON_TICKS     = 2;    // ~100 à 200 ms haut avant réveil MCP
constexpr uint32_t MCP_IGN_OFF_DELAY_MS = 500;  // ~500 ms bas avant mise en veille (filtre creux démarreur)
constexpr uint32_t MCP_POLL_MS          = 20;
constexpr uint32_t MCP_RETRY_FAST_MS    = 250;
constexpr uint32_t MCP_RETRY_SLOW_MS    = 2000; // Backoff si U16 ne répond pas malgré le contact ON
constexpr uint8_t  MCP_FAST_RETRIES     = 3;
constexpr uint8_t  HEALTH_CHECK_TICKS   = 50;   // Contrôle registres config toutes les ~1 s
constexpr uint8_t  DEBOUNCE_TICKS       = 3;    // ~60 à 80 ms (3 ticks consécutifs après changement)

struct McpDebounce {
	uint8_t daCounter;
	uint8_t acCounter;
	bool lastDaRaw;
	bool lastAcRaw;
};

// Buffers SPI statiques en SRAM standard (.bss, hors pile thread / CCM RAM) pour compatibilité DMA.
// Accès exclusivement sous spiAcquireBus(&SPID1) depuis mcp23s17Thread.
alignas(4) static uint8_t mcpSpiTx[MCP_SPI_FRAME_LEN];
alignas(4) static uint8_t mcpSpiRx[MCP_SPI_FRAME_LEN];

// Configuration SPI1 : Mode 0 (CPOL=0, CPHA=0), ~1.3 MHz (APB2=84 MHz / 64)
// Initialisation à zéro + affectation par nom pour rester compatible entre versions ChibiOS.
static SPIConfig mcpSpiConfig = {};

static void mcpInitSpiConfig() {
	mcpSpiConfig = {};
	mcpSpiConfig.cr1 = static_cast<uint16_t>(SPI_CR1_BR_2 | SPI_CR1_BR_0); // fPCLK / 64
	mcpSpiConfig.cr2 = 0;
#if defined(SPI_SELECT_MODE) && defined(SPI_SELECT_MODE_PAD) && (SPI_SELECT_MODE == SPI_SELECT_MODE_PAD)
	mcpSpiConfig.ssport = GPIOE;
	mcpSpiConfig.sspad = 3; // IO_CS sur PE3
#elif defined(SPI_SELECT_MODE) && defined(SPI_SELECT_MODE_PORT) && (SPI_SELECT_MODE == SPI_SELECT_MODE_PORT)
	mcpSpiConfig.ssport = GPIOE;
	mcpSpiConfig.ssmask = (1U << 3);
#elif defined(SPI_SELECT_MODE) && defined(SPI_SELECT_MODE_LINE) && (SPI_SELECT_MODE == SPI_SELECT_MODE_LINE)
	mcpSpiConfig.ssline = PAL_LINE(GPIOE, 3);
#endif
}

// Détection compile-time des champs debugIntField1 / debugIntField2 (aucune erreur s'ils sont absents)
template <typename T, typename = void>
struct HasDebugInt1 : std::false_type {};
template <typename T>
struct HasDebugInt1<T, std::void_t<decltype(std::declval<T&>().debugIntField1)>> : std::true_type {};

template <typename T, typename = void>
struct HasDebugInt2 : std::false_type {};
template <typename T>
struct HasDebugInt2<T, std::void_t<decltype(std::declval<T&>().debugIntField2)>> : std::true_type {};

template <typename T>
static void mcpPublishToOutputChannels(T& out, uint32_t packed, uint32_t spiErrors) {
#if MCP_EXPORT_TO_TS_DEBUG
	if constexpr (HasDebugInt1<T>::value) {
		using Field1 = std::decay_t<decltype(out.debugIntField1)>;
		if constexpr (std::is_integral_v<Field1> && sizeof(Field1) >= 4) {
			out.debugIntField1 = static_cast<Field1>(packed);
		}
	}
	if constexpr (HasDebugInt2<T>::value) {
		using Field2 = std::decay_t<decltype(out.debugIntField2)>;
		if constexpr (std::is_integral_v<Field2> && sizeof(Field2) >= 4) {
			out.debugIntField2 = static_cast<Field2>(spiErrors);
		}
	}
#else
	(void)out;
	(void)packed;
	(void)spiErrors;
#endif
}

static Mcp23s17State g_state = {};
static volatile int  g_diagLampOverride  = -1;    // -1 = auto, 0 = forcé OFF, 1 = forcé ON
static volatile bool g_mcpMonitorEnabled = false; // false = silencieux par défaut, true = uniquement sur changement
static volatile bool g_mcpSleeping       = true;  // true tant que contact PB12 = OFF
static bool g_started    = false;
static bool g_spiStarted = false;

static THD_WORKING_AREA(waMcp23s17Thread, 1536);

static inline bool isIgnKeyOn() {
	return palReadPad(GPIOB, 12) == PAL_HIGH;
}

static void mcpEnableSpiPins() {
	// CS à l'état haut avant passage en sortie pour éviter tout glitch bas
	palSetPad(GPIOE, 3);
	palSetPadMode(GPIOE, 3, PAL_MODE_OUTPUT_PUSHPULL | PAL_STM32_OSPEED_HIGHEST);
	// SPI1 (PA5=SCK, PA6=MISO, PA7=MOSI) en AF5
	palSetPadMode(GPIOA, 5, PAL_MODE_ALTERNATE(5) | PAL_STM32_OSPEED_HIGHEST);
	palSetPadMode(GPIOA, 6, PAL_MODE_ALTERNATE(5) | PAL_STM32_OSPEED_HIGHEST);
	palSetPadMode(GPIOA, 7, PAL_MODE_ALTERNATE(5) | PAL_STM32_OSPEED_HIGHEST);
}

static void mcpDisableSpiPins() {
	// Haute impédance en veille pour éviter tout back-powering si U16 n'est plus alimenté
	palSetPadMode(GPIOE, 3, PAL_MODE_INPUT);
	palSetPadMode(GPIOA, 5, PAL_MODE_INPUT);
	palSetPadMode(GPIOA, 6, PAL_MODE_INPUT);
	palSetPadMode(GPIOA, 7, PAL_MODE_INPUT);
}

static inline uint8_t mcpLampToOlatb(bool on) {
	const bool pinHigh = DIAG_LAMP_ACTIVE_HIGH ? on : !on;
	return pinHigh ? MCP_B_DIAG_LAMP_OUT : 0x00;
}

// Appelle spiStart() une seule fois par phase active (contact ON)
static inline void mcpBusLock() {
	spiAcquireBus(&SPID1);
	if (!g_spiStarted) {
		spiStart(&SPID1, &mcpSpiConfig);
		g_spiStarted = true;
	}
}

static inline void mcpBusUnlock() {
	spiReleaseBus(&SPID1);
}

static void mcpStopSpi() {
	spiAcquireBus(&SPID1);
	if (g_spiStarted) {
		spiStop(&SPID1);
		g_spiStarted = false;
	}
	spiReleaseBus(&SPID1);
}

static void mcpWriteRegLocked(uint8_t reg, uint8_t value) {
	mcpSpiTx[0] = MCP_OPCODE_WRITE;
	mcpSpiTx[1] = reg;
	mcpSpiTx[2] = value;
	palClearPad(GPIOE, 3);
	spiSend(&SPID1, MCP_SPI_FRAME_LEN, mcpSpiTx);
	palSetPad(GPIOE, 3);
}

static uint8_t mcpReadRegLocked(uint8_t reg) {
	mcpSpiTx[0] = MCP_OPCODE_READ;
	mcpSpiTx[1] = reg;
	mcpSpiTx[2] = 0x00;
	mcpSpiRx[0] = 0x00;
	mcpSpiRx[1] = 0x00;
	mcpSpiRx[2] = 0x00;
	palClearPad(GPIOE, 3);
	spiExchange(&SPID1, MCP_SPI_FRAME_LEN, mcpSpiTx, mcpSpiRx);
	palSetPad(GPIOE, 3);
	return mcpSpiRx[2];
}

static bool mcpVerifyConfigLocked(bool expectedLampOn) {
	const uint8_t expectedOlatb = mcpLampToOlatb(expectedLampOn);
	const uint8_t iocon  = mcpReadRegLocked(REG_IOCON);
	const uint8_t iodira = mcpReadRegLocked(REG_IODIRA);
	const uint8_t iodirb = mcpReadRegLocked(REG_IODIRB);
	const uint8_t gppua  = mcpReadRegLocked(REG_GPPUA);
	const uint8_t gppub  = mcpReadRegLocked(REG_GPPUB);
	const uint8_t olatb  = mcpReadRegLocked(REG_OLATB);
	return (iocon == MCP_IOCON_VAL) &&
	       (iodira == MCP_IODIRA_VAL) &&
	       (iodirb == MCP_IODIRB_VAL) &&
	       (gppua == MCP_GPPUA_MASK) &&
	       (gppub == MCP_GPPUB_MASK) &&
	       ((olatb & MCP_B_DIAG_LAMP_OUT) == expectedOlatb);
}

// Initialise U16 en écrivant OLATB AVANT de passer GPB3 en sortie (évite tout glitch voyant),
// puis relit les 6 registres clés pour confirmer la présence et l'intégrité SPI.
static bool mcpInitChip(bool lampOn) {
	mcpBusLock();
	mcpWriteRegLocked(REG_IOCON, MCP_IOCON_VAL);
	mcpWriteRegLocked(REG_GPPUA, MCP_GPPUA_MASK);
	mcpWriteRegLocked(REG_GPPUB, MCP_GPPUB_MASK);
	mcpWriteRegLocked(REG_OLATB, mcpLampToOlatb(lampOn));
	mcpWriteRegLocked(REG_IODIRA, MCP_IODIRA_VAL);
	mcpWriteRegLocked(REG_IODIRB, MCP_IODIRB_VAL);
	const bool ok = mcpVerifyConfigLocked(lampOn);
	mcpBusUnlock();
	return ok;
}

static bool mcpVerifyConfig(bool expectedLampOn) {
	mcpBusLock();
	const bool ok = mcpVerifyConfigLocked(expectedLampOn);
	mcpBusUnlock();
	return ok;
}

static void mcpReadPorts(uint8_t& portA, uint8_t& portB) {
	mcpBusLock();
	portA = mcpReadRegLocked(REG_GPIOA);
	portB = mcpReadRegLocked(REG_GPIOB);
	mcpBusUnlock();
}

static void mcpSetDiagLampHw(bool on, Mcp23s17State& local) {
	mcpBusLock();
	mcpWriteRegLocked(REG_OLATB, mcpLampToOlatb(on));
	mcpBusUnlock();
	local.diagLampOn = on;
}

static void mcpResetDebounce(McpDebounce& db) {
	db.daCounter = 0;
	db.acCounter = 0;
	db.lastDaRaw = false;
	db.lastAcRaw = false;
}

// Efface tous les états I/O et défauts lorsque U16 est hors ligne ou en veille (conserve spiErrors)
static void mcpClearIoState(Mcp23s17State& local) {
	const uint32_t savedErrors = local.spiErrors;
	local = {};
	local.online = false;
	local.spiErrors = savedErrors;
}

static bool computeAutoDiagLamp(const Mcp23s17State& s) {
	if (hasFirmwareError()) {
		return true;
	}
	return s.faultInj14 ||
	       s.faultInj23 ||
	       s.faultStepperNfault ||
	       s.faultMainRelay ||
	       s.faultFuelPump ||
	       s.faultAcRelay;
}

static bool computeDesiredLamp(const Mcp23s17State& s, int overrideMode) {
	if (overrideMode == 1) {
		return true;
	}
	if (overrideMode == 0) {
		return false;
	}
	return computeAutoDiagLamp(s);
}

static void mcpDecodeInputs(uint8_t portA, uint8_t portB, Mcp23s17State& local, McpDebounce& db) {
	local.rawPortA = portA;
	local.rawPortB = portB;

	// Décodage retours STATUS (VNLD5090 : 1 = OK, 0 = défaut)
	local.faultInj14         = (portA & MCP_A_INJ14_STATUS) == 0;
	local.faultInj23         = (portA & MCP_A_INJ23_STATUS) == 0;
	local.faultStepperNfault = NFAULT_ACTIVE_LOW ? ((portA & MCP_A_NFAULT_STATUS) == 0) : ((portA & MCP_A_NFAULT_STATUS) != 0);
	local.faultTacho         = (portA & MCP_A_TACHO_STATUS) == 0;
	local.faultDiagLamp      = (portA & MCP_A_DIAGLAMP_STATUS) == 0;
	local.faultMainRelay     = (portA & MCP_A_MAINRLY_STATUS) == 0;
	local.faultCanister      = (portA & MCP_A_CANISTER_STATUS) == 0;

	local.faultFuelPump      = (portB & MCP_B_FUELPUMP_STATUS) == 0;
	local.stepperAtHome      = NHOME_ACTIVE_LOW ? ((portB & MCP_B_NHOME_STATUS) == 0) : ((portB & MCP_B_NHOME_STATUS) != 0);
	local.faultAcRelay       = (portB & MCP_B_ACRELAY_STATUS) == 0;

	// Anti-rebond Pressostat_DA (GPB4)
	const bool daPinHigh = (portB & MCP_B_PRESSOSTAT_DA) != 0;
	const bool daRawActive = PRESSOSTAT_DA_ACTIVE_HIGH ? daPinHigh : !daPinHigh;
	if (daRawActive == db.lastDaRaw) {
		if (db.daCounter < DEBOUNCE_TICKS) {
			db.daCounter++;
		}
		if (db.daCounter >= DEBOUNCE_TICKS) {
			local.pressostatDaActive = daRawActive;
		}
	} else {
		db.lastDaRaw = daRawActive;
		db.daCounter = 0;
	}

	// Anti-rebond AC_CONN (GPB5)
	const bool acPinHigh = (portB & MCP_B_AC_CONN) != 0;
	const bool acRawActive = AC_CONN_ACTIVE_HIGH ? acPinHigh : !acPinHigh;
	if (acRawActive == db.lastAcRaw) {
		if (db.acCounter < DEBOUNCE_TICKS) {
			db.acCounter++;
		}
		if (db.acCounter >= DEBOUNCE_TICKS) {
			local.acConnActive = acRawActive;
		}
	} else {
		db.lastAcRaw = acRawActive;
		db.acCounter = 0;
	}
}

uint32_t mcp23s17PackStatusWord(const Mcp23s17State& s) {
	// Bit 31 toujours à 0 pour rester positif en int32_t côté TunerStudio
	uint32_t w = static_cast<uint32_t>(s.rawPortA) | (static_cast<uint32_t>(s.rawPortB) << 8);
	if (s.online)             w |= (1U << 16);
	if (s.pressostatDaActive) w |= (1U << 17);
	if (s.acConnActive)       w |= (1U << 18);
	if (s.stepperAtHome)      w |= (1U << 19);
	if (s.diagLampOn)         w |= (1U << 20);
	if (s.faultInj14)         w |= (1U << 21);
	if (s.faultInj23)         w |= (1U << 22);
	if (s.faultStepperNfault) w |= (1U << 23);
	if (s.faultMainRelay)     w |= (1U << 24);
	if (s.faultFuelPump)      w |= (1U << 25);
	if (s.faultAcRelay)       w |= (1U << 26);
	if (s.faultCanister)      w |= (1U << 27);
	if (s.faultTacho)         w |= (1U << 28);
	if (s.faultDiagLamp)      w |= (1U << 29);
	if (s.spiErrors > 0)      w |= (1U << 30);
	return w;
}

static void mcpCommitState(const Mcp23s17State& local) {
	chSysLock();
	g_state = local;
	chSysUnlock();

#if MCP_EXPORT_TO_TS_DEBUG
	mcpPublishToOutputChannels(
		engine->outputChannels,
		mcp23s17PackStatusWord(local),
		local.spiErrors
	);
#endif
}

static bool mcpStateChanged(const Mcp23s17State& a, const Mcp23s17State& b) {
	return a.online             != b.online ||
	       a.pressostatDaActive != b.pressostatDaActive ||
	       a.acConnActive       != b.acConnActive ||
	       a.stepperAtHome      != b.stepperAtHome ||
	       a.diagLampOn         != b.diagLampOn ||
	       a.faultInj14         != b.faultInj14 ||
	       a.faultInj23         != b.faultInj23 ||
	       a.faultStepperNfault != b.faultStepperNfault ||
	       a.faultTacho         != b.faultTacho ||
	       a.faultDiagLamp      != b.faultDiagLamp ||
	       a.faultMainRelay     != b.faultMainRelay ||
	       a.faultCanister      != b.faultCanister ||
	       a.faultFuelPump      != b.faultFuelPump ||
	       a.faultAcRelay       != b.faultAcRelay;
}

static void mcpPrintCompact(const Mcp23s17State& s, const char* tag) {
	if (!s.online) {
		efiPrintf("[MCP %s] on=0 err=%lu (hors ligne / etats I/O invalides)",
			tag, (unsigned long)s.spiErrors);
		return;
	}
	efiPrintf("[MCP %s] on=1 err=%lu | DA=%d AC=%d nHOME=%d MIL=%d | OK: I14=%d I23=%d nF=%d TAC=%d MST=%d MR=%d CAN=%d FP=%d ACR=%d",
		tag,
		(unsigned long)s.spiErrors,
		s.pressostatDaActive ? 1 : 0, s.acConnActive ? 1 : 0,
		s.stepperAtHome ? 1 : 0, s.diagLampOn ? 1 : 0,
		s.faultInj14 ? 0 : 1, s.faultInj23 ? 0 : 1, s.faultStepperNfault ? 0 : 1,
		s.faultTacho ? 0 : 1, s.faultDiagLamp ? 0 : 1, s.faultMainRelay ? 0 : 1,
		s.faultCanister ? 0 : 1, s.faultFuelPump ? 0 : 1, s.faultAcRelay ? 0 : 1);
}

static bool mcpHandleConfigDrift(Mcp23s17State& local, McpDebounce& db) {
	local.spiErrors++;
	const int ovr = g_diagLampOverride;
	const bool restoreLamp = (ovr == 1) ? true : ((ovr == 0) ? false : local.diagLampOn);
	const bool recovered = mcpInitChip(restoreLamp);
	mcpResetDebounce(db);
	if (recovered) {
		local.diagLampOn = restoreLamp;
		if (g_mcpMonitorEnabled) {
			efiPrintf("[MCP RST] err=%lu derive/reset config detecte -> reinit OK",
				(unsigned long)local.spiErrors);
		}
		return true;
	}
	mcpClearIoState(local);
	return false;
}

static THD_FUNCTION(mcp23s17Thread, arg) {
	(void)arg;
	chRegSetThreadName("mcp23s17");

	// Laisse l'initialisation standard rusEFI (GPIO / PB12) se terminer
	chThdSleepMilliseconds(200);

	Mcp23s17State local = {};
	Mcp23s17State prevState = {};
	McpDebounce db = {};

	bool mcpActive = false;
	uint8_t ignOnTicks = 0;
	uint32_t ignOffMs = 0;
	uint32_t lastSleepMs = 0;
	uint8_t healthTick = 0;
	uint8_t offlineRetries = 0;

	while (true) {
		// 1) Mode veille : tant que PB12 = 0, aucune activité sur SPI1 ni sur U16
		if (!mcpActive) {
			if (isIgnKeyOn()) {
				ignOnTicks++;
				if (ignOnTicks >= MCP_IGN_ON_TICKS) {
					ignOnTicks = 0;
					ignOffMs = 0;
					lastSleepMs = 0;
					healthTick = 0;
					offlineRetries = 0;
					mcpResetDebounce(db);

					mcpEnableSpiPins();
					mcpInitSpiConfig();
					g_mcpSleeping = false;

					if (g_mcpMonitorEnabled) {
						efiPrintf("[MCP WAKE] contact ON (PB12=1) -> demarrage MCP");
					}

					local.online = mcpInitChip(false);
					if (local.online) {
						// Test voyant 1 seconde au réveil
						mcpSetDiagLampHw(true, local);
						mcpCommitState(local);
						chThdSleepMilliseconds(1000);
						mcpSetDiagLampHw(false, local);
					} else {
						local.spiErrors++;
						offlineRetries = 1;
					}

					mcpCommitState(local);
					prevState = local;
					mcpActive = true;

					const uint32_t initialSleep = local.online ? MCP_POLL_MS : MCP_RETRY_FAST_MS;
					lastSleepMs = initialSleep;
					chThdSleepMilliseconds(initialSleep);
					continue;
				}
			} else {
				ignOnTicks = 0;
			}

			chThdSleepMilliseconds(MCP_IGN_SLEEP_MS);
			continue;
		}

		// 2) Détection coupure contact (temporisée pour tolérer les creux au démarreur)
		if (isIgnKeyOn()) {
			ignOffMs = 0;
		} else {
			ignOffMs += lastSleepMs;
			if (ignOffMs >= MCP_IGN_OFF_DELAY_MS) {
				if (local.online) {
					mcpSetDiagLampHw(false, local);
				}
				mcpStopSpi();
				mcpDisableSpiPins();
				mcpClearIoState(local);
				mcpResetDebounce(db);
				mcpCommitState(local);
				prevState = local;

				g_mcpSleeping = true;
				mcpActive = false;
				ignOffMs = 0;
				ignOnTicks = 0;
				lastSleepMs = 0;

				if (g_mcpMonitorEnabled) {
					efiPrintf("[MCP SLEEP] contact OFF (PB12=0) -> mise en veille");
				}

				chThdSleepMilliseconds(MCP_IGN_SLEEP_MS);
				continue;
			}
		}

		// 3) Mode actif (contact ON)
		uint32_t sleepMs = MCP_POLL_MS;

		if (!local.online) {
			const int ovr = g_diagLampOverride;
			const bool restoreLamp = (ovr == 1);
			if (mcpInitChip(restoreLamp)) {
				local.online = true;
				local.diagLampOn = restoreLamp;
				healthTick = 0;
				offlineRetries = 0;
				mcpResetDebounce(db);
			} else {
				local.spiErrors++;
				mcpClearIoState(local);
				mcpResetDebounce(db);
				if (offlineRetries < MCP_FAST_RETRIES) {
					offlineRetries++;
					sleepMs = MCP_RETRY_FAST_MS;
				} else {
					sleepMs = MCP_RETRY_SLOW_MS;
				}
			}
		}

		if (local.online) {
			healthTick++;
			bool checkNow = (healthTick >= HEALTH_CHECK_TICKS);
			uint8_t portA = 0;
			uint8_t portB = 0;

			if (!checkNow) {
				mcpReadPorts(portA, portB);
				// Pull-ups NC sur GPA0/GPB6/GPB7 : 0x00/0x00 signale un reset ou MISO bloqué bas
				if (portA == 0x00 && portB == 0x00) {
					checkNow = true;
				}
			}

			if (checkNow) {
				healthTick = 0;
				if (!mcpVerifyConfig(local.diagLampOn)) {
					if (!mcpHandleConfigDrift(local, db)) {
						offlineRetries = 1;
						sleepMs = MCP_RETRY_FAST_MS;
					}
				}
				if (local.online) {
					mcpReadPorts(portA, portB);
				}
			}

			if (local.online) {
				mcpDecodeInputs(portA, portB, local, db);
				const bool desiredLamp = computeDesiredLamp(local, g_diagLampOverride);
				if (desiredLamp != local.diagLampOn) {
					mcpSetDiagLampHw(desiredLamp, local);
				}
			}
		}

		mcpCommitState(local);

		// Envoi automatique uniquement sur changement d'état si mcpmon 1 est actif
		if (g_mcpMonitorEnabled && mcpStateChanged(local, prevState)) {
			mcpPrintCompact(local, "CHG");
		}
		prevState = local;

		lastSleepMs = sleepMs;
		chThdSleepMilliseconds(sleepMs);
	}
}

static void cmdMcpStatus() {
	const Mcp23s17State s = mcp23s17GetState();
	if (g_mcpSleeping) {
		efiPrintf("MCP23S17: EN VEILLE (contact OFF / PB12=0) | spiErr=%lu | mon=%d ovr=%d",
			(unsigned long)s.spiErrors, g_mcpMonitorEnabled ? 1 : 0, g_diagLampOverride);
		return;
	}
	const uint32_t packed = mcp23s17PackStatusWord(s);
	efiPrintf("MCP23S17: online=%d spiErr=%lu rawA=0x%02X rawB=0x%02X packed=0x%08lX",
		s.online ? 1 : 0, (unsigned long)s.spiErrors, s.rawPortA, s.rawPortB, (unsigned long)packed);
	if (!s.online) {
		efiPrintf("  HORS LIGNE : etats I/O et retours STATUS invalides (mon=%d, ovr=%d)",
			g_mcpMonitorEnabled ? 1 : 0, g_diagLampOverride);
		return;
	}
	efiPrintf("  Inputs: DA=%d AC_CONN=%d nHOME=%d | Lamp(GPB3)=%d (ovr=%d) | mon=%d",
		s.pressostatDaActive ? 1 : 0, s.acConnActive ? 1 : 0, s.stepperAtHome ? 1 : 0,
		s.diagLampOn ? 1 : 0, g_diagLampOverride, g_mcpMonitorEnabled ? 1 : 0);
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

static void cmdMcpMonitor(int mode) {
	if (mode != 0 && mode != 1) {
		efiPrintf("MCP23S17: usage mcpmon 0|1 (0=off, 1=sur changement d'etat)");
		return;
	}
	g_mcpMonitorEnabled = (mode == 1);
	efiPrintf("MCP23S17: monitor = %d (0=off, 1=sur changement d'etat)", mode);
}

void mcp23s17Start() {
	if (g_started) {
		return;
	}
	g_started = true;

	addConsoleAction("mcp", cmdMcpStatus);
	addConsoleActionI("mcplamp", cmdMcpLamp);
	addConsoleActionI("mcpmon", cmdMcpMonitor);

	chThdCreateStatic(waMcp23s17Thread, sizeof(waMcp23s17Thread), static_cast<tprio_t>(NORMALPRIO - 1), mcp23s17Thread, nullptr);
}

Mcp23s17State mcp23s17GetState() {
	Mcp23s17State copy;
	chSysLock();
	copy = g_state;
	chSysUnlock();
	return copy;
}

bool mcp23s17IsPressostatDaActive() {
	const Mcp23s17State s = mcp23s17GetState();
	return s.online && s.pressostatDaActive;
}

bool mcp23s17IsAcConnActive() {
	const Mcp23s17State s = mcp23s17GetState();
	return s.online && s.acConnActive;
}

void mcp23s17SetDiagLampOverride(int mode) {
	if (mode < -1 || mode > 1) {
		mode = -1;
	}
	g_diagLampOverride = mode;
}