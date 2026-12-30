#pragma once

#include <cstdint>

struct Mcp23s17State {
	bool online;
	uint32_t spiErrors;
	uint8_t rawPortA;
	uint8_t rawPortB;

	// Entrées fonctionnelles filtrées (anti-rebond)
	bool pressostatDaActive;
	bool acConnActive;

	// État courant de la sortie voyant diagnostic (GPB3)
	bool diagLampOn;

	// Retours diagnostics actifs (true = défaut détecté)
	bool faultInj14;
	bool faultInj23;
	bool faultStepperNfault;
	bool faultTacho;
	bool faultDiagLamp;
	bool faultMainRelay;
	bool faultCanister;
	bool faultFuelPump;
	bool stepperAtHome;
	bool faultAcRelay;
};

// Démarre le bus SPI1, initialise le MCP23S17 (U16) et lance le thread de polling
void mcp23s17Start();

// Récupère une copie cohérente du dernier état lu
Mcp23s17State mcp23s17GetState();

// Lecture directe des entrées utiles
bool mcp23s17IsPressostatDaActive();
bool mcp23s17IsAcConnActive();

// Contrôle manuel du voyant diagnostic (GPB3) : -1 = auto (suit MIL rusEFI), 0 = OFF, 1 = ON
void mcp23s17SetDiagLampOverride(int mode);

// Encodage compact 31 bits (bits 0..7 = rawA, 8..15 = rawB, 16..30 = drapeaux, bit 31 = 0)
uint32_t mcp23s17PackStatusWord(const Mcp23s17State& s);