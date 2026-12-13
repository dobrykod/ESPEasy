#pragma once

#include <stdint.h>

constexpr uint8_t MCP_Pin_Disabled = 0;

// MCP GPIO port assignments
// Pins 33-48 are damaged.
// Pins 49-64 are damaged.
// Pins 81-96 are damaged.

constexpr uint8_t Front_LED_Pin = MCP_Pin_Disabled;
constexpr uint8_t Wiata_Przycisk_Pin = MCP_Pin_Disabled;

constexpr uint8_t Poddasze_LED_Pin = 1;
constexpr uint8_t Kotlownia_LED_Pin = 2;
constexpr uint8_t Garaz_LED_1_Pin = 5;
constexpr uint8_t Schody_LED_Pin = 4;
constexpr uint8_t Garaz_LED_2_Pin = 3;
constexpr uint8_t Korytarz_LED_Pin = 6;
constexpr uint8_t Wiatrolap_LED_Pin = 7;
constexpr uint8_t Podjazd_LED_Pin = 9;
constexpr uint8_t Garaz_Wentylator_Pin = 10;
constexpr uint8_t Wiata_LED_Pin = 11;
constexpr uint8_t Dzwonek_Pin = 12;
constexpr uint8_t Front_Drzwi_Pin = 29;
constexpr uint8_t Garaz_Brama_Pin = 31;
constexpr uint8_t Garaz_Brama_Sec_Pin = 32;
constexpr uint8_t Garaz_Przycisk_Lewy_Pin = 65;
constexpr uint8_t Poddasze_Przycisk_1_Pin = 66;
constexpr uint8_t Garaz_Drzwi_Pin = 67;
constexpr uint8_t Kotlownia_Przycisk_Pin = 68;
constexpr uint8_t Wiatrolap_Drzwi_Pin = 69;
constexpr uint8_t Kotlownia_Drzwi_Pin = 70;
constexpr uint8_t Wiatrolap_Przycisk_1_Pin = 72; // Lewy górny
constexpr uint8_t Wiatrolap_Przycisk_5_Pin = 73; // Dolny
constexpr uint8_t Schody_Przycisk_Prawy_Parter_Pin = 75;
constexpr uint8_t Schody_Przycisk_Lewy_Poddasze_Pin = 76;
constexpr uint8_t Schody_Przycisk_Lewy_Parter_Pin = 77;
constexpr uint8_t Schody_Przycisk_Prawy_Poddasze_Pin = 78;
constexpr uint8_t Kominek_Przycisk_Lewy_Pin = 79;
constexpr uint8_t Kominek_Przycisk_Prawy_Pin = 80;
constexpr uint8_t Poddasze_Przycisk_2_Pin = 97;
constexpr uint8_t Garaz_Przycisk_Prawy_Pin = 98;
constexpr uint8_t Furtka_Przycisk_Pin = 99;
constexpr uint8_t Wiatrolap_PIR_LED_Pin = 100;
constexpr uint8_t Wiatrolap_PIR_Pin = 101;
constexpr uint8_t Poddasze_PIR_Pin = 102;
constexpr uint8_t Wiatrolap_Przycisk_4_Pin = 103; // Prawy środkowy
constexpr uint8_t Wiatrolap_Przycisk_2_Pin = 104; // Prawy górny
constexpr uint8_t Wiatrolap_Przycisk_3_Pin = 105; // Lewy środkowy
constexpr uint8_t Poddasze_PIR_LED_Pin = 106;
constexpr uint8_t Wiata_Drzwi_Pin = 108;
constexpr uint8_t Spare_1_Pin = 117;
constexpr uint8_t Spare_2_Pin = 118;
constexpr uint8_t Furtka_Zamek_Pin = 119;
constexpr uint8_t Furtka_LED_Pin = 120;

struct ShutterPins
{
  uint8_t motorUp, motorDown, buttonUp, buttonDown;
};

constexpr ShutterPins Kuchnia_Roleta_N_Pins = {109, 110, 17, 18};
constexpr ShutterPins Kuchnia_Roleta_E_Pins = {126, 125, 19, 20};
constexpr ShutterPins Poddasze_Roleta_S_Pins = {124, 123, 28, 27};
constexpr ShutterPins Poddasze_Roleta_N_Pins = {121, 122, 26, 25};
constexpr ShutterPins Salon_Roleta_Pins = {114, 113, 23, 24};
constexpr ShutterPins Jadalnia_Roleta_Pins = {112, 111, 21, 22};

constexpr int Front_LED_Timeout_Seconds     = 30;
constexpr int Garaz_LED_1_Timeout_Seconds   = 300;
constexpr int Kotlownia_LED_Timeout_Seconds = 120;
constexpr int PIR_LED_Timeout_Seconds       = 30;
constexpr int Wiata_LED_Timeout_Seconds     = 300;
constexpr int Wiatrolap_LED_Timeout_Seconds = 300;

constexpr int Dzwonek_Pulse_ms              = 150;
constexpr int Furtka_Zamek_Pulse_ms         = 20;
constexpr int Furtka_LED_Pulse_ms           = 200;
constexpr int Garaz_Brama_Pulse_ms          = 200;

// One poll per ESPEasy 50 Hz tick. Used to convert gesture durations to milliseconds.
constexpr uint16_t MCP_Poll_Interval_ms = 20;

// Consecutive matching polls required for each input (1 disables filtering).
constexpr uint8_t MCP_Debounce_Samples = 5;
static_assert(MCP_Debounce_Samples > 0, "Debounce requires at least one sample");
