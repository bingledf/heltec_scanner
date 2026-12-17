// Copy to local_config.h (gitignored) and edit. Never commit local_config.h.
#pragma once

// Regulatory region for Sub-GHz TX safety gate & default band presets.
// Uncomment ONE region (leaving all commented selects RF_REGION_NONE: TX disabled, RX unrestricted):
// #define RF_REGION_ANZ
// #define RF_REGION_US
// #define RF_REGION_EU868
// #define RF_REGION_EU433
// #define RF_REGION_JP

// Text blinked by the "MORSE" LED profile (PRG triple-click)
#define MORSE_BEACON_TEXT "CQ CQ"

// 3-byte OUIs whose frames WIFIDEEP always snapshots (comma-separated brace groups)
#define WIFIDEEP_TARGET_OUIS {0x00, 0x00, 0x00}
// e.g. #define WIFIDEEP_TARGET_OUIS {0xAA, 0xBB, 0xCC}, {0x11, 0x22, 0x33}
