#!/usr/bin/env python3
"""
RF Transmit Safety Policy & Regulatory Region Profile Module.
Strictly enforces transmit (TX) limits for the configured regulatory region.
When no region is configured (default: UNSET), TX is blocked while RX scanning remains unrestricted.
"""

import json
import os
from pathlib import Path

REGIONS = {
    "UNSET": {
        "code": 0,
        "name": "Unconfigured (TX Disabled, RX Unrestricted)",
        "tx_enabled": False,
        "tx_min_mhz": 0.0,
        "tx_max_mhz": 0.0,
        "max_tx_dbm": 0.0,
        "ism_sweep": (433.0, 435.0, 25.0, "433 MHz LPD / ISM Band"),
        "ism_fine": (863.0, 928.0, 250.0, "Wide Sub-GHz ISM 863-928 MHz (RX-Only)"),
        "sniff_primary": (433.920, 125.0, 9, "12"),
        "sniff_secondary": (869.525, 125.0, 9, "12"),
        "cad_range": (863.0, 928.0, 500.0),
    },
    "US": {
        "code": 1,
        "name": "US / ITU Region 2 (902-928 MHz ISM)",
        "tx_enabled": True,
        "tx_min_mhz": 902.000,
        "tx_max_mhz": 928.000,
        "max_tx_dbm": 22.0,
        "ism_sweep": (902.0, 928.0, 200.0, "US 902-928 MHz ISM Band"),
        "ism_fine": (902.0, 915.0, 50.0, "US915 LoRa Sub-band"),
        "sniff_primary": (906.875, 250.0, 11, "2B"),
        "sniff_secondary": (914.000, 250.0, 8, "12"),
        "cad_range": (902.0, 928.0, 500.0),
    },
    "EU_433": {
        "code": 2,
        "name": "EU 433 MHz SRD",
        "tx_enabled": True,
        "tx_min_mhz": 433.050,
        "tx_max_mhz": 434.790,
        "max_tx_dbm": 10.0,
        "ism_sweep": (433.0, 435.0, 25.0, "433 MHz LPD / ISM Band"),
        "ism_fine": (433.05, 434.79, 12.5, "EU433 SRD Sub-band"),
        "sniff_primary": (433.875, 250.0, 11, "2B"),
        "sniff_secondary": (433.920, 125.0, 9, "12"),
        "cad_range": (433.0, 435.0, 100.0),
    },
    "EU_868": {
        "code": 3,
        "name": "EU 868 MHz SRD / LoRa",
        "tx_enabled": True,
        "tx_min_mhz": 863.000,
        "tx_max_mhz": 870.000,
        "max_tx_dbm": 14.0,
        "ism_sweep": (863.0, 870.0, 50.0, "EU868 863-870 MHz SRD / LoRa Band"),
        "ism_fine": (869.4, 869.65, 12.5, "EU868 869.525 MHz Sub-band"),
        "sniff_primary": (869.525, 250.0, 11, "2B"),
        "sniff_secondary": (868.100, 125.0, 7, "34"),
        "cad_range": (863.0, 870.0, 250.0),
    },
    "JP": {
        "code": 5,
        "name": "Japan AS923 (920-928 MHz)",
        "tx_enabled": True,
        "tx_min_mhz": 920.000,
        "tx_max_mhz": 928.000,
        "max_tx_dbm": 13.0,
        "ism_sweep": (920.0, 928.0, 100.0, "JP AS923 920-928 MHz Band"),
        "ism_fine": (920.5, 923.5, 25.0, "JP AS923 LoRa Sub-band"),
        "sniff_primary": (920.800, 125.0, 11, "2B"),
        "sniff_secondary": (922.000, 125.0, 9, "12"),
        "cad_range": (920.0, 928.0, 250.0),
    },
    "ANZ": {
        "code": 6,
        "name": "Australia / NZ LIPD (915-928 MHz ISM)",
        "tx_enabled": True,
        "tx_min_mhz": 915.000,
        "tx_max_mhz": 928.000,
        "max_tx_dbm": 22.0,
        "ism_sweep": (915.0, 928.0, 100.0, "ANZ 915-928 MHz ISM Band"),
        "ism_fine": (918.0, 922.0, 25.0, "ANZ Meshtastic / LoRa Sub-band (High-Res 25 kHz)"),
        "sniff_primary": (919.875, 250.0, 11, "2B"),
        "sniff_secondary": (924.000, 250.0, 8, "12"),
        "cad_range": (915.0, 928.0, 500.0),
    },
}


class RFSafetyError(RuntimeError):
    """Raised when an outgoing transmission (TX) violates permitted region/frequency/power limits."""


def get_active_region_name() -> str:
    """Resolve active region from HELTEC_REGION env var or gitignored region.local.json; default UNSET."""
    env_reg = os.environ.get("HELTEC_REGION", "").strip().upper()
    if env_reg:
        return env_reg if env_reg in REGIONS else "UNSET"
    for candidate_dir in (
        Path(os.environ.get("HELTEC_DATA_DIR", "")),
        Path(__file__).resolve().parent,
    ):
        if not str(candidate_dir):
            continue
        cfg = candidate_dir / "region.local.json"
        if cfg.exists():
            try:
                data = json.loads(cfg.read_text())
                reg = str(data.get("region", "UNSET")).strip().upper()
                return reg if reg in REGIONS else "UNSET"
            except Exception:
                return "UNSET"
    return "UNSET"


def get_region_profile(region_name: str = None) -> dict:
    name = (region_name or get_active_region_name()).strip().upper()
    return REGIONS.get(name, REGIONS["UNSET"])


def is_tx_frequency_permitted(
    center_mhz: float, bw_khz: float = 250.0, region_name: str = None
) -> bool:
    prof = get_region_profile(region_name)
    if not prof["tx_enabled"]:
        return False
    half_bw_mhz = (bw_khz / 1000.0) * 0.5
    low_edge = center_mhz - half_bw_mhz
    high_edge = center_mhz + half_bw_mhz
    return (low_edge >= prof["tx_min_mhz"]) and (high_edge <= prof["tx_max_mhz"])


def assert_tx_permitted(
    center_mhz: float = None,
    bw_khz: float = 250.0,
    power_dbm: float = None,
    region_code: int = None,
    tx_enabled: bool = True,
    region_name: str = None,
) -> None:
    prof = get_region_profile(region_name)
    if not tx_enabled or not prof["tx_enabled"] or prof["code"] == 0:
        raise RFSafetyError(
            "RF Safety Block: TX is disabled because no regulatory region is configured "
            "(active region: UNSET). Set HELTEC_REGION or create region.local.json (see region.example.json)."
        )
    if region_code is not None and region_code != prof["code"]:
        raise RFSafetyError(
            f"RF Safety Block: Radio region code is {region_code}, expected {prof['name']} "
            f"(code {prof['code']}). Transmitting outside configured region is blocked."
        )
    if center_mhz is None:
        center_mhz = prof["sniff_primary"][0]
    if power_dbm is None:
        power_dbm = prof["max_tx_dbm"]
    if not is_tx_frequency_permitted(center_mhz, bw_khz, region_name=region_name):
        half_bw = (bw_khz / 1000.0) * 0.5
        raise RFSafetyError(
            f"RF Safety Block: Requested TX frequency {center_mhz:.3f} MHz (BW {bw_khz:.1f} kHz -> "
            f"[{center_mhz - half_bw:.3f}, {center_mhz + half_bw:.3f}] MHz) is outside the permitted "
            f"{prof['name']} band [{prof['tx_min_mhz']:.3f}, {prof['tx_max_mhz']:.3f}] MHz."
        )
    if power_dbm > prof["max_tx_dbm"]:
        raise RFSafetyError(
            f"RF Safety Block: Requested TX power {power_dbm} dBm exceeds regulatory cap "
            f"({prof['max_tx_dbm']} dBm) for {prof['name']}."
        )
