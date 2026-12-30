# SDP27 — cost-reduced JLCPCB order (2026-11-17)

## 1. One KiCad change first (U2 thermal vias)
Change the 4 vias under U2's exposed pad from 0.20 mm drill / 0.40 mm dia
to **0.30 mm drill / 0.50 mm dia**, and move each one about 0.08 mm toward
the pad center (pitch 1.16 mm -> 1.00 mm) so the copper stays inside the
1.6 x 1.6 mm pad. Re-run DRC, then re-export the Gerbers + drill files.
Leave them unfilled (optionally tented on the bottom side). TI's BQ24074
guidance allows filled, plugged *or tented* vias.

## 2. PCB settings
| Field | Setting |
|---|---|
| Layers / size / qty | 2 / 90 x 60 mm / 5 |
| Thickness / copper | 1.6 mm / 1 oz |
| Color | Green |
| Surface finish | LeadFree HASL (ENIG optional if it's only a few $) |
| Min via hole / diameter | 0.3 mm / >= 0.45 mm (the cheapest option) |
| Via covering | Tented (NOT epoxy filled & capped) |
| Everything else | Default / No |
| Remarks | Leave empty |

## 3. PCBA settings
| Field | Setting |
|---|---|
| PCBA type | **Economic** |
| Side | Top |
| PCBA qty | **2 or 3** (the rest ship as bare boards) |
| BOM / CPL | BOM_SMT_ONLY_BasicParts.csv + CPL_SMT_ONLY.csv |

## 4. Hand-solder yourselves (buy from DigiKey)
J1, J2, J3, J4, J5, J10, SW1, SW2 (THT), plus A1 Nano and J8 SD breakout.

## Swaps in BOM_SMT_ONLY_BasicParts.csv
- Passives -> JLC Basic/Preferred UNI-ROYAL 1% 0603 resistors and Samsung MLCCs
  (same values; caps are 25 V parts, so equal or better DC-bias derating)
- R1 511k -> 510k (Basic). With R2 = 91k as the TPS63802 FB divider:
  Vout = 0.5 V x (1 + 510/91) = 3.302 V (was 3.308 V)
- D4 SK34A -> SS34 (Basic, same SMA package, 40 V / 3 A)
- D1/D2 Kingbright -> JLC Basic 0805 green/red LEDs
- J6/J7/J11 merged into one BOM line (same part)
- Unchanged (still extended, ~$3 each): U1, U2, L1, J9, J6/7/11, SW3, C12
