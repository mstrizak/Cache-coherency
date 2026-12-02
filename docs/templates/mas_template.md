# MAS: `<block_name>`

| | |
|---|---|
| File(s) | `rtl/<dir>/<block>.sv` |
| Owner | |
| Status | draft / reviewed / implemented / verified / integrated |
| Version | 0.1 |

## 1. Purpose
One paragraph: what the block does and where it sits (link the diagram in interfaces.md).

## 2. Features
- Feature list. Each feature gets an ID (F1, F2, ...) used in the verification plan.

## 3. Parameters
| Name | Default | Range | Description |
|---|---|---|---|

## 4. Interface
| Port | Dir | Type/width | Clock | Description |
|---|---|---|---|---|

Handshake rules and a timing diagram per handshake (WaveDrom, `docs/mas/wave/<block>_*.json`).

## 5. Micro-architecture
- Block diagram (`docs/mas/img/<block>.*` or Mermaid inline).
- Datapath description: registers, muxes, RAMs, and their widths.
- Latency and throughput of each operation.

## 6. Control / FSM
- FSM diagram.
- State table: state, condition, next state, outputs.

## 7. Corner cases and races
| ID | Scenario | Required behaviour |
|---|---|---|

## 8. Assertions
| ID | Property (English) | SVA name |
|---|---|---|

## 9. Verification plan
| Feature / corner case | Test (directed or random) | Coverage item | Status |
|---|---|---|---|

## 10. Implementation results
Filled from `docs/metrics.md`: LUT, FF, BRAM, Fmax on xc7z020clg400-1.

## 11. Open questions and decisions
Link to entries in `docs/decisions.md`.
