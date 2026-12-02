# Review checklist

Use for every block PR. Tick each item or explain why it does not apply.

## Spec
- [ ] The MAS is updated in this PR and matches the RTL (ports, FSM, latencies).
- [ ] Any port change is also reflected in `docs/interfaces.md`.
- [ ] New design decisions are recorded in `docs/decisions.md`.

## RTL
- [ ] Lint is clean (`verilator --lint-only -Wall`), with no new waivers (or each one justified).
- [ ] No latches: registers only in `always_ff`, every `always_comb` output has a default.
- [ ] FSM states use an enum; all states are reachable; `default` goes to a safe state.
- [ ] Reset values are defined for all control registers.
- [ ] Handshakes follow the rules in `docs/interfaces.md` section 4 (hold until ack/ready).
- [ ] No combinational loops between blocks (check paths through req/ack and snoop signals).
- [ ] Widths are explicit, with no silent truncation.
- [ ] Coherence: the state changes match the tables in `docs/plan.md` 1.4; races R1 to R7 are handled where relevant.

## Verification
- [ ] Every feature and corner case in the MAS has a test.
- [ ] Random tests pass with at least 3 seeds; the seeds are logged.
- [ ] Functional coverage is 100% or holes are justified; line coverage is at least 95%.
- [ ] Assertions are bound and were seen to fire on an injected bug.

## Implementation
- [ ] Out-of-context synthesis on xc7z020clg400-1 is done, and results are added to `docs/metrics.md`.
- [ ] Timing is met at the target clock, or the critical path is explained.

## Housekeeping
- [ ] CI is green.
- [ ] Commit messages explain why, not only what.
