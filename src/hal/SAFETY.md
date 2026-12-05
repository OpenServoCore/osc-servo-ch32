# HAL concurrency safety boundary

This crate wraps `ch32-metapac` registers. The metapac exposes safe `.modify()` /
`.write()` / `.read()` for every register. However, MMIO register access is
outside Rust's data-race model. `.modify()` is a lw/op/sw on a peripheral
address, and the compiler does not catch a race between two priority contexts
that touch the same register. The result is a lost update. An RMW that races
against a different-bit write from a higher-priority context silently drops
that write.

This module is the safety boundary. Code outside `hal/` should only call HAL
helpers and never touch the metapac directly. Each helper that needs more than
"single-context, safe" treatment carries an inline contract above its
definition. The contracts are only at the source. This file keeps no parallel
registry of them.

## Concurrency model on V006 (QingKe V2A)

The chip has two PFIC priority classes:

- **HIGH**: ISRs at this class serialize against each other (no mutual
  preemption) and preempt both LOW ISRs and MAIN.
- **LOW**: ISRs at this class preempt MAIN. They cannot preempt each other or
  HIGH.
- **MAIN**: the dispatcher / service loop. Any ISR preempts it, and it cannot
  preempt an ISR.

The motor kernel is the only HIGH ISR. The bus vectors share LOW. MAIN's
`pfic::mask_bus` holds LOW off and leaves HIGH live, so it orders MAIN against
the bus only. A register that the kernel also writes still needs the helper's
critical section.

The chip has no atomic XOR / fetch-or on MMIO. The hardware gives these atomic
primitives, each for one register:

- GPIO `BSHR` / `BCR`: per-pin set/clear.
- DMA channel `IFCR`: per-flag write-1-to-clear.
- USART status bits: clear by the SR-then-DR read sequence.

Thus an RMW on a register that ≥ 2 priority contexts write is unsafe, unless
one of these is true:

- Every bit that one context might write is also written by the other. The RMW
  is then at worst self-healing.
- A critical section wraps the access.
- An atomic primitive replaces the RMW.

## Audit tiers

Every `.modify()` in this module is in one of three tiers. New callers must
keep this invariant true.

### Tier 1: single-context, safe

Only one priority context ever writes the register. RMW is fine, and it needs
no annotation.

### Tier 2: multi-context registers, RMW guarded by internal CS

≥ 2 priority contexts write the register, but only to the same bits. The
helper wraps its `.modify()` in `critical_section::with`, so the RMW is atomic
against any preempting writer to the same register. Callers do not need their
own CS.

On V006/V2A a CS costs ~5 cycles through `mstatus.MIE` (csrrci + csrw). A
nested CS (a call to these helpers from inside an ISR or another CS) is a
no-op, because the inner `with` disables interrupts that are already disabled.

### Tier 3: must use atomic primitives, not `.modify()`

These are registers where more than one priority touches *different bits*. An
RMW on them corrupts state. The helper uses the per-register atomic primitive
in its place:

- GPIO port-bit toggle → `BSHR` / `BCR`, never `OUTDR.modify`.
- DMA channel flag clear → `IFCR.write` (write-1-to-clear, hardware-atomic
  per bit), never `IFCR.modify`.

## Checklist for a new HAL helper

1. **Identify every priority context that calls it.** Trace from this crate
   outward. If the helper is `pub`, also check callers in other crates.
2. **Identify every other helper that writes the same register.** Their
   callers count too.
3. **If single-context** → Tier 1, no annotation needed.
4. **If multi-context same-bit** → Tier 2. Wrap the RMW in
   `critical_section::with` and document the contract inline.
5. **If multi-context different-bit** → Tier 3 is required. Options:
   - Replace RMW with an atomic primitive (BSHR/BCR/IFCR/single-bit write).
   - Wrap the modify in `critical_section::with(|_| ...)`.
   - Hoist the write to a single context and route requests through an atomic
     "pending" flag (the apply-after-ISR pattern).

## Why `.modify()` is not marked `unsafe` upstream

The race class is any non-atomic peripheral access that more than one priority
can reach. `.modify()` is only one case of it. A bare `read()` then `write()`
has the same race. Marking `.modify()` `unsafe` at the metapac layer would
force `unsafe` on every legitimate single-writer use across the entire
chiptool ecosystem (every chip family, every embedded Rust HAL). The proper
gate is the HAL surface. This module is the chokepoint, and these tier rules
enforce it.
