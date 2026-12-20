# Review policy

pr-review reads this file from the PR's base branch, never the PR's own copy.

## Dimensions

- correctness: logic, error and edge paths, state machines, resource lifetime
- concurrency: interrupt and thread safety, handler priorities, shared state with ISRs and DMA, ordering, reentrancy
- hardware conformance: clock, register and peripheral use against the SAMD21/SAMD51 datasheet and errata through the
  read-doc skill, SAMD21 vs SAMD51, crystal and crystalless boards
- API, compatibility and conventions: public API and configuration, backward compatibility, tests and docs kept in
  step, the repository's conventions, clang-format only on `test/hil/`, existing core code never reformatted, line
  endings kept

## What counts as a defect

- SAMD51-only code outside an `__SAMD51__` guard in code also built for SAMD21 (`cores/arduino/`, `libraries/`, a
  variant a SAMD21 board selects), or a source default for `CRYSTALLESS` or `USE_TINYUSB`, which only `boards.txt`
  sets.
- An edit to a submodule's code (Adafruit_TinyUSB_Arduino, Adafruit_ZeroDMA) instead of a gitlink bump to its
  upstream fix.
- A new CI job left out of `ci-ok`'s `needs`.
- A HIL battery change that writes outside the application span or preserves state across sketches without
  extending the recovery that restores `core_cdc`.
- A new or changed `.claude/skills/` script without its test in `.claude/test/`.

## Evidence

Every finding names `file:line` and a concrete trigger, the inputs or state that reach it, with its consequence. A
hardware claim cites the document and section read through `read-doc`; a lookup that could not run is pending. A
finding with no reproducible path, or a hardware claim no document confirms, is reported as a question, not a defect.

## Leave to CI

Do not repeat what CI and pre-commit already report (build, test, HIL, formatting, spelling and static-analysis
failures); a cause you verified independently is still a finding. Report what they cannot see: hardware behaviour (CI
runs no HIL), register and clock use against the documents, ISR races, and variants outside its build matrix.

## Limits

- nits: 5
