# Tadpole Avionics C++ Coding Standard

**Draft for team review · AVI-7.** Applies to first-party firmware and HIL
adapter code. Use the C++ dialect selected by the target build. The verified
Teensy build currently uses GNU C++17. Review a dialect change separately.

## Style and organization

- **CPP-01 Format consistently.** Use the checked-in `.clang-format` with
  clang-format 23.1.3 on `.ino`, `.cpp` and `.h` files. Use four spaces, a
  120-column wrapping target and the existing include order. Run
  `clang-format --dry-run --Werror --style=file <files>` before review.
- **CPP-02 Use names that carry meaning.** Use PascalCase for types and
  lowerCamelCase for functions and variables. Name timing limits, register
  addresses and device configuration values with typed constants. State units
  and coordinate frames where data crosses a module boundary. Preserve existing
  names and values that form an external interface until a paired review.
- **CPP-03 Keep state with its owner.** Keep mutable state private to its
  module and expose a narrow interface. Keep portable core headers independent
  of Arduino and Teensy. Put board I/O and HIL transport behind platform
  interfaces. Keep the sketch focused on startup and application orchestration.

## Embedded behavior

- **CPP-04 Bound work and memory.** Give each normal operation an explicit
  work limit or timeout. Prefer fixed-capacity storage and avoid heap allocation
  after initialization. Document intentionally nonreturning platform paths and
  what guarantees their completion or why they must remain nonreturning.
- **CPP-05 Make failure handling explicit.** Validate inputs at interfaces.
  Check results that report I/O failure, short writes or truncation. Mark
  important success/failure returns `[[nodiscard]]`. Document intentional
  discards at the call site. Keep required runtime checks active in release
  builds and give them a defined response.

## Review and verification

- **CPP-06 Record verification.** Link behavior changes to requirements.
  Build the supported target, review warnings and static-analysis findings,
  and test the affected behavior. For a shared HIL contract change, review both
  ends and record both revisions and the checks run. Record deviations with
  the rule ID, rationale and review decision.

References: [NASA SWE-061](https://swehb.nasa.gov/pages/viewpage.action?pageId=110494122),
[JPL Power of Ten](https://spinroot.com/gerard/pdf/P10.pdf) and
[F Prime formatting](https://github.com/nasa/fprime/blob/devel/.clang-format).
