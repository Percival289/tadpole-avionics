# AVI-7 C++ Coding Standard and Baseline Audit

**2026-12-06 · tadpole-avionics · HIL · base `3784d17`.**
The formatter was applied and verified locally. The coding standard is a draft
for team review. Codex authored the configuration and documents.

## 1 Goal

Make the approved C++ layout repeatable and identify current gaps against the
[draft standard](../cpp-coding-standard.md). Success means all 14 first-party
C++ and sketch files pass the repository formatter without a second diff.

## 2 Findings

| Rule | Location | Current finding |
| --- | --- | --- |
| CPP-01 | All 14 files | No formatting violations under the repository configuration. |
| CPP-02 | `src/core/types.h:5`, `:38` | `alertLevel` and `HIL_mode` differ from the draft casing convention. The README and build script use the existing setting name, so treat it as an interface. |
| CPP-02 | Sketch `:101`, `src/platform/board.cpp:26`, `:44`, `:74`, `:81`, `:102` | Serial wait, freshness, polling limit, heartbeat, status cadence and startup timeout use inline numeric limits. |
| CPP-02 | `src/devices/imu/lf_mpu6050.cpp:9`, `:15`, `:28`, `:38` and `src/platform/imu_registers.h:20`, `:37` | The driver and simulated register model repeat raw register addresses and configuration values. |
| CPP-03 | `src/core/state.h:4`, sketch `:11`, `:24` | Five shared state objects are exposed as mutable `extern` declarations. Six mutable sketch objects have file-scope declarations with external linkage. |
| CPP-03 | `src/core/types.h:3`, `src/core/logger.cpp:14` | Core types pull in Arduino, and core logging writes directly to the board console. That couples portable code to the target. |
| CPP-04 | `src/platform/board.cpp:34` | The comment explains the reset request. It leaves the intentionally nonreturning wait and its expected reset guarantee implicit. |
| CPP-05 | `src/platform/board.cpp:156`, `:157`, `:180` | Three `Wire.write` calls discard byte counts. The installed Teensy API returns zero if a byte cannot be queued. |
| CPP-05 | Sketch `:59`, `:104`, `:113` and `src/core/logger.cpp:14` | The `snprintf` result is ignored, and console write results are discarded without an explicit best-effort policy. |
| CPP-05 | `src/platform/device_bus.h:6`, `src/devices/imu/lf_mpu6050.h:10`, `src/platform/imu_registers.h:20` | The register bus, sensor and simulated register APIs expose important Boolean status returns without `[[nodiscard]]`. |

Build documentation also drifts from the target. `README.md:81` lists C++20,
while the compile database records `-std=gnu++17`. CPP-06 applies when reviewing
discrete changes. A source snapshot alone cannot show what was reviewed.

## 3 Approach

The inline style used for the original pass now lives in `.clang-format`. For
example, `SortIncludes: Never` preserves the original include order, and
`ColumnLimit: 120` preserves the approved wrapping target. CPP-01 can be checked
by the formatter. Rules about ownership and error handling still need review.

## 4 Actual verification

- Ran clang-format 23.1.3 in check and apply modes on all 14 files. File hashes
  matched before and after. `git diff --check` passed.
- Ran the documented compile-only command. It succeeded for Teensy 4.1 with
  Dual Serial and HIL mode enabled.
- Compared the build's compile database with the README and checked the
  relevant Arduino library signature and implementation locally.

## 5 Attempts and lessons

Clang-tidy first lacked the ARM toolchain header search paths. Supplying the
paths exposed a conflicting `random()` declaration in a Teensy header. The
working GCC target build and the partial Clang analysis answer different
questions. The findings above were checked in the source.

## 6 Limits

The audit is a baseline for review. Static analysis remained incomplete, and
verification ended at compilation. Firmware fixes need their own reviewed
proposal. Changes are uncommitted.

## 7 Practice

Trace one `Wire.write` call to its library implementation. Find what it returns
for one accepted byte and for a rejected byte, then identify which of those
results the current caller uses.
