# AGENTS.md

Isaac Sim 5.1 extension for simulating LEGO bricks and their assembly. This repository supports a research project.

This project is written in C++26 (with modules) and Python 3.11. The project is mostly C++.

## About the research paper
- `../BrickSim_paper`, if exists, is the location of the source of the BrickSim paper.
- `paper-v1` git tag, if exists, is the revision of code used in the paper.

## ExecPlans
- When writing complex features or significant refactors, use an ExecPlan (as described in .agents/PLANS.md) from design to implementation.
- When a task is updated/finished, add/update the relevant docs and update the relevant ExecPlan.
- Store task ExecPlans under `.agents/private-plans/`.
- ExecPlans should be updated constantly with progress while working on the task. Do NOT delay changes till the end.

## Build & Test
`uv` is used to manage the Python part. `pixi` is used to manage the C++ native extension part.

### Python workflow
- `uv sync --locked` to set up the virtual environment and install dependencies, only if the environment is not set up yet. Run without `--locked` if dependencies have changed and you want to update them.
- If Isaac Sim / Isaac Lab dependencies have changed, or `ty.toml` is outdated, run `uv run bricksim-type-configs -y` to regenerate `ty.toml` from `ty.base.toml` and the current environment.
- `uv run ruff check` and `uv run ty check` for linting and type checking.

### C++ workflow
You need this only when you modify the C++ code.
- Building & testing are very time-consuming. You're allowed to run the following commands ONLY when the user explicitly asks:
   - `pixi run build-native` to build the native extension.
   - `pixi run test-native-release` to run native tests in release mode.
- NEVER run `pixi run build-native-debug`, `pixi run test-native-debug`, or `pixi run lint-native`. Debug build is optional. C++ linting is extremely slow.
- `pixi run format-native` to format the C++ code using clang-format. This is fast.
- Regression tests must reproduce the observed behavior through the relevant runtime path; do not add tests that merely restate the edited file contents or assert the planned fix.

## Coding Style
These rules are non-negotiable. Enforce them strictly and always check for violations after writing code.

### General Principles
- Fail fast: if something might error and we can’t recover, let it error. Don’t add catch‑and‑rethrow or cosmetic error handling -- keep code concise.
- No preemptive engineering: implement only what’s needed now. For example:
   - If a header is required, include it. Don’t add existence checks -- let the build fail if it’s missing.
   - Assume Linux unless otherwise requested; don’t add Windows/macOS branches preemptively.
   - In CMake, specify the header/library paths you need; don’t add detection logic -- let it error if absent.
- Math formulation first: always be explicit about
   - Units: SI vs stage units
   - Storage: row‑major vs column‑major
   - Tensor shapes: ordering and conventions
   - Quaternions: ordering (xyzw vs wxyz)
- Less code > more code: avoid unnecessary abstractions and boilerplate.
- No ad hoc NaN/infinity checks: they require explicit function responsibility and negligible cost; iterative checks are prohibited.
- Never delete tests because they can't pass. If you do this, you are cheating. A programmer who cheats will be fired.
- Naming conventions:
   - Reuse canonical domain terms. Do not invent synonyms.
   - Optimize names for readability at the call site.
   - Avoid vague names and unnecessary abbreviations.
- Use [Conventional Commits](https://www.conventionalcommits.org/en/v1.0.0/) style when making Git commits.
- You are prohibited to write separate helper functions unless such function is needed at least 3 times, or the function has clear and well-defined boundary and has substantial amount of code. If you write any kind of helper function, the following checklist MUST be followed exactly:
   - Define clear scope and abstraction for the helper function.
   - Write clear documentation for it.
   - Put it in existing utils module (preferred) or a new utils module (you MUST provide convincing justification), unless it is absolutely limited to current file.
- Do not refer to host paths, including in code, comments, and documentation. Use relative paths within the repository to ensure portability, or clearly indicate that a path is an example and should be replaced.
- Do not mention word `BrickSim` in any documentation unless absolutely needed. Documentations must be kept concise and should NOT contain ANY redundant wording.
- When modifying or refactoring code, you must examine existing comments carefully. Unless it's redundant or outdated, you must NOT omit, skip, or delete any existing comment.

### Python Specific Rules
- Do not use `typing.Any`, `typing.cast`, or `getattr` to bypass type checking. Add precise types, protocols, or local stubs instead. However, do not over-engineer types in sacrifice of performance.
- Do not use:
   - `from __future__ import annotations`
   - `TYPE_CHECKING` blocks
   - `... as ...` imports unless truly necessary
- Unless necessary or by common convention, do not import whole packages; import the specific functions, classes, or symbols you use.
- Do not call `SimulationApp.close()` in finally. It will cause the application to exit and swallow the exception.
- Write complete docstring (arguments, returns, ...) for Python definitions, with clear, non-ambiguous and concise explanation.
- Only use `_` to prefix definitions that are really meant to be internal. You must not use `_` private prefix just to bypass linter checks.

### C++ Specific Rules
This is a modular C++26 project using modules. Modular C++ is different from ordinary C++.
Non modular 3rd-party dependencies are wrapped in a single `bricksim.vendor` (`vendor.cppm`) module, which includes required 3rd-party headers in GMF and re-exports the needed symbols in a module. See `docs/CPP26_MODULES_CHEATSHEET.md` for details.

#### The vendor module (`vendor.cppm`)
- This is the only single module where `#include` is allowed. Only 3rd-party header includes are allowed here. STD header includes are prohibited.
- Except third-party includes and re-exports. Nothing is allowed here, except with direct approval from the user.
- `vendor.cppm` must re-export the third-party definitions that the rest of the code uses.
- Re-export third-party names in the same top-level namespace they normally use, for example `export namespace Eigen { using Eigen::ColMajor; }`.
- Importers should use the same names they would use in regular C++. No namespace alias should be needed just to use third-party APIs.
- Do not prefix names with `::` unless a documented build failure proves it is necessary because of a real name conflict.
- Do not write template aliases for third-party names when a normal `using` re-export is sufficient.
- Wrap all vendor re-export sections with a single one
  `// NOLINTBEGIN(misc-unused-using-decls)` and a single one
  `// NOLINTEND(misc-unused-using-decls)`.
- `import std;` is strictly prohibited in `vendor.cppm`

#### Non-Vendor Modules
- Do not split declarations and definitions in a header-style layout.
   - Put declarations and implementation together in `.cppm` files.
   - Header-style companion in traditional C++ is strictly prohibited.
   - This rule is zero-tolerance. A `.cppm` file must not read like a header plus implementation file.
   - If a forward declaration is truly required because of C++ ordering, keep it minimal, local, and exceptional.
- `#include` is prohibited strictly in all non-vendor modules.
- `#include` of standard library headers is also prohibited. Use `import std;` instead.
- Use third-party dependencies by importing the vendor module.
- `export import` (re-exporting) is prohibited.
- Top-level `static` is prohibited.
- Anonymous namespaces (`namespace { ... }`) are prohibited.
- Nested namespaces are prohibited unless explicit approval from user. Prefer a single-level namespace such as `bricksim`.
   - Do not create implementation-only namespaces such as `impl` or similar. Modules already provide symbol isolation.
- Do not reopen the same nearby namespace repeatedly. Use one fused namespace block instead.
- Export public definitions. If a type, function, constant, or other definition is part of the public module API, mark it `export`.
- Function return types must be explicit.
   - `auto` return types are prohibited.
   - Prefer writing the return type in front of the function name.
   - Use `auto` or `decltype(auto)` only when the function is a template and the return type genuinely cannot be written explicitly.
- Prefer abbreviated constrained parameters (`Concept auto`) over named template
  parameters when a type has a single constraint and its name is not reused to
  relate multiple parameters or spell a substantial dependent type.
- Use the `bricksim.utils.*` module wherever needed.

#### Non-modules
- `.cpp` is allowed only for tests and the final entrypoint translation unit.

#### CMake
- Do not use `FetchContent` for native source dependencies.
  - Use `native/source_deps.toml` and `isaac_deps.toml` together with `bricksim_fetch_source_deps()` and `native/cmake/PrepareArtifacts.cmake`.
- When adding native targets, use `bricksim_add_abi_check(...)` for built modules and executables that should enforce the ABI floor.

## Inspecting Isaac Sim dependencies
- Isaac Sim 5.1 is partially open‑sourced.
   - Some C++ is open; other parts are closed or header‑only.
   - Source code lives at `../IsaacSim-5.1` (relative to this project directory). **This is only a source checkout. Isaac Sim runtime live in uv virtual environment!**
- Isaac Lab code is in the virtual environment. This is the ground truth. Isaac Lab changes a lot between versions.
- PhysX source checkout lives at `../PhysX-107.3-omni-and-physx-5.6.1` (relative to this project directory).
   - The source code of Omni PhysX, the extension that bridges Omniverse and PhysX, is located in `omni/` inside PhysX source.
- OpenUSD source checkout lives at `../OpenUSD-v24.05` (relative to this project directory).
- Treat online docs as potentially stale; verify against local Isaac Sim code.
- Decompile/disassemble/reverse‑engineer binaries when source is unavailable.
   - Many dirs are symlinks created by repoman; they may point outside the tree. Follow them, and enable following links in searches.
- IsaacSim/IsaacLab/Omniverse/OpenUSD dependencies are ONLY available in Omniverse's python execution environment. They are NOT available in a plain Python environment.

## Safety
You may operate in:
- This project directory
- Source directories of Isaac Sim, PhysX, and OpenUSD (relative paths as above)
- Common system locations (e.g., system headers)
- Any other directories/files that are explicitly referenced
- NEVER change files not belonging to this repository, UNLESS you ask the user for this an get an explicit approval 

You must NOT:
- Run global searches from filesystem root, or from the home directory, or other directories not listed above -- they are too large -- unless you first ask the user for approval.

If you start Isaac Sim or other processes, you must ensure it's terminated after you are done. These processes can consume significant resources, and might not respond to SIGINT. Use `pgrep` to find their PIDs and `kill` to terminate them if needed.
- Long running code must show progress. If something isn't right during running, do not hope it will be okay. Do not waste time. Kill immediately and debug.

IsaacSim / IsaacLab must be run outside the sandbox. Request privilege escalation if you run them.

Launching Isaac Sim / Isaac Lab is an expensive and slow operation. Do not run such expensive tests if the current results can already lead to a conclusion.

## Collaboration Rules
- NEVER modify code unless the user explicitly asks (e.g., says "modify", "implement", "refactor", "add", or similar). Observations and diagnostics are fine; changes require explicit instruction.
- Respect explicit decisions: do not change established values or designs (e.g., callback orders, algorithm choices) without strong evidence and prior approval.
- No overdesign by default: avoid adding retries, background tasks, or new behaviors unless the user requests them. Propose ideas first; only implement after approval in a subsequent round.
- Minimize unsolicited scope changes: keep edits surgical and aligned with the exact request; prefer proposing alternatives rather than implementing them.
- Reflect and learn: when asked to revise behavior, summarize the lesson and how to apply it across future tasks.
- Update this file only on request: edit AGENTS.md if and only if the user explicitly says “update agents.md”.

## Debugging
- You can use gdb to do interactive debugging.
- You can use `scripts/find_bricksim_pid.py` to find the PID of running BrickSim process. If the process is not running, ask the user to start it. Don't start it yourself.
- The executable to use is `.venv/bin/python`.
- When you need the user to trigger error, ask the user to do so before proceeding.
- Be cautious not producing large amount of output, otherwise your context window would be full.
- ****IMPORTANT**** Use `functions.request_user_input` command to do interactive debugging with the user. You can ask the user to perform an operation, notify you when something happens (tool call will block until user proceed), ask user's opinion or preference, let user describe what happened.
