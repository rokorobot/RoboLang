# RoboLang development steps

A one-page history of RoboLang, from the legacy v1 code to RoboLang 2.8, iteration I12 of the
[language roadmap](LANGUAGE_ROADMAP.md) (all 12 original near gaps closed), RSI horizon scan 2
(`G-PROX` promoted to near), the Unitree G1 and NVIDIA Isaac OS humanoid backends, the
open-model benchmark pre-registration and the bench pilot. Sources:
[development plan](DEVELOPMENT_PLAN.md), [strategy](STRATEGY.md), [language roadmap](LANGUAGE_ROADMAP.md),
[decision records](../spec/decisions/) 0001–0054 and git history up to 2026-12-08.

> ⚠️ Everything below is simulation only. Physical execution is not authorized.

The Mermaid diagram below is the editable source. Update it when a step lands.
[`development-steps.png`](development-steps.png) is a snapshot as of 2026-12-08, rendered from
[`development-steps.html`](development-steps.html): update the `steps` list there too, then re-render with
`chromium --headless --screenshot=docs/development-steps.png --window-size=1500,2320 docs/development-steps.html`.

```mermaid
timeline
    title RoboLang development steps
    2025-11-08 : 0 · Legacy v1 baseline (9e9f92f) : text-scanner runtime and ROS 2 adapter, no grammar or tests
    2026-10-11 : 1 · Development plan v1.1 → v2.0 : 2 · RoboLang 1.1 language correctness (RL-11A–E) : lexer, parser, validator, Task IR 1.0, validate and inspect
    2026-10-19 : 3 · RFC-001 AI-native architecture (0002, D1–D8)
    2026-10-27 : 4 · Foundation 1, RL-BASIC-01 simulate (signed off) : 5 · RL-ARCH-02 Core 0.1 and reference simulation (gate 1 PASS) : 6 · RoboLang 1.2 combined conditions (LANG-1)
    2026-10-28 : 7 · INTEROP-1/2, gate 2 bundle frozen (28c69fe) : INTEROP-3/4 deferred (0017, 0023)
    2026-10-29 : 8 · Authoring benchmark drives the roadmap (0024) : 9 · RoboLang 1.3 goals and typed sensors, CORE-1 IR reader, export-goal, delegate, validate --world, shipped reference
    2026-10-30 : 10 · RoboLang 1.4 bounded branching (N4) : 11 · Core 0.2 frozen (0028) : 12 · 0.2.0 on PyPI
    2026-10-30 to 11-01 : 13 · H3-1 ROS 2 backend in Gazebo, phases 1–4 : 11 tasks × 3 runs succeed, 51/51 oracle checks agree
    2026-11-02 : 14 · INTEROP-3 relaunched on Core 0.2 (0030), bundle frozen
    2026-11-02 to 11-04 : 15 · RoboLang 1.5 (0031–0034) : region_clear and robot_ready, holder check, step failure handlers
    2026-11-09 to 11-10 : 16 · Set 4, 1.5 taught and accepted (0035) : 17 · RoboLang 1.6 measured values (0036), set 5 : 18 · Gate 2 passed, independent amr-07 25/25 (0037), H3 met
    2026-11-11 to 11-13 : 19 · Release 0.3.0 (1.5, 1.6, Core 0.2) and 0.3.1 : 20 · H4 starts, safety case draft, 0038 physical-mode authorization (still refused, A731) : 21 · G8 v1 ROS 2 adapter removed from legacy/ (H19)
    2026-11-16 to 11-17 : 22 · RSI-01 activity atlas, foresight R2, gap check R3, language cycle L1–L6 (D5)
    2026-11-17 : 23 · I1 G-PATH → 1.7 region limits (0039), 0.4.0 : 24 · I2 G-ACT → 1.8 declared actions (0040), 0.5.0 : 25 · I3 G-CLOCK → 1.9 clock readings (0042), 0.6.0
    2026-11-18 : 26 · I4 G-LOOP → 2.0 mission layer (0041), 0.7.0 : 27 · I5 G-MSG → 2.1 incoming messages (0043), 0.8.0 : 28 · I6 G-PERCEIVE → 2.2 more measured kinds (0044), 0.9.0 : 29 · I7 G-CHOOSE L1–L2, 0045 approved
    2026-11-19 to 11-22 : 30 · H4-1 Unitree G1 humanoid backend in MuJoCo (0046), phases 1–3, simulation only : 31 · Held-out benchmark set rules (RL-20D)
    2026-11-24 to 11-29 : 32 · I7 G-CHOOSE → 2.3 choosing at run time (0045), 0.10.0 : 33 · I8 G-SELF → 2.4 the robot's own state (0048), 0.11.0 : 34 · H4-1 G1 phase 4 accepted (0046)
    2026-11-29 : 35 · Low-energy bench pilot approved (0047), steps 1–2 (bench safety case, measurement sheet, authorization 0.2)
    2026-12-06 : 36 · I9 G-TRIGGER → 2.5 mission triggers (0049), 0.12.0 : 37 · NVIDIA Isaac OS spike go (0051) on rented RTX 4090
    2026-12-07 : 38 · I10 G-CALC → 2.6 calculation and text (0052), 0.13.0 : 39 · I11 G-DATE → 2.7 dates and days (0053), 0.14.0 : 40 · Isaac OS phase 3 + K5 passed (10/10 RT walking runs, arm targets ≤ 0.04 rad) : 41 · Open-model benchmark steps 1–2 (0050: provider merged, M1–M9 approved)
    2026-12-07 : 42 · I12 G-CONC → 2.8 robots acting at the same time (0054), 0.15.0: all 12 original near gaps closed : 43 · RSI A2 horizon scan 2 (G-PROX promoted to near) & I13 G-PROX probes (LE-7 met)
    2026-12-08 : 44 · I13 G-PROX → 2.9 people nearby (0055), 0.16.0
    2026-12-10 : 45 · I14 G-FORCE → 2.10 force limits (0056), 0.17.0
    2026-12-15 : 46 · I15 G-INTERRUPT → 2.11 interrupts (0057), 0.18.0
    2026-12-16 : 47 · I16 G-PREDICT → 2.12 charge forecasts (0058), 0.19.0
    2026-12-24 : 48 · I17 G-TEACH → 2.13 taught skills and learned checks (0059), 0.20.0
    Next : 49 · Isaac OS phase 4 grasp/place (#226) & open-model sweep (0050) : 50 · Owner ISO check & bench pilot (0047 steps 3–5) : 51 · Partner pilot G7 (not authorized)
```

## Horizons ([strategy](STRATEGY.md) section 3)

| Horizon | Target | State on 2026-12-08 |
|---|---|---|
| H1 Trust the basics | ~Nov 2026 | Nearly met: reference shipped, PyPI live; the 2026-11-16 weekly run passed but is not recorded in the strategy; the 11-23 run failed on an API error |
| H2 Express real requests | ~Q1 2027 | Met 2026-10-30. Since then 1.5 to 2.8 built and accepted on pre-registered sets (all 12 original near gaps closed; `G-PROX` promoted to near by A2 scan 2) |
| H3 Leave the symbolic world | ~Q2 2027 | Met 2026-11-10: Gazebo task family passes; gate 2 passed with an independent Core 0.2 implementation |
| H4 Earn hardware | ~H2 2027 | Current horizon since 2026-11-12: safety case draft (33 hazards), 0038 steps 1–3, G1 backend accepted in MuJoCo (2026-11-29), bench pilot approved (0047 steps 1–2), Isaac OS phase 3 + K5 passed & phase 4 prepared (#226), open-model M1–M9 pre-registration approved (0050). Physical mode not authorized |
