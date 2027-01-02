# Standards check: low-energy bench limits (E1–E10)

**Status:** Pre-signature engineering check for [decision 0047](../../spec/decisions/0047-low-energy-bench-pilot.md)
section 3 and [bench safety case](bench-safety-case.md) section 3. **Does not sign the safety case and does not enable
physical mode (`A731`).**

> **Verification boundary (read before signing):** ISO/TS 15066:2016, ISO 10218-1:2011 / 2025, ISO 10218-2:2025,
> ISO 13850, and IEC 62368-1 are copyrighted paywalled standards. All threshold values below were checked against
> published engineering summaries and official ROBOTIS actuator documentation, **not** directly against licensed copies
> of the ISO text. Before signing section 6 of [bench-safety-case.md](bench-safety-case.md), the owner confirms the
> referenced values against the official standards text if claiming formal standards compliance. This pilot is an
> internal bench test, not a CE-marked or industrially certified cell (0047 section 6; industrial safety stays in G7).

## 1. Bottom line

- **Numeric ceilings E1–E5 do not need to be lowered for hand, finger, or forearm contact.** Every proposed numeric
  ceiling sits comfortably inside both **ISO/TS 15066:2016** (absorbed into **ISO 10218-2:2025 Annex M / N**) and the
  new **ISO 10218-1:2025 Class I robot** envelope (`≤ 10 kg` mass, `≤ 50 N` force, `≤ 250 mm/s` speed).
- **Four non-numeric gaps must be tightened before signing:**
  1. **E4 (contact pressure & sharp edges):** ISO/TS 15066 enforces a **pass-both** rule on force (`N`) *and* local
     pressure (`N/cm²`). Even `20 N` on a sharp `0.05 cm²` edge produces `400 N/cm²` — more than double the lowest
     quasi-static hand/finger pressure limit (`190 N/cm²`). Gripper fingertips and exposed edges must be flat/rounded
     or padded (`≥ 0.5 cm²` contact area, no sharp edges or burrs).
  2. **E9 (head, face, and neck exclusion):** ISO/TS 15066 / ISO 10218-2:2025 **prohibit** collaborative contact with
     the skull, forehead, face, eyes, and front of neck (and at the `0047` ceiling `1.25 kg @ 0.25 m/s`, transient face
     impact reaches `67.6 N > 65 N`). Safety glasses must be **worn** (not merely "within reach") and head/face/neck
     must stay strictly outside the `E5` reach envelope whenever actuator power is on.
  3. **E3 / E4 / E8 (Dynamixel EEPROM mutability):** ROBOTIS `XM430-W350-T` EEPROM registers (`Velocity Limit` addr 44,
     `Current Limit` addr 38, `PWM Limit` addr 36, `Operating Mode` addr 11) lock only while `Torque Enable = 1`; there
     is no hardware write-protect jumper. Unconfigured at 12 V (`46 RPM`, `r = 0.38 m`), OpenManipulator-X tip speed can
     reach `1.83 m/s` (`297 N / 0.59 J` transient on a hand with a `0.5 kg` payload, above ISO/TS 15066's `280 N /
     0.49 J` limit). Backstops: keep hands out of reach during powered runs, restrict first sessions to foam blocks
     (`≤ 50 g`, where even unconfigured `1.83 m/s` stays at `246 N / 0.40 J`), limit bench supply current (E1), and
     read back servo EEPROM registers (M9) at session start. Also note: on `XM430-W350-T`, `Max/Min Position Limit`
     (addr 48/52) are **ignored** in Mode 5 (`Current-based Position Control`), so arm joints stay in Mode 3 (`Position
     Control`) with reduced `Velocity Limit` + `PWM Limit` + position limits, while the gripper uses Mode 5 (`Current
     Limit`) bounded by its mechanical end-stops.
  4. **E7 (Stop Category 0 hardware detail):** Per ISO 13850 Stop Category 0, the power cut must be a **latching**
     switch cutting the **12 V DC actuator rail directly** (not AC mains upstream of PSU bulk capacitors that keep
     servos powered for 1–2 seconds), and restoring power must not auto-restart motion.
- **Standards edition update:** ISO 10218-1:2025 and ISO 10218-2:2025 supersede the 2011 editions and absorb
  ISO/TS 15066:2016 into ISO 10218-2:2025 (Annex M biomechanical limits, Annex N PFL validation), while adding
  safety-related cybersecurity (protecting safety parameters against unauthorized modification — directly relevant to
  E8 and Dynamixel EEPROM read-back).

## 2. Biomechanical math (ISO/TS 15066 Annex A.3 / ISO 10218-2:2025 Annex M)

Using the ISO/TS 15066 inelastic mass-spring transient contact model:

- Reduced mass: `μ = (1 / m_H + 1 / m_R)^(-1)`, with effective robot mass `m_R = M / 2 + m_L` (Formula A.6).
- Transient contact energy and peak force: `E = 0.5 * μ * v²` and `F_tr = v * sqrt(k * μ)`.
- Published Table A.2 / A.3 reference parameters (confirm against licensed text):
  - **Hands & fingers:** `m_H = 0.6 kg`, `k = 75 N/mm` (`75,000 N/m`); quasi-static `F_max = 140 N`, `p_max = 190–300 N/cm²`
    (lowest: back of hand ND `190 N/cm²`, forefinger end joint ND `220 N/cm²`, forefinger pad D `300 N/cm²`); transient
    (`2×`): `F_max = 280 N`, `p_max = 380–600 N/cm²`, `E_max = 0.49 J` (Table A.4).
  - **Lower arm / wrist:** `m_H = 2.0 kg`, `k = 40 N/mm`; quasi-static `F_max = 160 N`, `p_max = 180–190 N/cm²`;
    transient (`2×`): `F_max = 320 N`.
  - **Face (masticatory) & skull / forehead:** `m_H = 4.4 kg`, `k = 75 N/mm` (face) / `150 N/mm` (skull); quasi-static
    `F_max = 65 N` (face) / `130 N` (skull), `p_max = 110–130 N/cm²`; **transient contact not permitted (no `2×`
    multiplier; contact must be engineered out)**.

### Transient impact checks

| Case | `m_R` (kg) | `v` (m/s) | Body region | `E` (J) | `F_tr` (N) | Limit (`F_tr` / `F_qs`) | Margin / verdict |
|---|---:|---:|---|---:|---:|---|---|
| 0047 ceiling (`M=1.5`, `m_L=0.5`) | 1.25 | 0.25 | Hands & fingers | 0.0127 | 43.6 | 280 N / 140 N | **PASS** (6.4× below tr, 38× below 0.49 J) |
| 0047 worst-case (`M + m_L`) | 2.00 | 0.25 | Hands & fingers | 0.0144 | 46.5 | 280 N / 140 N | **PASS** (6.0× below tr) |
| 0047 ceiling (`M=1.5`, `m_L=0.5`) | 1.25 | 0.25 | Lower arm / wrist | 0.0240 | 43.9 | 320 N / 160 N | **PASS** (7.3× below tr) |
| OpenManipulator-X + `0.5 kg` payload | 0.85 | 0.25 | Hands & fingers | 0.0110 | 40.6 | 280 N / 140 N | **PASS** (6.9× below tr) |
| OpenManipulator-X + foam block (`≤ 50 g`) | 0.40 | 0.25 | Hands & fingers | 0.0075 | 33.5 | 280 N / 140 N | **PASS** (8.4× below tr) |
| **Fault case:** OM-X unconfigured (`46 RPM`, `r=0.38 m`) + `0.5 kg` | 0.85 | 1.83 | Hands & fingers | **0.5896** | **297.4** | 280 N / 0.49 J | **FAIL** — motivates M9 read-back + foam-only |
| **Fault case:** OM-X unconfigured (`46 RPM`, `r=0.38 m`) + foam | 0.40 | 1.83 | Hands & fingers | 0.4021 | 245.6 | 280 N / 0.49 J | **PASS** (foam backstop holds) |
| 0047 ceiling (`M=1.5`, `m_L=0.5`) | 1.25 | 0.25 | Face (prohibited) | 0.0304 | **67.6** | 65 N (prohibited) | **FAIL** — motivates E9 head/face exclusion |

### Contact pressure check (E4 = 20 N quasi-static; 43.6 N transient at 0047 ceiling)

| Contact area `A` | Pressure at `20 N` (E4) | vs `190 N/cm²` hand qs | Pressure at `43.6 N` tr | vs `380 N/cm²` hand tr | Verdict |
|---|---:|---|---:|---|---|
| `0.05 cm²` (sharp `5 mm²` edge) | **400 N/cm²** | **FAIL (2.1× over)** | **872 N/cm²** | **FAIL (2.3× over)** | Sharp edges forbidden |
| `0.10 cm²` (`10 mm²` narrow edge) | **200 N/cm²** | **FAIL (above 190)** | **436 N/cm²** | **FAIL (above 380)** | Too narrow |
| `0.50 cm²` (`5 × 10 mm` flat/padded tip) | 40 N/cm² | **PASS (4.75× margin)** | 87 N/cm² | **PASS (4.4× margin)** | **Minimum required in E4 / M5** |
| `1.00 cm²` (`10 × 10 mm` flat/padded tip) | 20 N/cm² | **PASS (9.5× margin)** | 44 N/cm² | **PASS (8.7× margin)** | Recommended |

## 3. Limit-by-limit check (E1–E10)

| # | Proposed 0047 limit | Relevant standard & benchmark | Verdict | Action for safety case / measurement sheet |
|---|---|---|---|---|
| **E1** | `≤ 12 V DC`, current-limited bench supply at lowest workable current (or protected battery) | **IEC 62368-1 ES1:** `≤ 60 V DC` is safe-to-touch extra-low voltage. `12 V DC` is 5× below ES1. Current limit bounds simultaneous stall torque and heating across all 5 `XM430-W350-T` servos (`2.3 A` stall each at `12 V`). | **OK (no lowering)** | Keep `≤ 12 V DC`. Note in M2: verify bench supply enters constant-current (CC) limiting cleanly without over-voltage overshoot. |
| **E2** | Arm `≤ 1.5 kg` moving, payload `≤ 0.5 kg` (mobile `≤ 2 kg`) | **ISO 10218-1:2025 Class I:** `≤ 10 kg`. **ISO/TS 15066 Annex A.3:** at `0.25 m/s`, `m_R = 1.25 kg` yields `43.6 N` / `0.0127 J` on hands (6.4× below `280 N`). OpenManipulator-X assembled weight is `~0.70 kg`. | **OK (no lowering)** | Keep `≤ 1.5 kg` / `≤ 0.5 kg`. Keep foam-only (`≤ 50 g`) in section 7 first sessions as an explicit physical backstop against the unconfigured-speed fault case. |
| **E3** | `≤ 0.25 m/s` at the tool, configured in servos and measured | **ISO 10218-1:2011 / 2025:** reduced speed and Class I ceiling = `250 mm/s` (`0.25 m/s`). OpenManipulator-X (`r = 0.38 m`) needs `ω ≤ 0.658 rad/s` (`6.28 RPM`), i.e., `XM430` `Velocity Limit` (addr 44, `0.229 RPM/unit`) `≤ 27` for single-joint worst case (lower if multiple joints add; verify physically in M4). | **TIGHTEN ENFORCEMENT** | Keep `≤ 0.25 m/s` (`BENCH_MAX_SPEED_MPS = 0.25` unchanged). Document in safety case section 2 and M9 that `XM430` EEPROM is software-writable when Torque is off, so verify `Velocity Limit` (addr 44) at session start and keep hands outside reach during runs. |
| **E4** | `≤ 20 N` at the fingertips, measured with force gauge | **ISO/TS 15066 Table A.2 / ISO 10218-2:2025 Annex M:** hand/finger quasi-static force `140 N`, pressure `190–300 N/cm²`. **ISO 10218-1:2025 Class I:** `≤ 50 N`. Force `20 N` has 7× margin on force, **but fails pressure if contact area `< 0.11 cm²`**. Also `XM430` stall torque (`4.1 N·m`) requires `Current Limit` (addr 38) in Mode 5 (`Current-based Position Control`) on the gripper. | **TIGHTEN (ADD GEOMETRY + MODE)** | Keep `≤ 20 N`. Add to E4 and M5: flat/rounded or padded fingertip pads (`≥ 0.5 cm²` contact area, no sharp edges/burrs anywhere on arm or gripper), and record gripper `Operating Mode = 5` + `Current Limit` (addr 38) + `PWM Limit` (addr 36) in M9. |
| **E5** | Reach `≤ 0.5 m`; cannot reach past marked area or bench edge | **ISO/TS 15066 / ISO 10218-2:** workspace boundaries prevent unexpected contact and falling loads. OpenManipulator-X reach is `~0.38 m`. **Crucial `XM430` hardware note:** `Max/Min Position Limit` (addr 48/52) are **ignored** in Mode 5 (`Current-based Position Control`) and only active in Mode 3 (`Position Control`). | **TIGHTEN M9 NOTE** | Keep `≤ 0.5 m` (`BENCH_MAX_REACH_M = 0.50` unchanged). Require arm joints in Mode 3 (`Position Control`) so EEPROM `Max/Min Position Limit` (addr 48/52) are enforced, and verify base clamping + reach envelope in M6. |
| **E6** | Desktop arms only; no humanoids, legged robots, drones, or tools (blades, heat, lasers, needles) | **ISO/TS 15066 & ISO 12100:** eliminates sharp/thermal/cutting/radiation tooling hazards and toppling hazards not bounded by low-energy limits. | **OK** | Keep unchanged. |
| **E7** | Hardware switch cutting actuator power, independent of software, within reach, tested every session | **ISO 13850 & ISO 10218-1 (Stop Category 0):** immediate removal of actuator power via a latching, manually resettable device that overrides all software and cannot auto-restart on reset. Cutting AC mains upstream of a bench PSU leaves bulk capacitors powering 12 V servos for 1–2 s. | **TIGHTEN SPEC** | Specify in E7 and M7: **latching** hardware switch cutting the **12 V DC actuator rail directly** (between bench supply and robot/U2D2 power hub), clearly marked and unobstructed within operator reach; verify immediate limp stop and no auto-restart in M7. |
| **E8** | Wireless off; wired USB (U2D2) or isolated Ethernet; firmware recorded | **ISO 10218-1:2025 / ISO 10218-2:2025 cybersecurity:** safety-related parameters and control links must be protected against unauthorized modification or remote access. OpenManipulator-X uses wired USB-to-TTL (U2D2) with no onboard radio, but host software can rewrite servo EEPROM if compromised. | **TIGHTEN PROCEDURE** | Keep wireless off and wired isolated link (M8). Add session-start servo EEPROM read-back check (M9) against the commissioned control-table dump so unauthorized or accidental parameter drift is detected before motion. |
| **E9** | Operator present; safety glasses within reach | **ISO/TS 15066 Clause 5.5.5 / Table A.2 (ISO 10218-2:2025 Annex M):** contact with skull, forehead, face, eyes, and front of neck is **prohibited** for PFL (no transient multiplier; even `0.25 m/s` at `0047` ceiling exceeds `65 N` face limit). "Within reach" is too weak. | **TIGHTEN (REQUIRED)** | Change E9 to: operator **wears** safety glasses while within reach, and keeps **head, face, and neck strictly outside the E5 reach envelope** whenever actuator power is on (no leaning over the arm during runs). |
| **E10** | Bench supply preferred; if battery used: fire-safe bag, never unattended, removed when idle | **UL 2054 / UN 38.3 / NFPA Li-ion bench practice:** mains bench supply eliminates LiPo thermal-runaway risk entirely. | **OK** | Keep bench supply strongly preferred (OpenManipulator-X ships with a 12 V bench supply; avoid LiPo entirely in the bench pilot). |

## 4. Owner confirmation checklist (before signing `bench-safety-case.md` section 6)

1. Confirm the highlighted biomechanical limits (`140 N` / `190–300 N/cm²` hand/finger quasi-static, `2×` transient,
   `0.49 J` energy, head/face/neck exclusion) against ISO/TS 15066:2016 Table A.2–A.4 or ISO 10218-2:2025 Annex M, and
   `250 mm/s` reduced speed / Class I limits (`10 kg`, `50 N`, `250 mm/s`) against ISO 10218-1:2025.
2. Confirm acceptance of the four tightened conditions added to [bench-safety-case.md](bench-safety-case.md) and
   [measurement-sheet-template.md](measurement-sheet-template.md) (E4 fingertip contact area `≥ 0.5 cm²` / no sharp
   edges; E9 safety glasses worn + head/face/neck exclusion; E3/E4/E8 EEPROM read-back + arm Mode 3 / gripper Mode 5 +
   foam-only first sessions; E7 latching switch on the 12 V DC rail).
3. Complete hardware commissioning and sign the unit's measurement sheet (M1–M10 + photos + EEPROM control-table dump).
4. Fill in and sign section 6 of [bench-safety-case.md](bench-safety-case.md). Physical mode (`A731`) remains disabled
   until step 4 of decision 0047 is explicitly approved and executed.
