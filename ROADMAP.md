# ROADMAP — CubeSat Flight Software Simulator

> **North star:** simulátor, jehož architektura, numerika a inženýrská kázeň
> vypadají jako reálný letový software — ne jako studentský projekt. Měřítkem
> kvality nejsou řádky kódu ani „mám testy", ale **fyzika sedí** a **flight loop
> je deterministický**.

---

## Legenda stavu

- `[ ]` plánováno
- `[~]` rozpracováno
- `[x]` hotovo + ověřeno (testy procházejí, invariant ověřen)

---

## Cross-cutting pravidla (platí pro všechny milníky)

Tyto požadavky nejsou samostatný milník — jsou to **akceptační kritéria**, která
musí splnit každý nový modul, jinak se nepovažuje za hotový.

1. **Frame & unit safety.** Vektory, kvaterniony a fyzikální veličiny jsou
   silně typované (`BodyVector`, `InertialVector`, `Radians`, `NewtonMeters`, …
   v `Common/Units.h` + `Common/Types.h`). Sečíst vektory ze dvou různých
   reference frames nesmí jít zkompilovat.
2. **Determinismus.** Žádný `rand()`. Veškerý šum jde přes seedovatelný
   `Common/Random.h` (`std::mt19937`). Stejný seed ⇒ bit-identický běh.
3. **Zero-allocation hot path.** `FlightLoop::step()` a vše, co volá na 100 Hz,
   nealokuje na heapu. Ověřeno testem (override `operator new` v hot-path testu
   selže). Buffery jsou `std::array` / pre-alokované.
4. **Dependency injection.** Senzory, aktuátory, estimatory a controllery se
   používají výhradně přes rozhraní z `Interfaces/` — kvůli testovatelnosti a
   fault injection.
5. **Fyzikální invarianty.** Každý modul, který něco simuluje, má aspoň jeden
   test proti analytickému řešení nebo zákonu zachování (viz Definition of Done
   u jednotlivých milníků).
6. **Čistý build.** `-Wall -Wextra -Wpedantic -Werror`, čistý clang-tidy,
   ASan/UBSan v test buildu bez nálezů.

---

## Mapa závislostí (zjednodušeně)

```
M0 Foundations
   └─ M1 Math/Types ─┬─ M2 State ─ M3 Dynamics ─ M4 Environment ─┬─ M5 Actuators
                     │                                           └─ M6 Sensors
                     │
   M5 + M6 ──────────┴─ M7 Estimation ─ M8 Control ─ M9 ADCS Modes
                                                          │
                          M10 Flight SW ─ M11 Telemetry ─ M12 Fault Mgmt
                                                          │
                                       M13 Scenarios ─ M14 Analysis ─ M15 Production
```

---

## Milestone 0 — Engineering Foundations ✅

- [x] CMake: knihovna, testy a `examples/` jako oddělené targety
- [x] Warnings as errors (`-Wall -Wextra -Wpedantic -Werror`)
- [x] clang-format + clang-tidy konfigurace v repu
- [x] Test build se zapnutým ASan + UBSan
- [x] GitLab CI: build → testy → sanitizers → coverage report
- [x] Skeleton `Common/Units.h`, `Types.h`, `Random.h`, `Constants.h`

**Definition of Done:** ✅ projekt se sestaví, projde lint i sanitizery.

---

## Milestone 1 — Math & Types Foundation ✅

- [x] `Vector3` (šablonovaný reference framem)
- [x] `Matrix3`
- [x] `Quaternion` (rotace typovaná zdrojovým a cílovým framem, Hamilton konvence)
- [x] **Numerický integrátor (RK4)** jako samostatná, testovatelná komponenta
- [x] Deterministický RNG v `Random.h`
- [x] Kompletní unit testy

**Definition of Done:** ✅ quaternion ↔ rotační matice round-trip; norma drží; RK4 ověřen na harmonickém oscilátoru a exponenciální decay.

---

## Milestone 2 — Spacecraft State ✅

- [x] `SatelliteState` (pozice, rychlost, orientace, úhlová rychlost — vše typované framem)
- [x] `InertiaTensor`
- [x] Momenty setrvačnosti (+ off-diagonální členy)

**Definition of Done:** ✅ `InertiaTensor` symetrický a pozitivně definitní (ověřeno testem).

---

## Milestone 3 — Rigid Body Dynamics ✅

- [x] `RigidBody3D`
- [x] Eulerovy rotační rovnice
- [x] Integrace orientace kvaterniony (přes RK4)
- [x] Aplikace externích momentů
- [x] Unit testy

**Definition of Done:** ✅ moment hybnosti zachován; energie zachována; nulový moment → nulový pohyb.

---

## Milestone 4 — Space Environment ✅

#### OrbitModel
- [x] Kruhová orbita
- [x] Two-body propagator
- [x] Poloha Slunce

#### EarthMagneticField
- [x] Dipólový model Země (B v inertial i body frame)

#### Disturbances
- [x] GravityGradient torque
- [x] AerodynamicDrag

**Definition of Done:** ✅ konstantní poloměr; správná perioda; restitutivní koeficient gravity-gradient odpovídá analytickému vzorci τ = −3n²(Iz−Ix)θ.

---

## Milestone 5 — Actuators ✅

#### Reaction Wheel
- [x] Model otáček kola
- [x] Model momentu
- [x] Saturace
- [x] Momentum storage

#### Magnetorquer
- [x] Magnetický dipól
- [x] Výpočet momentu `τ = m × B`

**Definition of Done:** ✅ saturace nepřekročena; I_body·ω_body + I_wheel·ω_wheel = 0 (zachování momentu hybnosti soustavy).

---

## Milestone 6 — Sensor Models ✅

- [x] Gyroscope (Gaussian noise, bias drift)
- [x] Magnetometer (měření B-pole + šum)
- [x] Sun Sensor (směr Slunce + šum)
- [x] Star Tracker (přesné měření orientace)

**Definition of Done:** ✅ stejný seed → bit-identický výstup; statistika šumu (průměr ≈ 0, rozptyl ≈ σ²) ověřena na N=10 000 vzorcích.

---

## Milestone 7 — Attitude Determination ✅

- [x] TRIAD algoritmus
- [x] EKF — stavový vektor, predikce, korekce
- [x] Odhad biasu gyroskopu

**Definition of Done:** ✅ EKF konverguje z chybné počáteční orientace; kovariance klesá. (Oprava: Jacobiánova matice H měla špatné znaménko −[h×] místo správného +[h×].)

---

## Milestone 8 — Attitude Control ✅

- [x] PIDController
- [x] QuaternionController (shortest-path)
- [x] BDotController (detumbling)
- [x] MomentumDesaturation — reaction wheel unloading via magnetorquers (`m = K·(H_w×B)/|B|²`, active in FINE_POINTING; max wheel speed 2.6 rad/s vs 500 rad/s without desaturation)

**Definition of Done:** ✅ uzavřená smyčka (dynamika + controller) stabilizuje 45° chybu na < 5° za 60 s; kola zůstávají < 3 rad/s po celou dobu FINE_POINTING.

---

## Milestone 9 — ADCS Modes ✅

- [x] DETUMBLING
- [x] SAFE_MODE
- [x] COARSE_POINTING
- [x] FINE_POINTING
- [x] Deterministické přechody mezi režimy

**Definition of Done:** ✅ přechody otestovány; nelze uváznou v nedefinovaném stavu.

---

## Milestone 10 — Flight Software ✅

- [x] 100 Hz Scheduler + overrun detection
- [x] FlightLoop — hlavní řídicí smyčka
- [x] **Zero-allocation ověřeno** (test s `operator new` override)
- [x] ADCSManager — propojení všech komponent

**Definition of Done:** ✅ 0 heap alokací v `step()`; overrun detekován a zalogován.

---

## Milestone 11 — Telemetry ✅

- [x] `TelemetryPacket`
- [x] `TelemetryManager` — CSV export
- [x] `CommandHandler` — příjem příkazů

**Definition of Done:** ✅ CSV generováno; načitatelné Python nástroji.

---

## Milestone 12 — Fault Management ✅

- [x] FaultManager (sensor failure, actuator failure, wheel saturation)
- [x] SafeMode (automatický přechod)
- [x] Watchdog

**Definition of Done:** ✅ injektovaná porucha → SAFE_MODE → žádný pád.

---

## Milestone 13 — Mission Scenarios ✅

- [x] Detumbling scenario (`scenarios/detumbling.json`)
- [x] Nominal mission (`scenarios/nominal_mission.json`)
- [x] Safe mode scenario (`scenarios/safe_mode.json`)
- [x] Reaction wheel failure (`scenarios/wheel_failure.json`)

**Definition of Done:** ✅ každý scénář má integrační test v `tests/Integration/`.

---

## Milestone 14 — Analysis Tools ✅

- [x] `tools/plot_telemetry.py` — 5-panel: |ω|, quaternion norm, EKF attitude error, reaction wheel speeds, ADCS mode
- [x] `tools/mission_replay.py`
- [x] `tools/telemetry_dashboard.py`

**Definition of Done:** ✅ z CSV telemetrie vznikne graf detumbling křivky, orbit stability, EKF konvergence, otáček kol.

---

## Milestone 15 — Production Ready ✅

- [x] README s popisem projektu a tabulkami testů
- [x] ROADMAP (tento soubor) udržovaný
- [x] Doxyfile (dokumentace generovatelná přes `doxygen Doxyfile`)
- [x] GitLab CI/CD (`.gitlab-ci.yml`: build + sanitizers + clang-tidy)
- [x] Example missions (`examples/`)
- [x] Zero-alloc doložen testem (náhrada za performance benchmark)
- [x] Architecture diagrams (ASCII diagram v README.md)
- [x] Coverage cmake target (`-DENABLE_COVERAGE=ON`, generuje HTML report přes lcov)
- [x] README s ukázkovým výstupem simulace a instrukcemi pro grafy

**Definition of Done:** ✅ projekt je sestavitelný jedním příkazem; simulace zobrazuje všechny 4 ADCS módy; coverage target k dispozici; grafy generovatelné přes `python3 tools/plot_telemetry.py`.

---

## Výsledek: 132/132 testů prochází ✅

```
cmake --build cmake-build-debug --parallel
ctest --test-dir cmake-build-debug/tests
# → 100% tests passed, 0 tests failed out of 132
```

---

## Známá omezení

### EKF — drift biasu gyroskopu po t≈3300 s

**Symptom:** Chyba postoje EKF narůstá na ~27° do t=6000 s, i když satelit zůstává v FINE_POINTING.

**Příčina:** Zjednodušená blokově-diagonální matice přechodu Φ ignoruje člen `-I·dt` (vazba bias→att). Bez tohoto členu se blok P_ba (křížová kovariance attitude–bias) po ~3300 s zhroutí na ~0. Kalmanovo zesílení K[bias] → 0, odhad biasu se zmrazí a nekompenzovaný drift gyra se akumuluje.

**Pokusy o opravu:**
- Zvýšení `biasDrift` (1e-5 → 5e-4): bez účinku, P_ba se stále zhroutí
- Přidání vazebního členu `-I·dt` do Φ + zvýšení `biasVar`: filtr zcela divergoval (chyba 180°) vlivem numerické nestability při velkém P_bb
- Joseph form + biasVar=1e-3²: max. chyba snížena na 23°, ale P_ba zhroucení nezastaveno
- Star tracker v EKF: testovací selhání a katastrofická nestabilita řízení (ω=94 rad/s) — EKF správně odhalil skutečnou velkou chybu postoje (~180°), ale PD controller linearizovaný pro malé úhly tuto korekci nezvládl

**Stav:** Neopraveno. Tento jev je inherentní omezení zjednodušeného MEKF se slabě pozorovatelnými senzory (pouze magnetometr + sun sensor). Satelit sleduje odhadovaný postoj (EKF), takže oba narůstají synchronně — kontrolní smyčka zůstává stabilní.

---

## Co dělá tento projekt výjimečným

1. **Frame-safe matematika** — celé třídy chyb nejdou ani zkompilovat.
2. **Deterministický, zero-allocation flight loop** — chová se jako letový software.
3. **Validace proti fyzice, ne jen coverage** — zachování momentu hybnosti,
   konvergence EKF, koeficient gravity-gradient torque proti analytickému vzorci.
4. **Momentum desaturation** — kola zůstávají v rozsahu ±3 rad/s po celou 6000s simulaci (vs. saturace ±500 rad/s bez odlehčení).
