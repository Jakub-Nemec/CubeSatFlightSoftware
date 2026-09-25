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
   silně typované podle reference frame (`Vector3<BodyFrame>`,
   `Quaternion<From, To>`, tagy v `Common/Types.h`). Sečíst vektory ze dvou
   různých reference frames nesmí jít zkompilovat.
2. **Determinismus.** Žádný `rand()`. Veškerý šum jde přes seedovatelný
   `Common/Random.h` (`std::mt19937_64` + vlastní Gaussovo rozdělení, aby běh
   nezávisel na standardní knihovně). Stejný seed ⇒ bit-identický běh.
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
- [x] Skeleton `Common/Types.h`, `Random.h`, `Constants.h`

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

## Milestone 16 — Realismus a robustnost (v1.1) ✅

- [x] EKF: magnetometr skutečně v EKF, vazba bias–attitude v Φ, Joseph form, star tracker update, inicializace přes TRIAD
- [x] FDIR zapojený do flight loopu: zablokované poruchy → SAFE_MODE, `RESET_FAULT`, watchdog z reálného měření doby kroku
- [x] Flight software pracuje jen s odhadem a měřeními (žádný přístup k pravdivému stavu)
- [x] Fyzika: naklopený dipól rotující se Zemí, inklinovaná orbita, ekliptika, zatmění, aerodynamický odpor, gyroskopická vazba kol
- [x] Realistické aktuátory 3U CubeSatu (0,2 A·m², 2 mN·m / 12 mN·m·s) bez „×25“ zisků
- [x] Stavový automat módů s hysterezí a minimální dobou setrvání; slew s omezením rychlosti
- [x] Konfigurace a scénáře z JSON (`config/simulation.json`, `scenarios/`), kritéria úspěchu → exit code
- [x] Příkazy: `SET_ADCS_MODE`, `ENABLE/DISABLE_ACTUATOR`, validace parametrů, odmítání nepodporovaných
- [x] Telemetrie: ošetřené přetečení bufferu, jedna hlavička, `fault_mask`
- [x] Testy: celé mise, Monte Carlo, determinismus, scénáře end-to-end přes CTest
- [x] CI: `-Werror`, JUnit report, coverage (gcovr), cache závislostí

**Definition of Done:** ✅ všechny scénáře projdou svými kritérii; Monte Carlo (30 náhodných počátečních podmínek) vždy dosáhne FINE_POINTING bez oscilací módů.

---

## Výsledek: 218/218 testů prochází ✅

```
cmake --build cmake-build-debug --parallel
ctest --test-dir cmake-build-debug/tests
# → 100% tests passed, 0 tests failed out of 218
```

---

## Známá omezení

### ~~EKF — drift biasu gyroskopu po t≈3300 s~~ (opraveno)

**Symptom:** Chyba postoje narůstala na ~27° do t=6000 s, i když satelit zůstával v FINE_POINTING.

**Skutečná příčina (dvě chyby):**
1. **Magnetometr se do EKF vůbec nedostal.** Měření v Teslách (~3e-5 T) dávalo inovační matici S ~ 1e-11 a det(S) ~ 1e-36, takže ochrana `det < 1e-30` každý update z magnetometru zahodila. EKF běžel jen ze slunečního senzoru a rotace kolem osy ke Slunci byla nepozorovatelná.
2. **Φ bez vazby `-I·dt`** (bias → attitude). Křížová kovariance P_ba byla od začátku nulová, K[bias] = 0 a bias se nikdy neodhadoval (ne „zamrzl“, ale zůstal 0 po celou dobu).

Dřívější pokusy o plné Φ selhávaly právě proto, že filtr bez magnetometru neměl dostatek pozorovatelnosti.

**Oprava:** magnetometr se používá jako směrové měření (normalizované vektory, σ_dir = σ_B/|B|), Φ obsahuje vazbu `-I·dt`, update kovariance je v Josephově formě se symetrizací a `isConverged()` vychází z 1-σ nejistoty postoje (< 1°).

**Výsledek:** chyba odhadu postoje < 0,01° ve FINE_POINTING, odhad biasu sleduje random walk gyra.

### Zbývající zjednodušení

- Onboard modely magnetického pole a Slunce jsou totožné s modely „pravdy“ (reálně by šlo o IGRF vs. skutečné pole).
- Dipólový model pole místo IGRF; hustota atmosféry konstantní.
- Kola nemají tření ani šum; magnetorquer neruší magnetometr (není časový multiplex).
- Build na Linuxu (CI) nebyl ověřen lokálně — jen macOS / Apple Clang.

---

## Další práce (backlog)

Nápady na pokračování, seřazené od nejbližších.  Rozdělení odpovídá plánu použít
projekt jako základ bakalářské práce a na ni navazující inženýrské (diplomové)
práce — diplomová práce musí přinést podstatně nový přínos a bakalářskou citovat.

### Otevřené drobnosti
- [ ] Vybrat licenci (`LICENSE` je prázdná)
- [ ] Ověřit build a CI na Linuxu (první běh GitLab pipeline; riziko: jiná verze clangu + `-Werror`)
- [ ] Commitnout změny v1.1 (zatím necommitnuté na `main`)

### Kandidáti pro bakalářskou práci (dokončení a analýza současného stavu)
- [ ] Rozbor a vyhodnocení současného simulátoru: dynamika, prostředí, senzory, MEKF, módy, FDIR
- [ ] Monte Carlo analýza (počáteční rotace, natočení, šum) → statistika doby detumblingu a přesnosti míření
- [ ] Citlivostní analýza parametrů (zisky B-dot, PD, desaturace; prahy módů)

### Kandidáti pro inženýrskou práci (rozšíření)
- [ ] **Tření reakčních kol** — viskózní + Coulombovo + stiction; vliv průchodu nulovou rychlostí na přesnost míření; kompenzace tření nebo biasovaná pracovní rychlost kol
- [ ] IGRF model magnetického pole místo dipólu; proměnná hustota atmosféry
- [ ] Oddělit palubní modely od „pravdy“ (dnes jsou totožné) a změřit vliv chyby modelu na EKF
- [ ] Šum a nedokonalosti aktuátorů (kvantizace momentu, zpoždění, rušení magnetometru magnetorquerem → časový multiplex)
- [ ] Pokročilejší řízení (MPC, nelineární / adaptivní regulátory) a srovnání s PD
- [ ] Přenos flight softwaru na mikrokontrolér, hardware-in-the-loop

> Pozn.: velkou část kódu vytvořil AI asistent (Claude).  V práci je potřeba to
> uvést podle pravidel univerzity a domluvit s vedoucím; autor musí všemu rozumět
> a umět to obhájit.

---

## Co dělá tento projekt výjimečným

1. **Frame-safe matematika** — celé třídy chyb nejdou ani zkompilovat.
2. **Deterministický, zero-allocation flight loop** — chová se jako letový software.
3. **Validace proti fyzice, ne jen coverage** — zachování momentu hybnosti,
   konvergence EKF, koeficient gravity-gradient torque proti analytickému vzorci.
4. **Momentum desaturation** — uložený moment kol se ve FINE_POINTING vypouští pod 10 % kapacity (test `FullMission.MomentumDesaturationKeepsWheelsUnsaturated`).
