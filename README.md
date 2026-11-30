# 1U CubeSat Mission Analysis (Python)

This package analyses a full mission for a 1U CubeSat in a 420 km, 51.6° orbit. It covers:
- **Orbit:** J2 + drag propagation and orbital lifetime.
- **Operations:** ground-station passes and the data volume they allow.
- **Environment:** eclipses and the beta angle over a year.
- **System budgets:** power, link and mass.

One command produces a summary report with tables and figures.

```
 config.json ──► run_analysis.py ──► results/summary.md   (all numbers, budget tables)
                       │             results/passes.csv   (every pass: AOS, LOS, max elevation)
                       ▼             results/*.png        (ground track, elevation, beta/eclipse,
                mission/ package                           power, power over year, lifetime, link margin)
  orbit · frames · environment · passes · power · link
```

It needs only Python 3.9+, NumPy and Matplotlib. A full run takes about 10 seconds.

---

## 1. Run it

```bash
cd CubeSatMissionAnalysis
python3 tests/test_mission.py      # 10 verification tests, all should PASS
python3 run_analysis.py            # writes results/
```
Open `results/summary.md` (any Markdown viewer, or VS Code) and the PNG figures. To study a different design, edit `config.json` and run it again.

---

## 2. Folder structure

```
CubeSatMissionAnalysis/
├── config.json            mission definition (orbit, spacecraft, station, power, links, mass)
├── run_analysis.py        runs every analysis step and writes the report
├── mission/
│   ├── constants.py       Earth, Sun and physical constants
│   ├── frames.py          Julian date, GMST, ECI↔ECEF, geodetic, azimuth/elevation/range
│   ├── environment.py     atmosphere density, Sun vector, Earth shadow, beta angle
│   ├── orbit.py           elements→state, RK4 propagation with J2 + drag, lifetime model
│   ├── passes.py          pass detection, AOS/LOS interpolation, slant range
│   ├── power.py           solar generation (nadir/tumbling), loads, battery state of charge
│   └── link.py            link budget (EIRP, path loss, C/N0, Eb/N0, margin)
├── tests/test_mission.py  verification against analytic results
└── results/               output (regenerated on every run)
```

---

## 3. Methods

### 3.1 Orbit propagation (`orbit.py`)
The orbit is integrated with Cowell's method in the ECI frame, using fixed-step RK4 (10 s by default):

```
r'' = −μ r/|r|³ + a_J2 + a_drag

a_J2   = −(3/2) J2 μ R² / r⁵ · [x(1−5z²/r²), y(1−5z²/r²), z(3−5z²/r²)]
a_drag = −½ ρ(h) (Cd A/m) |v_rel| v_rel,     v_rel = v − ω_E × r
```

- **J2** makes the orbit plane precess: RAAN drifts by about −5 °/day at 51.6°, which slowly changes the Sun geometry over the year.
- **Drag** uses an exponential atmosphere (Vallado, Table 8-4).
- **Altitude:** the instantaneous radius oscillates by several km within each orbit because of J2, so altitude change is measured with **orbit-averaged** radii.

### 3.2 Orbital lifetime (`orbit.py`)
For a near-circular orbit, averaging drag over one revolution gives:
```
da/dt = −ρ(h) · (Cd A / m) · √(μ a)
```
This is integrated until the altitude falls to 120 km.

**Solar activity:** it changes thermospheric density by roughly an order of magnitude over the solar cycle. The model therefore runs three density cases (×0.5, ×1, ×3). Treat them as a sensitivity band, not a forecast. For a precise forecast use a NRLMSISE-00/JB2008 model with solar-flux predictions, e.g. ESA DRAMA/OSCAR or NASA DAS.

### 3.3 Frames and ground-station passes (`frames.py`, `passes.py`)
- **ECI → ECEF:** rotate by the Greenwich mean sidereal angle (IAU-82).
- **ECEF → geodetic:** WGS-84 ellipsoid, Bowring iteration.
- **Elevation and azimuth:** computed in the station's East-North-Up frame.
- **A pass** is any interval with elevation above the minimum (10° by default).
  - AOS and LOS are interpolated between time samples.
  - The peak elevation is refined with a parabola through the three highest samples.

**Data volume per day:**
```
Data/day = contact time/day × bit rate × protocol efficiency
```

**Slant range at elevation ε** (this sets the worst-case link distance):
```
d(ε) = √((R+h)² − (R cos ε)²) − R sin ε
```

### 3.4 Eclipses and beta angle (`environment.py`)
- **Numerical eclipses:** a cylindrical Earth-shadow model applied along the propagated orbit.
- **Beta angle:** the angle between the Sun direction and the orbit plane, β = asin(ŝ · ĥ).
- **Over a year:** the RAAN drifts with J2 and the Sun moves along the ecliptic, so β cycles. For a circular orbit, the analytic eclipse fraction is:
```
f_ecl = (1/π) · acos( √(h² + 2Rh) / ((R+h) cos β) )     for |β| < asin(R/(R+h)), otherwise 0
```
The longest eclipses occur at β = 0: about 36 min out of 93 at 420 km.

### 3.5 Power (`power.py`)
Each face with cells produces:
```
P_face = S · η · A_cells · packing · (1 − degradation) · η_MPPT · max(0, n̂ · ŝ)
```
in sunlight, and zero in eclipse. S = 1361 W/m², corrected for the Earth–Sun distance.

**Attitude modes:**
- **`nadir`:** +Z points to nadir and +X along the velocity (LVLH frame). The face normals are computed in ECI at every step.
- **`tumbling`:** a random attitude. For any convex body the mean projected area is (total area)/4.

**What the code computes:**
- **Loads:** continuous loads × duty cycle, plus the transmitter during every pass.
- **Battery:** state of charge is integrated with charge and discharge efficiencies, giving the maximum depth of discharge.
- **Worst-case season:** one orbit is recomputed every 2 days through the year (with the J2-drifted RAAN and that day's Sun), giving the minimum orbit-average generation.

### 3.6 Link budget (`link.py`)
```
EIRP  = P_tx + G_tx − L_line,tx
FSPL  = 20 log10(4π d f / c)
C/N0  = EIRP − FSPL − L_atm − L_pol − L_point + G_rx − L_line,rx − 10 log10(k T_sys)
Eb/N0 = C/N0 − 10 log10(R_b)
Margin = Eb/N0 − (Eb/N0)_req − L_impl          (aim for ≥ 3 dB at the minimum elevation)
```
The default required Eb/N0 is 9.6 dB: BPSK, coherent detection, BER 10⁻⁵. Change it to match your radio's modulation and coding.

### 3.7 Mass budget
Each item gets a design-maturity margin:
- **5 %** for off-the-shelf parts;
- **10 %** for modified parts;
- **20 %** for new designs.

The total is compared with the deployer limit. The default is 2.00 kg for a 1U, per CubeSat Design Specification Rev. 14; check your deployer's own limit.

---

## 4. Default results (`config.json` as supplied)

| Topic | Result |
|---|---|
| Period, RAAN drift | 92.97 min, −4.95 °/day |
| Drag decay at 420 km | about 200 m/day |
| Passes over Indore (≥10°) | ~2.9 per day, mean 5.4 min, ~15.5 min contact per day |
| Downlink capacity (UHF 9600 bit/s) | ~0.78 MB/day against 0.5 MB/day generated |
| Eclipse | 0 – 38.8 % of the orbit over the year (longest 36 min) |
| Power (nadir, 5 faces × 2 cells) | 1.42 – 2.52 W orbit average against a 1.28 W load; battery DoD ~11 % |
| Lifetime from 420 km | ~0.25 – 1.5 years depending on solar activity (≪ 25-year guideline) |
| Link margins at 10° elevation | downlink ~7.7 dB, uplink ~37 dB |
| Mass | 1.13 kg with maturity margins → 43 % system margin to 2.0 kg |

**Placeholder inputs:** the loads, cell layout, radio parameters and component masses are typical 1U values. Replace them with your real components; the analysis updates automatically.

---

## 5. Configuration reference (`config.json`)

| Section | Key points |
|---|---|
| `mission` | epoch (UTC), analysis length in days, time step |
| `orbit` | altitude, eccentricity, inclination, RAAN, argument of perigee, true anomaly |
| `spacecraft` | mass, drag area (0.01 m² for a 1U face-on; ~0.015 m² tumbling average), Cd (~2.2) |
| `lifetime` | re-entry altitude, density scale cases, guideline in years |
| `ground_station` | latitude, longitude, altitude, minimum elevation |
| `power` | attitude mode, active cell area per face, efficiencies, loads, transmitter power, battery |
| `links` | any number of links: frequency, Tx power, gains, losses, noise temperature, data rate, required Eb/N0 |
| `data` | data generated per day, protocol efficiency |
| `mass_budget` | items with maturity margins, limit, system margin target |

---

## 6. Trade studies to try (and what to look for)

1. **Ground station latitude:** move it to a high-latitude station, such as Svalbard (78°N). It never sees a 51.6° orbit at 10° elevation, so this shows why station choice depends on inclination.
2. **Attitude:** switch `power.attitude` to `tumbling`, as during detumbling. Generation drops; check whether the load can still be supported before the ADCS has stabilised the spacecraft.
3. **Data rate:** raise the UHF rate to 19200 bit/s, or add an S-band link (e.g. 2.4 GHz, 1 Mbit/s, 2 W, patch antenna, 3 m dish). Watch the margin fall as the data volume rises.
4. **Altitude:** compare 400 km and 550 km. Higher orbits give more contact time and longer life, but approach the 25-year limit.
5. **Battery size:** at what capacity does the depth of discharge exceed 30 % at β = 0?

---

## 7. Troubleshooting

| Symptom | Cause / fix |
|---|---|
| `ModuleNotFoundError: mission` | run from the project folder (`cd CubeSatMissionAnalysis`) |
| No passes found | check station latitude/longitude signs (east and north positive) and the minimum elevation |
| Power budget negative | check `cell_area_per_face_m2` (m², not cm²) and the face names (`+X … -Z`) |
| Link margin oddly high or low | check units: frequency in Hz, power in W, rate in bit/s |
| Slow run | raise `time_step_s` (20–30 s is still accurate for passes) or shorten `analysis_days` |

---

## 8. CV line

*Built a Python mission-analysis tool for a 1U CubeSat (420 km, 51.6°):*
- *J2 + drag orbit propagation and lifetime;*
- *ground-station pass prediction and data budget;*
- *beta-angle and eclipse analysis over a year;*
- *power, UHF/VHF link and mass budgets;*
- *verified against 10 analytic test cases.*
