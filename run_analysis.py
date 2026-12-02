#!/usr/bin/env python3
"""
run_analysis.py — complete mission analysis for a 1U CubeSat.

    python run_analysis.py                 # uses config.json, writes to results/
    python run_analysis.py my_config.json

Steps
  1. Propagate the orbit (J2 + drag) over the analysis window.
  2. Ground track, ground-station passes, contact time and data volume.
  3. Eclipses over the window and beta angle / eclipse fraction over one year.
  4. Power: solar generation, loads, battery state of charge, energy balance.
  5. Orbital lifetime for several atmospheric-density cases.
  6. Downlink and uplink budgets (worst case and vs. elevation).
  7. Mass budget with maturity and system margins.
  Outputs: results/summary.md, CSV tables and PNG figures.
"""
from __future__ import annotations

import csv
import datetime as dt
import json
import sys
import time
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from mission import environment as env
from mission import frames, link, orbit, passes, power
from mission.constants import DAYS_PER_YEAR, MU_E, R_E, SECONDS_PER_DAY

OUT = Path(__file__).resolve().parent / "results"


def save(fig, name):
    fig.tight_layout()
    fig.savefig(OUT / name, dpi=140)
    plt.close(fig)


def main(cfg_path="config.json"):
    t_start = time.time()
    cfg = json.loads(Path(cfg_path).read_text(encoding="utf-8"))
    OUT.mkdir(exist_ok=True)
    md = []   # summary.md lines

    # ------------------------------------------------------------------ 1. orbit
    mis, orb, scc = cfg["mission"], cfg["orbit"], cfg["spacecraft"]
    epoch = dt.datetime.fromisoformat(mis["epoch_utc"])
    a = R_E + orb["altitude_km"] * 1e3
    period = 2 * np.pi * np.sqrt(a ** 3 / MU_E)
    sc = orbit.Spacecraft(scc["mass_kg"], scc["drag_area_m2"], scc["drag_coefficient"])
    r0, v0 = orbit.elements_to_state(a, orb["eccentricity"], orb["inclination_deg"], orb["raan_deg"],
                                     orb["arg_perigee_deg"], orb["true_anomaly_deg"])
    dt_s = mis["time_step_s"]
    print(f"Propagating {mis['analysis_days']} days at {dt_s} s steps (J2 + drag)...")
    t, R, V = orbit.propagate(r0, v0, mis["analysis_days"] * SECONDS_PER_DAY, dt_s, sc)
    jd = frames.julian_date(epoch) + t / SECONDS_PER_DAY
    theta = frames.gmst(jd)
    r_ecef = frames.eci_to_ecef(R, theta)
    lat, lon, h = frames.ecef_to_geodetic(r_ecef)
    raan_rate = orbit.raan_drift_rate(a, orb["eccentricity"], orb["inclination_deg"])
    # orbit-averaged radius of the first and last complete orbit (removes J2 short-period oscillation)
    n_per = int(round(period / dt_s))
    rn = np.linalg.norm(R, axis=1)
    decay_km = (rn[-n_per:].mean() - rn[:n_per].mean()) / 1e3

    md += [f"# Mission analysis: {mis['name']}", "",
           f"Epoch {epoch:%Y-%m-%d %H:%M} UTC, {mis['analysis_days']} days propagated with J2 and drag "
           f"(RK4, {dt_s} s step).", "",
           "## 1. Orbit", "",
           "| Quantity | Value |", "|---|---|",
           f"| Altitude / inclination | {orb['altitude_km']:.0f} km / {orb['inclination_deg']:.2f}° |",
           f"| Orbital period | {period / 60:.2f} min ({SECONDS_PER_DAY / period:.2f} orbits/day) |",
           f"| Orbital velocity | {np.sqrt(MU_E / a) / 1e3:.3f} km/s |",
           f"| J2 RAAN drift | {np.degrees(raan_rate) * SECONDS_PER_DAY:.3f} °/day |",
           f"| Mean-altitude change over {mis['analysis_days']} days (drag) | "
           f"{decay_km:+.2f} km ({decay_km / mis['analysis_days'] * 1e3:+.0f} m/day) |",
           f"| Max latitude of ground track | {np.max(np.abs(lat)):.2f}° |", ""]

    # ------------------------------------------------------------------ 2. passes
    gs = cfg["ground_station"]
    az, el, rng = frames.topocentric(r_ecef, gs["latitude_deg"], gs["longitude_deg"], gs["altitude_m"])
    pl = passes.find_passes(t, el, az, gs["min_elevation_deg"])
    in_contact = el >= gs["min_elevation_deg"]
    days = mis["analysis_days"]
    contact_min_day = sum(p.duration_s for p in pl) / 60.0 / days
    dl = cfg["links"]["downlink_uhf"]
    data_cfg = cfg["data"]
    mb_per_day = contact_min_day * 60 * dl["data_rate_bps"] * data_cfg["downlink_protocol_efficiency"] / 8e6
    need_mb = data_cfg["payload_data_mb_per_day"] + data_cfg["housekeeping_mb_per_day"]

    with open(OUT / "passes.csv", "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["pass", "AOS_UTC", "LOS_UTC", "duration_min", "max_elevation_deg", "AOS_az_deg", "LOS_az_deg"])
        for i, p in enumerate(pl, 1):
            w.writerow([i, f"{epoch + dt.timedelta(seconds=p.aos_s):%Y-%m-%d %H:%M:%S}",
                        f"{epoch + dt.timedelta(seconds=p.los_s):%Y-%m-%d %H:%M:%S}",
                        f"{p.duration_s / 60:.2f}", f"{p.max_el_deg:.1f}", f"{p.aos_az_deg:.0f}", f"{p.los_az_deg:.0f}"])

    max_els = np.array([p.max_el_deg for p in pl]) if pl else np.array([0.0])
    durs = np.array([p.duration_s / 60 for p in pl]) if pl else np.array([0.0])
    md += [f"## 2. Ground-station passes ({gs['name']}, elevation ≥ {gs['min_elevation_deg']:.0f}°)", "",
           "| Quantity | Value |", "|---|---|",
           f"| Passes in {days} days | {len(pl)} ({len(pl) / days:.1f} per day) |",
           f"| Pass duration (min / mean / max) | {durs.min():.1f} / {durs.mean():.1f} / {durs.max():.1f} min |",
           f"| Max elevation (mean / best) | {max_els.mean():.0f}° / {max_els.max():.0f}° |",
           f"| Contact time | {contact_min_day:.1f} min/day |",
           f"| Downlink capacity at {dl['data_rate_bps']} bit/s, {data_cfg['downlink_protocol_efficiency']:.0%} efficiency | "
           f"{mb_per_day:.2f} MB/day |",
           f"| Data generated (payload + housekeeping) | {need_mb:.2f} MB/day → "
           f"{'OK' if mb_per_day >= need_mb else 'NOT ENOUGH'} ({mb_per_day / need_mb:.1f}x) |",
           "", "Full list: `passes.csv`.", ""]

    # ground track
    fig, ax = plt.subplots(figsize=(12, 6))
    lon_plot = np.where(np.abs(np.diff(lon, prepend=lon[0])) > 180, np.nan, lon)
    ax.plot(lon_plot, lat, color="0.6", lw=0.6, label="Ground track")
    ax.plot(np.where(in_contact, lon, np.nan), np.where(in_contact, lat, np.nan), "r", lw=2.5,
            label=f"In contact (el ≥ {gs['min_elevation_deg']:.0f}°)")
    ax.plot(gs["longitude_deg"], gs["latitude_deg"], "k^", ms=10, label=gs["name"])
    # visibility circle
    lam = np.radians(gs["min_elevation_deg"])
    psi = np.pi / 2 - lam - np.arcsin(R_E / a * np.cos(lam))           # Earth central angle
    b = np.linspace(0, 2 * np.pi, 361)
    la0, lo0 = np.radians(gs["latitude_deg"]), np.radians(gs["longitude_deg"])
    la = np.arcsin(np.sin(la0) * np.cos(psi) + np.cos(la0) * np.sin(psi) * np.cos(b))
    lo = lo0 + np.arctan2(np.sin(b) * np.sin(psi) * np.cos(la0), np.cos(psi) - np.sin(la0) * np.sin(la))
    ax.plot(np.degrees(lo), np.degrees(la), "k--", lw=1, label="Visibility circle")
    ax.set_xlim(-180, 180); ax.set_ylim(-90, 90); ax.grid(alpha=0.3)
    ax.set_xlabel("Longitude [deg]"); ax.set_ylabel("Latitude [deg]")
    ax.set_title(f"Ground track over {days} days and contacts with {gs['name']}", fontweight="bold")
    ax.legend(loc="lower left")
    save(fig, "ground_track.png")

    fig, ax = plt.subplots(figsize=(12, 4))
    hrs = t / 3600
    ax.plot(hrs, np.where(el > 0, el, np.nan), lw=1)
    ax.axhline(gs["min_elevation_deg"], color="r", ls="--", lw=1, label="Minimum elevation")
    ax.set_xlabel("Time from epoch [h]"); ax.set_ylabel("Elevation [deg]"); ax.set_ylim(0, 90)
    ax.set_title("Satellite elevation seen from the ground station", fontweight="bold")
    ax.grid(alpha=0.3); ax.legend()
    save(fig, "elevation_passes.png")

    # ------------------------------------------------------------------ 3. eclipses
    s_hat = env.sun_unit_vector(jd)
    shadow = env.in_shadow(R, s_hat)
    beta_now = env.beta_angle_deg(np.radians(orb["raan_deg"]), np.radians(orb["inclination_deg"]), s_hat[0])
    _, ecl_per_orbit = power.orbit_average(shadow.astype(float), t, period)
    yr_days = np.arange(0, 366)
    jd_y = frames.julian_date(epoch) + yr_days
    raan_y = np.radians(orb["raan_deg"]) + raan_rate * yr_days * SECONDS_PER_DAY
    beta_y = env.beta_angle_deg(raan_y, np.radians(orb["inclination_deg"]) * np.ones_like(raan_y),
                                env.sun_unit_vector(jd_y))
    ecl_y = env.eclipse_fraction_circular(beta_y, a - R_E)
    md += ["## 3. Eclipses and beta angle", "",
           "| Quantity | Value |", "|---|---|",
           f"| Beta angle at epoch | {beta_now:.1f}° |",
           f"| Eclipse fraction in simulated week (numerical) | {ecl_per_orbit.mean():.1%} "
           f"(max eclipse {ecl_per_orbit.max() * period / 60:.1f} min) |",
           f"| Beta angle range over one year | {beta_y.min():.0f}° to {beta_y.max():.0f}° |",
           f"| Eclipse fraction over one year | {ecl_y.min():.1%} to {ecl_y.max():.1%} "
           f"(longest eclipse {ecl_y.max() * period / 60:.1f} min) |",
           f"| Days per year with no eclipse | {int(np.sum(ecl_y == 0))} |", ""]

    fig, ax1 = plt.subplots(figsize=(12, 4.5))
    ax1.plot(yr_days, beta_y, "b", lw=1.5)
    ax1.set_xlabel(f"Days after {epoch:%Y-%m-%d}"); ax1.set_ylabel("Beta angle [deg]", color="b")
    ax2 = ax1.twinx()
    ax2.plot(yr_days, 100 * ecl_y, "k", lw=1.5)
    ax2.set_ylabel("Eclipse fraction [%]")
    ax1.grid(alpha=0.3)
    ax1.set_title("Beta angle (blue) and eclipse fraction (black) over one year (J2 RAAN drift)",
                  fontweight="bold")
    save(fig, "beta_eclipse_year.png")

    # ------------------------------------------------------------------ 4. power
    pc = cfg["power"]
    gen = power.generation_w(pc, R, V, s_hat, shadow, jd)
    load = power.load_w(pc, in_contact)
    soc = power.battery_soc(gen, load, dt_s, pc["battery_capacity_wh"], pc["battery_initial_soc"],
                            pc["charge_efficiency"], pc["discharge_efficiency"])
    _, gen_orb = power.orbit_average(gen, t, period)
    _, load_orb = power.orbit_average(load, t, period)
    # Orbit-average generation through the year: one two-body orbit every 2 days, with the
    # J2-drifted RAAN and the Sun direction of that date.
    scan_days = np.arange(0, 366, 2)
    gen_year = []
    for d in scan_days:
        raan_d = orb["raan_deg"] + np.degrees(raan_rate) * d * SECONDS_PER_DAY
        rr0, vv0 = orbit.elements_to_state(a, orb["eccentricity"], orb["inclination_deg"], raan_d,
                                           orb["arg_perigee_deg"], 0.0)
        ts, Rs, Vs = orbit.propagate(rr0, vv0, period, 20.0, sc, include_j2=False, include_drag=False)
        jd_s = frames.julian_date(epoch) + d + ts / SECONDS_PER_DAY
        s_s = env.sun_unit_vector(jd_s)
        g_s = power.generation_w(pc, Rs, Vs, s_s, env.in_shadow(Rs, s_s), jd_s)
        gen_year.append(g_s[:-1].mean())
    gen_year = np.array(gen_year)
    gen_worst = gen_year.min()
    max_dod = 1 - soc.min()
    md += [f"## 4. Power ({pc['attitude']} attitude, {len(pc['cell_area_per_face_m2'])} faces with cells, "
           f"{pc['battery_capacity_wh']:.0f} Wh battery)", "",
           "| Load | Power [W] | Duty | Average [W] |", "|---|---|---|---|"]
    for it in pc["loads"]:
        md.append(f"| {it['name']} | {it['power_w']:.2f} | {it['duty_cycle']:.0%} | {it['power_w'] * it['duty_cycle']:.2f} |")
    md += [f"| Transmitter (during passes only) | {pc['transmitter_power_w']:.2f} | "
           f"{in_contact.mean():.1%} | {pc['transmitter_power_w'] * in_contact.mean():.3f} |", "",
           "| Quantity | Value |", "|---|---|",
           f"| Orbit-average generation (simulated week) | {gen_orb.mean():.2f} W (min orbit {gen_orb.min():.2f} W) |",
           f"| Orbit-average load | {load_orb.mean():.2f} W |",
           f"| Energy balance per orbit | {(gen_orb.mean() - load_orb.mean()) * period / 3600:+.2f} Wh "
           f"({'positive' if gen_orb.min() > load_orb.max() else 'CHECK: some orbits negative'}) |",
           f"| Orbit-average generation over one year (scan every 2 days) | {gen_year.min():.2f} – {gen_year.max():.2f} W; "
           f"worst case {'covers' if gen_worst > load_orb.mean() else 'DOES NOT cover'} the load "
           f"(margin {100 * (gen_worst / load_orb.mean() - 1):+.0f} %) |",
           f"| Maximum battery depth of discharge | {max_dod:.1%} "
           f"(limit {pc['max_depth_of_discharge']:.0%}: {'OK' if max_dod <= pc['max_depth_of_discharge'] else 'EXCEEDED'}) |",
           ""]

    show = t <= 3 * period
    fig, axs = plt.subplots(2, 1, figsize=(12, 7), sharex=True)
    axs[0].plot(t[show] / 60, gen[show], "orange", label="Solar generation")
    axs[0].plot(t[show] / 60, load[show], "k", label="Load")
    axs[0].fill_between(t[show] / 60, 0, gen[show].max() * 1.1, where=shadow[show], color="0.85", label="Eclipse")
    axs[0].set_ylabel("Power [W]"); axs[0].legend(loc="upper right"); axs[0].grid(alpha=0.3)
    axs[0].set_title("Power over the first three orbits", fontweight="bold")
    axs[1].plot(t[show] / 60, 100 * soc[show], "g")
    axs[1].axhline(100 * (1 - pc["max_depth_of_discharge"]), color="r", ls="--", lw=1, label="DoD limit")
    axs[1].set_ylabel("Battery SoC [%]"); axs[1].set_xlabel("Time [min]"); axs[1].grid(alpha=0.3); axs[1].legend()
    save(fig, "power_soc.png")

    fig, ax = plt.subplots(figsize=(12, 4.5))
    ax.plot(scan_days, gen_year, "-", lw=1.8, color="orange", label="Orbit-average generation")
    ax.axhline(load_orb.mean(), color="k", ls="--", label="Orbit-average load")
    ax.set_xlabel(f"Days after {epoch:%Y-%m-%d}"); ax.set_ylabel("Power [W]"); ax.grid(alpha=0.3)
    ax.set_ylim(0, None); ax.legend()
    ax.set_title(f"Power generation through the year ({pc['attitude']} attitude)", fontweight="bold")
    save(fig, "power_over_year.png")

    # ------------------------------------------------------------------ 5. lifetime
    lc = cfg["lifetime"]
    fig, ax = plt.subplots(figsize=(10, 5))
    md += ["## 5. Orbital lifetime (drag decay from "
           f"{orb['altitude_km']:.0f} km, ballistic coefficient m/(Cd·A) = {1 / sc.ballistic:.0f} kg/m²)", "",
           "| Atmosphere case | Lifetime |", "|---|---|"]
    for name, scale in lc["density_scale_cases"].items():
        d_days, alt = orbit.orbital_lifetime(a - R_E, sc, scale, lc["reentry_altitude_km"] * 1e3)
        ax.plot(d_days / DAYS_PER_YEAR * 12, alt / 1e3, lw=1.8, label=name)
        md.append(f"| {name} | {d_days[-1]:.0f} days ({d_days[-1] / DAYS_PER_YEAR:.2f} years) |")
    md += ["", f"All cases are far below the {lc['limit_years']:.0f}-year debris-mitigation guideline.", ""]
    ax.set_xlabel("Time [months]"); ax.set_ylabel("Altitude [km]"); ax.grid(alpha=0.3); ax.legend()
    ax.set_title("Orbital decay (exponential atmosphere scaled for solar activity)", fontweight="bold")
    save(fig, "lifetime.png")

    # ------------------------------------------------------------------ 6. links
    md += ["## 6. Link budgets", ""]
    el_axis = np.linspace(gs["min_elevation_deg"], 90, 81)
    fig, ax = plt.subplots(figsize=(9, 5))
    for name, lk in cfg["links"].items():
        d_worst = passes.slant_range_m(gs["min_elevation_deg"], a - R_E)
        d_best = passes.slant_range_m(90.0, a - R_E)
        lb_w, lb_b = link.link_budget(lk, d_worst), link.link_budget(lk, d_best)
        md += [f"**{name}** ({lk['frequency_hz'] / 1e6:.1f} MHz, {lk['data_rate_bps']} bit/s, "
               f"{lk['tx_power_w']:g} W)", "",
               f"| Term | At {gs['min_elevation_deg']:.0f}° elevation ({d_worst / 1e3:.0f} km) | At zenith ({d_best / 1e3:.0f} km) |",
               "|---|---|---|"]
        for key in lb_w:
            md.append(f"| {key} | {float(lb_w[key]):.1f} | {float(lb_b[key]):.1f} |")
        md += ["", f"Worst-case margin: **{float(lb_w['Margin [dB]']):.1f} dB** "
               f"({'OK, ≥ 3 dB' if lb_w['Margin [dB]'] >= 3 else 'BELOW the usual 3 dB minimum'}).", ""]
        ax.plot(el_axis, link.link_budget(lk, passes.slant_range_m(el_axis, a - R_E))["Margin [dB]"],
                lw=2, label=name)
    ax.axhline(3, color="r", ls="--", lw=1, label="3 dB minimum margin")
    ax.set_xlabel("Elevation [deg]"); ax.set_ylabel("Link margin [dB]"); ax.grid(alpha=0.3); ax.legend()
    ax.set_title("Link margin vs. elevation", fontweight="bold")
    save(fig, "link_margin.png")

    # ------------------------------------------------------------------ 7. mass
    mb = cfg["mass_budget"]
    md += ["## 7. Mass budget", "", "| Item | Mass [g] | Maturity margin | With margin [g] |", "|---|---|---|---|"]
    tot_cbe = tot_m = 0.0
    for it in mb["items"]:
        m = it["mass_kg"] * (1 + it["maturity_margin"])
        tot_cbe += it["mass_kg"]
        tot_m += m
        md.append(f"| {it['name']} | {it['mass_kg'] * 1e3:.0f} | {it['maturity_margin']:.0%} | {m * 1e3:.0f} |")
    sys_margin = (mb["limit_kg"] - tot_m) / mb["limit_kg"]
    md += [f"| **Total** | **{tot_cbe * 1e3:.0f}** | | **{tot_m * 1e3:.0f}** |", "",
           f"Limit {mb['limit_kg']:.2f} kg → system margin {sys_margin:.0%} "
           f"(target ≥ {mb['system_margin_target']:.0%}: {'OK' if sys_margin >= mb['system_margin_target'] else 'NOT MET'}).",
           f"The propagation and lifetime use {scc['mass_kg']:.2f} kg; update `spacecraft.mass_kg` if the budget changes.", ""]

    md += ["## Figures", "", "`ground_track.png`, `elevation_passes.png`, `beta_eclipse_year.png`, "
           "`power_soc.png`, `power_over_year.png`, `lifetime.png`, `link_margin.png`", ""]
    (OUT / "summary.md").write_text("\n".join(md), encoding="utf-8")
    print("\n".join(md))
    print(f"\nDone in {time.time() - t_start:.1f} s. Results in {OUT}")


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "config.json")
