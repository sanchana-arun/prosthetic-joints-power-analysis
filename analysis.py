import sys
import json
import numpy as np
import pandas as pd

LOG  = sys.argv[1] if len(sys.argv) > 1 else "gait_log.csv"
SIDE = "right"  # one prosthetic leg (same leg as the C++ end-of-run printout)

# FIX 1: all constants come from the C++ run, so the two programs cannot disagree
P = json.load(open("params.json"))
CYCLE_S, WARMUP_S = P["CYCLE_S"], P["WARMUP_S"]
KM, ETA, REGEN    = P["KM"], P["ETA"], P["ETA_REGEN"]
BATT_WH, ELEC_W   = P["BATT_WH"], P["ELEC_W"]
LOG_DT            = P["LOG_DT"]          # time between logged rows [s]

# FIX 2: same electrical model as the C++ (including regen)
def batt_power(g, km=KM, eta=ETA, regen=REGEN):
    return g.torque_Nm**2 / km**2 + np.where(g.p_mech > 0, g.p_mech / eta, g.p_mech * regen)

df = pd.read_csv(LOG)

# FIX 5: keep whole cycles only, after the warm-up cycle
n = int(np.floor((df.time.max() - WARMUP_S) / CYCLE_S + 1e-9))
if n < 1:
    sys.exit("Log is shorter than warm-up + one full cycle.")
t_end = WARMUP_S + n * CYCLE_S
df = df[(df.time > WARMUP_S + 1e-9) & (df.time <= t_end + 1e-9) & (df.side == SIDE)]
df = df.sort_values(["joint", "time"]).copy()
T = n * CYCLE_S                                  # exact analysed duration [s]
dt = LOG_DT

df["p_mech"] = df.torque_Nm * df.vel_rad_s       # W
df["p_batt"] = batt_power(df)                    # W

# FIX 3: cross-check Python against what the C++ logged
err_mech = (df.p_mech - df.p_mech_W).abs().max()
err_elec = (df.p_batt - df.p_elec_W).abs().max()
assert err_mech < 1e-4 * max(1, df.p_mech_W.abs().max()), f"p_mech mismatch vs C++: {err_mech}"
assert err_elec < 1e-4 * max(1, df.p_elec_W.abs().max()), f"p_elec mismatch vs C++: {err_elec}"

print(f"{SIDE} leg | {n} whole cycles analysed ({T:.1f} s) | KM={KM}, ETA={ETA}, regen={REGEN}\n")

rows = []
for j in ["hip", "knee", "ankle"]:
    g = df[df.joint == j]
    rows.append(dict(joint=j,
                     peak_torque_Nm=g.torque_Nm.abs().max(),
                     rms_torque_Nm=np.sqrt((g.torque_Nm**2).mean()),
                     peak_power_W=g.p_mech.abs().max(),
                     avg_pos_mech_power_W=g.p_mech.clip(lower=0).sum() * dt / T,   # FIX 14
                     avg_net_mech_power_W=g.p_mech.sum() * dt / T,                 # FIX 14
                     avg_battery_power_W=g.p_batt.sum() * dt / T))
t = pd.DataFrame(rows).set_index("joint")
t["battery_share_%"] = 100 * t.avg_battery_power_W / t.avg_battery_power_W.sum()
print(t.round(2).to_string())

usable = BATT_WH * 0.9
# FIX 15: honest scenario names (not a simulation of an unpowered hip)
for name, p in [("With hip actuator", t.avg_battery_power_W.sum()),
                ("Battery draw excluding hip actuator", t.loc[["knee", "ankle"], "avg_battery_power_W"].sum())]:
    hrs = usable / (p + ELEC_W)
    print(f"\n{name}: walking draw {p:.1f} W (+{ELEC_W:.0f} W electronics)"
          f" -> {hrs:.2f} h on {BATT_WH:.0f} Wh, {hrs*3600/CYCLE_S:.0f} strides per charge,"
          f" {(p + ELEC_W)*CYCLE_S:.0f} J/stride")  # CHANGE: include ELEC_W so J/stride matches hrs & strides

# FIX 13: sensitivity sweep over the assumed electrical parameters
print("\nSensitivity (all three joints, one leg):")
sweep = []
for km in [0.25, 0.5, 1.0, 2.5, 5.0]:
    for eta in [0.7, 0.8, 0.9]:
        for regen in [0.0, 0.3]:
            p = sum(batt_power(df[df.joint == j], km, eta, regen).sum() * dt / T
                    for j in ["hip", "knee", "ankle"])
            sweep.append(dict(KM=km, ETA=eta, regen=regen, draw_W=p,
                              hours=usable / (p + ELEC_W)))
print(pd.DataFrame(sweep).round(2).to_string(index=False))