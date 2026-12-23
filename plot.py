#!/usr/bin/env python3
"""Plots from a dronesim log:  python3 plot.py flight.csv [picture.png] [--lang uk]"""
import csv
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

args = sys.argv[1:]
UK = False
if "--lang" in args:
    k = args.index("--lang")
    UK = args[k + 1:k + 2] == ["uk"]
    del args[k:k + 2]


def tr(en, uk):
    return uk if UK else en


src = args[0] if args else "flight.csv"
dst = args[1] if len(args) > 1 else src.rsplit(".", 1)[0] + ".png"

rows = list(csv.DictReader(open(src)))
step = max(1, len(rows) // 6000)          # at most ~6000 points per line
rows = rows[::step]
col = {k: [float(r[k]) for r in rows] for k in rows[0]}
t = col["t"]
M = [1, 2, 3, 4]
colors = ["#2a6fdb", "#e0731f", "#2e9e5b", "#c9384a"]

panels = [
    (tr("Position, m", "Позиція, м"), [("x", "x"), ("y", "y"), ("z", tr("height", "висота"))]),
    (tr("Angles, °", "Кути, °"), [("roll", tr("roll", "крен")), ("pitch", tr("pitch", "тангаж")), ("yaw", tr("yaw", "рискання"))]),
    (tr("Roll: setpoint vs gyro, °/s", "Крен: завдання і гіро, °/с"), [("sp_p", tr("setpoint", "завдання")), ("gy_p", tr("gyro (filtered)", "гіро (фільтр)")), ("p", tr("actual", "насправді"))]),
    (tr("Motor speed, rpm", "Оберти моторів, об/хв"), [(f"rpm{i}", f"M{i}") for i in M]),
    (tr("Motor current, A (minus = braking)", "Струм моторів, А (мінус = гальмування)"), [(f"i{i}", f"M{i}") for i in M]),
    (tr("Battery current, A", "Струм батареї, А"), [("ibatt", tr("current", "струм"))]),
    (tr("Voltage, V", "Напруга, В"), [("vbus", tr("ESC bus", "шина ESC")), ("vbatt", tr("battery terminals", "клеми батареї"))]),
    (tr("Peak MOSFET Vds, V", "Пік Vds на MOSFET, В"), [("vds_pk", "Vds")]),
    (tr("Losses, W", "Втрати, Вт"), [("p_esc", "ESC"), ("p_cu", tr("motor copper", "мідь моторів")), ("p_fe", tr("motor iron", "залізо моторів")), ("p_lead", tr("leads+XT60", "дроти+XT60"))]),
    (tr("Motor temperature, °C", "Температура моторів, °C"), [(f"tmot{i}", f"M{i}") for i in M]),
    (tr("ESC and battery temperature, °C", "Температура ESC і батареї, °C"), [(f"tesc{i}", f"ESC{i}") for i in M] + [("tbatt", tr("battery", "батарея"))]),
    (tr("Aero: ground effect and vortex ring", "Аеро: ефект землі й вихрове кільце"), [("ge", tr("ground, thrust multiplier", "земля, множник тяги")), ("vrs", tr("thrust lost to VRS", "втрата тяги у VRS"))]),
]

fig, axes = plt.subplots(len(panels) // 2, 2, figsize=(15, 3.1 * len(panels) // 2), sharex=True)
for ax, (title, series) in zip(axes.flat, panels):
    for j, (key, label) in enumerate(series):
        ax.plot(t, col[key], lw=1.0, color=colors[j % len(colors)] if j < 4 else "#555", label=label)
    ax.set_title(title, fontsize=10, loc="left")
    ax.grid(alpha=0.25)
    ax.spines[["top", "right"]].set_visible(False)
    if len(series) > 1:
        ax.legend(fontsize=7, frameon=False, ncol=min(len(series), 4))
for ax in axes[-1]:
    ax.set_xlabel(tr("time, s", "час, с"))
fig.tight_layout()
fig.savefig(dst, dpi=110)
print(tr("saved:", "збережено:"), dst)
