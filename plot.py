#!/usr/bin/env python3
"""Графики по логу dronesim:  python3 plot.py flight.csv [картинка.png]"""
import csv
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

src = sys.argv[1] if len(sys.argv) > 1 else "flight.csv"
dst = sys.argv[2] if len(sys.argv) > 2 else src.rsplit(".", 1)[0] + ".png"

rows = list(csv.DictReader(open(src)))
step = max(1, len(rows) // 6000)          # не больше ~6000 точек на линию
rows = rows[::step]
col = {k: [float(r[k]) for r in rows] for k in rows[0]}
t = col["t"]
M = [1, 2, 3, 4]
colors = ["#2a6fdb", "#e0731f", "#2e9e5b", "#c9384a"]

panels = [
    ("Положение, м", [("x", "x"), ("y", "y"), ("z", "высота")]),
    ("Углы, °", [("roll", "крен"), ("pitch", "тангаж"), ("yaw", "рыскание")]),
    ("Крен: заказ vs гиро, °/с", [("sp_p", "заказ"), ("gy_p", "гиро (фильтр)"), ("p", "реально")]),
    ("Обороты моторов, об/мин", [(f"rpm{i}", f"M{i}") for i in M]),
    ("Ток моторов, А (минус = торможение)", [(f"i{i}", f"M{i}") for i in M]),
    ("Батарея: ток, А", [("ibatt", "ток")]),
    ("Напряжение, В", [("vbus", "шина ESC"), ("vbatt", "клеммы батареи")]),
    ("Пик Vds на MOSFET, В", [("vds_pk", "Vds")]),
    ("Потери, Вт", [("p_esc", "ESC"), ("p_cu", "медь моторов"), ("p_fe", "железо моторов"), ("p_lead", "провод+XT60")]),
    ("Температура моторов, °C", [(f"tmot{i}", f"M{i}") for i in M]),
    ("Температура ESC и батареи, °C", [(f"tesc{i}", f"ESC{i}") for i in M] + [("tbatt", "батарея")]),
    ("Аэро: эффект земли и вихревое кольцо", [("ge", "земля, множитель тяги"), ("vrs", "потеря тяги в VRS")]),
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
    ax.set_xlabel("время, с")
fig.tight_layout()
fig.savefig(dst, dpi=110)
print("сохранено:", dst)
