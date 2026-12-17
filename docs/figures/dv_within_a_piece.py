"""docs/figures/dv_within_a_piece.svg (framework §8.5): Delta V along E4's oven wait, exact vs once per piece.

Run: uv run --with matplotlib python docs/figures/dv_within_a_piece.py
"""

from pathlib import Path

import matplotlib

matplotlib.use("svg")
import matplotlib.pyplot as plt
import numpy as np

BLUE, ORANGE = "#257de0", "#f47230"
INK, INK2, GRID = "#1f1f1f", "#6b6b6b", "#e6e6e6"
plt.rcParams.update({"font.family": "sans-serif", "font.size": 10, "svg.fonttype": "none"})

u = np.linspace(10.75, 25.75, 3001)
true = np.where(u < 24, 1.75, np.where(u < 25.625, 1.75 + (u - 24), 29 - u))
flat = np.full_like(u, 1.75)

fig, ax = plt.subplots(figsize=(7.2, 3.6), dpi=100)
ax.fill_between(u, flat, true, where=true > flat, color=BLUE, alpha=0.18, linewidth=0)
ax.plot(u, true, color=BLUE, lw=2, solid_capstyle="round")
ax.plot(u, flat, color=ORANGE, lw=2, ls=(0, (5, 3)), solid_capstyle="round")

ax.text(17.5, 1.75 - 0.17, "once per piece: ΔV evaluated at 10.75, held at 1.75", color=INK, ha="center", va="top")
ax.text(23.85, 2.7, "exact / adaptive: ΔV(u)", color=INK, ha="right", va="center")
ax.annotate("", xy=(24.9, 2.7), xytext=(23.95, 2.7), arrowprops=dict(arrowstyle="-|>", color=INK2, lw=1))
ax.annotate(
    "area missed by once per piece: 1.52 (× λ)",
    xy=(25.1, 2.0),
    xytext=(23.85, 2.0),
    color=INK,
    ha="right",
    va="center",
    fontsize=9,
    arrowprops=dict(arrowstyle="-|>", color=INK2, lw=1),
)

for x in (24, 25.625):
    ax.axvline(x, color=INK2, lw=0.8, ls=":")
ax.annotate(
    "25.625: better to serve first, then help",
    xy=(25.6, 3.375),
    xytext=(23.85, 3.375),
    color=INK2,
    ha="right",
    va="center",
    fontsize=8.5,
    arrowprops=dict(arrowstyle="-|>", color=INK2, lw=1),
)
ax.text(23.9, 1.0, "24: a request now\ndelays the late serve", color=INK2, ha="right", va="bottom", fontsize=8.5)
ax.axvline(25.75, color=INK2, lw=0.8)
ax.text(
    25.85,
    1.0,
    "piece ends\n25.75 (bake\ndone); order\ndue 26",
    color=INK2,
    ha="left",
    va="bottom",
    fontsize=8.5,
    transform=ax.transData,
)

ax.set_xlim(10.75, 27.0)
ax.set_ylim(0.9, 3.6)
ax.set_xlabel("u: when the request arrives (minutes)", color=INK)
ax.set_ylabel("ΔV(u) (minutes)", color=INK)
ax.set_title(
    "E4, oven plan: the wait from 10.75 to 25.75 is one piece (no effect fires)", color=INK, fontsize=10.5, loc="left"
)
ax.grid(axis="y", color=GRID, lw=0.8)
ax.set_axisbelow(True)
for s in ("top", "right"):
    ax.spines[s].set_visible(False)
for s in ("left", "bottom"):
    ax.spines[s].set_color(INK2)
ax.tick_params(colors=INK2)
fig.tight_layout()
fig.savefig(Path(__file__).with_name("dv_within_a_piece.svg"))
