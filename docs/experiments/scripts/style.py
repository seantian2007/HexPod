"""Shared figure/table style for the X1-X8 reports (research-paper look)."""
import os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

SCRIPTS = os.path.dirname(os.path.abspath(__file__))          # code/docs/experiments/scripts
CODE = os.path.abspath(os.path.join(SCRIPTS, "..", "..", ".."))  # repository root (code/)
LOGS = os.path.join(CODE, "logs")                               # robot logs (not in git)
FIG = os.path.join(SCRIPTS, "..", "figures")                    # PNGs used by the reports

C1, C2, C3 = "#257de0", "#f47230", "#00b894"   # categorical slots 1-3
C4, C5, C6 = "#f2a600", "#ee7fac", "#008a17"
C7, C8 = "#6a4ce2", "#ec4647"
GRAY = "#8a8a8a"
DARK = "#333333"
LIGHT = "#e9e9e9"
BAND = "#f3f3f3"

plt.rcParams.update({
    "font.family": "DejaVu Sans",
    "font.size": 8.5,
    "axes.titlesize": 9,
    "axes.labelsize": 8.5,
    "xtick.labelsize": 8,
    "ytick.labelsize": 8,
    "legend.fontsize": 7.5,
    "legend.frameon": False,
    "axes.spines.top": False,
    "axes.spines.right": False,
    "axes.edgecolor": "#555555",
    "axes.linewidth": 0.7,
    "axes.grid": True,
    "grid.color": LIGHT,
    "grid.linewidth": 0.6,
    "grid.linestyle": "-",
    "axes.axisbelow": True,
    "xtick.color": "#444444",
    "ytick.color": "#444444",
    "xtick.major.width": 0.6,
    "ytick.major.width": 0.6,
    "lines.linewidth": 1.4,
    "lines.markersize": 4.5,
    "savefig.dpi": 220,
    "savefig.bbox": "tight",
    "savefig.pad_inches": 0.04,
    "figure.facecolor": "white",
    "axes.facecolor": "white",
})


def panel(ax, letter, x=-0.12, y=1.04):
    ax.text(x, y, f"({letter})", transform=ax.transAxes, fontsize=9.5,
            fontweight="bold", va="bottom", ha="left")


def save(fig, name):
    path = os.path.join(FIG, name)
    fig.savefig(path)
    plt.close(fig)
    print("saved", path)
    return path


def table_png(name, header, rows, col_w=None, align=None, title=None,
              notes=None, fontsize=8.5, row_h=0.26, bold_first_col=False,
              group_rules=()):
    """Booktabs-style table rendered to PNG: top/mid/bottom rules, no verticals."""
    ncol = len(header)
    col_w = col_w or [1.0] * ncol
    align = align or (["left"] + ["center"] * (ncol - 1))
    W = sum(col_w)
    nrow = len(rows)
    title_h = 0.34 if title else 0.0
    notes_lines = 0
    if notes:
        notes_lines = sum(1 + len(n) // 120 for n in notes)
    H = title_h + row_h * (nrow + 1) + 0.12 + 0.17 * notes_lines + 0.05
    fig = plt.figure(figsize=(W, H))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, W)
    ax.set_ylim(H, 0)
    ax.axis("off")
    y = 0.02
    if title:
        ax.text(0.02, y + 0.17, title, fontsize=fontsize + 0.5, fontweight="bold",
                va="center", ha="left")
        y += title_h
    ax.plot([0, W], [y, y], color="black", lw=1.0)
    xs = [0]
    for w in col_w:
        xs.append(xs[-1] + w)

    def cell(i, text, yy, bold=False):
        a = align[i]
        if a == "left":
            x, ha = xs[i] + 0.06, "left"
        elif a == "right":
            x, ha = xs[i + 1] - 0.06, "right"
        else:
            x, ha = (xs[i] + xs[i + 1]) / 2, "center"
        ax.text(x, yy, text, fontsize=fontsize, va="center", ha=ha,
                fontweight="bold" if bold else "normal")

    for i, h in enumerate(header):
        cell(i, h, y + row_h / 2, bold=True)
    y += row_h
    ax.plot([0, W], [y, y], color="black", lw=0.6)
    for r, row in enumerate(rows):
        if r in group_rules:
            ax.plot([0, W], [y, y], color="#999999", lw=0.4)
        for i, t in enumerate(row):
            cell(i, str(t), y + row_h / 2, bold=(bold_first_col and i == 0))
        y += row_h
    ax.plot([0, W], [y, y], color="black", lw=1.0)
    y += 0.08
    if notes:
        for n in notes:
            ax.text(0.04, y + 0.08, n, fontsize=fontsize - 1.2, va="center",
                    ha="left", color="#444444")
            y += 0.17 * (1 + len(n) // 120)
    return save(fig, name)
