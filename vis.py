import numpy as np
import matplotlib.pyplot as plt

# Positive mechanical power (W) from Table tab:all_results
controllers = [
    "Controller 1\n(Baseline)",
    "Controller 2\n(Interp. + Vert. GRF)",
    "Controller 3\n(Fwd GRF + Push-Off)",
    "Controller 4\n(Braking-to-Prop.)"
]

low_gain = {
    "Hip":   [36.4, 202.9, 209.9, 188.0],
    "Knee":  [17.8, 254.0, 131.4, 199.8],
    "Ankle": [1.5,  3.4,   9.7,   11.6]
}

high_gain = {
    "Hip":   [61.8, 84.7,  414.4, 38.2],
    "Knee":  [50.5, 16.5,  214.3, 30.9],
    "Ankle": [4.7,  2.1,   49.7,  50.4]
}

# Styling for publication quality (matches LaTeX report aesthetics)
plt.rcParams.update({
    "font.family": "serif",
    "font.size": 9.5,
    "axes.titlesize": 11,
    "axes.labelsize": 10,
    "xtick.labelsize": 8.5,
    "ytick.labelsize": 9,
    "legend.fontsize": 9
})

# Colorblind-safe Okabe-Ito inspired palette
colors = {
    "Hip":   "#D55E00",  # Vermilion / Coral (highlights primary joint of interest)
    "Knee":  "#0072B2",  # Deep Blue
    "Ankle": "#009E73"   # Bluish Green
}

fig, axes = plt.subplots(1, 2, figsize=(11, 4.3), sharey=True)
x = np.arange(len(controllers))
width = 0.25

panels = [
    (axes[0], low_gain,  "(a) Low-Gain Configuration ($\\pm 150\\,\\mathrm{N\\cdot m}$ limit)"),
    (axes[1], high_gain, "(b) High-Gain Configuration ($\\pm 500\\,\\mathrm{N\\cdot m}$ limit)")
]

for ax, data, title in panels:
    for idx, joint in enumerate(["Hip", "Knee", "Ankle"]):
        offset = (idx - 1) * width
        bars = ax.bar(
            x + offset,
            data[joint],
            width,
            label=joint,
            color=colors[joint],
            edgecolor="black",
            linewidth=0.5,
            zorder=3
        )
        # Value labels above each bar
        for bar in bars:
            height = bar.get_height()
            ax.annotate(
                f"{height:.1f}",
                xy=(bar.get_x() + bar.get_width() / 2, height),
                xytext=(0, 3),
                textcoords="offset points",
                ha="center",
                va="bottom",
                fontsize=7.2,
                rotation=0
            )

    ax.set_title(title, fontweight="bold", pad=10)
    ax.set_xticks(x)
    ax.set_xticklabels(controllers)
    ax.grid(axis="y", linestyle="--", alpha=0.45, zorder=0)
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)

axes[0].set_ylabel("Average Positive Power (W)")
axes[0].set_ylim(0, 470)  # Headroom above the 414.4 W bar label

# Single shared legend at the top
handles, labels = axes[0].get_legend_handles_labels()
fig.legend(
    handles,
    labels,
    loc="upper center",
    ncol=3,
    frameon=False,
    bbox_to_anchor=(0.5, 1.03)
)

plt.tight_layout(rect=[0, 0, 1, 0.94])
plt.savefig("power_comparison.pdf", bbox_inches="tight")
plt.savefig("power_comparison.png", dpi=300, bbox_inches="tight")
plt.show()