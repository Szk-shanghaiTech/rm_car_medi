"""生成底盘俯视图（全向轮 X 型，45° 安装），用于中期作业文档。

输出 docs/figures/底盘俯视图.png 与 .svg。

坐标约定（车体坐标，右手系）：
    x = 车头方向（前为正）
    y = 车体左侧为正
    z = 垂直纸面向外，逆时针为正

绘图坐标：画布向右 = −y（车的左边在画面左边），画布向上 = +x（车头朝上）。

轮子编号与 C620 ID 来自实测：
    A = 左前 = ID1，B = 右前 = ID4，C = 右后 = ID2，D = 左后 = ID3
A/C 在「左前—右后」对角线上，B/D 在「右前—左后」对角线上，所以解算时先把
车体速度旋转 45°，再套用十字型的逆解。
"""

from __future__ import annotations

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import FancyBboxPatch, Rectangle  # noqa: E402
from matplotlib.transforms import Affine2D  # noqa: E402

for _f in ("C:/Windows/Fonts/msyh.ttc", "C:/Windows/Fonts/simhei.ttf"):
    if Path(_f).exists():
        matplotlib.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei"]
        break
matplotlib.rcParams["axes.unicode_minus"] = False

HALF = 210.0        # 半轴距 = 半轮距，mm
WHEEL_LEN = 112.0   # 轮子俯视长度（沿滚动方向）
WHEEL_WID = 30.0    # 轮子宽度

# (画布 x, 画布 y, 轮子长轴角度, 名称, ID, 前进时符号)
# 画布 x = −y车体，画布 y = +x车体
WHEELS = {
    "A": dict(p=(-HALF, +HALF), ang=-45, name="左前", cid=1, fwd="+", color="#c0392b"),
    "B": dict(p=(+HALF, +HALF), ang=+45, name="右前", cid=4, fwd="+", color="#27ae60"),
    "C": dict(p=(+HALF, -HALF), ang=-45, name="右后", cid=2, fwd="−", color="#2980b9"),
    "D": dict(p=(-HALF, -HALF), ang=+45, name="左后", cid=3, fwd="−", color="#d68910"),
}


def draw_wheel(ax, spec: dict) -> None:
    px, py = spec["p"]
    c = spec["color"]
    tr = Affine2D().rotate_deg(spec["ang"]).translate(px, py) + ax.transData

    body = FancyBboxPatch(
        (-WHEEL_LEN / 2, -WHEEL_WID / 2), WHEEL_LEN, WHEEL_WID,
        boxstyle="round,pad=0,rounding_size=5",
        linewidth=1.7, edgecolor=c, facecolor=c + "26", zorder=3,
    )
    body.set_transform(tr)
    ax.add_patch(body)

    # 辊子：与长边成 45° 的一排细线（全向轮的辊子）
    for t in range(int(-WHEEL_LEN / 2) + 16, int(WHEEL_LEN / 2) - 8, 17):
        seg = plt.Line2D([t, t + 11], [-WHEEL_WID / 2 - 1, WHEEL_WID / 2 + 1],
                         color=c, lw=1.0, alpha=0.8, zorder=4)
        seg.set_transform(tr)
        ax.add_line(seg)

    # 轮轴：垂直于长边的一小段（表示安装方向）
    axle = plt.Line2D([0, 0], [-WHEEL_WID / 2 - 16, WHEEL_WID / 2 + 16],
                      color=c, lw=1.2, ls=(0, (2, 2)), alpha=0.9, zorder=4)
    axle.set_transform(tr)
    ax.add_line(axle)


def label_wheel(ax, key: str, spec: dict) -> None:
    px, py = spec["p"]
    ox = 1.0 if px > 0 else -1.0
    oy = 1.0 if py > 0 else -1.0
    lx, ly = px + ox * 96, py + oy * 62
    ha = "left" if ox > 0 else "right"
    c = spec["color"]
    ax.text(lx, ly, f"{key}  ID{spec['cid']}", fontsize=15, fontweight="bold",
            color=c, ha=ha, va="center", zorder=6)
    ax.text(lx, ly - 30, f"{spec['name']}轮", fontsize=11, color=c, ha=ha, va="center", zorder=6)
    ax.text(lx, ly - 52, f"前进时 {spec['fwd']}", fontsize=9.5, color="#555",
            ha=ha, va="center", zorder=6)


def main() -> int:
    fig, ax = plt.subplots(figsize=(8.6, 8.0))
    ax.set_aspect("equal")
    ax.axis("off")

    ax.add_patch(Rectangle((-HALF, -HALF), 2 * HALF, 2 * HALF, linewidth=2.2,
                          edgecolor="#2c3e50", facecolor="#eef2f5", zorder=1))
    ax.add_patch(Rectangle((-HALF + 28, -HALF + 28), 2 * HALF - 56, 2 * HALF - 56,
                          linewidth=0.9, edgecolor="#aab7c0", facecolor="none",
                          linestyle=(0, (4, 3)), zorder=2))

    # 两条 45° 对角线：A—C 与 B—D，即两个解算轴
    ax.plot([-HALF, HALF], [-HALF, HALF], ls="--", lw=1.0, color="#bdc3c7", zorder=1.5)
    ax.plot([-HALF, HALF], [HALF, -HALF], ls="--", lw=1.0, color="#bdc3c7", zorder=1.5)
    ax.text(0, 0, "A—C 对角线\nvx′ 轴", fontsize=9, color="#7f8c8d", ha="center",
            va="bottom", rotation=45, zorder=6)
    ax.text(0, 0, "B—D 对角线\nvy′ 轴", fontsize=9, color="#7f8c8d", ha="center",
            va="top", rotation=-45, zorder=6)

    for key, spec in WHEELS.items():
        draw_wheel(ax, spec)
        label_wheel(ax, key, spec)

    # 车头
    ax.annotate("", xy=(0, HALF + 150), xytext=(0, HALF + 46),
                arrowprops=dict(arrowstyle="-|>", lw=3.2, color="#111"))
    ax.text(0, HALF + 172, "车头", fontsize=17, fontweight="bold", ha="center")

    # 坐标轴（放在左侧中部，避开四个角的标签）
    ox, oy = -HALF - 318, -30
    ax.annotate("", xy=(ox + 95, oy), xytext=(ox, oy),
                arrowprops=dict(arrowstyle="-|>", lw=1.5, color="#34495e"))
    ax.annotate("", xy=(ox, oy + 95), xytext=(ox, oy),
                arrowprops=dict(arrowstyle="-|>", lw=1.5, color="#34495e"))
    ax.text(ox + 103, oy, "−y（右）", fontsize=9, color="#34495e", va="center")
    ax.text(ox, oy + 104, "x（前）", fontsize=9, color="#34495e", ha="center")
    ax.plot([ox], [oy], "o", ms=4, color="#34495e")
    ax.text(ox + 6, oy - 22, "z 逆时针为正", fontsize=9, color="#34495e", ha="left")

    ax.text(0, -HALF - 250,
            "轮子 45° 安装：A/C 在「左前—右后」对角线，B/D 在「右前—左后」对角线。\n"
            "虚线是轮子的长边（滚动方向），短虚线是轮轴。\n"
            "「前进时 +/−」是四轮实测的转向符号：A+ B+ C− D−。",
            fontsize=10, ha="center", va="top", color="#555", linespacing=1.7)

    ax.set_xlim(-HALF - 340, HALF + 300)
    ax.set_ylim(-HALF - 300, HALF + 250)
    ax.set_title("四轮全向底盘俯视图（X 型布局，轮子 45° 安装）", fontsize=14, pad=4)

    out = Path(__file__).resolve().parents[2] / "docs" / "figures"
    out.mkdir(parents=True, exist_ok=True)
    for ext in ("png", "svg"):
        path = out / f"底盘俯视图.{ext}"
        fig.savefig(path, dpi=170, bbox_inches="tight")
        print(f"图 -> {path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
