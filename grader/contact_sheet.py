"""Put the path.png of several runs side by side.
Usage: python grader/contact_sheet.py out.png run_folder1 run_folder2 ..."""
import sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.image as mpimg
import matplotlib.pyplot as plt

out, runs = sys.argv[1], sys.argv[2:]
cols = 2
rows = (len(runs) + cols - 1) // cols
fig, axes = plt.subplots(rows, cols, figsize=(7 * cols, 4 * rows))
axes = list(axes.flatten())
for ax in axes:
    ax.axis("off")
for ax, r in zip(axes, runs):
    ax.imshow(mpimg.imread(f"{r}/path.png"))
    ax.set_title(r.rstrip("/").split("/")[-1], fontsize=9)
fig.savefig(out, dpi=110, bbox_inches="tight")
print("saved", out)
