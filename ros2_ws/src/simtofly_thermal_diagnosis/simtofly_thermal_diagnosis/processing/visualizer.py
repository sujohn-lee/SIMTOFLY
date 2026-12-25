import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
import numpy as np

def render_thermal(temperature_c, hotspots=None, title="Thermal temperature (°C)"):
    data = np.asarray(temperature_c,dtype=np.float32)
    fig,ax = plt.subplots(figsize=(10,7))
    image = ax.imshow(data,cmap="inferno")
    fig.colorbar(image,ax=ax,label="Temperature (°C)")
    ax.set_title(title); ax.set_xlabel("X (pixels)"); ax.set_ylabel("Y (pixels)")
    for item in hotspots or []:
        x,y,w,h = item.bbox_xywh
        ax.add_patch(Rectangle((x,y),w,h,fill=False,edgecolor="cyan",linewidth=1.5))
        ax.text(x,max(0,y-4),f"HS{item.hotspot_id}",color="cyan",fontsize=8,weight="bold")
    fig.tight_layout(); fig.canvas.draw()
    rgb = np.asarray(fig.canvas.buffer_rgba())[...,:3].copy()
    plt.close(fig)
    return rgb
