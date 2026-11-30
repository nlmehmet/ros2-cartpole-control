"""Render actual simulated ROS state telemetry, not synthetic physics or hardware."""
import argparse
import csv
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
from matplotlib.patches import Rectangle

def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("csv", type=Path)
    p.add_argument("output", type=Path)
    args = p.parse_args()
    if args.output.exists():
        p.error("Choose a fresh output path")
    with args.csv.open() as f:
        reader = csv.reader(f)
        if next(reader) != ["t", "x", "x_dot", "theta", "theta_dot", "force"]:
            raise ValueError("Unexpected CSV header")
        a = np.array([[float(v) for v in row] for row in reader])
    if a.ndim != 2 or a.shape[1] != 6 or len(a) < 10 or not np.isfinite(a).all():
        raise ValueError("Invalid telemetry")
    if np.any(np.diff(a[:,0]) < 0) or a[-1,0] - a[0,0] < 1:
        raise ValueError("Insufficient monotonic trace")
    if np.ptp(a[:,3]) < 1e-4:
        raise ValueError("No measured angular motion")
    # Select recorded samples; no generated trajectory or interpolation.
    indices = np.unique(np.searchsorted(a[:,0], np.linspace(a[0,0], a[-1,0], min(80, len(a))), side="left").clip(0,len(a)-1))
    fig, (ax, plot) = plt.subplots(2,1,figsize=(7,5), gridspec_kw={"height_ratios":[1,1]})
    fig.suptitle("ROS 2 Cart-Pole | recorded LQR simulation telemetry", fontsize=12)
    ax.set(xlim=(-max(2.5, np.max(np.abs(a[:,1]))+1), max(2.5, np.max(np.abs(a[:,1]))+1)), ylim=(-.2,.85), aspect="equal", xlabel="Position (m)")
    ax.axhline(0,color="gray",lw=1)
    cart=Rectangle((-.16,0),.32,.13,color="#287b83")
    ax.add_patch(cart)
    rod,=ax.plot([],[],color="#dc8437",lw=4,marker="o",markevery=[1])
    stamp=ax.text(.02,.94,"",transform=ax.transAxes,va="top")
    plot.plot(a[:,0],np.degrees(a[:,3]),color="#287b83",lw=1.5)
    plot.set(xlabel="Recorded time (s)",ylabel="Angle (deg)")
    plot.grid(alpha=.25)
    marker=plot.axvline(a[0,0],color="#dc8437")
    def frame(i):
        t,x,_,theta,_,_=a[i]
        cart.set_x(x-.16)
        rod.set_data([x,x+.5*np.sin(theta)],[.13,.13+.5*np.cos(theta)])
        stamp.set_text(f"t={t:.2f} s | theta={np.degrees(theta):.2f} deg")
        marker.set_xdata([t,t])
        return cart,rod,stamp,marker
    fig.tight_layout()
    animation=FuncAnimation(fig,frame,frames=indices,interval=100,blit=False)
    animation.save(args.output,writer=PillowWriter(fps=10),dpi=85)
    plt.close(fig)
    print(f"ROS_TELEMETRY_GIF_OK samples={len(a)} frames={len(indices)}")
if __name__=="__main__":
    main()
