"""Logger düğümünün yazdığı CSV'yi grafiğe çevirir.

    python3 tools/plot_log.py /tmp/cartpole_log.csv results/lqr_run.png
"""
import csv
import errno
import io
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def main(csv_path, out_path):
    required_columns = ("t", "theta", "x", "force")
    with open(csv_path) as f:
        reader = csv.DictReader(f)
        rows = list(reader)
        fieldnames = reader.fieldnames or []

    if not rows:
        raise ValueError("CSV log contains no data rows")
    missing_columns = [name for name in required_columns if name not in fieldnames]
    if missing_columns:
        raise ValueError(f"Missing CSV columns: {', '.join(missing_columns)}")

    def col(k):
        try:
            values = np.array([float(r[k]) for r in rows])
        except (TypeError, ValueError) as exc:
            raise ValueError(f"CSV column {k!r} contains a missing or invalid value") from exc
        if not np.isfinite(values).all():
            raise ValueError(f"CSV column {k!r} contains a non-finite value")
        return values

    t, theta, x, force = (col(k) for k in required_columns)

    requested_path = os.fsdecode(out_path)
    save_path = requested_path
    output_format = os.path.splitext(requested_path)[1][1:]
    if not output_format:
        output_format = matplotlib.rcParams["savefig.format"]
        save_path = f"{requested_path.rstrip('.')}.{output_format}"

    for path in (requested_path, save_path):
        if os.path.lexists(path):
            raise FileExistsError(errno.EEXIST, os.strerror(errno.EEXIST), path)

    fig, ax = plt.subplots(3, 1, figsize=(8, 7), sharex=True)
    try:
        ax[0].plot(t, np.rad2deg(theta))
        ax[0].set(ylabel="Açı (derece)", title=f"Kayıt: {csv_path}")
        ax[1].plot(t, x)
        ax[1].set(ylabel="Araba konumu (m)")
        ax[2].plot(t, force)
        ax[2].set(ylabel="Kuvvet (N)", xlabel="Zaman (s)")
        for a in ax:
            a.grid(alpha=0.3)
        fig.tight_layout()
        with io.BytesIO() as rendered:
            fig.savefig(rendered, format=output_format, dpi=150)
            with open(save_path, "xb") as output:
                output.write(rendered.getvalue())
    finally:
        plt.close(fig)
    print(f"Kaydedildi: {out_path}")


if __name__ == "__main__":
    if len(sys.argv) != 3:
        raise SystemExit("Kullanım: python3 tools/plot_log.py <girdi.csv> <cikti.png>")
    main(sys.argv[1], sys.argv[2])
