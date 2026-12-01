import csv
import glob
import os
import re
import sys

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from wykresy import summ, plot_dystans, plot_blad, summary_rows, write_summary

DPI = 170
CSV_OWN = "wyniki_podsumowanie.csv"
COMMON_MAX = 14.1       # wspolny zakres odleglosci do porownania (probka ma wyniki do ok. 15 m)
MIN_N = 10              # minimalna liczba probek, by punkt trafil na wykres/do tabeli

RX_EST = re.compile(
    r"ifft:\s*(-?\d+\.?\d*),\s*phase_slope:\s*(-?\d+\.?\d*),\s*rtt:\s*(-?\d+\.?\d*)")
RX_NAME = re.compile(r"sample_(\d+)[._](\d+)m", re.I)

EST = [  # klucz, nazwa na wykresie, kolor, marker
    ("ifft", "ifft", "tab:blue", "o"),
    ("phase_slope", "phase_slope", "tab:green", "s"),
    ("rtt", "rtt", "tab:purple", "^"),
]
BEST = ("best", "własny system: best (tryb 3)", "tab:red", "D")


# ------------------------------------------------------------------ dane
def read_sample(path):
    m = RX_NAME.search(path)
    dist = float("{}.{}".format(m.group(1), m.group(2)))
    with open(path, encoding="utf-8", errors="replace") as fh:
        text = fh.read()
    a = np.array(RX_EST.findall(text), float).reshape(-1, 3)
    return dict(
        dist=dist, n_lines=len(a),
        ifft=a[:, 0], phase_slope=a[:, 1],
        rtt=a[:, 2],   # cs_de_rtt() obcina ujemne wartosci do 0.00 (fmaxf) - to wynik, nie brak danych
        rtt_zero=float((a[:, 2] == 0.0).mean()) if len(a) else float("nan"),
        drops=text.count("Dropped subevent"),
        disconnected="Disconnected" in text)


def read_own(path):
    out = []
    with open(path, encoding="utf-8") as fh:
        for r in csv.DictReader(fh, delimiter=";"):
            if r["kategoria"] == "outdoor":
                out.append((float(r["dystans_rz_m"]), float(r["mediana_m"]),
                            float(r["ci95_dol_m"]), float(r["ci95_gora_m"]),
                            int(r["n"])))
    return sorted(out)


# ------------------------------------------------------------------ porownanie
def plot_porownanie(S, path, mode, nodata):
    """S: {klucz: [(dystans, med, lo, hi, n)]}; mode: 'dist' lub 'bias'."""
    fig, ax = plt.subplots(figsize=(9.2, 6.2 if mode == "dist" else 5.6))
    offs = {"ifft": -0.15, "phase_slope": -0.05, "rtt": 0.05, "best": 0.15}
    for key, lab, col, mk in EST + [BEST]:
        pts = S.get(key)
        if not pts:
            continue
        t = np.array([p[0] for p in pts])
        med = np.array([p[1] for p in pts])
        lo = np.array([p[2] for p in pts])
        hi = np.array([p[3] for p in pts])
        y = med if mode == "dist" else med - t
        label = lab if key == "best" else "próbka: " + lab
        main = key in ("ifft", "best")      # best = ifft (set_best_estimate w cs_de.c)
        ax.errorbar(t + offs[key], y, yerr=[med - lo, hi - med], fmt=mk + "-",
                    ms=6 if main else 4, lw=1.8 if main else 0.9, color=col,
                    ecolor=col, elinewidth=1.6, capsize=3,
                    alpha=0.95 if main else 0.45, label=label)
    xmax = 17.5
    if mode == "dist":
        ax.plot([0, xmax], [0, xmax], "k--", lw=1, label="idealnie (y = x)")
        ax.set_ylabel("zmierzony dystans [m]")
        ax.set_ylim(-1, 21)
        ax.set_title("Próbka ras_initiator (tryb 2/podtryb 1) a własny system (tryb 3)")
    else:
        ax.axhline(0, color="k", ls="--", lw=1, label="błąd zerowy")
        ax.set_ylabel("błąd mediany (zmierzony − rzeczywisty) [m]")
        ax.set_title("Błąd systematyczny: próbka a własny system (outdoor)")
    for dd in nodata:
        ax.axvline(dd, color="gray", ls=":", lw=1.2)
        ax.annotate("próbka: brak wyników,\nrozłączenie", (dd, ax.get_ylim()[0]),
                    xytext=(-4, 8), textcoords="offset points", ha="right",
                    fontsize=8, color="gray")
    ax.set_xlim(0, xmax)
    ax.set_xlabel("dystans rzeczywisty [m]")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8, loc="upper left" if mode == "dist" else "best")
    fig.tight_layout()
    fig.savefig(path, dpi=DPI)
    plt.close(fig)


def stats(pts, dmax):
    pts = [p for p in pts if p[0] <= dmax]
    if not pts:
        return None
    b = np.array([p[1] - p[0] for p in pts])
    return dict(k=len(b), mean=float(b.mean()),
                sd=float(b.std(ddof=1)) if b.size > 1 else 0.0,
                mae=float(np.abs(b).mean()),
                rmse=float(np.sqrt((b ** 2).mean())),
                rmse_off=float(np.sqrt(((b - b.mean()) ** 2).mean())))


# ------------------------------------------------------------------ main
def main():
    files = sorted(glob.glob("outdoor_sample_*.txt"))
    if not files:
        print("BLAD: brak plikow outdoor_sample_*.txt w biezacym katalogu.")
        return 1
    samples = sorted((read_sample(f) for f in files), key=lambda s: s["dist"])
    nodata = [s["dist"] for s in samples if s["n_lines"] == 0]
    made, rows_sum = [], []
    S = {}

    # 1) wykresy jak z wykresy.py - osobno dla kazdej estymaty
    for key, name, *_ in EST:
        items = [(s["dist"], s[key]) for s in samples if s[key].size >= MIN_N]
        if not items:
            continue
        plot_dystans(items, "fig_sample_{}_dystans.png".format(key),
                     "Próbka, {}: pomiar a dystans rzeczywisty".format(name))
        plot_blad(items, "fig_sample_{}_blad.png".format(key),
                  "Próbka, {}: błąd systematyczny".format(name))
        made += ["fig_sample_{}_dystans.png".format(key),
                 "fig_sample_{}_blad.png".format(key)]
        rows_sum += [summary_rows("sample", t, name, d) for t, d in items]
        S[key] = []
        for t, d in items:
            q = summ(d)
            S[key].append((t, q["med"], q["lo"], q["hi"], q["n"]))

    write_summary(rows_sum, "wyniki_sample_podsumowanie.csv")
    made.append("wyniki_sample_podsumowanie.csv")

    # 2) porownanie z wlasnym systemem (jesli jest CSV z wykresy.py)
    if os.path.exists(CSV_OWN):
        S["best"] = read_own(CSV_OWN)
        plot_porownanie(S, "fig_porownanie_dystans.png", "dist", nodata)
        plot_porownanie(S, "fig_porownanie_blad.png", "bias", nodata)
        made += ["fig_porownanie_dystans.png", "fig_porownanie_blad.png"]
    else:
        print("  brak {} - pomijam porownanie z wlasnym systemem".format(CSV_OWN),
              file=sys.stderr)

    # 3) tabela per dystans
    with open("sample_per_dystans.csv", "w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh, delimiter=";")
        w.writerow(["dystans_rz_m", "n_linii", "rtt_proc_zer", "odrzucone_podzdarzenia",
                    "rozlaczenie", "ifft_med", "ifft_blad", "phase_med", "phase_blad",
                    "rtt_med", "rtt_blad"])
        for s in samples:
            row = [s["dist"], s["n_lines"], round(s["rtt_zero"], 2), s["drops"],
                   int(s["disconnected"])]
            for key, *_ in EST:
                x = s[key]
                if x.size >= MIN_N:
                    m = float(np.median(x))
                    row += [round(m, 3), round(m - s["dist"], 3)]
                else:
                    row += ["", ""]
            w.writerow(row)
    made.append("sample_per_dystans.csv")

    # 4) statystyki bledu median dla serii
    rows = []
    print("Błąd median [m] (k = liczba punktów odległości):")
    print("{:30s} {:>3s} {:>8s} {:>6s} {:>6s} {:>6s} {:>10s}".format(
        "seria", "k", "średnia", "SD", "MAE", "RMSE", "RMSE-offs"))
    for key, name, *_ in EST + [BEST]:
        if key not in S:
            continue
        lab = BEST[1] if key == "best" else "próbka: " + name
        for tag, dmax in (("<=14 m", COMMON_MAX), ("wszystkie", 99)):
            st = stats(S[key], dmax)
            if st is None:
                continue
            print("{:30s} {:3d} {:+8.2f} {:6.2f} {:6.2f} {:6.2f} {:10.2f}  {}".format(
                lab, st["k"], st["mean"], st["sd"], st["mae"], st["rmse"],
                st["rmse_off"], tag))
            rows.append([lab, tag, st["k"]] + [round(st[k], 3) for k in
                        ("mean", "sd", "mae", "rmse", "rmse_off")])
    with open("sample_porownanie_serie.csv", "w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh, delimiter=";")
        w.writerow(["seria", "zakres", "k_punktow", "blad_sredni_m", "SD_m", "MAE_m",
                    "RMSE_m", "RMSE_po_odjeciu_offsetu_m"])
        w.writerows(rows)
    made.append("sample_porownanie_serie.csv")

    print("\nZapisano {} plików:".format(len(made)))
    for m in made:
        print("  {:34s} {} kB".format(m, max(1, os.path.getsize(m) // 1024)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
