import csv
import os
import re
import sys

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

DPI = 170
SEED = 5
RNG = np.random.default_rng(SEED)      # tylko do rozrzutu punktow na wykresach
N_BOOT = 2000
SKIP_FIRST = 0       # ile pierwszych pomiarow w pliku pominac (rozbieg mediany)
ORIENT_ORDER = ["toward", "away", "left", "right", "up", "down"]
ORIENT_PL = {"toward": "do", "away": "od", "left": "lewo",
             "right": "prawo", "up": "góra", "down": "dół"}

RX_MEAS = re.compile(
    r"I:\s*(\d+)\s+DISTANCE:\s*(-?\d+\.?\d*)\s*m\s+HDG:\s*(-?\d+\.?\d*)")
RX_HDG = re.compile(r"I:\s*HDG:")
SKIP_EXT = {".png", ".csv", ".md", ".json", ".py", ".jpg", ".pdf", ".svg", ".bmp"}


# ------------------------------------------------------------------ dane
def is_log(path):
    try:
        with open(path, encoding="utf-8", errors="replace") as fh:
            head = fh.read(8000)
    except OSError:
        return False
    return ("DISTANCE:" in head) or bool(RX_HDG.search(head))


def read_log(path):
    """Skanuje caly tekst (nie linie) - odporne na sklejone/porozrywane linie UART."""
    with open(path, encoding="utf-8", errors="replace") as fh:
        text = fh.read()
    out, seen = [], set()
    for m in RX_MEAS.finditer(text):
        key = (int(m.group(1)), m.group(2), m.group(3))
        if key in seen:
            continue
        seen.add(key)
        out.append((int(m.group(1)), float(m.group(2)), float(m.group(3))))
    out.sort(key=lambda r: r[0])          # kolejnosc czasowa = kolejnosc numerow
    return out[SKIP_FIRST:]


def distance_from_name(name):
    stem = re.sub(r"\.txt$", "", name, flags=re.I)
    m = re.search(r"(\d+(?:[.,]\d+)?)\s*m(?![a-z])", stem, flags=re.I)
    return float(m.group(1).replace(",", ".")) if m else None


def classify(name):
    stem = re.sub(r"\.txt$", "", name, flags=re.I)
    low = stem.lower()
    d = distance_from_name(name)
    if d is None:
        return None
    if "rotate" in low or "obrot" in low or "obrót" in low:
        return ("rotate", d, None)
    mo = re.match(r"^\d+(?:[.,]\d+)?m_(left|right|down|up|away|toward)$", low)
    if mo:
        return ("orient", d, mo.group(1))
    if low.startswith("indoor") or low.startswith("in_"):
        return ("indoor", d, None)
    if low.startswith("outdoor") or low.startswith("out_"):
        return ("outdoor", d, None)
    return ("other", d, None)


def collect():
    series, meta = {}, {}
    for name in sorted(os.listdir(".")):
        if not os.path.isfile(name):
            continue
        if os.path.splitext(name)[1].lower() in SKIP_EXT:
            continue
        if not is_log(name):
            continue
        cls = classify(name)
        if cls is None:
            print("  pominiety (brak dystansu w nazwie): {}".format(name),
                  file=sys.stderr)
            continue
        series[name] = read_log(name)
        meta[name] = cls
    return series, meta


# ------------------------------------------------------------------ statystyka
def tau_int(x):
    """Zintegrowany czas autokorelacji (w probkach); 1 = brak korelacji.
    Sumowanie konczy sie przy pierwszej niedodatniej autokorelacji."""
    x = np.asarray(x, float)
    n = x.size
    xc = x - x.mean()
    var = float(np.dot(xc, xc)) / n
    if n < 8 or var == 0.0:
        return 1.0
    tau = 1.0
    for k in range(1, n // 3):
        rho = float(np.dot(xc[:-k], xc[k:])) / (n * var)
        if rho <= 0.0:
            break
        tau += 2.0 * rho
    return max(tau, 1.0)


def summ(x, n_boot=N_BOOT):
    """Mediana + 95% CI z bootstrapu BLOKOWEGO (ruchome bloki).

    Kolejne pomiary sa skorelowane (mediana kroczaca z okna 3 w inicjatorze,
    wolna zmiana warunkow), wiec zwykly bootstrap daje zbyt waskie przedzialy.
    Dlugosc bloku = max(5, ceil(2*tau)). Kolejnosc x musi byc czasowa.
    Zwraca tez n_eff = n / tau (efektywna liczba niezaleznych pomiarow)."""
    x = np.asarray(x, float)
    n = x.size
    tau = tau_int(x)
    b = int(min(max(5, np.ceil(2.0 * tau)), max(n // 2, 1)))
    rng = np.random.default_rng(SEED)   # ten sam wynik dla tych samych danych
    k = int(np.ceil(n / b))
    starts = rng.integers(0, n - b + 1, size=(n_boot, k))
    idx = (starts[:, :, None] + np.arange(b)).reshape(n_boot, -1)[:, :n]
    bs = np.median(x[idx], axis=1)
    return dict(med=float(np.median(x)),
                lo=float(np.percentile(bs, 2.5)),
                hi=float(np.percentile(bs, 97.5)),
                p5=float(np.percentile(x, 5)),
                p95=float(np.percentile(x, 95)),
                n=int(n), tau=float(tau), n_eff=float(n / tau), block=b)


def pl(x, nd=2):
    return "{:.{}f}".format(x, nd).replace(".", ",")


# ------------------------------------------------------------------ wykresy
def plot_dystans(items, path, title):
    """items: [(dystans, tablica_pomiarow)]"""
    items = [(t, d) for t, d in items if d.size]
    fig, ax = plt.subplots(figsize=(8.2, 6.6))
    S = [summ(d) for _, d in items]
    tv = np.array([t for t, _ in items], float)
    med = np.array([s["med"] for s in S])
    spread = 0.03 * (tv.max() / 9.0 if tv.max() > 0 else 1.0)

    for i, (t, d) in enumerate(items):
        ax.scatter(np.full(d.size, t) + RNG.normal(0, spread, d.size), d,
                   s=5, alpha=0.18, color="tab:blue", linewidths=0,
                   label="pomiary" if i == 0 else None)

    ax.errorbar(tv, med,
                yerr=[med - np.array([s["p5"] for s in S]),
                      np.array([s["p95"] for s in S]) - med],
                fmt="none", ecolor="tab:orange", elinewidth=1.0, capsize=3,
                label="5–95 percentyl")
    ax.errorbar(tv, med,
                yerr=[med - np.array([s["lo"] for s in S]),
                      np.array([s["hi"] for s in S]) - med],
                fmt="o", ms=5.5, color="tab:red", ecolor="darkred",
                elinewidth=2.0, capsize=5,
                label="mediana + 95% CI (bootstrap blokowy)")

    hi = max(max(s["p95"] for s in S), tv.max())
    lim = [0, hi * 1.12]
    ax.plot(lim, lim, "k--", lw=1, label="idealnie (y = x)")
    ax.set_xlabel("dystans rzeczywisty [m]")
    ax.set_ylabel("zmierzony dystans [m]")
    ax.set_title(title)
    ax.set_xlim(lim)
    ax.set_ylim(lim)
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8, loc="upper left")
    fig.tight_layout()
    fig.savefig(path, dpi=DPI)
    plt.close(fig)


def plot_blad(items, path, title):
    """items: [(dystans, tablica_pomiarow)]"""
    items = [(t, d) for t, d in items if d.size]
    fig, ax = plt.subplots(figsize=(8.2, 5.2))
    S = [summ(d) for _, d in items]
    tv = np.array([t for t, _ in items], float)
    med = np.array([s["med"] for s in S])
    bias = med - tv

    ax.axhline(0, color="k", lw=1, ls="--", label="błąd zerowy")
    ax.errorbar(tv, bias,
                yerr=[med - np.array([s["p5"] for s in S]),
                      np.array([s["p95"] for s in S]) - med],
                fmt="none", ecolor="tab:orange", elinewidth=1.0, capsize=3,
                alpha=0.85, label="rozrzut pojedynczego pomiaru (5–95)")
    ax.errorbar(tv, bias,
                yerr=[med - np.array([s["lo"] for s in S]),
                      np.array([s["hi"] for s in S]) - med],
                fmt="o", ms=5.5, color="tab:red", ecolor="darkred", capsize=5,
                elinewidth=2.0, label="mediana błędu + 95% CI (bootstrap blokowy)")
    ax.axhline(bias.mean(), color="tab:blue", ls=":", lw=1.8,
               label="średnia z median = {:+.2f} m".format(bias.mean()).replace(".", ","))
    if bias.size > 1:
        sd = float(bias.std(ddof=1))
        ax.fill_between([0, tv.max() * 1.05], bias.mean() - sd,
                        bias.mean() + sd, color="tab:blue", alpha=0.10,
                        label="±1 SD median ({:.2f} m)".format(sd).replace(".", ","))

    ax.set_xlabel("dystans rzeczywisty [m]")
    ax.set_ylabel("błąd (zmierzony − rzeczywisty) [m]")
    ax.set_title(title)
    ax.set_xlim(0, tv.max() * 1.05)
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(path, dpi=DPI)
    plt.close(fig)


def plot_orientacje(items, path):
    """items: [(dystans, etykieta_orientacji, tablica)] - jeden dystans, wiele orientacji."""
    fig, ax = plt.subplots(figsize=(max(7.0, 1.6 * len(items)), 5.2))
    S = [summ(d) for _, _, d in items]
    med = np.array([s["med"] for s in S])
    xs = np.arange(len(items))
    truth = items[0][0]

    ax.axhline(truth, color="k", ls="--", lw=1.2,
               label="dystans rzeczywisty {} m".format(pl(truth, 3)))
    ax.bar(xs, med, 0.55, color="tab:blue", alpha=0.3)
    ax.errorbar(xs, med,
                yerr=[med - np.array([s["p5"] for s in S]),
                      np.array([s["p95"] for s in S]) - med],
                fmt="none", ecolor="tab:orange", capsize=5, lw=1.1,
                label="5–95 percentyl")
    ax.errorbar(xs, med,
                yerr=[med - np.array([s["lo"] for s in S]),
                      np.array([s["hi"] for s in S]) - med],
                fmt="o", ms=7, color="tab:red", ecolor="darkred", capsize=7,
                lw=2.4, label="mediana + 95% CI (bootstrap blokowy)")
    for i, s in enumerate(S):
        ax.annotate("{:+.2f}".format(s["med"] - truth).replace(".", ","),
                    (i, s["med"]), xytext=(0, 11), textcoords="offset points",
                    ha="center", fontsize=9)

    ax.set_xticks(xs)
    ax.set_xticklabels(["{}\nn={}".format(ORIENT_PL.get(lab, lab), d.size)
                        for _, lab, d in items])
    ax.set_ylabel("zmierzony dystans [m]")
    ax.set_title("Stały dystans: dokładność w zależności od orientacji")
    ax.set_ylim(0, max(max(s["p95"] for s in S), truth) * 1.15)
    ax.grid(axis="y", alpha=0.3)
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(path, dpi=DPI)
    plt.close(fig)


def plot_kat(recs, truth, path, name):
    """Dystans w funkcji kata - dla plikow obrotowych (3m_rotate).
    Reflektor znajduje sie w kierunku 0 deg; HDG dodatni = zgodnie z zegarem."""
    d = np.array([r[1] for r in recs], float)
    h = np.array([r[2] for r in recs], float)

    fig, (a1, a2) = plt.subplots(1, 2, figsize=(13.4, 5.8),
                                 gridspec_kw=dict(width_ratios=[1.0, 1.15]))

    # lewy: biegunowy
    a1.remove()
    a1 = fig.add_subplot(1, 2, 1, projection="polar")
    th = np.radians(h)
    a1.scatter(th, d, s=5, alpha=0.25, color="tab:blue", label="pomiary")
    bins = np.radians(np.arange(-180, 181, 10))
    which = np.clip(np.digitize(th, bins) - 1, 0, len(bins) - 2)
    mb, cb = [], []
    for k in range(len(bins) - 1):
        m = which == k
        if m.sum() >= 5:
            mb.append(float(np.median(d[m])))
            cb.append((bins[k] + bins[k + 1]) / 2.0)
    if mb:
        a1.plot(cb, mb, "o-", color="tab:red", ms=4, lw=1.6,
                label="mediana (biny 10°)")
    a1.plot(np.linspace(0, 2 * np.pi, 200), [truth] * 200, "k--", lw=1.2,
            label="prawda {} m".format(pl(truth, 3)))
    a1.set_theta_zero_location("N")
    a1.set_theta_direction(-1)
    a1.set_rlim(0, max(10.0, float(np.percentile(d, 99)) * 1.1))
    a1.set_title("Dystans w funkcji kąta\n(0° = reflektor, dodatni zgodnie z zegarem)",
                 fontsize=10)
    a1.legend(fontsize=7.5, loc="lower left", bbox_to_anchor=(1.0, 0.0))

    # prawy: kartezjanski
    a2.scatter(h, d, s=5, alpha=0.22, color="tab:blue", label="pomiary")
    a2.axhline(truth, color="k", ls="--", lw=1.2,
               label="prawda {} m".format(pl(truth, 3)))
    a2.axvline(0, color="tab:green", ls=":", lw=1.2, label="kierunek reflektora (0°)")
    a2.set_xlabel("HDG [°]")
    a2.set_ylabel("zmierzony dystans [m]")
    a2.set_title("Obrót 360°: dystans w funkcji HDG", fontsize=10)
    a2.set_xlim(-190, 190)
    a2.grid(alpha=0.3)
    a2.legend(fontsize=8)

    fig.tight_layout()
    fig.savefig(path, dpi=DPI)
    plt.close(fig)


# ------------------------------------------------------------------ tabela
def summary_rows(cat, dist, label, d):
    s = summ(d)
    err = d - dist
    return [cat, dist, label, s["n"], round(s["n_eff"], 1), s["block"],
            round(s["med"], 3), round(s["lo"], 3), round(s["hi"], 3),
            round(s["p5"], 3), round(s["p95"], 3),
            round(s["med"] - dist, 3),
            round(float(np.mean(np.abs(err))), 3),
            round(float(np.sqrt(np.mean(err ** 2))), 3),
            round(float(np.std(d, ddof=1)) if d.size > 1 else 0.0, 3)]


def write_summary(rows, path="wyniki_podsumowanie.csv"):
    head = ["kategoria", "dystans_rz_m", "orientacja", "n", "n_eff", "dl_bloku",
            "mediana_m", "ci95_dol_m", "ci95_gora_m", "p5_m", "p95_m",
            "blad_mediany_m", "MAE_m", "RMSE_m", "SD_m"]
    with open(path, "w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh, delimiter=";")
        w.writerow(head)
        w.writerows(rows)


# ------------------------------------------------------------------ main
def main():
    series, meta = collect()
    if not series:
        print("BLAD: nie znaleziono plikow z logami.")
        return 1

    orient, indoor, outdoor, rotate = [], [], [], []
    for name, cls in meta.items():
        cat, dist = cls[0], cls[1]
        d = np.array([r[1] for r in series[name]], float)
        if not d.size:
            print("  pusty (0 pomiarow): {}".format(name), file=sys.stderr)
            continue
        if cat == "orient":
            orient.append((dist, cls[2], d))
        elif cat == "indoor":
            indoor.append((dist, d))
        elif cat == "outdoor":
            outdoor.append((dist, d))
        elif cat == "rotate":
            rotate.append((dist, name, series[name]))

    orient.sort(key=lambda x: ORIENT_ORDER.index(x[1]))
    indoor.sort(key=lambda x: x[0])
    outdoor.sort(key=lambda x: x[0])
    rotate.sort(key=lambda x: x[0])
    made, rows = [], []

    if indoor:
        plot_dystans(indoor, "fig_indoor_dystans.png",
                     "Pomiar a dystans rzeczywisty")
        plot_blad(indoor, "fig_indoor_blad.png", "Błąd systematyczny")
        made += ["fig_indoor_dystans.png", "fig_indoor_blad.png"]
        rows += [summary_rows("indoor", t, "", d) for t, d in indoor]

    if orient:
        plot_orientacje(orient, "fig_3m_orientacje.png")
        made.append("fig_3m_orientacje.png")
        rows += [summary_rows("orient", t, lab, d) for t, lab, d in orient]

    if outdoor:
        plot_dystans(outdoor, "fig_outdoor_dystans.png",
                     "Pomiar a dystans rzeczywisty")
        plot_blad(outdoor, "fig_outdoor_blad.png", "Błąd systematyczny")
        made += ["fig_outdoor_dystans.png", "fig_outdoor_blad.png"]
        rows += [summary_rows("outdoor", t, "", d) for t, d in outdoor]

    for dist, name, recs in rotate:
        stem = re.sub(r"\.txt$", "", name, flags=re.I)
        out = "fig_{}_kat.png".format(stem.lower())
        plot_kat(recs, dist, out, name)
        made.append(out)
        rows.append(summary_rows("rotate", dist, "", np.array([r[1] for r in recs])))

    write_summary(rows)
    made.append("wyniki_podsumowanie.csv")

    print("Zapisano {} plików:".format(len(made)))
    for m in made:
        print("  {:34s} {} kB".format(m, os.path.getsize(m) // 1024))
    return 0


if __name__ == "__main__":
    sys.exit(main())
