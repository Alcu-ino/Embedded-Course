#!/usr/bin/env python3
"""
plot_telemetria.py - grafici in tempo reale della telemetria del pendolo.

Il firmware (telemetria.c) raccoglie un campione per ogni periodo di controllo
e ogni 5 periodi manda un pacchetto da 138 byte (5 campioni con timestamp)
sulla Virtual COM Port dell'ST-LINK. Questo script:
    - stampa i timestamp di ogni pacchetto e segnala i campioni mancanti
      (saltati dalla scheda a buffer pieno, o pacchetti persi sulla linea);
    - disegna:
    1. angolo del pendolo [gradi]           (180 = verticale alta)
    2. velocita' angolare misurata e stimata [rad/s]
         - misurata  : derivata grezza dell'encoder (encoder.w)
         - stimata   : stimatore dell'LQR (solo quando l'LQR e' attivo)
         - filtrata  : filtro dello swing-up (quando l'LQR non e' attivo)
    3. posizione misurata del carrello [mm]  (0 = centro dopo l'homing)
Le zone in cui l'LQR e' attivo sono evidenziate in verde. L'asse dei tempi
usa i timestamp della scheda (tick / Fs): i buchi restano buchi.

Uso:
    pip install pyserial matplotlib numpy
    python3 plot_telemetria.py --port /dev/ttyACM0
    python3 plot_telemetria.py --port /dev/ttyACM0 --finestra 20 --log prova.csv
    python3 plot_telemetria.py --csv prova.csv            (riapre un log salvato)
    python3 plot_telemetria.py --csv prova.csv --png prova.png   (salva l'immagine)
    python3 plot_telemetria.py --port /dev/ttyACM0 --senza-stampa (niente timestamp a terminale)

Fs del firmware = 250 Hz: --fs 250 (default). Serve a convertire i tick in secondi.
"""
import argparse
import csv
import struct
import sys
import threading
import time
from collections import deque

import numpy as np

SYNC = b"\xAA\x55"
N_CAMPIONI = 5                      # TELEM_N_CAMPIONI
LEN_CAMPIONE = 26
LEN = 6 + N_CAMPIONI * LEN_CAMPIONE + 2     # 138 byte
FMT_CAMPIONE = "<IfffffBx"
ST_LQR = 0x01
ST_GUASTO = 0x02
CAMPI = ["t", "tick", "angolo_deg", "w_mis", "w_lqr", "w_su", "p_m", "lqr", "guasto"]


def crc16(data: bytes) -> int:
    """CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF (come telemetria.c)."""
    c = 0xFFFF
    for x in data:
        c ^= x << 8
        for _ in range(8):
            c = ((c << 1) ^ 0x1021) & 0xFFFF if c & 0x8000 else (c << 1) & 0xFFFF
    return c


class Parser:
    """Ricostruisce i pacchetti dal flusso seriale (spezzato in modo qualsiasi).
    Restituisce (n_pacchetto, saltati, [5 campioni])."""

    def __init__(self):
        self.buf = bytearray()
        self.crc_err = 0

    def feed(self, dati: bytes):
        self.buf += dati
        out = []
        while True:
            i = self.buf.find(SYNC)
            if i < 0:
                del self.buf[:-1]
                break
            if i > 0:
                del self.buf[:i]
            if len(self.buf) < LEN:
                break
            t = bytes(self.buf[:LEN])
            if crc16(t[2:LEN - 2]) == struct.unpack_from("<H", t, LEN - 2)[0]:
                n_pk, n_c, saltati = struct.unpack_from("<HBB", t, 2)
                campioni = [struct.unpack_from(FMT_CAMPIONE, t, 6 + i * LEN_CAMPIONE)
                            for i in range(min(n_c, N_CAMPIONI))]
                out.append((n_pk, saltati, campioni))
                del self.buf[:LEN]
            else:
                self.crc_err += 1
                del self.buf[:1]
        return out


class Dati:
    """Buffer circolare dei campioni, scritto dal thread seriale."""

    def __init__(self, n):
        self.lock = threading.Lock()
        self.col = {k: deque(maxlen=n) for k in CAMPI}
        self.mancanti = 0           # campioni mancanti secondo i timestamp
        self.saltati_scheda = 0     # campioni che la scheda dichiara di aver scartato
        self.pacchetti = 0
        self.pk_persi = 0
        self.tick_prec = None
        self.pk_prec = None

    def aggiungi_pacchetto(self, n_pk, saltati, campioni, dt):
        """Aggiunge i 5 campioni; restituisce le righe e i campioni mancanti prima."""
        with self.lock:
            self.pacchetti += 1
            self.saltati_scheda += saltati
            if self.pk_prec is not None:
                self.pk_persi += max(0, ((n_pk - self.pk_prec) & 0xFFFF) - 1)
            self.pk_prec = n_pk
            righe, buco = [], 0
            for (tick, ang, w_mis, w_lqr, w_su, p, st) in campioni:
                if self.tick_prec is not None:
                    gap = (tick - self.tick_prec) & 0xFFFFFFFF
                    if gap > 1:
                        buco += gap - 1
                        # NaN nel buco: la linea del grafico si interrompe
                        for k in CAMPI:
                            self.col[k].append(np.nan if k != "t" else (self.tick_prec + 1) * dt)
                self.tick_prec = tick
                lqr = 1 if st & ST_LQR else 0
                riga = (tick * dt, tick, ang, w_mis, w_lqr if lqr else np.nan,
                        np.nan if lqr else w_su, p, lqr, 1 if st & ST_GUASTO else 0)
                for k, v in zip(CAMPI, riga):
                    self.col[k].append(v)
                righe.append(riga)
            self.mancanti += buco
            return righe, buco

    def copia(self):
        with self.lock:
            return {k: np.array(v, dtype=float) for k, v in self.col.items()}


def stampa_pacchetto(n_pk, saltati, righe, buco, dt):
    """Una riga a terminale per pacchetto: numero, timestamp dei 5 campioni, buchi."""
    ticks = " ".join("%7d" % r[1] for r in righe)
    t0, t1 = righe[0][0], righe[-1][0]
    nota = ""
    if buco:
        nota += "   <-- mancano %d campioni prima di questo pacchetto" % buco
    if saltati:
        nota += "   (la scheda ne ha saltati %d: buffer pieno)" % saltati
    print("pk %5d  tick %s   t = %8.3f .. %8.3f s%s" % (n_pk, ticks, t0, t1, nota), flush=True)


def scrivi_log(log, righe):
    for r in righe:
        log.writerow(["%.4f" % r[0], r[1]] + ["%.6g" % x for x in r[2:7]] + [r[7], r[8]])


def lettore(ser, dati, parser, dt, log, stop, stampa):
    while not stop.is_set():
        b = ser.read(ser.in_waiting or 1)
        if not b:
            continue
        for (n_pk, saltati, campioni) in parser.feed(b):
            righe, buco = dati.aggiungi_pacchetto(n_pk, saltati, campioni, dt)
            if stampa:
                stampa_pacchetto(n_pk, saltati, righe, buco, dt)
            if log is not None:
                scrivi_log(log, righe)


def zone_lqr(ax, t, lqr):
    """Evidenzia gli intervalli in cui l'LQR e' attivo."""
    if len(t) == 0:
        return
    d = np.diff(np.concatenate(([0], np.nan_to_num(lqr).astype(int), [0])))
    for a, b in zip(np.where(d == 1)[0], np.where(d == -1)[0]):
        ax.axvspan(t[a], t[b - 1], color="tab:green", alpha=0.12, lw=0)


def disegna(fig, axs, d, finestra=None):
    for ax in axs:
        ax.clear()
    t = d["t"]
    if finestra and len(t):
        m = t >= t[-1] - finestra
        d = {k: v[m] for k, v in d.items()}
        t = d["t"]

    # il passaggio 360 -> 0 (pendolo in basso) non e' un salto vero: si interrompe la linea
    ang = d["angolo_deg"].copy()
    if len(ang) > 1:
        ang[1:][np.abs(np.diff(d["angolo_deg"])) > 180.0] = np.nan
    axs[0].plot(t, ang, color="tab:blue", lw=1)
    axs[0].set_ylim(-5, 365)
    axs[0].set_yticks([0, 90, 180, 270, 360])
    axs[0].axhline(180, color="k", lw=0.6, ls=":")
    axs[0].set_ylabel("angolo [gradi]")

    axs[1].plot(t, d["w_mis"], color="0.6", lw=0.8, label="misurata (encoder)")
    axs[1].plot(t, d["w_lqr"], color="tab:red", lw=1.2, label="stimata (LQR)")
    axs[1].plot(t, d["w_su"], color="tab:orange", lw=1.2, label="filtrata (swing-up)")
    axs[1].set_ylabel("vel. angolare [rad/s]")
    axs[1].legend(loc="upper left", fontsize=8, ncol=3)

    axs[2].plot(t, d["p_m"] * 1000.0, color="tab:purple", lw=1)
    axs[2].axhline(0, color="k", lw=0.6, ls=":")
    axs[2].set_ylabel("posizione [mm]")
    axs[2].set_xlabel("tempo [s]  (verde = LQR attivo)")

    for ax in axs:
        zone_lqr(ax, t, d["lqr"])
        ax.grid(True, alpha=0.3)
    g = np.nan_to_num(d["guasto"]) > 0
    if len(t) and g.any():
        tg = t[np.argmax(g)]
        for ax in axs:
            ax.axvline(tg, color="k", lw=1.5)
        axs[0].set_title("GUASTO (finecorsa) a t = %.2f s" % tg, color="tab:red")


def carica_csv(nome):
    righe = list(csv.DictReader(open(nome)))
    d = {k: np.array([float(r[k]) if r[k] not in ("", "nan") else np.nan for r in righe])
         for k in CAMPI}
    # buchi nei timestamp: NaN in mezzo cosi' la linea si interrompe
    if len(d["tick"]) > 1:
        buchi = np.where(np.diff(d["tick"]) > 1)[0] + 1
        for k in CAMPI:
            d[k] = np.insert(d[k], buchi, np.nan if k != "t" else d["t"][buchi - 1])
    return d


def main():
    ap = argparse.ArgumentParser(description="Telemetria pendolo: grafici in tempo reale")
    ap.add_argument("--port", help="porta seriale ST-LINK VCP (/dev/ttyACM0, COMx)")
    ap.add_argument("--baud", type=int, default=921600, help="deve coincidere con TELEM_BAUD")
    ap.add_argument("--fs", type=float, default=250.0, help="Fs del firmware [Hz]: tick -> secondi")
    ap.add_argument("--finestra", type=float, default=10.0, help="secondi mostrati in tempo reale")
    ap.add_argument("--log", help="salva tutte le trame in questo CSV")
    ap.add_argument("--csv", help="riapre un CSV salvato invece di leggere la seriale")
    ap.add_argument("--png", help="con --csv: salva il grafico in un'immagine invece di mostrarlo")
    ap.add_argument("--senza-stampa", action="store_true", help="non stampa i timestamp a terminale")
    args = ap.parse_args()

    if args.png:
        import matplotlib
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    # ---- modalita' offline: grafico di un log ----
    if args.csv:
        d = carica_csv(args.csv)
        fig, axs = plt.subplots(3, 1, sharex=True, figsize=(12, 8))
        disegna(fig, axs, d)
        fig.suptitle(args.csv)
        fig.tight_layout()
        if args.png:
            fig.savefig(args.png, dpi=120)
            print("Grafico salvato in", args.png)
        else:
            plt.show()
        return

    if not args.port:
        ap.error("serve --port (oppure --csv per riaprire un log)")

    import serial
    ser = serial.Serial(args.port, args.baud, timeout=0.05)
    ser.reset_input_buffer()

    fh = log = None
    if args.log:
        fh = open(args.log, "w", newline="")
        log = csv.writer(fh)
        log.writerow(CAMPI)

    dati = Dati(int(args.finestra * args.fs * 1.2) + 10)
    parser = Parser()
    stop = threading.Event()
    th = threading.Thread(target=lettore, args=(ser, dati, parser, 1.0 / args.fs, log, stop,
                                                not args.senza_stampa), daemon=True)
    th.start()

    fig, axs = plt.subplots(3, 1, sharex=True, figsize=(12, 8))
    plt.ion()
    plt.show()
    print("In ascolto su %s @ %d baud. Chiudi la finestra per uscire." % (args.port, args.baud))
    try:
        while plt.fignum_exists(fig.number):
            d = dati.copia()
            if len(d["t"]):
                disegna(fig, axs, d, args.finestra)
                fig.suptitle("pacchetti %d   campioni mancanti %d (saltati dalla scheda %d, "
                             "pacchetti persi in linea %d)   errori CRC %d"
                             % (dati.pacchetti, dati.mancanti, dati.saltati_scheda,
                                dati.pk_persi, parser.crc_err), fontsize=9)
            fig.canvas.draw_idle()
            plt.pause(0.1)                   # ~10 aggiornamenti al secondo
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        th.join(timeout=1.0)
        ser.close()
        if fh is not None:
            fh.close()
            print("Log salvato in", args.log)


if __name__ == "__main__":
    main()
