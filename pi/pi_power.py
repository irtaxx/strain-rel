#!/usr/bin/env python3
"""
pi_power.py — Raspberry Pi mendengarkan perintah mati dari ESP32.

Layanan kecil ini berjalan sendiri, TERPISAH dari strain_agent.py, dan
hanya punya dua tugas lewat satu kabel serial ke ESP32:

  1. Mengirim denyut ("$HB") tiap beberapa detik, supaya ESP tahu Pi
     hidup dan layanannya jalan.
  2. Saat ESP mengirim "$SHUTDOWN", menghentikan strain-agent dengan
     bersih (arsip ditutup, antrean tersimpan), menyinkronkan kartu SD,
     memberi tahu ESP ("$BYE"), lalu mematikan Pi. Sesudah itu ESP
     menunggu sebentar dan memutus daya lewat relay.

Kenapa terpisah dari strain_agent.py: agent memegang port USB data dan
sering di-restart saat pembaruan. Kalau kendali daya ikut di dalamnya,
agent yang macet berarti Pi tidak bisa dimatikan dari jauh.

Protokol (teks, satu baris per pesan, gaya NMEA):

    $ISI*HH\\n        HH = XOR seluruh karakter ISI, dua digit heksa besar

    ESP -> Pi : $SHUTDOWN    matikan sekarang
                $PING        tanda kabel hidup (hanya dicatat di mode --dengar)
    Pi -> ESP : $HB          denyut berkala
                $STOPPING    perintah diterima, sedang menghentikan layanan
                $BYE         layanan sudah berhenti, Pi mati sekarang

Baris dengan checksum salah atau terpotong dibuang. Satu byte rusak di
kabel tidak boleh sampai mematikan Pi.

Kabel (3 kawat, keduanya 3,3 V, jangan ke 5 V):
    Pi GPIO14 (TXD, pin 8)  -> ESP32 RX2 (GPIO16)
    Pi GPIO15 (RXD, pin 10) <- ESP32 TX2 (GPIO17)
    Pi GND                  -- ESP32 GND
"""

import argparse
import os
import shlex
import signal
import subprocess
import sys
import time

try:
    import serial
except ImportError:
    sys.exit("pyserial belum terpasang:  sudo apt install python3-serial")


# ---------------------------------------------------------------------
#  Protokol
# ---------------------------------------------------------------------

def checksum(isi: str) -> int:
    c = 0
    for ch in isi.encode("ascii"):
        c ^= ch
    return c


def bungkus(isi: str) -> bytes:
    return f"${isi}*{checksum(isi):02X}\n".encode("ascii")


def urai(baris: bytes):
    """Isi pesan kalau barisnya utuh dan checksum-nya cocok; selain itu None."""
    try:
        t = baris.decode("ascii").strip()
    except UnicodeDecodeError:
        return None
    if len(t) < 5 or t[0] != "$" or t[-3] != "*":
        return None
    isi, hh = t[1:-3], t[-2:]
    try:
        if int(hh, 16) != checksum(isi):
            return None
    except ValueError:
        return None
    return isi


def log(*a):
    print(time.strftime("%H:%M:%S"), *a, flush=True)


# ---------------------------------------------------------------------
#  Penghubung
# ---------------------------------------------------------------------

class PiPower:
    def __init__(self, args):
        self.a = args
        self.ser = None
        self.jalan = True
        self.sedang_mati = False
        self.selesai_mati = False
        self.buf = bytearray()
        self.t_hb = 0.0
        self.t_tutup = 0.0

    def buka(self):
        """Buka port; kalau gagal, coba lagi terus. Lokasi jauh tidak boleh
        ditinggal dengan layanan yang mati hanya karena kabel belum tercolok."""
        # Port yang baru saja terputus tidak dibuka lagi seketika: port yang
        # terbuka tapi tak bisa dibaca (dipakai proses lain, adaptor lepas-pasang)
        # akan membuat putaran buka-putus berjalan ribuan kali per detik.
        sisa = self.t_tutup + self.a.coba_ulang - time.monotonic()
        if sisa > 0:
            time.sleep(sisa)
        while self.jalan:
            try:
                self.ser = serial.Serial(self.a.port, self.a.baud, timeout=0.2)
                self.ser.reset_input_buffer()
                log(f"Port {self.a.port} @ {self.a.baud} terbuka")
                return
            except (serial.SerialException, OSError) as e:
                log(f"Port belum bisa dibuka ({e}); coba lagi {self.a.coba_ulang:.0f} detik")
                time.sleep(self.a.coba_ulang)

    def kirim(self, isi):
        try:
            self.ser.write(bungkus(isi))
            self.ser.flush()
        except (serial.SerialException, OSError) as e:
            log(f"Gagal menulis ke port: {e}")
            self.tutup()

    def tutup(self):
        try:
            if self.ser:
                self.ser.close()
        except Exception:
            pass
        self.ser = None
        self.t_tutup = time.monotonic()

    def jalankan(self, perintah: str, batas: float) -> bool:
        """Jalankan perintah luar tanpa shell. True kalau selesai dengan kode 0."""
        try:
            r = subprocess.run(shlex.split(perintah), timeout=batas,
                               stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
            if r.returncode != 0:
                log(f"  '{perintah}' kode {r.returncode}: {r.stdout.strip()[:200]}")
            return r.returncode == 0
        except subprocess.TimeoutExpired:
            log(f"  '{perintah}' melewati {batas:.0f} detik")
            return False
        except (OSError, ValueError) as e:
            log(f"  '{perintah}' gagal dijalankan: {e}")
            return False

    def matikan(self):
        """Urutan mati. Hanya dipanggil sekali; sesudahnya Pi tidak kembali ke loop."""
        self.sedang_mati = True
        log("Perintah SHUTDOWN diterima dari ESP")
        self.kirim("STOPPING")

        for nama in self.a.layanan:
            log(f"Menghentikan {nama} ...")
            ok = self.jalankan(self.a.perintah_stop.format(layanan=nama), self.a.batas_stop)
            log(f"  {nama}: {'berhenti' if ok else 'GAGAL berhenti, lanjut'}")

        log("Menyinkronkan kartu SD ...")
        self.jalankan("sync", 30)

        # Tiga kali supaya satu baris yang rusak tidak membuat ESP menunggu
        # sampai batas waktu terpanjangnya.
        for _ in range(3):
            self.kirim("BYE")
            time.sleep(0.3)

        log("Mematikan Raspberry Pi")
        self.jalankan(self.a.perintah_mati, 30)

        # Sampai di sini Pi sedang dalam proses mati (atau perintah matinya
        # tidak bekerja). Jangan kembali mengirim denyut seolah hidup; ESP
        # memutus daya sendiri setelah batas waktunya. Loop utama tetap
        # membaca port supaya SHUTDOWN yang terlambat dijawab BYE.
        self.selesai_mati = True

    def proses(self, isi: str):
        if self.a.dengar:
            log(f"Diterima dari ESP: ${isi}" + ("   (tidak dijalankan: mode --dengar)"
                                              if isi == "SHUTDOWN" else ""))
            return
        if isi == "SHUTDOWN" and not self.sedang_mati:
            self.matikan()
        elif isi == "SHUTDOWN":
            self.kirim("BYE" if self.selesai_mati else "STOPPING")

    def putaran(self):
        self.buka()
        while self.jalan:
            if self.ser is None:
                self.buka()
                continue

            sekarang = time.monotonic()
            if sekarang - self.t_hb >= self.a.hb and not self.sedang_mati:
                self.t_hb = sekarang
                self.kirim("HB")
                if self.ser is None:
                    continue

            try:
                data = self.ser.read(256)
            except (serial.SerialException, OSError) as e:
                log(f"Port terputus: {e}")
                self.tutup()
                continue

            if not data:
                continue
            self.buf.extend(data)
            # Penyangga dibatasi: derau tanpa akhir baris tidak boleh membengkak.
            if len(self.buf) > 4096:
                del self.buf[:-256]

            while b"\n" in self.buf:
                i = self.buf.index(b"\n")
                baris = bytes(self.buf[:i])
                del self.buf[:i + 1]
                isi = urai(baris)
                if isi is not None:
                    self.proses(isi)
                elif self.a.dengar and baris.strip():
                    log(f"Baris tidak sah (checksum/format salah): {baris[:60]!r}")

    def berhenti(self, *_):
        self.jalan = False


def main():
    ap = argparse.ArgumentParser(description="Pi mendengarkan perintah mati dari ESP32")
    ap.add_argument("--port", default="/dev/serial0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--layanan", nargs="*", default=["strain-agent"],
                    help="layanan systemd yang dihentikan sebelum Pi mati")
    ap.add_argument("--hb", type=float, default=5.0, help="selang denyut, detik")
    ap.add_argument("--coba-ulang", type=float, default=5.0)
    ap.add_argument("--batas-stop", type=float, default=60.0,
                    help="detik maksimum menunggu satu layanan berhenti")
    ap.add_argument("--perintah-stop", default="systemctl stop {layanan}")
    ap.add_argument("--perintah-mati", default="systemctl poweroff")
    ap.add_argument("--dengar", action="store_true",
                    help="uji kabel: tampilkan semua yang diterima dari ESP, "
                         "kirim denyut, tetapi JANGAN mematikan apa pun")
    a = ap.parse_args()

    p = PiPower(a)
    signal.signal(signal.SIGTERM, p.berhenti)
    signal.signal(signal.SIGINT, p.berhenti)
    log(f"pi_power mulai; layanan yang dihentikan saat mati: {', '.join(a.layanan) or '-'}")
    p.putaran()
    p.tutup()


if __name__ == "__main__":
    main()
