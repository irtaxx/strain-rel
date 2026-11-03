#!/usr/bin/env python3
"""
bangunkan_esp.py — periksa dan reset ESP32 dari jarak jauh.

    python3 bangunkan_esp.py

Dipakai saat port serial ada tapi tidak ada data masuk sama sekali.
Chip USB-serial (CP2102/CH340) adalah chip terpisah dari ESP32: ia
muncul di /dev begitu kabel dicolok, bahkan kalau ESP32 di belakangnya
hang, ter-reset terus, atau kehilangan daya. Jadi port yang ada tidak
membuktikan apa-apa tentang ESP32-nya.

Skrip ini mendengarkan dulu, lalu kalau sunyi, menarik jalur reset dan
mendengarkan lagi. Jalur DTR dan RTS pada chip USB-serial tersambung ke
pin GPIO0 dan EN — itu yang dipakai esptool untuk mereset papan secara
otomatis saat upload, dan bisa dipicu sendiri dari sini tanpa menyentuh
perangkatnya.

Layanan strain-agent dihentikan dulu karena dua proses tidak bisa
memakai satu port serial bersamaan, lalu DIPASTIKAN dinyalakan lagi
lewat blok finally — termasuk kalau skrip ini gagal di tengah atau
ditekan Ctrl-C. Lokasi yang jauh tidak boleh ditinggalkan dengan
layanan mati hanya karena pemeriksaan tidak selesai.
"""

import glob
import json
import os
import subprocess
import sys
import time

try:
    import serial
except ImportError:
    sys.exit("pyserial belum terpasang:  pip3 install pyserial --break-system-packages")

MAGIC = b"\xA5\x5A"
LAYANAN = "strain-agent"

H = "\033[1m"; N = "\033[0m"
HIJAU = "\033[0;32m"; MERAH = "\033[0;31m"; KUNING = "\033[0;33m"


def cari_port():
    """Port dari site.json kalau ada; kalau tidak, tebak dari /dev."""
    for kandidat in ("site.json", os.path.expanduser("~/strain-rel/site.json"),
                     os.path.expanduser("~/strain-rel/pi/site.json")):
        try:
            with open(kandidat) as f:
                p = json.load(f).get("port")
            if p and os.path.exists(p):
                return p
        except Exception:
            pass
    for pola in ("/dev/serial/by-id/*", "/dev/ttyUSB*", "/dev/ttyACM*"):
        ada = sorted(glob.glob(pola))
        if ada:
            return ada[0]
    return None


def baud():
    for kandidat in ("site.json", os.path.expanduser("~/strain-rel/site.json"),
                     os.path.expanduser("~/strain-rel/pi/site.json")):
        try:
            with open(kandidat) as f:
                return int(json.load(f).get("baud", 921600))
        except Exception:
            pass
    return 921600


def layanan_aktif():
    try:
        return subprocess.run(["systemctl", "is-active", LAYANAN],
                              capture_output=True, text=True).stdout.strip() == "active"
    except Exception:
        return False


def dengarkan(ser, detik, label):
    """Kumpulkan apa pun yang masuk selama sekian detik."""
    print(f"  Mendengarkan {detik} detik ({label})...", end="", flush=True)
    ser.reset_input_buffer()
    habis = time.time() + detik
    data = bytearray()
    while time.time() < habis:
        potong = ser.read(4096)
        if potong:
            data.extend(potong)
    print(f" {len(data):,} byte".replace(",", "."))
    return bytes(data)


def laporkan(data, detik):
    """Terjemahkan byte mentah jadi kesimpulan."""
    if not data:
        return False

    bingkai = data.count(MAGIC)
    laju = len(data) / detik

    # Baris teks diawali '#' adalah pesan diagnostik dari firmware —
    # berguna justru saat ada yang salah.
    teks = [b for b in data.split(b"\n")
            if b.strip().startswith(b"#")]
    for b in teks[:5]:
        print(f"    ESP32: {b.decode(errors='replace').strip()}")

    if bingkai:
        print(f"    {HIJAU}{bingkai} bingkai data{N} "
              f"(~{laju/1000:.1f} KB/s) — firmware sampler berjalan")
        return True

    print(f"    {KUNING}Ada byte tapi tanpa bingkai data{N} "
          f"(~{laju/1000:.1f} KB/s)")
    print(f"    Kemungkinan firmware lain, atau papan sedang boot-loop.")
    print(f"    Potongan: {data[:48]!r}")
    return True


def main():
    print()
    print(f"{H}═══ PERIKSA & BANGUNKAN ESP32 ═══{N}")

    port = cari_port()
    if not port:
        print(f"  {MERAH}● Tidak ada port serial sama sekali.{N}")
        print("    Chip USB-serial pun tidak terbaca. Periksa kabel USB —")
        print("    banyak kabel murah tidak punya jalur data — lalu daya papan.")
        print("    Lihat juga:  dmesg | grep -i usb | tail -20")
        return 1

    print(f"  Port : {port} @ {baud()}")

    perlu_nyalakan = layanan_aktif()
    if perlu_nyalakan:
        print(f"  Menghentikan {LAYANAN} sementara (port tidak bisa dibagi)...")
        subprocess.run(["sudo", "systemctl", "stop", LAYANAN], check=False)
        time.sleep(1.5)

    try:
        try:
            ser = serial.Serial(port, baud(), timeout=0.5)
        except serial.SerialException as e:
            print(f"  {MERAH}● Port tidak bisa dibuka: {e}{N}")
            return 1

        with ser:
            print()
            print(f"{H}1. Keadaan sekarang{N}")
            data = dengarkan(ser, 3, "tanpa diapa-apakan")
            if laporkan(data, 3):
                print()
                print(f"  {HIJAU}ESP32 ternyata mengirim.{N} Tidak perlu direset.")
                print(f"  Kalau agent tetap tidak menerima, masalahnya di agent,")
                print(f"  bukan di papan — lihat journalctl -u {LAYANAN} -n 50")
                return 0

            print(f"    {MERAH}Sunyi total.{N}")

            print()
            print(f"{H}2. Menarik jalur reset{N}")
            # Urutan reset baku ESP32: GPIO0 dibiarkan tinggi supaya papan
            # masuk mode jalankan, bukan mode unggah; EN ditarik rendah
            # sebentar lalu dilepas.
            ser.dtr = False      # GPIO0 tinggi -> mode jalankan
            ser.rts = True       # EN rendah    -> papan ditahan reset
            time.sleep(0.15)
            ser.rts = False      # EN dilepas   -> papan mulai boot
            print("    Pulsa reset dikirim. Menunggu papan boot...")
            time.sleep(1.2)

            data = dengarkan(ser, 5, "setelah reset")
            if laporkan(data, 5):
                print()
                print(f"  {HIJAU}ESP32 hidup kembali setelah reset.{N}")
                print(f"  Layanan akan dinyalakan lagi dan perekaman berlanjut.")
                return 0

            print(f"    {MERAH}Masih sunyi setelah reset.{N}")

        print()
        print(f"{H}Kesimpulan{N}")
        print("  Chip USB-serial terbaca, tapi ESP32 di belakangnya tidak")
        print("  menjawab reset. Itu di luar jangkauan perintah jarak jauh.")
        print()
        print("  Yang paling sering jadi sebab, berurutan:")
        print("    1. Papan kehilangan daya sendiri — kalau ESP32 disuplai")
        print("       terpisah dari USB, periksa jalur itu lebih dulu.")
        print("    2. Regulator papan rusak akibat tegangan turun saat")
        print("       pemadaman. Gejalanya persis begini: USB enumerasi,")
        print("       ESP32 tidak jalan.")
        print("    3. Flash rusak sehingga papan boot-loop tanpa keluaran.")
        print()
        print("  Langkah di lokasi: cabut-colok USB, lalu tekan tombol EN.")
        print("  Kalau tetap diam, papan perlu diganti atau di-flash ulang.")
        print()
        print("  Riwayat colok-cabut:  dmesg | grep -i -E 'usb|tty' | tail -20")
        return 2

    finally:
        if perlu_nyalakan:
            print()
            print(f"  Menyalakan {LAYANAN} kembali...")
            subprocess.run(["sudo", "systemctl", "start", LAYANAN], check=False)


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(130)
