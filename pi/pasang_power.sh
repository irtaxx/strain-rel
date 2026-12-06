#!/bin/bash
# ======================================================================
#  pasang_power.sh — memasang pi_power.py sebagai layanan systemd
#
#  Jalankan sekali di Raspberry Pi, dari folder yang sama dengan pi_power.py:
#      bash pasang_power.sh                 # port /dev/serial0
#      bash pasang_power.sh /dev/ttyUSB1    # kalau memakai adaptor USB-serial kedua
#
#  Layanan ini TERPISAH dari strain-agent. strain-agent tidak diubah.
# ======================================================================
set -e

NAMA="pi-power"
PORT="${1:-/dev/serial0}"
BAUD=115200
DI="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SKRIP="$DI/pi_power.py"

echo "=== Memasang layanan $NAMA ==="
[ -f "$SKRIP" ] || { echo "GAGAL: $SKRIP tidak ada."; exit 1; }

python3 - <<'PY' || { echo "GAGAL: pyserial belum terpasang.  sudo apt install python3-serial"; exit 1; }
import serial
PY

if [ ! -e "$PORT" ]; then
    echo
    echo "PERINGATAN: $PORT belum ada."
    if [ "$PORT" = "/dev/serial0" ]; then
        echo "UART bawaan Pi belum diaktifkan. Jalankan:"
        echo "    sudo raspi-config nonint do_serial_cons 1   # matikan konsol login di serial"
        echo "    sudo raspi-config nonint do_serial_hw 0     # aktifkan port serial perangkat keras"
        echo "    sudo reboot"
        echo "Layanan tetap dipasang dan akan mencoba lagi tiap 5 detik."
    fi
fi

# Layanan yang dihentikan sebelum Pi mati. Hanya yang memang terpasang.
LAYANAN=""
if systemctl list-unit-files --no-legend 2>/dev/null | grep -q '^strain-agent\.service'; then
    LAYANAN="strain-agent"
else
    echo
    echo "PERINGATAN: strain-agent.service belum terpasang (jalankan pasang_service.sh)."
    echo "Pi tetap bisa dimatikan, tapi tanpa menghentikan strain-agent lebih dulu."
fi

echo "Skrip   : $SKRIP"
echo "Port    : $PORT @ $BAUD"
echo "Layanan : ${LAYANAN:-(tidak ada)}"

sudo tee "/etc/systemd/system/$NAMA.service" > /dev/null <<UNIT
[Unit]
Description=Pi Power - perintah mati dari ESP32
After=multi-user.target

[Service]
Type=simple
# Berjalan sebagai root karena harus bisa menghentikan layanan dan mematikan Pi.
# Tidak menerima apa pun selain satu perintah yang dijaga checksum dari port serial.
ExecStart=/usr/bin/python3 $SKRIP --port $PORT --baud $BAUD ${LAYANAN:+--layanan $LAYANAN}
Environment=PYTHONUNBUFFERED=1
Restart=always
RestartSec=5
StartLimitIntervalSec=0
TimeoutStopSec=10
StandardOutput=journal
StandardError=journal
SyslogIdentifier=$NAMA

[Install]
WantedBy=multi-user.target
UNIT

sudo systemctl daemon-reload
sudo systemctl enable "$NAMA"
sudo systemctl restart "$NAMA"
sleep 2
sudo systemctl status "$NAMA" --no-pager -l | head -12

echo
echo "======================================================================"
echo " Selesai. Perintah berguna:"
echo "   journalctl -u $NAMA -f              lihat keluarannya"
echo "   sudo systemctl stop $NAMA           hentikan (uji kabel dulu, lihat di bawah)"
echo "   python3 $SKRIP --port $PORT --dengar"
echo "        uji kabel: tampilkan apa yang dikirim ESP, tanpa mematikan apa pun"
echo "======================================================================"
