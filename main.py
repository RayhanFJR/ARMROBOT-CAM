"""
main.py — Hub Interaktif ARMROBOT-CAM
=====================================
Antarmuka terpusat untuk semua fungsi robot arm + kamera.

Jalankan:
    python main.py
    python main.py --port COM5          (langsung set port serial)
    python main.py --source 3           (kamera index 3)
    python main.py --port COM5 --source 3

Fitur utama:
  [1] Kalibrasi Kamera       — jalankan calibrate_camera.py
  [2] Orange Tracker          — jalankan orange_tracker_charuco1.py
  [3] Gerakkan Robot (Kamera) — deteksi target → IK → kirim ke robot
  [4] Gerakkan Robot (Manual) — input XYZ / joint angles langsung
  [5] FK Interaktif           — explore posisi EE dengan atur joint
  [6] Simulasi Visual 3D     — animasi trajectory di matplotlib
  [7] Serial CLI              — komunikasi langsung ke ESP32
  [8] Pick & Place            — full sequence pick & place
  [0] Pengaturan              — ubah port, source kamera, parameter
  [c] CLI Mode                — ketik perintah bebas (seperti terminal)
  [q] Keluar
"""
import os
import sys
import subprocess
import json
import shlex
import math
import time

# Direktori
BASE_DIR = os.path.dirname(os.path.abspath(__file__))
CAMERA_DIR = os.path.join(BASE_DIR, "camera")
CONTROL_DIR = os.path.join(BASE_DIR, "control")

# ============================================================================
#  WARNA TERMINAL (ANSI escape, Windows 10+ support)
# ============================================================================
os.system("")  # enable ANSI on Windows

RESET  = "\033[0m"
BOLD   = "\033[1m"
DIM    = "\033[2m"
RED    = "\033[91m"
GREEN  = "\033[92m"
YELLOW = "\033[93m"
BLUE   = "\033[94m"
CYAN   = "\033[96m"
MAGENTA = "\033[95m"
WHITE  = "\033[97m"
BG_BLUE = "\033[44m"
BG_DARK = "\033[40m"


# ============================================================================
#  STATE — pengaturan global yang bisa diubah saat runtime
# ============================================================================
class Config:
    port: str = ""
    baud: int = 115200
    source: str = "0"
    width: int = 1280
    height: int = 720
    calib_file: str = os.path.join(CAMERA_DIR, "calib.npz")
    pose_file: str = os.path.join(CAMERA_DIR, "pose.npz")
    target_file: str = os.path.join(CAMERA_DIR, "target.json")
    urdf: str = os.path.join(CONTROL_DIR, "arm.urdf")
    z_offset: float = 0.05
    pitch: str = ""          # kosong = bebas, isi angka = kunci pitch (deg)
    safe_z: str = ""         # kosong = off, isi angka = approach 2-fase (m)
    scale_x: float = 1.0
    scale_y: float = 1.0
    offset_x: float = 0.0
    offset_y: float = 0.0

cfg = Config()


# ============================================================================
#  UTILITAS
# ============================================================================
def clear():
    os.system("cls" if os.name == "nt" else "clear")


def pause(msg="Tekan Enter untuk lanjut..."):
    input(f"\n  {DIM}{msg}{RESET}")


def banner():
    clear()
    print(f"""
{BG_BLUE}{WHITE}{BOLD}  ╔══════════════════════════════════════════════════════╗  {RESET}
{BG_BLUE}{WHITE}{BOLD}  ║           🤖  ARMROBOT-CAM  Control Hub  🤖          ║  {RESET}
{BG_BLUE}{WHITE}{BOLD}  ╚══════════════════════════════════════════════════════╝  {RESET}
""")


def header(title):
    clear()
    w = 56
    print(f"\n  {CYAN}{BOLD}{'═' * w}{RESET}")
    print(f"  {CYAN}{BOLD}  {title}{RESET}")
    print(f"  {CYAN}{BOLD}{'═' * w}{RESET}\n")


def status_bar():
    port_str = f"{GREEN}{cfg.port}{RESET}" if cfg.port else f"{RED}belum di-set{RESET}"
    cam_str = f"{GREEN}source={cfg.source}{RESET}"
    calib_ok = os.path.isfile(cfg.calib_file)
    pose_ok = os.path.isfile(cfg.pose_file)
    calib_str = f"{GREEN}✓{RESET}" if calib_ok else f"{RED}✗{RESET}"
    pose_str = f"{GREEN}✓{RESET}" if pose_ok else f"{RED}✗{RESET}"
    print(f"  {DIM}Port:{RESET} {port_str}  {DIM}│{RESET}  {DIM}Kamera:{RESET} {cam_str}  "
          f"{DIM}│{RESET}  {DIM}Calib:{RESET} {calib_str}  {DIM}Pose:{RESET} {pose_str}")
    print()


def run_script(script_path, args=None, cwd=None):
    """Jalankan script Python sebagai subprocess."""
    cmd = [sys.executable, script_path] + (args or [])
    print(f"\n  {DIM}$ {' '.join(cmd)}{RESET}\n")
    try:
        subprocess.run(cmd, cwd=cwd or os.path.dirname(script_path))
    except KeyboardInterrupt:
        print(f"\n  {YELLOW}Dihentikan (Ctrl+C){RESET}")
    except Exception as e:
        print(f"\n  {RED}Error: {e}{RESET}")


def ask(prompt, default=""):
    """Input dengan default value."""
    suffix = f" [{default}]" if default else ""
    val = input(f"  {prompt}{DIM}{suffix}{RESET}: ").strip()
    return val if val else default


def ask_port():
    """Minta port jika belum di-set."""
    if not cfg.port:
        print(f"  {YELLOW}Port serial belum di-set.{RESET}")
        cfg.port = ask("Masukkan port (mis. COM5)", "")
        if not cfg.port:
            print(f"  {RED}Port diperlukan untuk fungsi ini.{RESET}")
            return False
    return True


# ============================================================================
#  MENU FUNCTIONS
# ============================================================================

def menu_calibrate():
    """[1] Kalibrasi Kamera"""
    header("📷  Kalibrasi Kamera (ChArUco)")
    print(f"""  Langkah:
    1. Letakkan board ChArUco di depan kamera
    2. Tekan {BOLD}SPASI{RESET} untuk ambil frame (min. 15 frame)
       Gerakkan & miringkan board ke berbagai posisi
    3. Tekan {BOLD}K{RESET} untuk hitung kalibrasi → {CYAN}calib.npz{RESET}
    4. Tekan {BOLD}Q{RESET} untuk keluar

  {DIM}Kamera source: {cfg.source} | Resolusi: {cfg.width}x{cfg.height}{RESET}
""")
    source = ask("Kamera source", cfg.source)

    args = ["--source", source,
            "--width", str(cfg.width), "--height", str(cfg.height),
            "--out", cfg.calib_file]

    run_script(os.path.join(CAMERA_DIR, "calibrate_camera.py"), args)
    pause()


def menu_tracker():
    """[2] Orange Tracker"""
    header("🟠  Orange Tracker (ChArUco)")
    print(f"""  Tombol:
    {BOLD}B{RESET} = Set/simpan pose board (ChArUco 30 frame)
        → Setelahnya bisa adjust posisi lewat slider
    {BOLD}B{RESET} (lagi) = Simpan pose yang sudah di-adjust
    {BOLD}N{RESET} = Reset adjustment ke 0
    {BOLD}G{RESET} = Simpan target.json (posisi objek oranye)
    {BOLD}R{RESET} = Rekam CSV tracking
    {BOLD}Q{RESET} = Keluar

  {DIM}Output: pose.npz, target.json{RESET}
""")
    source = ask("Kamera source", cfg.source)
    plane_z = ask("Plane Z / tinggi objek dari board (mm)", "0")

    args = ["--source", source,
            "--width", str(cfg.width), "--height", str(cfg.height),
            "--calib", cfg.calib_file,
            "--pose", cfg.pose_file,
            "--plane-z", plane_z]

    run_script(os.path.join(CAMERA_DIR, "orange_tracker_charuco1.py"), args)
    pause()


def menu_move_camera():
    """[3] Gerakkan Robot — target dari kamera"""
    header("🎯  Gerakkan Robot (Target Kamera)")

    if not os.path.isfile(cfg.target_file):
        print(f"  {RED}File target.json belum ada!{RESET}")
        print(f"  Jalankan Orange Tracker dulu (menu 2), tekan G untuk simpan target.")
        pause()
        return

    with open(cfg.target_file) as f:
        tgt = json.load(f)
    print(f"  Target dari kamera:")
    print(f"    X = {tgt.get('x_mm', '?'):.1f} mm")
    print(f"    Y = {tgt.get('y_mm', '?'):.1f} mm")
    print(f"    plane_z = {tgt.get('plane_z_mm', 0):.1f} mm")
    print()

    if not ask_port():
        pause()
        return

    z_off = ask("Z offset EE di atas target (m)", str(cfg.z_offset))
    pitch_input = ask("Pitch tool (deg, kosong = bebas)", cfg.pitch)
    safe_z_input = ask("Safe Z untuk approach 2-fase (m, kosong = off)", cfg.safe_z)
    dry_run = ask("Dry run saja? (y/N)", "n")

    args = ["--goal-tracker", cfg.target_file,
            "--z-offset", z_off,
            "--scale-x", str(cfg.scale_x),
            "--scale-y", str(cfg.scale_y),
            "--offset-x", str(cfg.offset_x),
            "--offset-y", str(cfg.offset_y)]

    if pitch_input:
        args += ["--pitch", pitch_input]
    if safe_z_input:
        args += ["--safe-z", safe_z_input]

    if dry_run.lower() == "y":
        args += ["--dry-run", "--plot"]
    else:
        args += ["--port", cfg.port, "--baud", str(cfg.baud)]

    run_script(os.path.join(CONTROL_DIR, "run_experiment1.py"), args, cwd=CONTROL_DIR)
    pause()


def menu_move_manual():
    """[4] Gerakkan Robot — input manual"""
    header("🕹️  Gerakkan Robot (Manual)")
    print(f"""  Mode:
    {BOLD}1{RESET} = Goal XYZ  (posisi EE dalam meter → IK otomatis)
    {BOLD}2{RESET} = Goal Q    (joint angles dalam derajat)
    {BOLD}3{RESET} = Kirim perintah langsung (mis. 'm' = home, 'p' = place)
""")
    mode = ask("Pilih mode (1/2/3)", "1")

    if mode == "1":
        x = ask("X (m)", "0.15")
        y = ask("Y (m)", "0.20")
        z = ask("Z (m)", "0.12")
        pitch_input = ask("Pitch tool (deg, kosong = bebas)", cfg.pitch)
        dry_run = ask("Dry run saja? (y/N)", "n")

        args = ["--goal-xyz", x, y, z]
        if pitch_input:
            args += ["--pitch", pitch_input]
        if dry_run.lower() == "y":
            args += ["--dry-run", "--plot"]
        else:
            if not ask_port():
                pause()
                return
            args += ["--port", cfg.port, "--baud", str(cfg.baud)]

        run_script(os.path.join(CONTROL_DIR, "run_experiment1.py"), args, cwd=CONTROL_DIR)

    elif mode == "2":
        angles = ask("Joint angles (deg), 5 nilai spasi", "0 0 0 0 0")
        parts = angles.split()
        if len(parts) != 5:
            print(f"  {RED}Harus 5 nilai joint!{RESET}")
            pause()
            return
        dry_run = ask("Dry run saja? (y/N)", "n")

        args = ["--goal-q"] + parts
        if dry_run.lower() == "y":
            args += ["--dry-run", "--plot"]
        else:
            if not ask_port():
                pause()
                return
            args += ["--port", cfg.port, "--baud", str(cfg.baud)]

        run_script(os.path.join(CONTROL_DIR, "run_experiment1.py"), args, cwd=CONTROL_DIR)

    elif mode == "3":
        if not ask_port():
            pause()
            return
        print(f"\n  {DIM}Perintah umum: m = home, p = place, Q 6 <val> = gripper{RESET}")
        cmd_str = ask("Perintah")
        if cmd_str:
            try:
                import serial
                ser = serial.Serial(cfg.port, cfg.baud, timeout=2.0)
                time.sleep(2.0)
                ser.reset_input_buffer()
                ser.write((cmd_str + "\n").encode())
                print(f"  {GREEN}Terkirim: {cmd_str}{RESET}")
                # Baca respon
                deadline = time.time() + 5.0
                while time.time() < deadline:
                    line = ser.readline().decode(errors="ignore").strip()
                    if line:
                        print(f"  ESP> {line}")
                    if "selesai" in line.lower() or "DONE" in line or "PONG" in line:
                        break
                ser.close()
            except Exception as e:
                print(f"  {RED}Error: {e}{RESET}")
    else:
        print(f"  {RED}Mode tidak dikenal.{RESET}")

    pause()


def menu_fk():
    """[5] FK Interaktif"""
    header("📐  FK Interaktif")
    print(f"  Atur joint angles, lihat posisi EE secara real-time di terminal.\n")

    start = ask("Konfigurasi awal (5 joint deg, kosong = semua 0)", "")
    step = ask("Step naik/turun per +/- (deg)", "5")

    args = ["--step", step]
    if start:
        args += ["--start"] + start.split()

    run_script(os.path.join(CONTROL_DIR, "fk_interactive.py"), args, cwd=CONTROL_DIR)
    pause()


def menu_simulation():
    """[6] Simulasi Visual 3D"""
    header("🎬  Simulasi Visual 3D")
    print(f"""  Mode:
    {BOLD}1{RESET} = Goal XYZ (posisi EE)
    {BOLD}2{RESET} = Goal Q (joint angles)
""")
    mode = ask("Pilih mode (1/2)", "1")

    if mode == "1":
        x = ask("X (m)", "0.10")
        y = ask("Y (m)", "0.18")
        z = ask("Z (m)", "0.14")
        pitch_input = ask("Pitch tool (deg, kosong = bebas)", "")
        speed = ask("Kecepatan animasi (1 = realtime)", "1")

        args = ["--goal-xyz", x, y, z, "--speed", speed]
        if pitch_input:
            args += ["--pitch", pitch_input]
    elif mode == "2":
        angles = ask("Goal joint angles (deg), 5 nilai", "30 20 -30 10 0")
        speed = ask("Kecepatan animasi (1 = realtime)", "1")
        args = ["--goal-q"] + angles.split() + ["--speed", speed]
    else:
        print(f"  {RED}Mode tidak dikenal.{RESET}")
        pause()
        return

    start = ask("Start Q (5 joint deg, kosong = semua 0)", "")
    if start:
        args += ["--start-q"] + start.split()

    run_script(os.path.join(CONTROL_DIR, "sim_visual.py"), args, cwd=CONTROL_DIR)
    pause()


def menu_serial_cli():
    """[7] Serial CLI"""
    header("🔌  Serial CLI (Debug ESP32)")

    if not ask_port():
        pause()
        return

    print(f"  Ketik perintah, Enter untuk kirim.")
    print(f"  Ketik 'exit' atau Ctrl+C untuk keluar.\n")

    run_script(os.path.join(CONTROL_DIR, "serial_cli.py"),
               [cfg.port, "--baud", str(cfg.baud)], cwd=CONTROL_DIR)
    pause()


def menu_pick_place():
    """[8] Pick & Place"""
    header("🏗️  Pick & Place (Full Sequence)")
    print(f"""  Alur:
    1. Deteksi target dari kamera (target.json)
    2. Approach 2-fase: hover → turun ke target
    3. Grip close (capit)
    4. Angkat + return ke home
    5. Pindah ke posisi place
    6. Grip open (lepas)
    7. Kembali ke home
""")

    if not os.path.isfile(cfg.target_file):
        print(f"  {RED}File target.json belum ada!{RESET}")
        print(f"  Jalankan Orange Tracker dulu (menu 2), tekan G.")
        pause()
        return

    if not ask_port():
        pause()
        return

    z_off = ask("Z offset EE di atas target (m)", str(cfg.z_offset))
    safe_z = ask("Safe Z / ketinggian aman hover (m)", "0.20")
    pitch_input = ask("Pitch tool (deg, kosong = bebas)", cfg.pitch)

    args = ["--goal-tracker", cfg.target_file,
            "--z-offset", z_off,
            "--safe-z", safe_z,
            "--port", cfg.port, "--baud", str(cfg.baud),
            "--scale-x", str(cfg.scale_x),
            "--scale-y", str(cfg.scale_y),
            "--offset-x", str(cfg.offset_x),
            "--offset-y", str(cfg.offset_y)]
    if pitch_input:
        args += ["--pitch", pitch_input]

    confirm = ask("Yakin jalankan? Area harus aman! (y/N)", "n")
    if confirm.lower() != "y":
        print(f"  {YELLOW}Dibatalkan.{RESET}")
        pause()
        return

    args += ["--yes"]
    run_script(os.path.join(CONTROL_DIR, "run_experiment1.py"), args, cwd=CONTROL_DIR)
    pause()


def menu_settings():
    """[0] Pengaturan"""
    while True:
        header("⚙️  Pengaturan")
        print(f"  {BOLD}Port & Koneksi{RESET}")
        print(f"    [1] Port serial    : {GREEN}{cfg.port or '(kosong)'}{RESET}")
        print(f"    [2] Baud rate      : {cfg.baud}")
        print()
        print(f"  {BOLD}Kamera{RESET}")
        print(f"    [3] Source kamera  : {cfg.source}")
        print(f"    [4] Resolusi       : {cfg.width}x{cfg.height}")
        print()
        print(f"  {BOLD}File Path{RESET}")
        print(f"    [5] File kalibrasi : {DIM}{cfg.calib_file}{RESET}")
        print(f"    [6] File pose      : {DIM}{cfg.pose_file}{RESET}")
        print(f"    [7] File target    : {DIM}{cfg.target_file}{RESET}")
        print()
        print(f"  {BOLD}Robot Parameter{RESET}")
        print(f"    [8] Z offset (m)   : {cfg.z_offset}")
        print(f"    [9] Scale X / Y    : {cfg.scale_x} / {cfg.scale_y}")
        print(f"    [a] Offset X / Y   : {cfg.offset_x} / {cfg.offset_y} mm")
        print(f"    [b] Pitch (deg)    : {cfg.pitch or '(bebas)'}")
        print(f"    [c] Safe Z (m)     : {cfg.safe_z or '(off)'}")
        print()
        print(f"    {DIM}[q] Kembali ke menu utama{RESET}")
        print()

        ch = ask("Pilih item untuk ubah", "q")

        if ch == "q":
            break
        elif ch == "1":
            cfg.port = ask("Port serial", cfg.port)
        elif ch == "2":
            cfg.baud = int(ask("Baud rate", str(cfg.baud)))
        elif ch == "3":
            cfg.source = ask("Source kamera", cfg.source)
        elif ch == "4":
            cfg.width = int(ask("Width", str(cfg.width)))
            cfg.height = int(ask("Height", str(cfg.height)))
        elif ch == "5":
            cfg.calib_file = ask("Path calib.npz", cfg.calib_file)
        elif ch == "6":
            cfg.pose_file = ask("Path pose.npz", cfg.pose_file)
        elif ch == "7":
            cfg.target_file = ask("Path target.json", cfg.target_file)
        elif ch == "8":
            cfg.z_offset = float(ask("Z offset (m)", str(cfg.z_offset)))
        elif ch == "9":
            cfg.scale_x = float(ask("Scale X", str(cfg.scale_x)))
            cfg.scale_y = float(ask("Scale Y", str(cfg.scale_y)))
        elif ch == "a":
            cfg.offset_x = float(ask("Offset X (mm)", str(cfg.offset_x)))
            cfg.offset_y = float(ask("Offset Y (mm)", str(cfg.offset_y)))
        elif ch == "b":
            cfg.pitch = ask("Pitch (deg, kosong = bebas)", cfg.pitch)
        elif ch == "c":
            cfg.safe_z = ask("Safe Z (m, kosong = off)", cfg.safe_z)


def cli_mode():
    """[c] CLI Mode — jalankan perintah bebas"""
    header("💻  CLI Mode")
    print(f"  Ketik perintah Python script apa saja.")
    print(f"  Contoh:")
    print(f"    {DIM}calibrate_camera.py --source 3{RESET}")
    print(f"    {DIM}run_experiment1.py --dry-run --plot --goal-xyz 0.15 0.20 0.12{RESET}")
    print(f"    {DIM}orange_tracker_charuco1.py --source 3 --manual-pose{RESET}")
    print(f"  Ketik {BOLD}exit{RESET} untuk kembali.\n")

    while True:
        try:
            cmd = input(f"  {CYAN}armbot>{RESET} ").strip()
        except (EOFError, KeyboardInterrupt):
            print()
            break

        if not cmd:
            continue
        if cmd.lower() in ("exit", "quit", "q"):
            break

        # Cari script di camera/ atau control/
        parts = cmd.split(maxsplit=1)
        script_name = parts[0]
        rest = parts[1] if len(parts) > 1 else ""

        script_path = None
        script_cwd = None
        for d in [CAMERA_DIR, CONTROL_DIR, BASE_DIR]:
            candidate = os.path.join(d, script_name)
            if os.path.isfile(candidate):
                script_path = candidate
                script_cwd = d
                break

        if script_path:
            # Parse rest as arguments (handle quotes)
            try:
                args = shlex.split(rest) if rest else []
            except ValueError:
                args = rest.split() if rest else []
            run_script(script_path, args, cwd=script_cwd)
        else:
            # Jalankan sebagai perintah shell biasa
            full_cmd = cmd
            print(f"\n  {DIM}$ {full_cmd}{RESET}\n")
            try:
                subprocess.run(full_cmd, shell=True, cwd=BASE_DIR)
            except KeyboardInterrupt:
                print(f"\n  {YELLOW}Dihentikan{RESET}")
            except Exception as e:
                print(f"  {RED}Error: {e}{RESET}")
        print()


# ============================================================================
#  TRACKER + AUTO-RUN (menu 3 shortcut: langsung track → move)
# ============================================================================
def menu_track_and_move():
    """[3] Track target lalu gerakkan robot"""
    header("🎯  Gerakkan Robot (Target Kamera)")
    print(f"""  Pilih sub-mode:
    {BOLD}1{RESET} = Buka tracker dulu (set pose + target baru)
    {BOLD}2{RESET} = Langsung pakai target.json yang sudah ada
""")
    sub = ask("Pilih (1/2)", "2" if os.path.isfile(cfg.target_file) else "1")

    if sub == "1":
        # Jalankan tracker dengan auto-run
        if not ask_port():
            pause()
            return

        source = ask("Kamera source", cfg.source)
        z_off = ask("Z offset (m)", str(cfg.z_offset))
        pitch_input = ask("Pitch (deg, kosong = bebas)", cfg.pitch)
        safe_z_input = ask("Safe Z (m, kosong = off)", cfg.safe_z)

        args = ["--source", source,
                "--width", str(cfg.width), "--height", str(cfg.height),
                "--calib", cfg.calib_file,
                "--pose", cfg.pose_file,
                "--auto-run",
                "--port", cfg.port,
                "--z-offset", z_off,
                "--scale-x", str(cfg.scale_x),
                "--scale-y", str(cfg.scale_y),
                "--offset-x", str(cfg.offset_x),
                "--offset-y", str(cfg.offset_y),
                "--control-dir", CONTROL_DIR]
        if pitch_input:
            args += ["--ar-pitch", pitch_input]
        if safe_z_input:
            args += ["--safe-z", safe_z_input]

        print(f"\n  {YELLOW}Tekan B → set pose, tekan G → langsung gerak ke target!{RESET}")
        run_script(os.path.join(CAMERA_DIR, "orange_tracker_charuco1.py"), args)
        pause()

    elif sub == "2":
        menu_move_camera()


# ============================================================================
#  MAIN MENU
# ============================================================================
def main():
    # Parse CLI args
    import argparse
    ap = argparse.ArgumentParser(description="ARMROBOT-CAM Control Hub")
    ap.add_argument("--port", default="", help="Port serial ESP32 (mis. COM5)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--source", default="0", help="Kamera source (index atau path)")
    a = ap.parse_args()

    cfg.port = a.port
    cfg.baud = a.baud
    cfg.source = a.source

    while True:
        banner()
        status_bar()

        print(f"  {BOLD}── Kamera ──────────────────────────────────────{RESET}")
        print(f"    {CYAN}[1]{RESET} 📷  Kalibrasi Kamera")
        print(f"    {CYAN}[2]{RESET} 🟠  Orange Tracker")
        print()
        print(f"  {BOLD}── Robot ───────────────────────────────────────{RESET}")
        print(f"    {CYAN}[3]{RESET} 🎯  Gerakkan Robot (Target Kamera)")
        print(f"    {CYAN}[4]{RESET} 🕹️   Gerakkan Robot (Manual XYZ/Joint)")
        print(f"    {CYAN}[5]{RESET} 📐  FK Interaktif")
        print(f"    {CYAN}[6]{RESET} 🎬  Simulasi Visual 3D")
        print()
        print(f"  {BOLD}── Komunikasi ──────────────────────────────────{RESET}")
        print(f"    {CYAN}[7]{RESET} 🔌  Serial CLI (Debug ESP32)")
        print(f"    {CYAN}[8]{RESET} 🏗️   Pick & Place (Full Sequence)")
        print()
        print(f"  {BOLD}── Lainnya ─────────────────────────────────────{RESET}")
        print(f"    {CYAN}[0]{RESET} ⚙️   Pengaturan")
        print(f"    {CYAN}[c]{RESET} 💻  CLI Mode (perintah bebas)")
        print(f"    {CYAN}[q]{RESET} 🚪  Keluar")
        print()

        try:
            choice = input(f"  {BOLD}Pilih menu > {RESET}").strip().lower()
        except (EOFError, KeyboardInterrupt):
            choice = "q"

        if choice == "1":
            menu_calibrate()
        elif choice == "2":
            menu_tracker()
        elif choice == "3":
            menu_track_and_move()
        elif choice == "4":
            menu_move_manual()
        elif choice == "5":
            menu_fk()
        elif choice == "6":
            menu_simulation()
        elif choice == "7":
            menu_serial_cli()
        elif choice == "8":
            menu_pick_place()
        elif choice == "0":
            menu_settings()
        elif choice == "c":
            cli_mode()
        elif choice in ("q", "quit", "exit"):
            clear()
            print(f"\n  {GREEN}Sampai jumpa! 👋{RESET}\n")
            break
        else:
            pass  # kembali ke menu


if __name__ == "__main__":
    main()
