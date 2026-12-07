#!/usr/bin/env python3
"""Find the rocket ESP32 Wi-Fi access point and open its dashboard on a Pi."""

import shutil
import subprocess
import time
import urllib.error
import urllib.request
import webbrowser


SSID = "ESP32-Rocket"
PASSWORD = "rocket1234"
INTERFACE = "wlan0"
DASHBOARD_URL = "http://192.168.4.1"
STATE_URL = DASHBOARD_URL + "/state"
SCAN_INTERVAL_SECONDS = 8
CONNECT_RETRY_SECONDS = 30
RETRY_INTERVAL_SECONDS = 3


def run_nmcli(*args, timeout=15):
    return subprocess.run(
        ["nmcli", *args],
        check=False,
        capture_output=True,
        text=True,
        timeout=timeout,
    )


def connected_to_rocket():
    result = run_nmcli("-g", "GENERAL.CONNECTION", "device", "show", INTERFACE)
    return result.returncode == 0 and result.stdout.strip() == SSID


def rocket_network_visible():
    run_nmcli("device", "wifi", "rescan", "ifname", INTERFACE, timeout=20)
    time.sleep(2)  # Allow the scan results to populate.
    result = run_nmcli(
        "-t", "--escape", "no", "-f", "SSID", "device", "wifi", "list",
        "ifname", INTERFACE, timeout=20,
    )
    return result.returncode == 0 and SSID in result.stdout.splitlines()


def connect_to_rocket():
    print(f"Connecting to {SSID}...")
    args = [
        "--wait", "25", "connection", "up", "id", SSID,
        "ifname", INTERFACE,
    ]
    result = run_nmcli(*args, timeout=30)
    error_text = result.stderr.strip() or result.stdout.strip()
    if result.returncode != 0 and "not authorized" in error_text.lower():
        print("NetworkManager requires permission; asking sudo to authorize this Wi-Fi connection.")
        print("Enter your Raspberry Pi user password if prompted.")
        try:
            # Activate the saved WPA-PSK profile; never elevate Python or the browser.
            result = subprocess.run(["sudo", "nmcli", *args], check=False, timeout=35)
        except (OSError, subprocess.TimeoutExpired) as error:
            print(f"Authorized connection attempt failed: {error}")
            return False
    if result.returncode != 0:
        if "unknown connection" in error_text.lower() or "not found" in error_text.lower():
            print(
                f"Wi-Fi profile '{SSID}' was not found. Create it once with: "
                f"sudo nmcli connection add type wifi ifname {INTERFACE} "
                f"con-name {SSID} ssid {SSID} wifi-sec.key-mgmt wpa-psk "
                f"wifi-sec.psk {PASSWORD}"
            )
        else:
            print("Wi-Fi connection failed:", error_text or "NetworkManager denied the request.")
        return False
    print(f"Connected to {SSID}.")
    return True


def dashboard_is_ready():
    try:
        with urllib.request.urlopen(STATE_URL, timeout=3) as response:
            return response.status == 200
    except (urllib.error.URLError, TimeoutError):
        return False


def open_dashboard():
    browser = shutil.which("chromium") or shutil.which("chromium-browser")
    if browser:
        print("Opening the dashboard in Chromium kiosk mode.")
        return subprocess.Popen(
            [browser, "--kiosk", "--noerrdialogs", "--disable-infobars", DASHBOARD_URL]
        )
    print("Chromium not found; opening the dashboard in the default browser.")
    webbrowser.open(DASHBOARD_URL, new=1)
    return None


def stop_browser(process):
    if process is not None and process.poll() is None:
        process.terminate()
        try:
            process.wait(timeout=3)
        except subprocess.TimeoutExpired:
            process.kill()


def main():
    if shutil.which("nmcli") is None:
        raise SystemExit("nmcli is unavailable. Enable NetworkManager on the Raspberry Pi OS.")

    browser_process = None
    browser_opened = False
    last_scan = 0.0
    last_connect_attempt = 0.0

    print(f"Looking for {SSID} on {INTERFACE}...")
    while True:
        if connected_to_rocket():
            if dashboard_is_ready():
                if not browser_opened or (browser_process is not None and browser_process.poll() is not None):
                    browser_process = open_dashboard()
                    browser_opened = True
            time.sleep(RETRY_INTERVAL_SECONDS)
            continue
        else:
            stop_browser(browser_process)
            browser_process = None
            browser_opened = False

        now = time.monotonic()
        if now - last_scan >= SCAN_INTERVAL_SECONDS:
            last_scan = now
            if rocket_network_visible() and now - last_connect_attempt >= CONNECT_RETRY_SECONDS:
                last_connect_attempt = now
                connect_to_rocket()
        time.sleep(RETRY_INTERVAL_SECONDS)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("Stopped.")
