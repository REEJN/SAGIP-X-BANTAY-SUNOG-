"""
Configure Raspberry Pi 3B wlan0 as a standalone Wi-Fi Hotspot (AP mode) at 10.42.0.1.

Once enabled, the Raspberry Pi broadcasts its own Wi-Fi network on boot without
waiting for an external router/hotspot, and serves the telemetry & video bridge
at a fixed static IP (10.42.0.1:8888 / 10.42.0.1:5000).
"""

import argparse
import os
import pty
import select
import time


def run_ssh_pty(host: str, user: str, password: str, remote_cmd: str) -> str:
    """Execute a shell command on the Pi via SSH using a PTY for password/sudo auth."""
    pid, fd = pty.fork()
    if pid == 0:
        os.execvp("ssh", ["ssh", "-t", "-o", "StrictHostKeyChecking=no", "-o", "ConnectTimeout=8", f"{user}@{host}", remote_cmd])

    out = b""
    sent_pw = False
    sent_sudo = False
    deadline = time.time() + 30
    while time.time() < deadline:
        r, _, _ = select.select([fd], [], [], 0.5)
        if fd in r:
            try:
                chunk = os.read(fd, 4096)
                if not chunk:
                    break
                out += chunk
                low = out.lower()
                if not sent_pw and b"password:" in low:
                    os.write(fd, (password + "\n").encode())
                    sent_pw = True
                elif sent_pw and not sent_sudo and b"[sudo] password" in low:
                    os.write(fd, (password + "\n").encode())
                    sent_sudo = True
            except OSError:
                break
        else:
            wpid, _ = os.waitpid(pid, os.WNOHANG)
            if wpid != 0:
                break
    try:
        os.waitpid(pid, os.WNOHANG)
    except Exception:
        pass
    return out.decode(errors="replace")


def build_hotspot_command(ssid: str, wifi_pass: str, sudo_pass: str, ap_ip: str) -> str:
    """Build idempotent hostapd + dnsmasq AP setup command for Raspberry Pi wlan0."""
    con_name = "BantayHotspot"
    prefix = ".".join(ap_ip.split(".")[:3])
    return (
        f"echo {sudo_pass} | sudo -S bash -s <<'HOTSPOT_EOF'\n"
        f"set -e\n"
        f"if ! command -v hostapd >/dev/null 2>&1; then\n"
        f"  DEBIAN_FRONTEND=noninteractive apt-get update -qq\n"
        f"  DEBIAN_FRONTEND=noninteractive apt-get install -y hostapd\n"
        f"fi\n"
        f"nmcli con down \"{con_name}\" 2>/dev/null || true\n"
        f"nmcli con delete \"{con_name}\" 2>/dev/null || true\n"
        f"cat <<'EOF' > /etc/NetworkManager/conf.d/99-bantay-unmanaged.conf\n"
        f"[keyfile]\n"
        f"unmanaged-devices=interface-name:wlan0\n"
        f"EOF\n"
        f"nmcli general reload || systemctl reload NetworkManager\n"
        f"cat <<'EOF' > /etc/hostapd/hostapd.conf\n"
        f"interface=wlan0\n"
        f"driver=nl80211\n"
        f"ssid={ssid}\n"
        f"country_code=PH\n"
        f"hw_mode=g\n"
        f"channel=6\n"
        f"ieee80211n=1\n"
        f"wmm_enabled=1\n"
        f"macaddr_acl=0\n"
        f"auth_algs=1\n"
        f"ignore_broadcast_ssid=0\n"
        f"wpa=2\n"
        f"wpa_passphrase={wifi_pass}\n"
        f"wpa_key_mgmt=WPA-PSK\n"
        f"rsn_pairwise=CCMP\n"
        f"ieee80211w=0\n"
        f"ctrl_interface=/var/run/hostapd\n"
        f"ctrl_interface_group=0\n"
        f"EOF\n"
        f"cat <<'EOF' > /etc/bantay-dnsmasq.conf\n"
        f"interface=wlan0\n"
        f"bind-interfaces\n"
        f"listen-address={ap_ip}\n"
        f"dhcp-range={prefix}.10,{prefix}.254,255.255.255.0,12h\n"
        f"dhcp-option=option:router,{ap_ip}\n"
        f"dhcp-option=option:dns-server,{ap_ip}\n"
        f"no-resolv\n"
        f"EOF\n"
        f"cat <<'EOF' > /etc/systemd/system/bantay-ap-net.service\n"
        f"[Unit]\n"
        f"Description=Static IP {ap_ip}/24 on wlan0 for Bantay-Sunog Hotspot\n"
        f"After=NetworkManager.service\n"
        f"Before=hostapd.service bantay-dnsmasq.service\n"
        f"[Service]\n"
        f"Type=oneshot\n"
        f"RemainAfterExit=yes\n"
        f"ExecStart=/bin/sh -c \"ip addr flush dev wlan0; ip addr add {ap_ip}/24 dev wlan0; ip link set dev wlan0 up\"\n"
        f"[Install]\n"
        f"WantedBy=multi-user.target\n"
        f"EOF\n"
        f"mkdir -p /etc/systemd/system/hostapd.service.d\n"
        f"cat <<'EOF' > /etc/systemd/system/hostapd.service.d/bantay.conf\n"
        f"[Unit]\n"
        f"After=bantay-ap-net.service\n"
        f"Requires=bantay-ap-net.service\n"
        f"EOF\n"
        f"cat <<'EOF' > /etc/systemd/system/bantay-dnsmasq.service\n"
        f"[Unit]\n"
        f"Description=DHCP server for Bantay-Sunog Hotspot (wlan0)\n"
        f"After=bantay-ap-net.service hostapd.service\n"
        f"Requires=bantay-ap-net.service hostapd.service\n"
        f"[Service]\n"
        f"ExecStartPre=/bin/sh -c \"ip addr show dev wlan0 | grep -q {ap_ip} || ip addr add {ap_ip}/24 dev wlan0\"\n"
        f"ExecStart=/usr/sbin/dnsmasq --keep-in-foreground --conf-file=/etc/bantay-dnsmasq.conf --dhcp-leasefile=/tmp/bantay-dnsmasq.leases\n"
        f"Restart=on-failure\n"
        f"RestartSec=2\n"
        f"[Install]\n"
        f"WantedBy=multi-user.target\n"
        f"EOF\n"
        f"systemctl daemon-reload\n"
        f"systemctl unmask hostapd\n"
        f"systemctl enable bantay-ap-net hostapd bantay-dnsmasq\n"
        f"systemctl restart bantay-ap-net hostapd bantay-dnsmasq\n"
        f"echo \"HOTSPOT_READY\"\n"
        f"HOTSPOT_EOF\n"
    )


def main():
    parser = argparse.ArgumentParser(description="Configure Raspberry Pi 3B as Wi-Fi Hotspot (AP)")
    parser.add_argument("--host", required=True, help="Current reachable IP of Raspberry Pi (e.g. 10.34.235.106 or 192.168.1.13)")
    parser.add_argument("--user", default="dan", help="Pi SSH username (default: dan)")
    parser.add_argument("--pass", dest="password", default="123", help="Pi SSH/sudo password (default: 123)")
    parser.add_argument("--ssid", default="BANTAY-SUNOG", help="Hotspot Wi-Fi SSID (default: BANTAY-SUNOG)")
    parser.add_argument("--wifi-pass", default="bantaysunog", help="Hotspot WPA2 password >=8 chars (default: bantaysunog)")
    parser.add_argument("--ap-ip", default="10.42.0.1", help="Static AP IP for Pi (default: 10.42.0.1)")
    args = parser.parse_args()

    cmd = build_hotspot_command(args.ssid, args.wifi_pass, args.password, args.ap_ip)
    print(f"Configuring Wi-Fi Hotspot '{args.ssid}' ({args.ap_ip}/24) on {args.user}@{args.host}...")
    print("Note: SSH will disconnect once wlan0 switches from client mode to Hotspot AP mode.")
    output = run_ssh_pty(args.host, args.user, args.password, cmd)
    print(output)
    print(f"\nConnect your laptop to Wi-Fi SSID '{args.ssid}' (password: '{args.wifi_pass}') and open http://localhost:8050/")


if __name__ == "__main__":
    main()
