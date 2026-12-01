# Raspberry Pi: policy timing against SITL

The roll policy runs on the Pi and flies SITL on a laptop over Wi-Fi. `fly_policy.py` prints the step rate and the time per step (state in, override out) when it exits. Target: 20 Hz, 99% of steps under 50 ms.

## Pi

Raspberry Pi OS Lite (64-bit), on the same Wi-Fi as the laptop, reachable over SSH. Check that nothing else runs in the background (old MAVProxy or control services skew the timing):

```bash
systemctl list-units --type=service --state=running
crontab -l
```

Copy the repository to the Pi (`git clone`, or `scp -r` from the laptop), then:

```bash
sudo apt install -y python3-venv
python3 -m venv ~/venvs/aero-pi
~/venvs/aero-pi/bin/pip install numpy pymavlink
```

Copy the trained policy (`data/models/roll_bc.npz`) to the same path on the Pi.

## Laptop (Windows, WSL2)

SITL in WSL2 is not reachable from other devices by default. On Windows 11, in `%UserProfile%\.wslconfig`:

```ini
[wsl2]
networkingMode=mirrored
```

Then, in PowerShell as administrator, allow inbound connections to WSL and restart it:

```powershell
Set-NetFirewallHyperVVMSetting -Name '{40E0AC32-46A5-438A-A0B2-2B479E8F2E90}' -DefaultInboundAction Allow
wsl --shutdown
```

The laptop's address is the Wi-Fi adapter's IPv4 address in `ipconfig`. On macOS or Linux no change is needed.

## Run

```bash
./aero sim --model ft3d --no-fg                       # laptop
~/venvs/aero-pi/bin/python sim/tools/fly_policy.py \
    --connect tcp:<laptop-ip>:5763 --hz 20 --rolls 5  # Pi
```

The last line is the timing result, e.g. `Policy timing over 177 steps: 20.0 Hz mean, step interval p99 65 ms; time per step median 0.29 ms, p99 0.47 ms, max 0.57 ms, 100.0% under 50 ms` (cloud CPU, for reference). The step interval follows the telemetry rate; the time per step is the Pi's own work.
