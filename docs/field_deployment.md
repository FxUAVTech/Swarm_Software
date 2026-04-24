# FxUAV Field Deployment Guide

## Hardware per drone

| Component            | Example                        | Notes                              |
|----------------------|--------------------------------|------------------------------------|
| Flight controller    | Pixhawk 6C / Cube Orange       | ArduCopter 4.x firmware            |
| Companion computer   | Raspberry Pi 4 / Jetson Nano   | Runs `mavlink_agent.py`            |
| Drone P900 radio     | Microhard P900                 | Connected to companion via USB/UART|
| FC ↔ companion cable | FTDI / UART                    | Telem2 port, 57600 baud            |

## Hardware on GCS laptop

| Component     | Notes                                              |
|---------------|----------------------------------------------------|
| GCS P900 radio| Connected via USB → shows as COM port              |
| Windows laptop| Runs `main.py`                                     |

---

## GCS setup

1. Plug the GCS P900 into the laptop USB.
2. Open Device Manager → Ports → note the COM port number (e.g. COM3).
3. Edit `config/config.yaml`:
   ```yaml
   gcs:
     position:
       lat: <your_field_lat>
       lon: <your_field_lon>

   transport:
     sim_mode: false
     serial_port: "COM3"    # your actual COM port
     baud_rate: 115200

   patrol:
     zones:
       - id: "ZONE_A"
         name: "Zone Alpha"
         sw_lat: <field_sw_lat>
         sw_lon: <field_sw_lon>
         ne_lat: <field_ne_lat>
         ne_lon: <field_ne_lon>
   ```
4. Install dependencies:
   ```
   pip install -r requirements.txt
   ```
5. Start the GCS:
   ```
   python main.py
   ```
6. Open a browser at `http://localhost:8080`.

---

## Drone companion computer setup

Repeat for each drone. Edit `vehicle_agent/mavlink_config.yaml`:

```yaml
drone_id: "DRONE-001"          # must match GCS config drones list
gcs_id: "GCS-001"

fc_serial_port: "/dev/ttyAMA0" # FC serial port on Linux (or COM4 on Windows)
fc_baud_rate: 57600            # ArduCopter Telem2 default

p900_serial_port: "/dev/ttyUSB0"  # P900 serial port on Linux
p900_baud_rate: 115200         # must match P900 radio config
```

Copy the repo to each companion computer:
```bash
git clone <repo> fxuav-swarm
cd fxuav-swarm
pip install pymavlink pyserial-asyncio pydantic pyyaml
python vehicle_agent/mavlink_agent.py --config vehicle_agent/mavlink_config.yaml
```

---

## P900 radio configuration

All P900 radios in the mesh must be configured identically except for their node address:

| Parameter      | Value          | Notes                             |
|----------------|----------------|-----------------------------------|
| Frequency band | 902–928 MHz    | Or your licensed band             |
| Baud rate      | 115200         | Must match `baud_rate` in config  |
| Network ID     | Same on all    | e.g. `FX01`                       |
| TX power       | Per local regs | Reduce for bench testing          |
| Mode           | Mesh or Point-to-Multipoint | Depends on P900 firmware |

Use Microhard's configuration utility (Windows) to set these before field use.

---

## Flight controller ArduCopter setup

1. Set `SERIAL2_BAUD = 57` (57600) for Telem2.
2. Set `SERIAL2_PROTOCOL = 2` (MAVLink 2).
3. Ensure `ARMING_CHECK` allows arming from companion computer commands.
4. Pre-set home location before flight if GPS lock is not guaranteed at startup.

---

## Pre-flight checklist

- [ ] All P900 radios powered and mesh is up (P900 link LED solid)
- [ ] GCS `python main.py` running, no serial errors in console
- [ ] Browser at `http://localhost:8080` shows fleet page loading
- [ ] Each drone companion computer running `mavlink_agent.py`
- [ ] Heartbeats appear in the UI for each drone (green status)
- [ ] RSSI values are reasonable (> -90 dBm) in the Mesh Health panel
- [ ] Patrol zones visible on the map at correct coordinates
- [ ] Battery percentages reading correctly from each drone
- [ ] Test `emergency_hold_all` from the UI — verify drones respond

---

## Switching back to simulation

Set `transport.sim_mode: true` in `config/config.yaml` and restart `main.py`.
The simulator will create virtual drones and run the Phase 2 demo scenario automatically.

---

## Troubleshooting

| Symptom                          | Check                                                    |
|----------------------------------|----------------------------------------------------------|
| No drones appear in UI           | Is mavlink_agent.py running on each drone?               |
|                                  | Are all P900 radios on the same network ID?              |
|                                  | Is the GCS COM port correct in config.yaml?              |
| Drone shows as stale immediately | P900 link marginal — check RSSI, reduce distance         |
| Commands not reaching drone      | Verify baud rate matches on GCS and drone P900           |
|                                  | Check ack_retry_count and ack_timeout_s in config.yaml   |
| FC not responding to arm/takeoff | Check fc_serial_port and fc_baud_rate in mavlink_config  |
|                                  | Verify ArduCopter SERIAL2_PROTOCOL = 2                   |
| Wrong relay position on map      | Update `gcs.position` in config.yaml to your field GPS   |
