# Q-FLOW :: Role 1 :: Run Guide
<!-- ==========================================================================
     How to run MDPr1.py on a Raspberry Pi 5 / Jetson Nano, and how it talks to
     the Arduino UNO R4 WiFi running the standalone qflow_arduino_r4.ino (sec. 5).
     ========================================================================== -->

## 0. Files

| File | Purpose |
| --- | --- |
| `MDPr1.py` | Role 1 engine: UDP ingest, QUBO, Qiskit QAOA, QPSO failover, relay bitmask egress |
| `qflow_arduino_r4.ino` | Standalone UNO R4 WiFi firmware: own HC-SR04 sensors plus UDP telemetry, 4-phase QUBO (exact enumeration + QPSO), D2..D5 relays, 12x8 LED matrix (sec. 5) |
| `traffic_live.py` | Bridges real public traffic data (TfL, TomTom, recorded files) into the telemetry contract (sec. 9) |
| `requirements.txt` | Exact Python dependency set |
| `.vscode/launch.json` | VS Code run configurations (self-test, simulation, hardware) |

## 1. Edge node setup (Raspberry Pi 5 / Jetson Nano)

```bash
# Raspberry Pi OS 64-bit (Bookworm) or Ubuntu 20.04 (JetPack)
sudo apt update && sudo apt install -y python3-venv python3-pip
cd ~/MDP                       # this folder
python3 -m venv qflow_env
source qflow_env/bin/activate
pip install --upgrade pip
pip install -r requirements.txt
```

If `pip install qiskit-aer` has no wheel for your platform (rare on aarch64):

```bash
pip install -r requirements.txt --only-binary=:all: || pip install qiskit qiskit-optimization networkx numpy scipy
```

The module degrades gracefully: with no Qiskit at all, it prints a warning and
runs on the QPSO fallback, so the control loop never stops.

## 2. Verify the maths before touching hardware

```bash
python MDPr1.py --self-test
```

Roughly 30 checks covering the telemetry contract, the distance->queue conversion, the
BPR weight formula, the QUBO coefficients and penalties, phase arbitration, the
relay table, the QPSO optimum, and one end-to-end UDP cycle. Expect
`SELF-TEST RESULT: ALL CHECKS PASSED`.

On the ARM edge node the QPSO `< 15 ms` budget is asserted (best of three warm
solves). On an x86 dev box the same measurement is held to a loose `< 250 ms`
ceiling instead: hybrid-core scheduling and desktop load inflate the
sub-millisecond numpy loop to 15-40 ms there, so the strict budget would only
flap, while the ceiling still catches a real slowdown.

## 3. Run with no hardware (safe on any laptop)

```bash
python MDPr1.py                       # 10 Hz sensor emulator + full pipeline
python MDPr1.py --cycles 5            # exactly five cycles then exit
python MDPr1.py --once                # one cycle, print the benchmark block
python MDPr1.py --skip-qaoa           # QPSO only: fastest live demo
```

Unreachable Arduino IPs are reported once and counted, never fatal.

## 4. Run against the real intersection

```bash
python MDPr1.py --no-simulator --arduino-ip 192.168.1.150 --cycles 0
```

| Flag | Meaning |
| --- | --- |
| `--no-simulator` | Disable the emulator; listen to the real HC-SR04 / LD1115H nodes |
| `--arduino-ip` | Arduino UNO R4 WiFi address (`192.168.1.150` by default) |
| `--ingress-port` | Sensor UDP port (default `5005`) |
| `--egress-port` | Arduino control UDP port (default `5006`) |
| `--interval` | Seconds between optimization cycles (default `2.0`) |
| `--failover-ms` | QAOA budget before QPSO takes over (default `80`) |
| `--qaoa-shots` / `--qaoa-maxiter` | AerSimulator shots and COBYLA iterations |
| `--no-mirror` | Stop the port-5005 firmware-compatibility packet |
| `--cycles 0` | Run until Ctrl+C |

## 5. Arduino UNO R4 WiFi

The sketch is **standalone**: no Raspberry Pi, Jetson or second MCU sits in the
loop. It pings its own HC-SR04 pair every 200 ms, runs the full 4-variable QUBO
once per second (exhaustive enumeration of all 16 states *and* a 12-particle /
25-iteration QPSO, both timed with `micros()`), applies the one-hot phase through
the clearance state machine, and drives the relays and the 12x8 LED matrix
itself:

| Phase | D2 NS green | D3 EW green | D4 NS left | D5 all-red |
| --- | --- | --- | --- | --- |
| 0 `NS_GREEN_EW_RED` | 1 | 0 | 0 | 1 |
| 1 `EW_GREEN_NS_RED` | 0 | 1 | 1 | 0 |
| 2 `NS_LEFT_TURN` | 1 | 1 | 0 | 1 |
| 3 `ALL_RED_CLEAR` | 0 | 0 | 0 | 0 |

1. Open `qflow_arduino_r4.ino` in Arduino IDE 2.x with the **Arduino UNO R4
   Boards** core installed, set `WIFI_SSID` / `WIFI_PASS`, then upload. Leaving
   both empty puts the board in offline bench mode: it keeps controlling the
   intersection from its local sensors and never blocks waiting for a network.
2. Wiring: relays on `D2` (NS green), `D3` (EW green), `D4` (NS left), `D5`
   (all-red); HC-SR04 on `D6/D7` (North) and `D8/D9` (East); common 5 V + GND
   from the Arduino to both relay modules. Use opto-isolated/transistor relay
   *modules*: a GPIO is rated 8 mA and only drives the module's IN pin, never a
   coil. Set `RELAY_ACTIVE_LOW` to `0` for active-HIGH boards.
3. Give the board a static lease of `192.168.1.150`, or pass its real address
   with `--arduino-ip`.
4. The sketch calls `udp.begin(5005)` and prints a full diagnostic block at
   115200 baud. All four channels are de-energised at boot, and every phase
change passes through a 2000 ms all-red clearance interval (spec 6.3).

### Telemetry the firmware accepts (UDP 5005)

One flat JSON object per datagram; every key is optional and order-independent:

```json
{"north_cm":183.0,"south_cm":199.2,"east_cm":66.2,"west_cm":300.0,
 "v_north":8.0,"v_south":6.4,"v_east":9.1,"v_west":8.0}
```

| Key | Meaning |
| --- | --- |
| `north_cm` ... `west_cm` | Stop-line distance in cm, converted with this engine's rule: `Q = max(0, floor((300 - d) / 45))`, clamped to 10 |
| `v_north` ... `v_west` | Approach speed in m/s from the LD1115H radar; absent `->` nominal 8.33 m/s (30 km/h) |

The two local HC-SR04 sensors (North, East) always win; a remote `*_cm` value is
used only when the local echo is missing. South and West have no local sensor
and depend on this stream. Packets older than 3 s are ignored, unknown keys are
dropped, and a datagram above 255 bytes is truncated.

### Why two egress ports

The specification defines the Arduino control channel as **5006**, and the
firmware does not consume that payload: it derives its own phase from its own
sensors and its own QUBO, so an unreachable board never stalls this engine.
`MDPr1.py` therefore sends:

* the full specification payload (phase, `relay_bitmask`, duration, solver,
  latency) to `<arduino-ip>:5006`, for logging and for any spec-compliant
  receiver, and
* a compact legacy mirror to `<arduino-ip>:5005`.

The flashed sketch still accepts that mirror for backwards compatibility: when
a datagram carries none of the eight keys above, `queue_depth_cm` is applied to
the **South** approach as a distance in cm. The mirror carries a single value -
the **largest** approach distance of the cycle - so it is a coarse fallback;
prefer sending the extended packet above when this engine drives the board.

Disable the mirror with `--no-mirror` once 5006 is the only channel you need.
The mirror is suppressed automatically when `--arduino-ip` is a loopback
address, because that packet would be re-absorbed by the engine's own ingest
socket on 5005.

## 6. Network check

```bash
ss -lunp | grep 5005                     # ingress socket is bound
ping -c 3 192.168.1.150                  # Arduino is reachable
```

The engine needs only the ingress UDP port inbound; everything else is outbound
unicast, so no firewall rules beyond allowing the process are required.

## 7. Interpreting the benchmark block

```
   Queue depth  (cm) : N: 183.0 S: 199.2 E:  66.2 W: 300.0   <- HC-SR04
   Queue count  (veh): N:     2 S:     2 E:     5 W:     0   <- floor((300-d)/45)
   Edge cost    w_i  : N: 22.777 ...                          <- BPR weight
   QAOA  vector ...  energy ... time ... ms
   QPSO  vector [0, 1, 0, 0] energy -540.8036 time 3.3 ms
   Selected solver   : QPSO_FAILOVER (failover budget 80 ms)
   Relay bitmask     : [0, 1, 1, 0] -> D2=0 D3=1 D4=1 D5=0
```

* `QISKIT_QAOA` - QAOA answered inside the 80 ms budget and its vector is used.
* `QPSO_FAILOVER` - QAOA exceeded 80 ms or errored; the QPSO vector is used.
* `QPSO_DIRECT` - `--skip-qaoa` was passed.
* QAOA runs natively here (`QAOAAnsatz` + `AerSimulator`, COBYLA backend).
  After the cold-start warm-up in `QiskitQAOAEngine.__init__`, a solve lands
  inside the 80 ms budget (~30-50 ms on a laptop, ~30 ms on the Pi), so
  `QISKIT_QAOA` is the normal case and `QPSO_FAILOVER` only triggers on a
  genuinely slow or failing solve.  The QPSO answer remains the safety net.
  Use `--skip-qaoa` for the fastest live demo, or `--failover-ms` to tune the
  budget.

## 8. VS Code

Open the folder, select the `qflow_env` interpreter
(`Ctrl+Shift+P` -> *Python: Select Interpreter*), then use **Run and Debug**:

* `Q-FLOW: self-test`
* `Q-FLOW: simulation (no hardware)`
* `Q-FLOW: hardware (no simulator)`

Or in the integrated terminal: `python MDPr1.py`.

## 9. Real traffic data (`traffic_live.py`)

The engine's contract is four approach distances in cm plus four radar speeds.
`traffic_live.py` fills it from real data instead of the built-in simulator.

| Provider | Key needed | What it gives |
| --- | --- | --- |
| `tfl` | none | Live congestion severity of a Transport for London road corridor (`Good`, `Moderate`, `Serious`, `Severe`, `Closed`), mapped to 1.00 / 0.62 / 0.38 / 0.25 / 0.12 of the 9.5 m/s free flow |
| `tomtom` | `TOMTOM_API_KEY` | Real `currentSpeed` per road segment from Flow Segment Data at a `lat,lon` point |
| `file` | none | A recording already in the contract, replayed with a fresh timestamp |

```bash
python traffic_live.py --provider tfl --roads A406,A205,A40,A13 --print
python traffic_live.py --provider tfl --roads A406,A205,A40,A13 --emit 127.0.0.1:5005 --cycles 0
TOMTOM_API_KEY=... python traffic_live.py --provider tomtom \
    --points "51.5074,-0.1278;51.5100,-0.1100;51.5000,-0.1200;51.5200,-0.1000"
```

The four roads (or points) map to N, S, E and W in the order given. Queue
distance is derived from speed with the same free-flow 9.5 m/s -> crawl 0.3 m/s
and 300 cm -> 45 cm curve the simulator uses, so live and simulated frames stay
on one scale. TfL publishes congestion state, not centimetres, so those
distances are modelled from the real state rather than measured by a detector.

Add `--flat` to publish the firmware's own schema (`north_cm`, `v_north`, ...)
instead of the nested engine contract. Use it when the packet goes straight to
the UNO R4 WiFi on port 5005 with no engine in between - the sketch parses flat
keys only.
