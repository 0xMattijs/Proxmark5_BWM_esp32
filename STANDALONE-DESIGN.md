# BWM standalone: commands from the module to the PM5

Status: proposal, 2026-12-15. Nothing here is implemented.

## Goal

Let the BWM send pm3 commands to the PM5 by itself, with no phone or PC
connected, and get the replies back. Every standalone feature depends on this:
simulating a dump stored on the BWM, running a key dictionary, saving a dump
or a trace for later download.

The work stays on the ARM wherever RF timing matters. The BWM adds storage
(336 KB NVS), a radio for a phone UI, and room for multi-step sequences.

## How the link works today

- The ARM is the UART host, and the BWM is the slave. The BWM can send
  broadcasts at any time without being asked.
- Client data reaches the ARM as broadcast 8093 (`DATA_FORWARD_FROM`), tagged
  with its endpoint: 0 = BLE, 1 = Wi-Fi. The ARM keeps one 4 KB receive FIFO
  per endpoint (`armsrc/bwm_frame.c`, `BWM_FIFOS`).
- The ARM sends each reply back to the endpoint its command came from
  (`bwm_fwd_latch_reply_ep()`), with command 5001 (`SEND_FORWARD_DATA_TO`).
  The BWM rejects an endpoint above 1 (`main/main.c`, `APP_CMD_SEND_FORWARD_DATA_TO`).
- The ARM switches the BWM to tagged mode with command 5002 and falls back to
  untagged mode on BWM firmware that doesn't support it.
- An ARM receives a command from USB or from the BWM link, and records which
  for each command (`armsrc/cmd.c`), so USB and BWM commands can interleave.
- Every command restarts the PM5's idle power-off clock (`appmain.c`,
  `pm5_autooff_touch()`), whatever link it came over.
- A long-running ARM command, such as a simulation, stops when any host data
  arrives (`data_available()`).
- The BWM handles UART commands inside its UART task (`uTask`), which must not
  block.
- Measured heap with Wi-Fi and BLE up, after the RAM changes in fork PR #3:
  38 KB free at idle, about 20 KB at the lowest during a TCP bulk transfer.

## Proposal

### 1. A local endpoint

Add endpoint 2, `LOCAL`, for traffic between the ARM and the BWM itself.

BWM side:

- A new engine task runs standalone sequences. To send a command, it builds
  an NG frame and sends it to the ARM as broadcast 8093 with endpoint 2.
- The 5001 handler accepts endpoint 2. It hands the reply bytes to the engine
  through a stream buffer instead of a radio, and acks as it does today.
- Memory: about 3 KB of task stack plus a 2 KB stream buffer that the engine
  drains as replies arrive. That's about 5 KB of the 20 KB low point.

ARM side:

- `BWM_FIFOS` goes from 2 to 3. This costs 4 KB of ARM RAM.
- `pick_rx_ep()` covers all three endpoints and serves client endpoints
  (BLE, Wi-Fi) before `LOCAL`.
- Reply routing needs no change: the latched endpoint is simply 2.

### 2. Agreeing on support

An ARM without the change silently drops frames for endpoint 2
(`payload[0] < BWM_FIFOS`), and a BWM without it rejects endpoint 2 in 5001.
Both sides must agree first. The existing 5002 handshake can carry this:

| ARM sends 5002 | BWM firmware | BWM answers | Result |
|---|---|---|---|
| 2 (tagged + local) | new | 2 | Local endpoint on |
| 2 | current | 1 | Tagged only, no local endpoint |
| 1 (current ARM) | new | 1 | Tagged only, no local endpoint |

The BWM starts no sequence unless the ARM asked for 2. The BWM already clears
tagging on reboot and on a baud change, so local mode resets with it.

### 3. Clients always win

A connected client takes priority over a standalone sequence.

- The BWM doesn't start a sequence while `LINK_STATE` reports a BLE or Wi-Fi
  client.
- The BWM can't see USB, but the ARM can. The ARM answers a `LOCAL` command
  with `PM3_EBUSY`, without running it, if any client command arrived in the
  last 10 s.
- If a client command arrives during a sequence, the ARM runs it as usual. If
  a `LOCAL` command was running, `data_available()` stops it, as it would for
  any host data. The engine's next step gets `PM3_EBUSY`, so the engine stops
  the sequence and records why.

### 4. Starting a sequence

Phase 1 needs one trigger for testing, and that's enough:

- A new app_com command from the ARM, `RUN_SEQUENCE <id>`, exposed in the
  client as `pm5 bwm run <id>`.

Later options, each a separate decision:

- The PM5 button: the ARM forwards a long press to the BWM instead of starting
  an ARM standalone mode.
- A phone UI: a second GATT characteristic for control, separate from the pm3
  data stream.
- Autorun at boot, from a flag in NVS.

### 5. Security

Whoever can trigger a sequence can run pm3 commands on the PM5. That's no
worse than today, where any BLE central can connect without pairing by
default. A phone trigger must require pairing.

## First step: a ping from the BWM

A minimal proof of the whole path, before any real feature:

1. ARM: add the third FIFO, the endpoint-2 handshake and the client-first rule.
2. BWM: accept endpoint 2 in 5001 and add a minimal engine that sends one
   `CMD_PING` with a 32-byte payload when `pm5 bwm run 0` asks for it.
3. The engine checks the echoed payload and reports pass or fail, which the
   client prints.

It works if all of these hold:

- `pm5 bwm run 0` passes over USB, BLE and TCP.
- A USB client command sent during the ping makes the next local step get
  `PM3_EBUSY`.
- A current ARM paired with the new BWM, and the reverse, both keep working,
  with local mode off.
- `pm5 bwm info` shows the heap cost.

## Alternatives considered

- **Pose as a BLE client.** The BWM injects frames as endpoint 0 while no
  phone is connected, and takes the BLE replies. No ARM change, but a phone
  that connects mid-sequence gets replies meant for the BWM. Rejected.
- **ARM standalone modes only** (`armsrc/Standalone`). These already work and
  stay the right place for timing-critical work, but they have no storage
  beyond the ARM's own and no UI.

## Open questions

- Where the ARM's extra 4 KB comes from. It probably shrinks BigBuf; check
  before committing to it.
- How the engine stops a long-running command it started, such as a
  simulation: `CMD_BREAK_LOOP`, or any byte, as `data_available()` allows.
- Whether upstream wants this. It changes the protocol in both repos, so
  raise it with the maintainers before building past the first step.
