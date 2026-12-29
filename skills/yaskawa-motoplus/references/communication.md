# Getting data in and out (vision, PLC, PC)

## Contents
- Choosing a channel
- D/P variables written by another device
- Fieldbus I/O and M registers
- Freshness: sequence counters and torn reads
- Sockets (TCP/UDP)
- Telemetry out
- Parameter blocks in D variables

## Choosing a channel

| Channel | Who writes | App reads with | Good for |
|---|---|---|---|
| D/I/B/R variables | JOB, PLC/PC over the controller's Ethernet server (HSE), a vendor app | `mpGetVarData` | parameters, scalars, flags |
| P variables | JOB, vendor JOBs (e.g. a vision vendor's `GET_POSE` job), HSE | `mpGetUserVars(MP_VAR_P)` | 6-DoF poses already in robot units |
| Fieldbus → I/O / M registers | PLC, camera (EtherNet/IP, PROFINET … option boards) | `mpReadIO` | deterministic cyclic data |
| Socket | PC/camera directly | `mpRecv` / `mpRecvFrom` | high rate, custom protocol, exact timestamps |

Vision systems usually send **absolute poses**, not increments. Plan for a low rate (1–30 Hz) and latency (tens of ms to over 1 s),
which is far slower than the interpolation cycle. The app holds the latest valid target and moves toward it with bounded steps, and it predicts
ahead when the target moves (see motion-control.md).

## D/P variables written by another device

```c
static int readPVar(int no, long out[6], int *isPulse)
{
    MP_USR_VAR_INFO v; int i;
    memset(&v, 0, sizeof(v));
    v.var_type = MK_VAR_TYPE(MP_VAR_P);
    v.var_no   = no;
    if (mpGetUserVars(&v) != OK) return 0;
    *isPulse = (v.val.p.dtype == MP_PULSE_DTYPE);
    for (i = 0; i < 6; i++) out[i] = v.val.p.data[i];   /* µm / 0.0001 deg */
    return 1;
}
```
Check `dtype` (base/robot/user), `uf_no` and `tool_no` against what you expect. A pose stored with tool 0 is the flange,
not your TCP. Some writers clear the variable to all zeros between results, so ignore all-zero poses. A pulse-type P
variable where you expect Cartesian is a fault, not data.

**Vendor interface modules.** A vision vendor's Yaskawa interface is typically its own MotoPlus `.out` (a TCP client to
the vision PC) plus INFORM JOBs that drive it through a variable mailbox (`SET` arguments and a command code, set a
busy flag, `WAIT` until the module clears it; inform-jobs.md pattern D). What that means for your app:
- It is a second app on the controller: shared task slots (realtime-and-tasks.md), and it stays installed.
- The pose lands in a P variable with **no timestamp and no sequence number**: detect new results by change, and treat
  capture-to-variable latency as a parameter you measure (tracking.md).
- The argument formats on the installed version can differ from the vendor's online docs: read the JOBs on the
  controller (they are plain text) before you write the calling JOB.
- Call the vendor's JOBs as they are. If you need an exact trigger time or a counter, the alternatives are to speak the
  vendor's TCP protocol from your own app, or to ask for a sequence counter in a register.

## Fieldbus I/O and M registers

- M registers are **16-bit unsigned**. Put signed or 32-bit values in two registers (agree on the word order), or use D vars.
- Read registers at `1000000 + n` with `mpReadIO`. Writable range: M000–M559.
- Momentary pulses can be shorter than your poll period, so ask the sender to **latch** bits or hold them for several scans.

## Freshness: sequence counters and torn reads

The data is a snapshot, and the app must know when it is **new**:
- Best: the writer increments a **sequence counter** after writing the payload. The app treats the payload as new when the counter
  changes. Read counter → payload → counter again, and if the counter changed during the read, retry. This avoids pairing a
  half-written payload with a counter.
- Without a counter, "the contents changed" means new. That can't tell a re-capture of a stationary target from old data.
- Record the arrival time of each new frame, estimate the capture time (arrival − latency, or a trigger timestamp), and **stop if
  data is older than the limit** (never extrapolate forever).

## Sockets (TCP/UDP)

Rules (Programmer's manual, Ethernet chapter):
- NORMAL tasks only. **`mpRecv` blocks forever** without data, so always call `mpSelect` with a timeout first, or set non-blocking mode with `mpIoctl(fd, FIONBIO, 1)`.
- At most **20 sockets**. Every `mpSocket` / `mpAccept` allocates memory, so close each one. Leaking sockets hangs the controller.
- Ports **9900–10499 are reserved** for the system. Use 20000–23000 for your own servers.
- The protocol is yours, so include `seq`, `timestamp`, `status` and fixed-size binary fields in network byte order (`mpNtohl`).

```c
struct timeval tv; fd_set rd; int n;
tv.tv_sec = 0; tv.tv_usec = 20000;                 /* 20 ms */
FD_ZERO(&rd); FD_SET(sock, &rd);
if (mpSelect(sock + 1, &rd, NULL, NULL, &tv) > 0 && FD_ISSET(sock, &rd)) {
    n = mpRecv(sock, buf, sizeof(buf), 0);
    if (n <= 0) { mpClose(sock); sock = -1; }      /* peer closed: reconnect */
}
```
The SDK samples `Ethernet control/TCP` and `UDP` show server and client loops.

## Telemetry out

- Write state, fault code, errors and counters to a block of D vars every ~50 ms from a NORMAL task (`mpPutVarData`, batched).
  Operators can watch them on the pendant and a PC can poll them over the controller's Ethernet server (HSE / the
  High-Speed Ethernet Server protocol on UDP 10040, where enabled).
- Publish one **heartbeat** or "app alive" value. That is the first thing to check when nothing happens.
- Publish a **build number**. Real builds need the hardware key, so the `.out` on the controller is often older than the
  source; a telemetry value settles "which build is this?" and lets the docs say which build has which feature.
- Publish, per axis, **target, applied and error**. With those three, most "moves wrong" questions are answered from the
  pendant without a debugger.
- Write a flag that a JOB waits on (e.g. "synchronised") immediately when it changes, not on the telemetry period.
- Leave a few variables after your block **for the JOBs' own use** (loop flags, counters, handshakes between JOBs) and
  document that the app ignores them.
- **A PC monitor over HSE** is worth building for anything that moves: a pendant variable screen cannot be read while the
  robot runs. It needs no change in the app and no task slot. The server has to be enabled on the controller. The
  protocol is documented in Yaskawa's High-Speed Ethernet Server manual (UDP 10040, `YERC` header; D variable command
  `0x7C`, P variable `0x7F`, plural D read `0x304` with up to 100 items per request; check these against the manual
  for your controller, and fall back to single reads if the plural read is refused). Keep the monitor read-only, and
  log to CSV on the PC: the app cannot write files in real time.

## Parameter blocks in D variables

- Reserve a contiguous block (e.g. D001–D049), and make the base index a compile-time constant so a site can move it.
- Read it at boot **and** at each start command. Treat 0 as "use the documented default" (so where 0 is meaningful, encode
  the value as 1-based).
- A parameter that can only be read at boot (it decides which task listens, for example) must be labelled so
  everywhere it appears, with the power-cycle procedure.
- Define speeds and accelerations in physical or fixed reference units (mm/s, or "per 4 ms") and convert them with the
  measured cycle. Never let a per-cycle number mean different speeds on different controllers.
- Have the JOB set **every** parameter it depends on at its top, even the defaults. Then the JOB file is the record of a
  tested configuration, and a value left behind by another JOB cannot leak in.
- Keep one authoritative table (number, name, unit, default, range, value tested on site) in the project docs and
  update it with every code change. If a PC tool mirrors the variable map, update it in the same change.
