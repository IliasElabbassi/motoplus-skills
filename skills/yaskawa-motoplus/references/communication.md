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
not your TCP. Some writers clear the variable to all zeros between results, so ignore all-zero poses.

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
- Write a flag that a JOB waits on (e.g. "synchronised") immediately when it changes, not on the telemetry period.

## Parameter blocks in D variables

- Reserve a contiguous block (e.g. D001–D049), and make the base index a compile-time constant so a site can move it.
- Read it at boot **and** at each start command. Treat 0 as "use the documented default" (so where 0 is meaningful, encode
  the value as 1-based).
- Keep one authoritative table (number, name, unit, default, range) in the project docs and update it with every code change.
