# MotoPlus API cheatsheet

These signatures were checked against the MotoPlus SDK 2.0 headers (YRC1000micro, `Real_*/latest/inc`). Other controllers and older
IDEs can differ slightly, so grep the local `motoPlus.h` tree when it is available.

## Contents
- Lifecycle and tasks
- Synchronisation
- Variables
- I/O and registers
- SKILLSND / sensor channel
- Motion
- Status and control
- Alarms and watchdog
- Sockets
- Kinematics
- Misc
- I/O address map

## Lifecycle and tasks
```c
void   mpUsrRoot(int a1,int a2,int a3,int a4,int a5,int a6,int a7,int a8,int a9,int a10);
mpExitUsrRoot;                                   /* macro, ends mpUsrRoot      */
int    mpCreateTask(int mpPriSpec, int stackSize, FUNCPTR entryPt,
                    int a1,...,int a10);         /* returns task id, <0 = fail */
STATUS mpDeleteTask(int tid);                    /* 0 = self                   */
STATUS mpTaskSuspend(int tid); STATUS mpTaskResume(int tid);
STATUS mpTaskDelay(int ticks);
float  mpGetRtc(void);                           /* tick period ms; int on DX200 */
```
Priorities: `MP_PRI_IO_CLK_TAKE` 0, `MP_PRI_IP_CLK_TAKE` 1, `MP_PRI_TIME_CRITICAL` 2, `MP_PRI_TIME_NORMAL` 3. Stack: `MP_STACK_SIZE`.

## Synchronisation
```c
STATUS mpClkAnnounce(int clk_id);                /* MP_INTERPOLATION_CLK, MP_IO_CLK */
SEM_ID mpSemBCreate(int options, SEM_B_STATE s); /* SEM_Q_FIFO|SEM_Q_PRIORITY, SEM_EMPTY|SEM_FULL */
STATUS mpSemTake(SEM_ID id, int timeout);        /* WAIT_FOREVER / NO_WAIT / ticks */
STATUS mpSemGive(SEM_ID id);
MSG_Q_ID mpMsgQCreate(int maxMsgs, int maxLen, int options);
STATUS mpMsgQSend(MSG_Q_ID, char *buf, UINT n, int timeout, int prio);
int    mpMsgQReceive(MSG_Q_ID, char *buf, UINT max, int timeout);
```

## Variables

| INFORM | Type | `MP_RESTYPE_VAR_*` (for `mpGetVarData`) | `MP_VAR_*` (for `mpGetUserVars`) |
|---|---|---|---|
| B | uint8 | `MP_RESTYPE_VAR_B` 1 | `MP_VAR_B` |
| I | int16 | `MP_RESTYPE_VAR_I` 2 | `MP_VAR_I` |
| D | int32 | `MP_RESTYPE_VAR_D` 3 | `MP_VAR_D` |
| R | float | `MP_RESTYPE_VAR_R` 4 | `MP_VAR_R` |
| S | char[32] | `MP_RESTYPE_VAR_S` 9 (`mpGetSVarInfo`) | `MP_VAR_S` |
| P | position | (`mpGetPosVarData`) | `MP_VAR_P` (also `MP_VAR_BP`, `MP_VAR_EX`) |

```c
/* Fast path for B/I/D/R: arrays of (type, index), up to several per call */
LONG mpGetVarData(MP_VAR_INFO *sData, LONG *rData, LONG num);   /* {usType, usIndex} */
LONG mpPutVarData(MP_VAR_DATA *sData, LONG num);                /* {usType, usIndex, ulValue} */

/* Generic path, any type including S and P (can block several ms: NORMAL task only) */
STATUS mpGetUserVars(MP_USR_VAR_INFO *info);
STATUS mpPutUserVars(MP_USR_VAR_INFO *info);
/* info.var_type = MK_VAR_TYPE(MP_VAR_P); info.var_no = 71;
   info.val.p = { UINT dtype; int tool_no; int uf_no; BITSTRING fig_ctrl; long data[8]; } */
```
P var `dtype`: `MP_PULSE_DTYPE` 0x00, `MP_BASE_DTYPE` 0x10, `MP_ROBO_DTYPE` 0x11, `MP_TOOL_DTYPE` 0x12, `MP_USER_DTYPE` 0x13.
Always check `dtype` (and `tool_no` / `uf_no`) before you use `data[]` as a Cartesian pose.

Batching: write telemetry in batches (e.g. 12 `MP_VAR_DATA` per `mpPutVarData`). The per-call maximum depends on the firmware, so
check the manual before you raise it.

## I/O and registers
```c
LONG mpReadIO (MP_IO_INFO *sData, USHORT *rData, LONG num);     /* {ulAddr}          */
LONG mpWriteIO(MP_IO_DATA *sData, LONG num);                    /* {ulAddr, ulValue} */
```
For bits, read 1 = ON. For M registers (address `1000000 + n`), the value is a 16-bit **unsigned** word. Build 32-bit values from two
registers (agree on the word order) and sign-extend 16-bit values yourself (`(short)raw`).

## SKILLSND / sensor channel
```c
STATUS mpReceiveSkillCommand(int sl_id, SYS2MP_SENS_MSG *msg);  /* blocks until SKILLSND */
void   mpEndSkillCommandProcess(int sl_id, SYS2MP_SENS_MSG *msg);/* releases the JOB      */
/* sl_id: MP_SL_ID1 (4) / MP_SL_ID2 (5)
   msg.main_comm == MP_SKILL_COMM (0): sub_comm MP_SKILL_SEND (1) = command in msg.cmd[256],
                                       MP_SKILL_END (2)  = forced end (JOB stopped / reset)
   msg.main_comm == MP_SL_RST_COMM (1): software / alarm reset notifications           */
```
Errors (negative): `E_MP_INACT_SKILLCMD -14`, `E_MP_USING_CTRL_GRP -15`, `E_MP_ROB_USE_SL_ID -16`, among others.

Which area a JOB's `SKILLSND` reaches is chosen by the controller, not by the app: R1 JOB → `MP_SL_ID1`, R2 JOB →
`MP_SL_ID2`, coordinated JOB → the slave robot's area. Only a JOB that controls an external axis alone uses a tag
(`SKILLSND SL5 "…"` → `MP_SL_ID1`, `SL6` → `MP_SL_ID2`). A receive that returns −1 right at start-up, together with
alarm 4475 at `SKILLSND`, means the controller has not assigned the robot to the sensor API (inform-jobs.md).
`MP_SKILL_END` arrives when a stopped JOB is restarted after a jog, a cursor move, a JOB selection or a step change.
`mpMeiPutCorrPath` returns −14 when no SKILLSND session is open.

## Motion
```c
int  mpExRcsIncrementMove(MP_EXPOS_DATA *src);             /* IP-clock; JOB on WAIT  */
int  mpMeiPutCorrPath(int sl_id, MP_POS_DATA *src);        /* IP-clock; during a move,
                                                              inside a SKILLSND session */
int  mpMeiIncrementMove(int sl_id, MP_POS_DATA *src);      /* older: SKILLSND + WAIT  */
int  mpMeiPutSpdOverride(int sl_id, CTRLG_T ctrl_grp,
                         long ratio[MP_GRP_NUM]);          /* 0..15000 = 0..150 %     */
int  mpMotStart(int options); int mpMotStop(int options);
int  mpMotTargetSend(CTRLG_T grp, MP_TARGET *t, int timeout);
int  mpMotTargetReceive(int grpNo, int id, int *recvId, int timeout, int options);
int  mpMotTargetClear(CTRLG_T grp, int options);
int  mpMotTargetGetVacantBufNum(int grpNo, int *n);
int  mpMotSetCoord(int grpNo, MP_COORD_TYPE type, int aux);/* MP_BASE_TYPE, MP_ROBOT_TYPE, MP_USER_TYPE, MP_PULSE_TYPE */
int  mpMotSetSpeed(int grpNo, MP_SPEED *spd);              /* vj 0.01 %, v 0.1 mm/s, vr 0.1 deg/s */
int  mpMotSetOrigin(int grpNo, int options);               /* MP_ABSO_VAL / MP_INC_VAL */
int  mpMotSetTool(int grpNo, int toolNo);
LONG mpMOVL(MP_MOVL_SEND_DATA*, MP_STD_RSP_DATA*);  LONG mpMOVJ(...);  LONG mpIMOV(...);
```
Structures: `MP_EXPOS_DATA` / `MP_POS_DATA` = `{ CTRLG_T ctrl_grp, m_ctrl_grp, s_ctrl_grp; MP_GRP_POS_INFO grp_pos_info[MP_GRP_NUM]; }`.
`MP_COORD { long x,y,z,rx,ry,rz,ex1,ex2; }`. `MP_TARGET { int id; MP_INTP_TYPE intp; MP_POS dst; MP_POS aux; }`.

## Status and control
These are all NORMAL-task calls, of the form `LONG f(*_SEND_DATA*, *_RSP_DATA*)`:
`mpGetCartPos`, `mpGetCartPosEx`, `mpGetPulsePos`, `mpGetFBPulsePos`, `mpGetServoPower` (`sServoPower`),
`mpGetMode` (`sMode`, `sRemote`), `mpGetPlayStatus` (`sStart`, `sHold`), `mpGetAlarmStatus`, `mpGetAlarmCode`, `mpGetCurJob`,
`mpGetToolNo`, `mpGetSysVersionNo`, `mpSetServoPower`, `mpHold` (`sHold`), `mpStartJob`, `mpSetCurJob`, `mpResetAlarm`,
`mpCancelError`. `MP_CART_POS_RSP_DATA.lPos[6]` holds µm / 0.0001°. `MP_CTRL_GRP_SEND_DATA.sCtrlGrp = 0` selects R1.

## Alarms and watchdog
```c
STATUS mpSetAlarm(short alm_code, char *alm_msg, UCHAR sub_code);  /* code 8000..8999, msg ≤ ~32 chars */
MP_WDG_HANDLE mpUsrWdogCreate(int delay_ms, MP_USR_WDG_ROUTINE fn); /* void fn(MP_WDG_HANDLE); NORMAL task */
int mpUsrWdogStart(MP_WDG_HANDLE h);  int mpUsrWdogClear(MP_WDG_HANDLE h); /* clear from the cycle task */
int mpUsrWdogDelete(MP_WDG_HANDLE h);
```
At most 2 user watchdogs. When one expires, servo power goes off for all groups and your routine runs (set flags, raise an alarm, but don't block).

## Sockets
BSD-like with an `mp` prefix: `mpSocket`, `mpBind`, `mpListen`, `mpAccept`, `mpConnect`, `mpSend` / `mpSendTo`, `mpRecv` / `mpRecvFrom`,
`mpClose`, `mpSelect(width, rd, wr, ex, struct timeval*)`, `mpSetsockopt`, `mpIoctl(fd, FIONBIO, &on)`, `mpHtons` / `mpHtonl` /
`mpNtohs` / `mpNtohl`, `mpInetAddr`. NORMAL tasks only. See communication.md.

## Kinematics
All take a `grpNo` from `mpCtrlGrpId2GrpNo(MP_R1_GID)`: `mpConvAxesToCartPos`, `mpConvCartPosToAxes` (IK, reachability),
`mpConvPulseToAngle` / `mpConvAngleToPulse`, `mpConvFBPulseToPulse`, `mpMakeFrame`, `mpMulFrame`, `mpInvFrame`,
`mpZYXeulerToFrame` / `mpFrameToZYXeuler`. NORMAL tasks only. They can transiently return `E_KINEMA_FAILURE` while an operator edits
the tool or frames.

## Misc
- `mpApplicationInfoNotify(MP_APPINFO_SEND_DATA*, MP_STD_RSP_DATA*)` shows the name, version and comment on the pendant's app list. It is
  not available in the Sim builds or on DX100/FS100, so guard it.
- `STATUS mpGetCounterPulse(int ch_no, int *counter, unsigned int flags)` (`MP_SYNC_CT_PULSE` / `MP_ASYNC_CT_PULSE`) reads a conveyor encoder counter input. It is Real-only (missing from the Sim library).
- `long mpCopyProtectActive(void) { return ON; }`: define this to bind the app to a controller key file (User's manual, copy protection).

## I/O address map

`ulAddr` values for `mpReadIO` (YRC1000micro Reference HW1484530 ch. 9). Writable ranges are marked **W**.

| Address | Signal |
|---|---|
| 10 – 5127 | Universal (general) input `#00010–#05127` |
| 10010 – 15127 | Universal output `#10010–#15127` **W** |
| 20010 – 25127 | External input |
| 30010 – 35127 | External output |
| 27010 – 29567 | Network input **W** (so the app can play the role of a fieldbus device) |
| 37010 – 39567 | Network output |
| 40010 – 42567 | Specific input |
| 50010 – 55127 | Specific output (e.g. `#50901` = the MotoPlus MM-task watchdog flag on some models) |
| 60010 – 60647 | Interface panel **W** |
| 70010 – 79997 | Auxiliary relay |
| 80010 – 85127 | Control input |
| 87010 – 87207 | Pseudo input |
| 1000000 – 1000999 | Register M000–M999 (**W** only for M000–M559; M560 and above are reserved by the system) |

The address is the signal number written as a decimal number without `#`. For example, general output `OT#(1)` is usually `#10010`, bit 0. Each
group of 8 bits is one decade (`#10010–#10017`, `#10020–#10027`, …), so logical signal n maps to
`base + (n-1)/8*10 + (n-1)%8`. Confirm this on the I/O monitor screen of the pendant.
