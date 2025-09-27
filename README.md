# Wuling EV Motor/Inverter CAN Reverse Engineering

This repo contains CAN bus logs from two different Wuling EV models:  
- **Hongguang Mini EV** (Alibaba-sourced motor + inverter kit, bench tested)  
- **Air EV (Indonesia variant)** – candump captured from the actual car  

The aim is to map VCU ↔ MCU messages and understand how to enable **reverse gear** on the Mini EV inverter.

---

## Current Status
- Using Air EV candump, I was able to identify several CAN IDs that map to **VCU → MCU torque/command messages**.  
- Replaying the forward command on the Mini EV inverter works correctly (motor spins forward).  
- Replaying the reverse command does **not** work:  
  - The inverter only outputs a small torque (value ~–52).  
  - Going beyond that switches back to forward rotation.  

---

## Identified CAN IDs

| Model                 | CAN ID   | Direction              | Function (suspected)                        | Notes                       |
|-----------------------|----------|------------------------|---------------------------------------------|-----------------------------|
| Air EV (IDN)          | 0x165    | VCU → MCU              | Torque request (forward/reverse)            | Forward & reverse both seen |
| Air EV (IDN)          | 0x155    | VCU → MCU              | Gear selector                               | Changes when shifting D ↔ R |
| Air EV (IDN)          | 0x16C    | MCU → VCU              | Actual torque / RPM feedback                | Matches motor response      |
| Mini EV (Alibaba kit) | 0x165    | Direct inject (Python) | Torque command (forward works, reverse not) | No VCU present              |
| Mini EV (Alibaba kit) | 0x16C    | MCU → Listen (Python)  | Torque/RPM feedback                         | Captured during bench run   |

---

## Logs
- Mini EV  
  - [logs/miniev_forward.log](logs/miniev_forward.log)  
  - [logs/miniev_reverse.log](logs/miniev_reverse.log)  

- Air EV (Indonesia)  
  - [logs/airev_drive.log](logs/airev_drive.log)  
  - [logs/airev_reverse.log](logs/airev_reverse.log)  

---

## Example Frames

### Air EV (VCU → MCU forward command snippet)
```
 (071.490327)  can0  165   [8]  82 07 FC 00 40 00 0D D2
 (071.500607)  can0  165   [8]  82 08 00 00 40 00 0E D8
 (071.510102)  can0  165   [8]  82 08 00 00 40 00 0F D9
 (071.520140)  can0  165   [8]  82 08 00 00 40 00 00 CA
 (071.530106)  can0  165   [8]  82 08 00 00 40 00 01 CB
 (071.540445)  can0  165   [8]  82 08 00 00 40 00 02 CC
 (071.550178)  can0  165   [8]  82 08 00 00 40 00 03 CD
 (071.560053)  can0  165   [8]  82 08 00 00 40 00 04 CE
 (071.570173)  can0  165   [8]  82 08 04 00 40 00 05 D3
 (071.580445)  can0  165   [8]  82 08 04 00 40 00 06 D4
 (071.590257)  can0  165   [8]  82 08 04 00 40 00 07 D5
 (071.600244)  can0  165   [8]  82 08 04 00 40 00 08 D6
 (071.610142)  can0  165   [8]  82 08 04 00 40 00 09 D7
 (071.620473)  can0  165   [8]  82 08 04 00 40 00 0A D8
 (071.630087)  can0  165   [8]  82 08 04 00 40 00 0B D9
 (071.640066)  can0  165   [8]  82 08 04 00 40 00 0C DA
 (071.650091)  can0  165   [8]  82 08 04 00 40 00 0D DB
```

### Air EV (VCU → MCU reverse command snippet)
```
 (081.799069)  can0  165   [8]  82 07 FC 00 40 00 04 C9
 (081.809062)  can0  165   [8]  82 07 F8 00 40 00 05 C6
 (081.819423)  can0  165   [8]  82 07 F8 00 40 00 06 C7
 (081.829064)  can0  165   [8]  82 07 F8 00 40 00 07 C8
 (081.839016)  can0  165   [8]  82 07 F4 00 40 00 08 C5
 (081.849037)  can0  165   [8]  82 07 F0 00 40 00 09 C2
 (081.859461)  can0  165   [8]  82 07 EC 00 40 00 0A BF
 (081.869106)  can0  165   [8]  82 07 EC 00 40 00 0B C0
 (081.879141)  can0  165   [8]  82 07 E8 00 40 00 0C BD
 (081.889295)  can0  165   [8]  82 07 E4 00 40 00 0D BA
 (081.899434)  can0  165   [8]  82 07 E0 00 40 00 0E B7
 (081.909014)  can0  165   [8]  82 07 DC 00 40 00 0F B4
 (081.919048)  can0  165   [8]  82 07 D8 00 40 00 00 A1
 (081.929132)  can0  165   [8]  82 07 D4 00 40 00 01 9E
 (081.939433)  can0  165   [8]  82 07 D0 00 40 00 02 9B
 (081.949031)  can0  165   [8]  82 07 CC 00 40 00 03 98
 (081.959105)  can0  165   [8]  82 07 CC 00 40 00 04 99
 (081.969125)  can0  165   [8]  82 07 C8 00 40 00 05 96
 (081.979750)  can0  165   [8]  82 07 C4 00 40 00 06 93
 (081.989269)  can0  165   [8]  82 07 C0 00 40 00 07 90
 (081.999049)  can0  165   [8]  82 07 BC 00 40 00 08 8D
 (082.009026)  can0  165   [8]  82 07 B8 00 40 00 09 8A
 (082.019422)  can0  165   [8]  82 07 B4 00 40 00 0A 87
 (082.028967)  can0  165   [8]  82 07 B0 00 40 00 0B 84
```

### Mini EV (forward works)
[logs/miniev_forward_165.log](logs/miniev_forward_165.log)  


### Mini EV (reverse attempt – works, but the torque is very small)
[logs/miniev_reverse_165.log](logs/miniev_reverse_165.log)


---

## Questions
1. Is the Mini EV inverter expecting an additional CAN frame (gear selector, brake status, etc.) before it accepts reverse torque?  
2. Could it be that the Mini EV variant I have has different logic or requires a different handshake sequence?  
3. Has anyone else captured reverse logs on the Mini EV?  

---

## Notes
- Logs captured at **500 kbps**, using **SocketCAN (can-utils)**.  
- Hardware: Mini EV inverter + motor kit (Alibaba). Photos:  
  - [`images/inverter.JPG`](images/inverter.JPG)  
  - [`images/motor.JPG`](images/motor.JPG)
  - [`images/fullpart.jpg`](images/fullpart.png)