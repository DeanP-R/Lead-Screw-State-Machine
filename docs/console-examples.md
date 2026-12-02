# Console examples

These excerpts are from the Linux pseudo-terminal integration run. Encoder values and correlation sequences depend on the simulated trajectory and the number of diagnostic requests sent.

## Home, move, track and stop

```text
Sent absolute [1], value -100
Rejected [1]: Home reference required
Sent home [1], value 0
Acknowledged [1], value 0
Reference candidate [1] at encoder 378. After independently verifying the physical reference, enter confirm 1.
Sent confirm [1], value 0
Home confirmed [1], value 0
Acknowledged [1], value 0
Sent absolute [2], value -150
Acknowledged [2], value 0
Move completed [2], value -145
Sent absolute [3], value -25
Acknowledged [3], value 0
Move completed [3], value -30
Sent track [4], value 0
Acknowledged [4], value 0
Sent stop [33], value 0
Acknowledged [33], value 0
State transitions: 9 (Tracking → Idle)
Last command value: 0 (stop)
Last command result: 33 (accepted)
```

The test independently reads the plant and checks that tracking settles within the configured two-millimetre deadband before issuing STOP.

## Stalled move

```text
Sent absolute [5], value -140
Acknowledged [5], value 0
State transitions: 10 (Idle → Moving)
Fault [5]: Move stalled, encoder -55
Inspect the fault snapshot and mechanism before clearing and re-homing.
Fault encoder: -55 (Move stalled)
Fault displacement: 0 (Moving)
Fault target: -140 (command absolute)
Fault elapsed: 500 ms (operation sequence 5)
Fault PWM: 185 (negative)
```

An ACK means the command was admitted. The completion or fault event reports its outcome.

## Sensor recovery and controller cutoff

```text
Fault [0]: Sensor initialisation failed, encoder 0
Restore the sensor or I²C bus, then clear the fault.
Sent clear [79], value 0
Rejected [79]: Invalid state or recovery prerequisite
Sent clear [80], value 0
Acknowledged [80], value 0
```

In the virtual run the sensor was restored between the two CLEAR requests.

```text
Sent absolute [2], value -200
Acknowledged [2], value 0
Fault [2]: Timer 2 disabled the PWM output after control-loop servicing stopped, encoder -145
Inspect the fault snapshot and mechanism before clearing and re-homing.
Fault PWM: 185 (negative)
```

The fault PWM field preserves the command at the time of the cutoff. The live motor page thereafter reports stopped.

## Reconnect after leaving a move without keepalives

```text
Sent status [2], value 0
Fault, encoder 89
Fault occurrences: 4 (Communication lease expired)
Fault encoder: 92 (Communication lease expired)
Fault target: 0 (command home)
Fault elapsed: 1500 ms (operation sequence 5)
Restore communication, clear the fault and start a new operation.
```

The live encoder can differ from the captured fault position because the model coasts after the cutoff.
