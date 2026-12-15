# LIN Node FMU with Triggered output

This directory contains a demo FMU a LIN node which uses a triggered output clock.

The LIN node first configures its baud rate (19200) and its node type.
The parameter `IsCommander` selects its role:
- the LIN Commander sends a Header with ID `0x1` every 300ms;
- a LIN Responder answers each Header it receives with a Response of 4 bytes of payload.

The FMU requires a simulator with support for triggered clocks, event mode and variable step size.

## Contents

This directory contains the source and description files of the FMU:
- `src`: Source code of the FMU
- `description`: Description files of the FMU
- `PackFmu.py`: Script to generate a source-code FMU

## Building the FMU

A script `PackFMU.py` is provided, which packages the demo source files, as well as all required FMI-LS-BUS headers, into a source code FMU.
This FMU can then be loaded by an importer or precompiled using, e.g., FMPy.

## Running the FMU

To run the FMU, a supported simulator and optionally a bus simulation FMU is required.
It can either be directly connected to another node FMU (or even another instance of this FMU) or to a bus simulation FMU using the `LinChannel` terminal.
Set `IsCommander` to `true` on exactly one of the connected nodes.
