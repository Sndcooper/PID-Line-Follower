# External Libraries `lib/`

This folder operates as a local clone for 3rd-party dependencies. We keep them here statically to guarantee that library updates from authors won't mysteriously break the firmware in the future.

### Contents:
- **Arduino-PID-Library**: Classic integer & double-based PID loops.
- **FastPID**: Int-math highly optimized PID calculations.

*Note: Depending on the active environment in `platformio.ini`, some libraries here might be flagged in `lib_ignore` if the current build doesn't require them.*