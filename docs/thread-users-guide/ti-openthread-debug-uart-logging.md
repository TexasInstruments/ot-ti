# Debug UART Logging (CC27xx)

CC27xx devices support routing OpenThread stack/CSL debug logs, and a
duplicate of the CLI's outgoing UART traffic, to a secondary debug UART so
they don't interfere with the primary NCP/CLI UART. This is disabled by
default.

The secondary debug UART is physically **UART1** on the device
(boosterpack pins 2 and 6 for TX/RX), driven through TI's **UART2 driver
API** in `src/uart.c` — `UART2` here refers to the SimpleLink UART driver
module name, not the UART1/UART2 hardware peripheral.

## Enabling debug UART logs

1. In `src/cc23xx_cc27xx/openthread.syscfg`, set:

   ```js
   var enableThreadSecondaryDebugUART = true;
   ```

   This adds a `UART2` instance named `CONFIG_DEBUG_UART` on UART1
   (boosterpack pins 2 & 6).

2. In `src/openthread-core-cc13xx_cc26xx-config.h`, uncomment:

   ```c
   #define OPENTHREAD_CONFIG_MAC_CSL_DEBUG_ENABLE 1
   #define OPENTHREAD_CONFIG_ENABLE_DEBUG_UART 1
   #define OPENTHREAD_CONFIG_LOG_LEVEL OT_LOG_LEVEL_DEBG
   #define OPENTHREAD_CONFIG_LOG_OUTPUT OPENTHREAD_CONFIG_LOG_OUTPUT_DEBUG_UART
   ```

3. Rebuild and reflash. Connect a UART-to-USB adapter to boosterpack pins
   2 (TX) and 6 (RX) to view the logs.

## Disabling debug UART logs

Reverse step 1 (`enableThreadSecondaryDebugUART = false`) and re-comment
the four defines in step 2, then rebuild.
