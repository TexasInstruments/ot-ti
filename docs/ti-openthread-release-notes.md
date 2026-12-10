# TI Openthread thread-v1.4-ti-2.2 Release

## Introduction

This Texas Instruments OpenThread GitHub repository contains the software development tools that enable engineers to develop Thread Device and is the starting point for Thread development on all SimpleLink™ Thread devices.

- Thread 1.4 networking stack based on [OpenThread](https://github.com/TexasInstruments/ot-ti)

## Supported TI devices and Thread roles

| Device                   | RCP | MTD | FTD | NCP | RCP-BLE Controller | Production | Evaluation Only |
| ------------------------ | --- | --- | --- | --- | ------------------ | ---------- | --------------- |
| [CC2652R][cc2652r]       | x   |     |     |     |                    |            | X               |
| [CC2652RB][cc2652rb]     | x   |     |     |     |                    |            | X               |
| [CC2652P][cc2652p]       | x   |     |     |     |                    |            | X               |
| [CC2652RSIP][cc2652rsip] | x   |     |     |     |                    |            | X               |
| [CC2652PSIP][cc2652psip] | x   |     |     |     |                    |            | X               |
| [CC2652R7][cc2652r7]     | x   | x   | x   | x   |                    |            | X               |
| [CC2652P7][cc2652p7]     | x   | x   | x   | x   |                    |            | X               |
| [CC2674R10][cc2674r10]   | x   | x   | x   | x   | x                  |            | X               |
| [CC2674P10][cc2674p10]   | x   | x   | x   | x   | x                  |            | X               |
| [CC2340R5][cc2340r5]     | x   |     |     |     |                    |            | X               |
| [CC2340R53][cc2340r53]   | x   | x   | x   | x   |                    |            | X               |
| [CC2755P10][cc2755p10]   | x   | x   | x   | x   | x                  |            | X               |
| [CC2755R10][cc2755r10]   | x   | x   | x   | x   | x                  |            | X               |
| [CC2755P20][cc2755p20]   | x   | x   | x   | x   | x                  |            | X               |

[cc2652r]: https://www.ti.com/product/CC2652R
[cc2652rb]: https://www.ti.com/product/CC2652RB
[cc2652p]: https://www.ti.com/product/CC2652P
[cc2652rsip]: https://www.ti.com/product/CC2652RSIP
[cc2652psip]: https://www.ti.com/product/CC2652PSIP
[cc2652r7]: https://www.ti.com/product/CC2652R7
[cc2652p7]: https://www.ti.com/product/CC2652P7
[cc2674r10]: https://www.ti.com/product/CC2674R10
[cc2674p10]: https://www.ti.com/product/CC2674P10
[cc2340r5]: https://www.ti.com/product/CC2340R5
[cc2340r53]: https://www.ti.com/product/CC2340R5
[cc2755p10]: https://www.ti.com/product/CC2755P10
[cc2755r10]: https://www.ti.com/product/CC2755R10
[cc2755p20]: https://www.ti.com/product/CC2755P20

Note: Previous Production Release: [TI-OpenThread v1.3-1.0 Release](https://github.com/TexasInstruments/ot-ti/releases/tag/thread-ti-v1.3-1.0)

## What's New

<!-- new features labelled with nf_thread-v1.4-ti-2.2) -->

- TIOP-1455: Add suppport for CC2755P20 Platform
- TIOP-1439: Add configuration to simplify NCP build in CMake file and instructions in NCP example readme.

## Fixed Issues

<!-- fixed issues labelled with fi_thread-v1.4-ti-2.2) -->

- TIOP-1505: CC23xx/CC27xx: Joiner role tests failed because the EUI-64 was read from an uninitialized buffer. Fixed by reading the factory EUI-64 from FCFG.
- TIOP-1505: CC23xx/CC27xx: Commissioner role tests failed the DTLS handshake because of a bug in the hardware SHA-256 driver (MBEDTLS_SHA256_ALT). Fixed by disabling the hardware SHA-256 so mbedTLS uses its software implementation.
- TIOP-1505: CC23xx/CC27xx: Energy scan reports were wrong because the hardware energy detect scan did not work. Fixed by disabling the hardware scan and enabling the software path.
- TIOP-1505: CC23xx/CC27xx: Extended address source matching was not implemented. Fixed by adding the extended address source match table and registering it with the radio hardware.
- TIOP-1505: CC23xx/CC27xx: CSL test cases failed their timing checks because frame pending was set for senders with no source match entry. Fixed by defaulting frame pending to 0 unless a source match entry sets it.
- TIOP-1505: CC23xx/CC27xx: CSL transmissions sent while the radio was receiving were not sent at the scheduled time. Fixed by passing the scheduled time to the transmit command.
- TIOP-1505: CC23xx/CC27xx: The 5th and later children never received their data because the source match bit mask was wrong for slots 4 and above. Fixed the `BIT_INDEX` macro by parenthesizing its argument.
- TIOP-1505: CC23xx/CC27xx: The short address source match lookup read past the end of the 20-entry table. Fixed by limiting the lookup to the table size.
- TIOP-1505: CC23xx/CC27xx: The source match table reported full after enough children had joined and left, because clearing an entry did not free its slot. Fixed by clearing the frame pending bit and then disabling the entry on clear.

## Known Issues

<!-- known issues labelled with ki_thread-v1.4-ti-2.2) -->

- SSED long ping issue - SSED goes out of sync if connected in a multihop chain

## Versioning

- openthread commit: [c9c19aa9fa5877cf1532c35a584618900e5c99c7](https://github.com/openthread/openthread/commit/c9c19aa9fa5877cf1532c35a584618900e5c99c7)
- Simplelink F2 SDK (repo_cc13xx_cc26xx): 7.40.00.77 [374a26a] (https://github.com/TexasInstruments/simplelink-lowpower-f2-sdk/commit/374a26a45a5b05cd87c62d9a5da04d9e6d0ed319)
- Simplelink F3 SDK (repo_cc23xx_cc27xx): lpf3-9.23.00.27 [6d60d15] (https://github.com/TexasInstruments/simplelink-lowpower-f3-sdk/commit/6d60d15a0746b028c05fcdab9573dd38a0d66941)
- FreeRTOS: v11.1.0
- SysConfig: 1.27.0
- Thread Border Router (OTBR) commit: [53125a4] (https://github.com/openthread/ot-br-posix/commit/53125a45f7f5a5b896c5bac5b85e6f9e8712bbe2)

## Technical Support and Product Updates

- [TI SimpleLink Solutions](https://www.ti.com/wireless-connectivity/overview.html)
- [TI E2E Community](https://e2e.ti.com/)
- [ti.com](https://www.ti.com/)
