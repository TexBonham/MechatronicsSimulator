# Renode External Control client (vendored)

ADR 0019 decision 5: the External Control C client, vendored from the pinned Renode release so client and server
match. Only `lib/` and `include/` are copied, unchanged; the build is `core/controller/renode/CMakeLists.txt`, not the
client's own `lib/CMakeLists.txt` (kept for reference).

| Item | Value |
|---|---|
| Release | Renode 1.17.1, build `1.17.1+20261123gite91f8232b` (`tools/renode.lock`) |
| Source | `renode_1.17.1_source.tar.xz`, SHA-256 `e361d45b7e7ffa68f714b5bccacd40709896c617cf037540cad3f6ae5fa25a81` (`source_sha256` in the lock), directory `tools/external_control_client/` |
| Copied | `lib/` (all eight files) and `include/renode_api.h`; `LICENSE` is the archive's root `LICENSE` |
| Built | `renode_api.c` and `connection.c` (the socket transport) as the static library `mechsim_renode_client`; `connection_in_process.c` and `time_override.c` are not built |
| Hosts | Linux only (ADR 0019 decision 7): the client uses POSIX sockets and GCC attributes; on Windows the emulated runtime is not built |

## Licence record (the gate of ADR 0019 decision 5, read 2026-12-12 at the pinned release)

| File | Notice |
|---|---|
| Root `LICENSE` of the release's source archive | MIT, "Copyright (c) Antmicro"; "The Renode software was created by Antmicro, who is the copyright holders for all files, unless stated otherwise"; libraries used by Renode under their own licences in their directories. Copied here as `LICENSE` |
| `lib/renode_api.c`, `lib/connection.c`, `lib/connection_in_process.c` | "Copyright (c) 2010-2026 Antmicro. This file is licensed under MIT License. Full license text is available in 'licenses/MIT.txt' file." |
| `lib/time_override.c` | As above, with "Copyright (c) 2010-2026 Silicon Labs" added |
| `lib/common.h`, `lib/connection.h`, `include/renode_api.h`, `lib/CMakeLists.txt`, `lib/RenodeAPISanitizers.cmake` | No notice: covered by the root `LICENSE` ("all files, unless stated otherwise") |

The `licenses/MIT.txt` the file headers cite is not in the source archive (nor in the portable package, whose
`licenses/` holds the bundled libraries' licences only); the root `LICENSE` carries the MIT text and the Antmicro
notice, which the MIT licence requires be kept with copies: it is kept here beside the sources.

## Checksums of the copied files (SHA-256)

| File | SHA-256 |
|---|---|
| `include/renode_api.h` | `701b640866f6d8ac46de95f692f50e01d0a3afc44461fb564380dbce4d25fd88` |
| `lib/renode_api.c` | `35ad9875f3d814cb587ca6329c162c4214427d65e5906510c7583d9e6d8f943d` |
| `lib/connection.c` | `d546459f337787a2f392b7467cebd716e89049622df6eb26fd23987d75eaf053` |
| `lib/connection.h` | `6a7d6136eb1d82c0d6f3d4ac89dca1a82dfea750b817bab45a1a5e597d9b220d` |
| `lib/common.h` | `abbe22fc38840e91e5cff494c78f59624ca3d27d0dfa273bbe1be9e084dd204a` |
| `lib/connection_in_process.c` | `bc3e78502f9537da3b042a0960244234d81820efbf881c472b7e0bd440ab1192` |
| `lib/time_override.c` | `1dce313c08596e76dcba556edf77a4aef84954401f6cdac066bfa6bcd9b2fcf7` |
| `lib/CMakeLists.txt` | `c95194974900d906a2b5021b0675a930448e2f23ed75734ecc87e370ef80199b` |
| `lib/RenodeAPISanitizers.cmake` | `e51dd91b122ad296bbb7e23b7294bcaf712592b4a757813e9d7a53cdf6e78f18` |
| `LICENSE` | `f81b19ff9bc4b30fae51a59452ed227cbf35af683c50e7e5b443fd4eb04881c7` |

## Build rules

Excluded from clang-tidy (C sources; the target sets `C_CLANG_TIDY` empty) and included as a system header by the
runtime's sources. Warnings as errors are kept: `-Wall -Wextra -Werror`, the client's own set. One exception, GCC only:
`-Wno-maybe-uninitialized`, because GCC 13 at `-O2` reports `header.type` in `generic_request_handler`
(`renode_api.c`) as maybe uninitialised; `parse_response` fills it on every path that returns no error, so the
warning is a false positive and the file is kept unchanged. The client never sees the sanitizer flags (the presets
set them for C++ only).

## What the pinned client does not have

The External Control API page that ADR 0019 cites names `renode_reset_machine` and `renode_run_monitor_command`;
neither is in this release's header. The runtime reaches the Monitor through `renode_run_script`, which runs a
Monitor script file the runtime writes into its run directory (the machine reset with its reload macro, a USART's
`WriteChar`).
