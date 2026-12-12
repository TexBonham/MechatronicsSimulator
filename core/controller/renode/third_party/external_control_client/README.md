# Renode External Control client (vendored)

ADR 0019 decision 5: the External Control C client, vendored from the pinned Renode release so client and server
match. Only `lib/` and `include/` are copied; the build is `core/controller/renode/CMakeLists.txt`, not the client's own
`lib/CMakeLists.txt` (kept for reference). Two local patches are applied in the tree, in order (below): decision 5
says vendored unchanged, and these are the deviations, for the owner to confirm at the gate (round 7 rulings 19 and
26).

| Item | Value |
|---|---|
| Release | Renode 1.17.1, build `1.17.1+20261123gite91f8232b` (`tools/renode.lock`) |
| Source | `renode_1.17.1_source.tar.xz`, SHA-256 `e361d45b7e7ffa68f714b5bccacd40709896c617cf037540cad3f6ae5fa25a81` (`source_sha256` in the lock), directory `tools/external_control_client/` |
| Copied | `lib/` (all eight files) and `include/renode_api.h`; `LICENSE` is the archive's root `LICENSE` |
| Patched | `patches/0001-failure-modes-return-errors.patch`, applied in the tree: `lib/connection.c`, `lib/connection.h`, `lib/renode_api.c`, `include/renode_api.h`; then `patches/0002-callback-table-per-connection.patch`: `lib/renode_api.c`, `lib/connection.c`, `include/renode_api.h` |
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

## Local patch 0001: the failure modes return errors (round 7 ruling 19, invariant 7)

The release's socket client calls `exit(EXIT_FAILURE)` on a socket error, waits forever for a reply when Renode closes
the connection or stops answering, and writes without `MSG_NOSIGNAL`, so a dead or stalled Renode could end the host
process, hang it or raise SIGPIPE instead of ending the run with `ControllerError` (CTL-019). The patch changes only
that:

| Change | File | What it does |
|---|---|---|
| 1. No exit | `lib/connection.c` | `check_and_handle_async_error` no longer exits: the first failure (socket error, failed read, allocation, protocol violation) is stored in the connection, both message channels are closed, the fatal error callback runs once (not while the connection is being closed) and the receiver thread ends |
| 2. Clean close is an error | `lib/connection.c` | The receiver treats a close it did not ask for (`recv` returning 0) as the failure "Renode closed the connection", instead of ending silently while a request waits |
| 3. Reply timeout | `lib/connection.c`, `lib/connection.h`, `lib/renode_api.c`, `include/renode_api.h` | Every wait for a reply (`channel_get` on the reply channels, against the monotonic clock) is bounded by the connection's `reply_timeout_ms`; past it the connection fails with "No reply from Renode within N ms". New entry point `renode_connect_with_timeout(port, reply_timeout_ms, &renode)`; `renode_connect` keeps its unbounded wait (0). The default handler thread's wait for server requests stays unbounded (it idles between events) and ends when the connection fails or closes |
| 4. Errors reach the caller | `lib/connection.c` | A failed connection returns its stored failure (`ERR_FATAL`) to the waiting request and to every later one, before anything is sent; the handler count is released on every early return, so `renode_disconnect` closes a failed connection at once (a response ID mismatch, which leaked the count, also fails the connection) |
| 5. No SIGPIPE | `lib/connection.c` | Sends use `send(..., MSG_NOSIGNAL)` instead of `write` |
| 6. Ordering | `lib/connection.c` | The server-request channel is initialised before the receiver thread starts, since a failure closes both channels |

Left as released, outside the patch: `lib/common.h:33-38` `assert_exit`, which prints and calls `exit` on a broken
internal assertion (a library bug, not a Renode failure; the only uses are internal invariants and `renode_api.c:442`,
an invalid time unit, which the runtime never passes: it uses `TU_MICROSECONDS` only), and `xmalloc`, which exits when
an allocation fails (the host is then out of memory either way). The client is built with `-fno-strict-aliasing`
(`core/controller/renode/CMakeLists.txt`): its message buffers are read through casts between unrelated struct types.

Changed lines carry a `mechsim:` comment. The pristine release is recovered with `patch -R -p1 < patches/0002-...`
and then `patch -R -p1 < patches/0001-...` in this directory and checked against the pristine checksums below; the
runtime's tests of each failure mode are in `core/controller/renode/tests/test_renode_runtime.cpp` ("Failure modes").

## Local patch 0002: the callback table per connection (round 7 ruling 26, CTL-037)

The release keeps one process-wide table of 1024 callbacks (`lib/renode_api.c`, `MAX_CALLBACK_COUNT`), indexed by the
event descriptor sent to Renode at registration. No entry is ever released and the table and its counter are updated
without a lock, so a process that loads the gantry is refused after about 170 loads (six change callbacks a load; 64
loads of 16), and two loads in parallel threads (ADR 0019 decision 1) race on the counter. The patch changes only that:

| Change | File | What it does |
|---|---|---|
| 1. Owned entries | `lib/renode_api.c` | An entry holds its owner (the `renode_t` handle that registered it, NULL when free), the command or callback and its user data; a registration takes the lowest free entry, so a process's first connection gets the descriptors 0, 1, ... as released |
| 2. Released on disconnect | `lib/renode_api.c` | `renode_disconnect_ex` releases the handle's entries after `renode_connection_close` has joined the connection's threads (no callback of it runs any more) and before the handle is freed (no later handle can share its address while its entries are held). A close that fails releases nothing |
| 3. Locked | `lib/renode_api.c` | The table and its counter are guarded by one mutex; an event looks its entry up under it, copies it and runs the callback after unlocking, so a callback may register or a connection close without deadlock |
| 4. Own connection only | `lib/renode_api.c`, `lib/connection.c` | An event names an entry only on the connection whose handle registered it: the handle is allocated before its connection opens and is the connection's server request user data, which `lib/connection.c` now passes to the request handler also while a reply is awaited (the release passed that request's own user data there), so an entry is matched by its owner handle, never against a connection pointer that a close has freed; any other descriptor (out of range, free, another connection's) is answered as an invalid event descriptor, as the release answers one past its counter |
| 5. Usage | `lib/renode_api.c`, `include/renode_api.h` | `renode_callback_table_usage(&in_use, &capacity)`; the runtime's tests read it through `src/callback_table.hpp` |

A full table stays an `ERR_FATAL` error, as released ("Cannot register any more callbacks", now naming the capacity
held by open connections); the runtime turns it into `ControllerConfigError` at load. The tests ("Client callback
table") load the stub image 80 times in one process on four threads with every stepper axis watched (16 callbacks a
load, 64 loads filling the released table), two runtimes in parallel threads, and one load that overfills the table.

## Checksums of the copied files (SHA-256)

The pristine column is the release as copied; the patched columns are the tree with patch 0001 applied, and with
patches 0001 and 0002 applied, the tree as committed (same as the column before for the files a patch leaves alone).

| File | SHA-256, pristine release | SHA-256, with patch 0001 | SHA-256, with patches 0001 and 0002 |
|---|---|---|---|
| `include/renode_api.h` | `701b640866f6d8ac46de95f692f50e01d0a3afc44461fb564380dbce4d25fd88` | `57dfac4e9b5d132ce504ad66551136bc5d652c5d6cf49a656192604913ee87ef` | `08d7309ed40fb4e79d842ce672c7dc9d45f4cc17a91a8e2a0a06b20d4c72a365` |
| `lib/renode_api.c` | `35ad9875f3d814cb587ca6329c162c4214427d65e5906510c7583d9e6d8f943d` | `6750f7542638d2df3c7e2bde482b4a86d5bd5eeca4386aea8181c07a674f953d` | `2390aa14f5d0ec8f18e1a8ba05b2537fe6505d05b19c52a4e989dd66d3116b26` |
| `lib/connection.c` | `d546459f337787a2f392b7467cebd716e89049622df6eb26fd23987d75eaf053` | `747806e7c1f90d1e59dec33420860a49d8ce66c1b82534b34b4f9d22089bcf56` | `34e77caaa643928cc115f26783d248f51bffcc763facb718b3f81e9dd54590f7` |
| `lib/connection.h` | `6a7d6136eb1d82c0d6f3d4ac89dca1a82dfea750b817bab45a1a5e597d9b220d` | `16a6f9d5930353a2ee9abf9a793dc07746f5db330abf826e6503aaabd6afa68b` | `16a6f9d5930353a2ee9abf9a793dc07746f5db330abf826e6503aaabd6afa68b` |
| `lib/common.h` | `abbe22fc38840e91e5cff494c78f59624ca3d27d0dfa273bbe1be9e084dd204a` | `abbe22fc38840e91e5cff494c78f59624ca3d27d0dfa273bbe1be9e084dd204a` | `abbe22fc38840e91e5cff494c78f59624ca3d27d0dfa273bbe1be9e084dd204a` |
| `lib/connection_in_process.c` | `bc3e78502f9537da3b042a0960244234d81820efbf881c472b7e0bd440ab1192` | `bc3e78502f9537da3b042a0960244234d81820efbf881c472b7e0bd440ab1192` | `bc3e78502f9537da3b042a0960244234d81820efbf881c472b7e0bd440ab1192` |
| `lib/time_override.c` | `1dce313c08596e76dcba556edf77a4aef84954401f6cdac066bfa6bcd9b2fcf7` | `1dce313c08596e76dcba556edf77a4aef84954401f6cdac066bfa6bcd9b2fcf7` | `1dce313c08596e76dcba556edf77a4aef84954401f6cdac066bfa6bcd9b2fcf7` |
| `lib/CMakeLists.txt` | `c95194974900d906a2b5021b0675a930448e2f23ed75734ecc87e370ef80199b` | `c95194974900d906a2b5021b0675a930448e2f23ed75734ecc87e370ef80199b` | `c95194974900d906a2b5021b0675a930448e2f23ed75734ecc87e370ef80199b` |
| `lib/RenodeAPISanitizers.cmake` | `e51dd91b122ad296bbb7e23b7294bcaf712592b4a757813e9d7a53cdf6e78f18` | `e51dd91b122ad296bbb7e23b7294bcaf712592b4a757813e9d7a53cdf6e78f18` | `e51dd91b122ad296bbb7e23b7294bcaf712592b4a757813e9d7a53cdf6e78f18` |
| `LICENSE` | `f81b19ff9bc4b30fae51a59452ed227cbf35af683c50e7e5b443fd4eb04881c7` | `f81b19ff9bc4b30fae51a59452ed227cbf35af683c50e7e5b443fd4eb04881c7` | `f81b19ff9bc4b30fae51a59452ed227cbf35af683c50e7e5b443fd4eb04881c7` |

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
