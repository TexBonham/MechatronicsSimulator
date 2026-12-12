# web/: browser client

Browser client over the local facade service (VIE-012, ADR 0007, ADR 0015 proposed). Holds no domain logic: every
value it shows comes from a facade message (FAC-016). Plain ES modules; no build step, no bundler, no npm, no CDN at
runtime. Writes no files (VIE-017) and names no design (invariant 2).

## Run it

```
uv run mechsim serve [--files-root PATH] [--runs PATH] [--port N]
```

Prints one line, `http://127.0.0.1:<port>/?token=<token>`; open it. The page and the WebSocket share the port: plain
GETs serve `/` (`index.html`), top-level `*.html`, `*.js`, `*.css` and `vendor/*`, `/favicon.ico` an empty 204,
anything else 404; the client reads
the token from its own URL and opens `/ws?token=<token>` on the same origin. Request paths (design, case, archive) are
relative to `--files-root` (default the repository root).

| File | Holds |
|---|---|
| `index.html`, `style.css` | Page and layout |
| `app.js` | Designs, runs (`run_case`; the list from `list_runs`, or an archive path), `replay_open`, cursor (`scrub`, `pause`, `step`), playback by `advance` (ruling 22), probe and `value_at` wiring; the pose drawn is always the cursor's own sample |
| `protocol.js` | `FacadeClient`: envelope, version 1, message ids, request/response matching, events, `decodeTickBatch` (header + one binary frame to `Float64Array` columns, FAC-019) |
| `replay.js` | three.js scene: bodies from `geometry` (box, sphere, cylinder, capsule, plane by sizes; convex hull as its vertices), posed from `pose:<body>.x y z roll pitch yaw` (Z-Y-X) over `subscribe_series` windows |
| `timeline.js` | Marks from `timeline` entries |
| `probes.js` | Probe panel from `probe` columns at the cursor |

## Vendored

| Library | Version | File | SHA-256 | Source |
|---|---|---|---|---|
| three.js (MIT) | 0.170.0 (r170) | `vendor/three.module.js` | `ce1fa418de16a19495a9f72495580e3015d7745c296d3ce0485897f902ddedfb` | npm `three@0.170.0`, `build/three.module.js` |

three.js 0.170.0 SHA-256 ce1fa418de16a19495a9f72495580e3015d7745c296d3ce0485897f902ddedfb

`tests/unit/test_web_client.py` checks the file against this hash. To upgrade, replace the file with another release's
`build/three.module.js` (self-contained up to r170; later releases split it into `three.core.js`) and update both
lines.

## Tests

Without a browser (ruling 21): `tests/unit/test_web_client.py` checks the kinds the client sends and handles against
`schemas/facade_protocol.json`, same-origin only, the vendored hash, a coarse domain-logic screen, no file writing, no
design names, playback by `advance` with no local simulated clock, the run list from `list_runs`, the drawn
pose taken only from the cursor's own sample, and the static route.

In a browser (brief M4-W): `tests/acceptance/test_web_client_browser.py` (marker `browser`) drives a headless Chromium
(software WebGL: `--use-angle=swiftshader --enable-unsafe-swiftshader`) against a `mechsim serve` subprocess on the
pendulum's P1, and on the gantry's G1 for the timeline marks and the signal and pin probes P1 does not record. It
asserts values, never pixels, against the archive read by the test: the checklist below item for item, plus requests to
the page's own origin only, no console or page error, and nothing written under the files root but the runs. It skips
without a browser (`MECHSIM_CHROMIUM` names the executable, else Playwright's own Chromium) unless
`MECHSIM_REQUIRE_BROWSER=1`, which makes a missing browser a failure.

Test hook: with `debug=1` in the page URL the client puts a frozen, read-only `window.__mechsimDebug` on the page:
`drawn()` (per body the drawn object count, position, Euler angles, order and quaternion as last set, whether the
renderer has a WebGL context, frames rendered) and `pending()` (open requests plus awaited tick batches). It reads
state only and draws nothing; the unit screen above still passes with it.

## Manual checklist (owner, once at the gate)

Status: every item's values are checked by the browser test (named per item); what is left here is what a person must
judge: that the page looks right (layout, the bodies' shapes and colours, the camera, readable marks and labels).

- [ ] `uv run mechsim serve` prints the URL; opening it shows "connected" and the design list.
      (`test_the_served_url_connects_and_lists_the_designs`)
- [ ] Run P1 from the page (design `designs/pendulum/design.yaml`, case from `test_cases/pendulum/`, seed and mode
      as the case states), or enter an existing P1 archive (`runs/<run id>.h5`) and press Open replay; the bodies draw.
      (`test_a_run_from_the_page_finishes_and_its_bodies_draw`)
- [ ] The run list shows the archives under `--runs` and the open replays (marked open); a finished run appears in it.
      (`test_the_run_list_holds_the_finished_run_marked_open`)
- [ ] Scrub with the slider; the cursor time and the body poses follow; Play, Pause and the step buttons work.
      (`test_scrub_moves_to_the_latest_sample_and_step_moves_one_sample`)
- [ ] Play at each rate: the cursor time advances at about the rate times wall time, playback stops at the last sample,
      and pausing on any frame shows the pose of the sample the readout names.
      (`test_play_at_a_rate_follows_the_page_clock`, `test_playback_stops_at_the_last_sample`)
- [ ] Timeline marks appear; clicking one moves the cursor to it. Marks closer than their width overlap on the bar
      (G1's commands at 0 s and 0.002 s); the list rows below reach each one.
      (`test_the_timeline_marks_are_the_facade_entries_and_move_the_cursor`)
- [ ] Probe a joint (kind joint, its name): position, velocity and force columns show with their units at the cursor.
      (`test_a_probe_shows_the_recorded_values_at_the_cursor`)
- [ ] A wrong token in the URL leaves the page at an error, not connected.
      (`test_a_wrong_token_ends_in_the_error_state_and_the_socket_is_refused`)
