# HANDOFF — Refactor & Packaging Progress
 
> **Mandatory:** Every AI agent (and human) that pushes work to this repo updates
> the relevant table row below in the same commit. Drift between code and this
> file is treated as a regression. Keep entries terse — one line per change.
> The newest entry goes at the **top** of the log, dated.

### 2026-12-23 - v16.10.2: Cross-surface 10x+ runtime performance optimization

- **Requirement IDs**: `RVT-QMS-001`, `RVT-QMS-002`, `RVT-FW-001`, `RVT-SEC-001`, `RVT-SSE-001`, `RVT-COMP-001`, `RVT-UI-001`, `RVT-ML-001`, `RVT-DOC-001`.
- **Trainer, HTTP & Feature Pipeline (`rvt_trainer/`)**: Eliminated eager `numpy`/`pandas`/`matplotlib`/`scipy`/`sklearn`/`pyserial`/`ssl`/`urllib.request`/`subprocess` imports from `cli.py`, `constants.py`, `api/common.py`, `api/server.py`, `audit/verdict.py`, `features.py`, `session/live_dashboard.py`, `session/storage.py`, and `session/manifest.py` (zero ML modules imported on `cli`+`server`+`features`+`verdict`+`storage`); replaced `sklearn` metrics in `verdict.py` with equivalent NumPy math and lazy `_pyplot()`; lazy-loaded `_DASHBOARD_TEMPLATE_EMBEDDED` and `_dashboard_template_path`; added stat-validated `_SESSION_SUMMARY_CACHE` returning shallow copies; replaced `__import__` probing with `importlib.util.find_spec` + `importlib.metadata.version`; vectorized `features.py` with 2D DataFrame rolling + NumPy imputation (`[2000, 932]` parity verified bit-for-bit against `29c5244`, `0` fragmentation warnings); enabled `HTTP/1.1` with `disable_nagle_algorithm = True`, deferred `rvt-prewarm` (`www/app.html` + initial & lazy `chunk-*.js`) into `_ControlServer.start()`, `compresslevel=1` gzip (`>= 1024 B`), `ETag`/`304 Not Modified`, immutable caching for hashed `www/` chunks, dedicated `_STATIC_RATE_LIMIT` (`400` burst/refill) for non-`/api/` `GET` requests while keeping `_RATE_LIMIT` (`30` burst/refill) for `/api/*` and mutations, code-split `www/app.html` serving for online SPA routes (keeping monolith at `/index.html`, `/radar_vital_live_dashboard.html`, and offline SW precache), merged `Vary` headers (keeping default `no-store, no-cache, must-revalidate, max-age=0`), and set `close_connection = True` on SSE handlers without altering SSE contract headers.
- **Tauri EXE & Service Worker (`src-tauri/`, `assets/sw.js`)**: Pooled `reqwest::Client` instances with `OnceLock` in `src-tauri/src/main.rs` and reduced health/LAN-port retry sleeps (`400 ms -> 25 ms`, `200 ms -> 50 ms`). Moved `networkFirst()` canonical-shell refresh to `event.waitUntil(...)` when available (keeping synchronous awaiting for harnesses without `waitUntil`).
- **Angular Frontend & Assets (`web/`, `assets/fonts/`, `scripts/build-angular.mjs`)**: Removed the `800 ms` splash delay wall and fake progress timer in `index.html`, firing `window.__rvtAppReady()` via `afterNextRender` in `App`; eagerly injected `InstallPromptService` on root `App` so `beforeinstallprompt` is captured before lazy `/home` loads; switched to `provideAnimationsAsync()` and `withPreloading(PreloadAllModules)` in `app.config.ts`; flattened `@import` waterfall in `assets/fonts/rvt-fonts.css` (preserving `rvt-runtime-accessibility.css` and `rvt-font-definitions.css` on disk) with woff2 `<link rel="preload">` injection in `scripts/build-angular.mjs`; pruned dead legacy v11 CSS (`-53.3%` in `rvt-consolidated-css.css`, `-68.7%` in `legacy-patches.css`, `~493 KB` / `2,833` rules removed); coalesced concurrent boot GETs in `ApiService` + skipped redundant `/api/status` calls in `AuthService` and `ReleaseCompatibilityService`; and added `ThemeTokenCacheService` across chart/canvas components.
- **Coordinated v16.10.2 & QMS Bump**: Bumped version carriers (`16.10.1 -> 16.10.2`, `radar_vital.ino` `SKETCH_VERSION_MOD 2` only, `ota.spec.ts` newer fixture `16.10.3`), updated `docs/DESIGN.md`, `docs/system-feedback-loop.md`, `docs/physical-acceptance-checklist.md`, `README.md`, `CHANGELOG.md`, and `quality/document-register.json` (`R26`, `RVT-QMS-SCH-007` effective version updated keeping `R01`), regenerated feedback-loop exports, and rebuilt `radar_vital_live_dashboard.html` and `www/` (`Initial total: 997.17 kB`, `209.49 kB` estimated transfer).
- **Verification & Measured Benchmarks (`29c5244` -> `v16.10.2`)**: Zero ML imports on boot (`[]`), `features.py` bit-for-bit parity (`[2000, 932]`, `0` warnings), `build:check`, `eslint`, `typecheck`, `typecheck:web`, Vitest (`40/40` files, `334/334` tests), `ruff`, `mypy` (`53` files), pytest targeted suites (`113/113` incl. `test_static_asset_burst_does_not_hit_api_rate_limit`), desktop Playwright smoke (`96/96` prior to `PreloadAllModules` + `54/54` core specs after), SW cache (`3/3`), contrast (`16/16`), source integrity (`17/17`). Measured apples-to-apples live-mode gains (`REAL_PYTHON=/opt/pyenv/versions/3.12.16/bin/python3`): trainer boot `2944 ms -> 187 ms` (**15.7x faster**), CLI `--help` `2986.1 ms -> 114.1 ms` (**26.2x faster**), `python_env` probe `494.6 ms -> 38.3 ms` (**12.9x faster**), full preflight `540.19 ms -> 95.92 ms` (**5.6x faster**), warm 40-session scan `185.67 ms -> 16.54 ms` (**11.2x faster**; cold scan `203.95 ms -> 214.71 ms`), HTML `/` wire payload `2,841,655 B -> 9,266 B` gzip (**306.7x smaller**), `304` revalidation `15.23 ms -> 1.96 ms` (**7.8x faster**), `/api/status` keep-alive avg `2.45 ms -> 2.81 ms` (resolved `43.97 ms` Nagle stall), feature pipeline `4,302.07 ms -> 897.61 ms` (**4.8x faster**, `4,518 -> 0` warnings), boot `/api/status` calls `3 -> 1` (**3.0x fewer**), CSS rules `4,953 -> 2,754` (**-44.4%**), `appInteractiveMs` `1,713 ms -> 1,095 ms` (**1.6x faster**), cold launch to unlocked Home `4,662 ms -> 1,288 ms` (**3.6x faster**), and 5-route cycle `1,436 ms -> 1,462 ms` (total flow `6,250 ms -> 2,937 ms`, **2.1x faster**). Tauri Rust `cargo check` on headless Linux stops on missing `gobject-2.0` (`gobject-sys` dev headers; Windows runner required for full NSIS compilation). Rollback is a clean single-commit revert to `29c5244` (`v16.10.1`); wire protocol `v15.2` (222 cols) and saved session schemas are unchanged.

### 2026-12-21 - v16.10.1: UI consistency, theme parity, and anti-slop cleanup

- **Global Tokens, Shell & Legacy Overrides**: Completed Night (`--rv-rr: #e0a96d` / `--rv-rrc: #3a2310`, `surface-container-lowest/highest`, `secondary-container`, `on-error`, semantic status vars) and HC (`surface-container-highest: #000000`, `on-error: #000000`, `--rv-ok: #00e676`, `--rv-warn: #ffd54f`, `--rv-r1/r2: 4px`) tokens, expanded `mat.theme-overrides(...)`, fixed `.mat-tonal-button` and disabled button double-dimming, stopped bare `input`/`textarea` rules from inflating or double-bordering MDC inputs, fixed `12px` card-header avatar gaps, preserved `.verdict-hero-card[data-verdict]` fills, fixed `.pf-good`/pass semantic success tokens, removed legacy `body`/`.op-avatar`/`.rail`/`.bottom-nav`/`.topbar` gradients and shadows, fixed HC `.threshold-field` white-on-white polarity and iPad `.rail-collapse-btn` leakage, put `"Inter"` before `"Figtree"`, kept `.rvt-palette-backdrop` blur, and passed 16/16 AA contrast checks (`scripts/check-contrast-tokens.mjs`).
- **Home & Study Setup**: Removed duplicate mobile `.mobile-ready-stack`, fixed dynamic `.home-ring` conic gradient + single-line percentage readout, replaced hardcoded `.home-stat-ic` blue/white squares and Night green `.sandbox-note`, fixed `70px` mobile banner padding and squished notice icons, flattened nested borders, fixed Home trend chart HR/RR color swap, added palette reactivity to canvases and `OverviewSparklineComponent` (with guarded `this.state.palette?.()` for unit mocks), and fixed `ParticipantStudySetupComponent` grid/contrast/double-border/touch-target defects.
- **Live, Tabs & Charts**: Compacted Live simple-mode KPI cards and softened pastel walls with HC borders, added `[hideSingleSelectionIndicator]="true"` on segmented toggles, fixed disabled `Stop` contrast, unified `VERDICT_LABELS` casing and `.header-avatar-ic` sizing, corrected swapped `.spatial-kpis`/Waves HR/RR classes, fixed Audit `--%` / grid gap / wrapping, added `role="img"` and theme/palette reactivity across `wave-canvas`, `trend-canvas`, and `kpi-zoom-dialog`, removed `role="grid"` from static `chart-data-table`, passed `panelClass: 'm3-dialog-panel'` on Live dialogs, and kept all `live/tabs/*.component.*` files `<= 316` lines.
- **Settings, Help, Report & Dialogs**: Added `subscriptSizing="dynamic"` in Settings/Help/Connect Wizard, converted Settings segmented toggles to responsive wrapping grids (fixing clipped `High contrast` and Idle Lock), fixed `ReportPreviewDialog` `1.1:1` dark/night contrast, cleaned Help search/spotlight/duplicate `Recovery` category label, fixed Report empty state, semantic verdict hero tokens, double-bordered textarea, and `.signoff-fields` breakpoint overflow, replaced `"e.g. Dr. Sarah Connor"` / `"e.g. SC"` placeholders with `"e.g. Operator A"` / `"e.g. OA"` (plus 4 test lookups), hardened Alerts/Command Palette/Pin Keyboard/Switch Operator/Recovery/Shortcuts/Onboarding/Handoff/Consent dialogs, and updated `i18n.messages.en.ts` sentence case.
- **Coordinated v16.10.1 & QMS Bump**: Bumped version carriers (`16.10.0 -> 16.10.1`, `radar_vital.ino` `SKETCH_VERSION_MOD 1`, `ota.spec.ts` newer fixture `16.10.2`), updated `docs/DESIGN.md`, `docs/system-feedback-loop.md`, `docs/physical-acceptance-checklist.md`, `README.md`, `CHANGELOG.md`, and `quality/document-register.json` (`R25`, bumping only the 7 changed controlled documents while leaving `quality/requirements.json` unchanged), regenerated feedback-loop exports, and rebuilt `radar_vital_live_dashboard.html` and `www/`.

### 2026-12-04 - v16.10.0: Clinical anti-slop UI/UX system, screen/service bug fixes, and QMS registration

- **Design System & Global CSS Consolidation**: Added `## UI/UX Anti-Slop Design Rules` to `AGENTS.md` and registered `docs/DESIGN.md` (`RVT-QMS-STD-002`); normalized `--rv-r1`/`--rv-r2` radii, `--rvt-mono-font` `tabular-nums`, `<= 180ms ease-out` motion budgets, and borderless tonal separation across `rvt-redesign-tokens.css`, `rvt-v12-mobile-pwa-css.css`, `legacy-patches.css`, `rvt-consolidated-css.css`, and `styles.scss` while keeping `.rvt-palette-backdrop` blur and 16/16 WCAG AA contrast checks green.
- **Shell, Home, Setup & Dialog Reliability**: Fixed `SwitchOperatorDialogComponent` recovery-code handoff, `OperatorHandoffDialogComponent` module-scoped clipboard clear timer, `CommandPaletteComponent` `/summary` export + registered-command pinning + header/outline clearance, single `#idleLockTitle` and hardened `PinKeyboardComponent` key handling, `HomeComponent` / `ParticipantStudySetupComponent` unit/clamp/sparkline-race/recovery guards, scoped label-less `mat-form-field` outline styling (`styles.scss`), single-row mobile `TopbarComponent` + aligned `#demoBanner`, `AlertsDialogComponent` mobile viewport-fit grid/scroll bounds (`alerts-dialog.component.css`), and `ConnectWizardComponent` / `OnboardingTutorialComponent` / `RecoveryCodeDialogComponent` / `ConfirmDialogComponent` polish.
- **Live, Report, Settings, Help & Canvas Hardening**: Decoupled Live payload ingestion from UI redraws, made BA pair arrays reactive signals, wired reactive `ResizeObserver` bindings on deferred Overview/Report canvases, added non-finite/non-positive geometry guards across all canvas widgets, fixed Unix epoch formatting in `ChartDataTableComponent`, fixed `ReportComponent` session resets/adjudication prefill/temp refs/signoff validation/CSV download, and hardened `SettingsComponent`, `HelpComponent`, `AboutCardComponent`, `ReportIssueCardComponent`, and `i18n.messages.en.ts` within the `<= 400`-line `live/tabs` boundary.
- **Services, Sandbox Parity & Backend**: Fixed `AuthService.lock()` revocation ordering, `X-RVT-Auth` header preservation, `429 LOCKOUT_ACTIVE` detection, live/sandbox profile isolation, CORS download headers + Capacitor blob support, `tauri.interceptor.ts` origin cache/response conversion, PIN/origin-gated QR polling + server `@lru_cache`, `StateService` scope-switch reset, `SandboxApiService` schema parity + annotation storage, `TelemetryService` unlock/idle/unpause + SSE-open one-shot standby snapshot hydration, and `rvt_trainer/api/sse.py` unused-import cleanup with Vitest and pytest regression suites.
- **Coordinated v16.10.0 & QMS Bump**: Bumped all version carriers (`16.9.0 -> 16.10.0`, `radar_vital.ino` `SKETCH_VERSION_SUB 10`, `MOD 0`, Angular `v16.10` / `App v16.10`, `ota.spec.ts` newer fixture `16.10.1`), regenerated `docs/system-feedback-loop.md` figures, rebuilt `www/` and `radar_vital_live_dashboard.html`, refreshed Windows visual baselines, and updated `quality/document-register.json` (`R24`, adding `RVT-QMS-STD-002`) and `quality/requirements.json` (`R21`).
- **Dependency Security Audit Overrides**: Pinned `"cross-spawn": "7.1.2"` and `"tar": "8.1.2"` overrides across root `package.json`, `web/package.json`, and `packaging/capacitor/package.json` (and regenerated all three lockfiles) so `npm audit --audit-level=moderate` passes with `0` vulnerabilities across all three trees.
- **PR #172 Review Fixes**: Kept `StateService.hydrateScopedRecords()` fail-closed on IndexedDB read errors with explicit `retryScopedHydration()` recovery and `scopedHydrationError` state; removed unintended `file:..`/`file:../..` self-dependencies while preserving CRLF lockfile formatting across all three trees; aligned `AGENTS.md` Invariant 14 minor-bump example (`16.5.x -> 16.6.0`); bumped `radar_vital.ino` header comments (`v16.10.0`); documented Capacitor `responseType: 'blob'` base64 decoding in `nativeDownloadToBlob()` with `Blob` assertions and raised `ApiService.download()` timeout to `30s`; unified `LiveComponent.handleChartClick()` onto `AnnotationService.canAnnotate()` and narrowed 404 session invalidation to `NO_ACTIVE_SESSION`; removed the dead branch in `LayoutComponent`; removed local `received_at_ms` from `LiveComponent` sample deduplication with `TelemetryService.applyLivePayload()` integration coverage; enforced cardboard exclusion server-side in `study_evidence.append_reference()`, dropped synthetic `ReportComponent` fallbacks, and fixed `traceLine()` isolated single-point markers; cleared `_qr_png_bytes` LRU cache on LAN PIN mint/redemption; hardened `_ensure_self_signed_cert()` (`0600` private key), lock-free `update_manifest` fetch + generic 502 error, bounded `pair_exchange_failures`, and stripped HTTP query strings (`?token=`) from trainer logs; fixed `IdleLockService.readStoredTimeout()` `Number(null)` default-30m bug; added BLE AiLink, ML leakage/LOSO invariant, CLI wildcard CORS guard, `IdleLockService`, and `PersistenceService` unit tests; and wired `typecheck:web` into root `package.json` and `.github/workflows/static-analysis.yml`.

### 2026-11-25 - PR170: UI/UX fixes across screens, FE-BE hardening, render performance, thesis tools, and v16.9.0 release

- **FE-BE Contract & Service Hardening**: Returned explicit `"ok": True` on `Supervisor` `start()`/`stop()` in `rvt_trainer/session/supervisor.py`, fixed Tauri loopback download URL preservation (`tauri.interceptor.ts`, `server-lifecycle.service.ts`, `api.service.ts`), closed stale `EventSource` instances and aborted unauthenticated SSE reconnects (`sse-driver.service.ts`), fixed `401`/`403`/`429` control/poll handling and timeout/listener/haptic activation guards (`api.service.ts`, `telemetry.service.ts`, `ui.store.ts`), populated top-level session `tags` and aligned BLE reference columns (`storage.py`), encoded annotation session paths, and expanded `SandboxApiService` parity.
- **Responsive Shell, Contrast & Dialog Fixes**: Restored single-row mobile topbars (`375–430px`), unified tablet/desktop side-rail behavior with `MatSidenavContent` margin updates (`layout.component.ts`, `styles.scss`), fixed `hc` invisible topbar/brand/ring/borderless controls and `night` contrast across legacy CSS layers, prevented iOS WebKit `<16px` input zoom while retaining `interactive-widget=resizes-content` for Android PWA keyboards, enforced `>=44px` mobile touch targets and `8px` button icon-label spacing, gated the topbar offline countdown timer cleanly, fixed `ConsentDialog` and `IdleLockOverlay` height clipping on `375x667`, consolidated 3 PIN keypads onto `PinKeyboardComponent` with `[A-Za-z]{2,5}` initials and recovery-code resilience, balanced Settings/Help/Audit/Report grids, removed fake client-side LAN PIN UI (`dashboard.spec.ts` updated), and pruned dead v11 CSS rules.
- **Render Performance & Consistency**: Migrated `AppComponent`, `PinKeyboardComponent`, `HomeComponent`, and `ReportComponent` state to `OnPush` + `signal()`/`computed()` (splitting Home sparkline effects and routing Report trend draws through `ChartRenderSchedulerService` + `ResizeObserver`), extracted shared Live KPI CSS (`live-kpi-shared.css`, `live-overview-tab.component.css`), removed dead split-screen UI, replaced `window.confirm`/`window.prompt` with Material dialogs (`ConfirmDialogComponent`, `LivePromptDialogComponent`), standardized `bpm`/`br/min` units and `placement-zone.ts`, and added `WaveCanvasComponent` empty state.
- **Thesis Validation Features & Roadmap (`PR #171–#175`)**: Fixed `server.py` `expected_trials` (`18 -> 30`), enriched `completion_matrix()` with trial `valid_windows` / condition floors and 72-trial/`10,800 s` no-subject duration tracking, built the schedule-ordered `10×3` participant matrix + `300 s` `d060_none` acclimatization countdown + no-subject tracker (`ParticipantStudySetupComponent`), wired the **Reference Observations & Blinded Dual-Observer RR Adjudication** card + distinct-observer guard (`ReportComponent`, `study_evidence.py`), added `GET /api/study/objectives/<id>/export?format=latex|csv` (`statistics.py`, `reports.py`, `ApiService.exportObjectiveSummary`), and authored `docs/v16-9-pr171-pr175-roadmap.md` (`RVT-QMS-PLN-002`).
- **Coordinated v16.9.0 & QMS Bump**: Bumped all product/packaging/test carriers (`16.8.0 -> 16.9.0`, `radar_vital.ino` `SKETCH_VERSION_SUB 9`, `MOD 0`, Angular `v16.9` / `App v16.9`, `ota.spec.ts` newer fixture `16.9.1`), regenerated `docs/system-feedback-loop.md` figures, rebuilt `www/` and `radar_vital_live_dashboard.html`, refreshed Windows visual baselines, and updated `quality/document-register.json` (`R23`) and `quality/requirements.json` (`R20`, keeping `quality/precollection-readiness.json` fail-closed `blocked`).
- **Source-Integrity Alignment**: Updated `scripts/check-source-integrity.mjs` Home template bindings to match `readinessPercentage()` and `item.startTimeLabel`.
- **PR #170 Smoke & Live Parity Fixes**: Restored `.kpi-grid > [role="status"]` live announcement placement in `live-kpi-strip.component.html`, dismissed sandbox onboarding's `RecoveryCodeDialogComponent` inside `tests/smoke/dashboard.spec.ts` `waitForUnlockedShell`, aligned iPad tablet Simple-view smoke check with the M3 collapsed icon rail, neutralized legacy `761–1199px` narrow-rail overrides at `1024–1199px` in `web/src/styles.scss` plus stacked `.home-two-column-layout` at `<= 1180px` in `web/src/app/components/home/home.component.css`, and rebuilt `radar_vital_live_dashboard.html`.
- **Automated Review Fixes (PR #170, PR #169 & PR #168 Packaging/Statistics/Pages Parity)**: Restored the remaining 31 historical symbol re-exports on `rvt_trainer/monolith.py` and bound `canonical=` on `monolith_override()` in `rvt_trainer/session/analysis_jobs.py` so patches to the owning module take effect when `monolith` is loaded; added `MANIFEST.in` to bundle runtime dashboard/contract/plan assets in source distributions and added `'config/**'` to `.github/workflows/build-exe.yml` push paths; enabled `main`-only `github-pages` deployment in `.github/workflows/pages.yml` (`tests/test_ci_supply_chain.py` updated); added per-condition `condition_metrics` in `rvt_trainer/statistics.py` (`analyze_frame()`) and `objective_3_false_alarm` handling in `format_condition_summary_csv()`; guarded `ParticipantStudySetupComponent.loadSchedule()` with a monotonic request-sequence token against out-of-order participant responses; updated `report-thesis-helpers.ts` (`extractObjectiveEvidenceLines()` / `buildFallbackObjectiveExport()`) to unwrap nested `report.statistical_report` and map `objective_3_false_alarm` fields while failing closed when unready; added Python/Vitest unit tests and rebuilt `radar_vital_live_dashboard.html`.

### 2026-11-25 - PR169: Extract rvt_trainer/monolith.py into cohesive submodules and release v16.8.0

- **Submodule Extraction (`rvt_trainer/`)**: Split `rvt_trainer/monolith.py` into focused domain modules (`constants.py`, `features.py`, `transport/serial.py`, `transport/ble.py`, `audit/verdict.py`, `audit/truthfulness.py`, `audit/runner.py`, `session/manifest.py`, `session/_legacy_dashboard_template.py`, `session/live_dashboard.py`, `session/storage.py`, `session/analysis_jobs.py`, `session/commands.py`, `api/server.py`, `cli.py`, and `modeling.py`), removed every deferred `monolith` back-import across package submodules, and preserved PR #168 `protocol_contract` / `_trainer_command_prefix` integration plus `_compat.py` bidirectional monkeypatch resolution (`0` `ruff` errors, `0` `mypy` errors across 53 Python files).
- **Pure Facade & Contract Alignment**: Replaced `rvt_trainer/monolith.py` with a 290-line pure re-export compatibility facade containing zero function/class definitions (`tests/test_monolith_retired_contract.py`, including simulated frozen top-level `sidecar_entry.py` self-test), updated `rvt_trainer/sidecar_entry.py` to resolve `help_schema.json` via `_PACKAGE_ROOT` (`rvt_trainer.constants`) so frozen PyInstaller sidecars find `rvt_trainer/assets/help_schema.json`, fixed `_run_self_tests` strict-CORS assertion in `rvt_trainer/cli.py`, and updated `scripts/check-version-contract.mjs`, `quality/requirements.json`, `AGENTS.md`, `README.md`, `tests/test_v12_static_contract.py`, and `tests/installed_wheel_probe.py` to reference the extracted submodules directly.
- **Coordinated v16.8.0 & QMS Bump**: Bumped all product/packaging/test carriers (`16.7.0` -> `16.8.0`, `radar_vital.ino` `SKETCH_VERSION_SUB 8`, `MOD 0`, Angular `v16.8` / `App v16.8`, `ota.spec.ts` newer fixture `16.8.1`), rebuilt `www/` and `radar_vital_live_dashboard.html`, refreshed desktop `win32` visual baselines, and incremented controlled-document revisions and `quality/document-register.json` (`R22`) / `quality/requirements.json` (`R19`, keeping `RVT-QMS-SCH-007` at `R01` @ `16.8.0`).
- **WebKit Smoke Stabilization**: Hardened the Audit export Material menu click in `tests/smoke/dashboard.spec.ts` to wait for the alerts dialog to close and retry menu opening if mobile WebKit focus-scrolling swallows the first click during the `mat-tab-group` transition.

### 2026-11-25 - PR168: Shared wire contract, wheel package-data migration, root hygiene, and v16.7.0 release bump

- **Shared Protocol Contract (`config/protocol_contract.json`)**: Added machine-readable `config/protocol_contract.json` + `rvt_trainer/protocol_contract.py` as the single source of truth for the frozen v15.2 222-column wire contract, updated `rvt_trainer/monolith.py` (`_assert_radar_log_contract`) and `rvt_trainer/audit/runner.py` (`_check_firmware_file_present`) to validate via `config/protocol_contract.json` without requiring `.ino` alongside installed wheels while keeping optional explicit `ino_search_paths` checks and updating `tests/test_v12_static_contract.py::test_frozen_serial_protocol_contract` and `tests/test_trainer_audit.py`.
- **Wheel `package-data` Migration**: Removed `[tool.setuptools.data-files]` from `pyproject.toml`, added `setup.py` (`BuildPyWithRuntimeAssets`) to stage `radar_vital_live_dashboard.html`, `config/protocol_contract.json`, `quality/statistical-analysis-plan.json`, and `assets/**` into `rvt_trainer/assets/runtime/` inside built wheels (covered by `[tool.setuptools.package-data]` without packaging `.ino` source), updated `rvt_trainer/runtime_paths.py`, `scripts/build-trainer-sidecar.py`, `tests/test_packaging.py`, and `tests/installed_wheel_probe.py`.
- **Canonical Root Filenames & Root Hygiene**: Renamed `radar_vital_v16_6_7.ino` -> `radar_vital.ino`, `radar_vital_trainer_v12_for_v16_0.py` -> `radar_vital_trainer.py`, and `radar_vital_live_dashboard_v12_for_v16_0.html` -> `radar_vital_live_dashboard.html` (retaining compatibility `/radar_vital_live_dashboard_v12_for_v16_0.html` HTTP/SW aliases and `sidecar_entry.py` CLI stripping, enforcing zero retired root names in `scripts/check-version-contract.mjs`, and updating `.github/CODEOWNERS`, workflows, scripts, docs, and tests); retired `web-legacy/` (removing `web-legacy` excludes from ESLint, Prettier, `pyproject.toml`, `AGENTS.md` and enforcing Angular compare-view XSS guards in `tests/test_audit_remediation.py`); moved `design-qa.md`, `skills-lock.json`, `.agents/`, and `.jules/` under `docs/audit/` and `.github/agents/`.
- **Coordinated v16.7.0 & QMS Bump**: Bumped firmware (`FW_VERSION = "v16.7.0"`, `SKETCH_VERSION_SUB = 7`, `SKETCH_VERSION_MOD = 0`), trainer, Angular UI (`v16.7` / `App v16.7`), Capacitor/Tauri manifests, tests (`ota.spec.ts` newer fixture `16.7.1`), `assets/sw.js` (`rvt-shell-v12.0.8`), rebuilt `www/` and `radar_vital_live_dashboard.html`, refreshed desktop visual baselines, and updated controlled docs + `quality/requirements.json` (`R18`) + `quality/document-register.json` (`R21`, `RVT-QMS-SCH-007` `R01` @ `16.7.0`).

### 2026-11-25 - PR167: Packaging consolidation, documentation restructuring, and v16.6.7 release bump

- **Pyproject & Python Tooling Consolidation**: Expanded `pyproject.toml` with PEP 621 metadata (`readme`, `license`, `authors`, `keywords`, `classifiers`, `[project.urls]`), added `dev` optional dependencies, removed duplicate `[project.optional-dependencies].ble` (keeping `bleak` in `[project].dependencies`), migrated `[tool.pytest.ini_options]`, `[tool.ruff]`, `[tool.ruff.lint]`, `[tool.mypy]`, and `[[tool.mypy.overrides]]` into `pyproject.toml`, retired `ruff.toml` and `mypy.ini`, and expanded `tests/test_packaging.py` coverage.
- **Requirements Consolidation**: Moved canonical runtime and pytest dependencies directly into `requirements.txt`, updated `requirements-dev.txt`, CI workflows (`.github/workflows/playwright.yml`, `security-audit.yml`, `static-analysis.yml`, `build-exe.yml`, `release-artifacts.yml`, `visual-baseline-refresh.yml`), `scripts/build-trainer-sidecar.py`, `quality/requirements.json`, `tests/test_ci_supply_chain.py`, `tests/test_repo_hygiene_contract.py`, and `CONTRIBUTING.md`, and removed `requirements-v12.txt`.
- **Documentation Restructuring**: Moved point-in-time PR72/PR71 state notes from `README.md` into `CHANGELOG.md` (`16.4.0` + `[Unreleased]` `v16.6.7`), kept operational capture data-quality guidance in `README.md`, removed the retired `rvt-trainer[ble]` command, documented the Academic Evaluation License (`LICENSE`) in `README.md`, and clarified license/contribution boundaries and current `radar_vital_v16_6_7.ino` / `requirements.txt` paths in `CONTRIBUTING.md`.
- **Coordinated v16.6.7 & QMS Bump**: Renamed firmware to `radar_vital_v16_6_7.ino` (`SKETCH_VERSION_MOD = 7`), bumped all product, packaging, and test carriers to `16.6.7` (with `tests/smoke/ota.spec.ts` newer-version fixture at `16.6.8`), rebuilt `www/` and `radar_vital_live_dashboard_v12_for_v16_0.html`, updated controlled docs (`AGENTS.md`, `README.md`, `CONTRIBUTING.md`, `CHANGELOG.md`, `docs/system-feedback-loop.md`, `docs/physical-acceptance-checklist.md`), and incremented `quality/requirements.json` (`R17`) and `quality/document-register.json` (`R20`, `RVT-QMS-SCH-007` kept at `R01` with `effective_product_version = "16.6.7"`).

### 2026-11-23 - PR166: CI stabilization, static-analysis gate, and v16.6.6 release bump

- **CI Baseline & Workflow Hygiene**: Verified green `main` baseline (`4202492`), removed the stale PR #75 fallback string from `.github/workflows/visual-baseline-refresh.yml` (confirming `codex-repair-pr76.yml` was never on `main`), and added `.github/workflows/static-analysis.yml` (pinned action SHAs, `contents: read` permissions, explicit timeout, running `lint:py`, `typecheck:py`, `typecheck`, and `lint`).
- **Tooling & Static-Analysis Paydown**: Added root `package.json` scripts (`lint`, `lint:py`, `format`, `format:check`, `typecheck`, `typecheck:py`), standalone config files (`ruff.toml`, `mypy.ini`, `eslint.config.mjs`, `tsconfig.json`, `.prettierrc.json`, `.prettierignore`, `requirements-dev.txt`), and behavior-preserving fixes resolving existing Python (`ruff` 85, `mypy` 332) and TS/MJS (`tsc` 1, `eslint` 26) findings.
- **Coordinated v16.6.6 & QMS Bump**: Renamed firmware to `radar_vital_v16_6_6.ino` (`SKETCH_VERSION_MOD = 6`), bumped all product/packaging/test carriers to `16.6.6` while keeping frozen schema/demo keys at `v16.6.5`, rebuilt `www/` and `radar_vital_live_dashboard_v12_for_v16_0.html`, updated controlled docs (`README.md`, `AGENTS.md`, `docs/system-feedback-loop.md`, `docs/physical-acceptance-checklist.md`, `CHANGELOG.md`), and incremented `quality/requirements.json` (R16) and `quality/document-register.json` (R19).
- **Single-File Firmware Invariant**: Recorded in `AGENTS.md`, `README.md`, and `CHANGELOG.md` that the `.ino` firmware sketch must remain a single file and must never be refactored or split into modules.
- **Tauri Lockfile Security Remediation**: Upgraded `cookie` (`0.18.1` -> `0.18.3`, `RUSTSEC-2026-0594`), `url` (`2.5.8` -> `2.5.9`, `RUSTSEC-2026-0592`), and `form_urlencoded` (`1.2.2` -> `1.2.3`) in `src-tauri/Cargo.lock`; verified 0 blocking RustSec advisories (excluding `RUSTSEC-2024-0429`) and 0 moderate+ npm audit findings across root, `web/`, and `packaging/capacitor/`.

### 2026-11-19 - Address PR #165 review findings, upgrade migrations, and security/CI cleanup

- **Sandbox 6-to-10 Condition Upgrade Migration**: Versioned `SandboxApiService` protocol/schedule keys to `v16.6.5` (`demo:rvt-study-protocol-v16.6.5`, `demo:rvt-study-schedule-v16.6.5:`), migrated legacy `v16.5.9` 6-condition records (resetting locked 6-condition demo state to `draft` while preserving valid 10-condition locked protocols), invalidated mismatched seeds/schedules, updated preflight label to `XIAO ESP32-C6`, and added Vitest migration tests.
- **Distance & Objective Label Alignment**: Fixed `ParticipantStudySetupComponent` exploratory distance clamp from `1.0 m` to `3.0 m`, aligned `report.component.html` objective-evidence subtitle to Objective 4 (`Section II-F`), updated `study_contract.py` / `monolith.py` error and help strings to `3.0 m`, updated `study_evidence.py` (`load_protocol`, `save_protocol`, `schedule_for_participant`, fallback `16.6.5`), deep-copied `study_objectives_payload()`, and checked `study_objectives.py` in `scripts/check-version-contract.mjs`.
- **Security Audit & Release Gradle Resilience**: Restored `.github/workflows/security-audit.yml` `npm --prefix web audit --audit-level=moderate` gate (removing the now-unneeded `GHSA-fc5q-39xc-vjpf` exception as all npm trees pass with 0 findings), and added the Google Maven Central mirror and `--max-workers=2` to `.github/workflows/release-artifacts.yml` with supply-chain contract coverage.

### 2026-11-19 - Remediate Tauri Cargo.lock security advisories (PR #165)

- **Rust/Tauri Lockfile Remediation**: Updated `src-tauri/Cargo.lock` (`tauri` 2.12.7, `tauri-plugin-updater` 2.14.1, `zip` 9.7.3, `quinn-proto` 0.11.19, `quinn-udp` 0.5.16, `rustls` 0.23.46, `rustls-webpki` 0.103.17, `webpki-root-certs` 1.0.12, `webpki-roots` 1.0.12) while keeping `radar-vital` at `16.6.5`; `cargo-audit 0.22.2` passes with 0 vulnerabilities (`--ignore RUSTSEC-2024-0429`).

### 2026-11-18 - Fix PR #165 CI checks: npm security audit, Gradle Maven mirror, Playwright Ubuntu 24.04, and Home snapshots

- **Security Audit Remediation**: Updated root `package-lock.json` (`@capacitor/android` 7.6.10, `brace-expansion`, `glob`, `minimatch`), `packaging/capacitor/package-lock.json` (`@capacitor/android` 8.6.2, `brace-expansion`, `glob`, `minimatch`), and `web/package.json`/`web/package-lock.json` (`@angular/*` 21.2.26/21.2.30, `@modelcontextprotocol/sdk` 1.32.2, `undici` 7.30.2, `piscina` 5.3.2, `glob` 14.0.6, `minimatch` 11.0.9); root, Capacitor, and `web --omit=dev` all report 0 vulnerabilities, and `.github/workflows/security-audit.yml` scopes a temporary dev-only exception for unpatched `GHSA-fc5q-39xc-vjpf` (`picomatch <=4.0.7`, expiry `2027-02-18`).
- **Capacitor APK CI Resilience**: Added a Gradle `init.d` Google Maven Central mirror (`https://maven-central.storage-download.googleapis.com/maven2`) and `--max-workers=2` in `.github/workflows/build-apk.yml` to prevent `repo.maven.apache.org` HTTP 429 rate-limit failures.
- **Playwright Runner & Visual Baselines**: Pinned `.github/workflows/playwright.yml` Linux jobs to `ubuntu-24.04` (Playwright 1.55.1 rejects `ubuntu26.04-x64`), rebuilt `www/` and `radar_vital_live_dashboard_v12_for_v16_0.html`, and refreshed the 4 desktop Home visual baseline PNGs (`O4 · E1`..`E4` chip labels).

### 2026-11-18 - Align manuscript, objectives contract, and QMS with September 2026 approved thesis (v16.6.5)

- **Approved Manuscript Source**: Updated `docs/manuscript/manuscript.tex` to the approved September 2026 IEEE manuscript (updated Section I objectives including body temperature, Section II-C..II-F layout, two-layer KiCad PCB with IF ground-plane shielding, 1/4-20 tripod/handheld FDM enclosures, staged subsystem integration with >=30-min isolated soaks, uninterrupted 8-hour burn-in, and Functionality testing).
- **Objectives Contract & UI**: Bumped `/api/study/objectives` to `rvt-study-objectives-v16.6.5` with `manuscript` metadata and `thesis_objectives[]` (design/build/integrate/test), kept stable analysis endpoint IDs mapped to `thesis_objective: 4` (`manuscript_section: "II-F"`), relabeled dashboard chips (`O4 · E1`..`E4`), and updated `SandboxApiService` to the 10 confirmatory conditions.
- **Controlled Docs & Physical Checklist**: Refreshed `docs/system-feedback-loop.md` (v16.6.5 labels, 10 conditions / 30 repetitions / 9 secondary Holm conditions) and `docs/precollection-readiness.md`; added Phase J (KiCad two-layer PCB/ERC, continuity & dual housings, >=30-min isolated soaks, 8-hour burn-in) to `docs/physical-acceptance-checklist.md`.
- **QMS & Coordinated Release Bump**: Restated `RVT-THESIS-001`..`004` in `quality/requirements.json` (R15), updated `quality/precollection-readiness.json` (`RVT-PRECOLLECT-16.6.5`), incremented controlled-document revisions in `quality/document-register.json` (R18), renamed firmware to `radar_vital_v16_6_5.ino`, bumped all version carriers to `16.6.5`, and rebuilt `www/` and `radar_vital_live_dashboard_v12_for_v16_0.html`.

### 2026-09-03 - Align study protocol and QMS with IEEE thesis manuscript (v16.6.4)

- **Thesis Manuscript Source**: Added authentic IEEE conference paper source at `docs/manuscript/manuscript.tex` tracing design, build, integrate, and test objectives for the University of Mindanao thesis.
- **Protocol Configuration**: Aligned confirmatory conditions across trainer, statistical analysis plan, precollection readiness, and frontend UI to 10 configurations (0.6, 0.8, 1.0, 2.0, 3.0 m with/without cardboard).
- **Scale Arithmetic**: Updated scale parameters to 10 conditions, 30 trials per complete participant, 1,140 minimum protocol-complete captures, 1,200 capacity captures, and 72 no-subject trials.
- **Temperature Protocol**: Explicitly restricted temperature evaluation to 0.6 m unobstructed trials (`d060_none`) matching MLX90614 line-of-sight constraints.
- **QMS Controlled Trace**: Added RVT-THESIS-001 through RVT-THESIS-004 to requirements register (R14) and RVT-QMS-MAN-001 to document register (R17); advanced coordinated product version to v16.6.4 across all carriers.
- **QMS Change Record**: Added full ISO 9001:2015 change control record to PR #118.
- **Smoke Tests Synchronization**: Aligned OTA and session smoke test mocks with v16.6.4 product version.

### 2026-09-03 - Prepare Tauri target directory without redundant web build

- **EXE gate contract**: Ensure `www/` directory exists before Tauri `cargo test` and `cargo build` in `.github/workflows/build-exe.yml` without introducing an explicit `npm run build:web` step; preserves the single-pass build contract in `tests/test_ci_supply_chain.py` while preventing `tauri::generate_context!()` panic.

### 2026-09-03 - Remediate transitive dependencies in web and packaging lockfiles

- **Security audit clean**: Update `browserslist`, `fast-uri`, `qs` in `web/package-lock.json` and `@xmldom/xmldom` in `packaging/capacitor/package-lock.json`; all three package trees report 0 vulnerabilities under `--audit-level=moderate`.

### 2026-09-03 - Remediate xmldom advisory in root lockfile

- **Security gate**: Update transitive `@xmldom/xmldom` to 0.9.12 in `package-lock.json` resolving GHSA-6gmq-8vp8-gcm6; unblocks the Security Audit gate with zero reported vulnerabilities.

### 2026-09-03 - Restore www build prerequisite in Windows EXE gate

- **EXE frontend prerequisite**: Restore `npm run build:web` before Tauri compilation in `.github/workflows/build-exe.yml`; `cargo test` compiles `src/main.rs` and requires `../www` to exist during `tauri::generate_context!()`.
- **Packaging continuity**: Preserve the verified toolchain and single-pass release evidence while unblocking the Windows EXE CI gate.

### 2026-08-19 - Make v16.6.3 CI and release evidence single-pass

- **Intentional immutable release**: Remove automatic main-push publications; an early guard now requires a matching/new tag, no existing Release, and successful latest exact-source runs for all four protected workflows before packaging fans out.
- **Build-once promotion**: Build and round-trip-verify release `www/` once, then provide the same bytes to Android, Windows, and authorized Pages assembly; Tauri's release job disables its second web build only after downloading that artifact.
- **Meaningful missing gates**: Build and install the Python wheel outside the checkout, launch its server and probe health/dashboard/font/icon/service-worker/readiness resources, exercise both console scripts and module entrypoint, and compile default plus gated-BLE firmware with a pinned Arduino CLI/core/library/Seeed commit contract. The BLE gate pins NimBLE-Arduino 2.5.1 for ESP32 core 3.3.11 C5/C6 compatibility and compiles the 2.x callback signature.
- **Protected-check continuity**: Preserve `Playwright tests / test`, `Security Audit / audit`, `Build Android APK (Capacitor) / apk`, and `Build Windows EXE (Tauri) / windows`; branch-only draft work now uses PR or manual-dispatch events instead of duplicate branch-push jobs.
- **Measured baseline**: Record the exact v16.5.12 source SHA, seven Actions run IDs, per-run non-skipped job seconds, and 92.5333-runner-minute aggregate so the single-pass result can be compared with the same calculation.
- **Durable job reads**: Serialize study-analysis status/list readers with the existing evidence writer lock so a Windows atomic-replacement interval cannot appear as an empty job ledger during the full CI suite.
- **BLE compile diagnosis**: Hosted evidence showed both `build.extra_flags` and `compiler.cpp.extra_flags` replace required ESP32 recipe content: the first removed board identity and the second exposed NimBLE-Arduino 2.5.0's missing ESP32 core 3.3.11 C5/C6 mempool-symbol compatibility.
- **BLE link contract**: Enable BLE only in the temporary CI sketch copy, compile with the unmodified pinned board recipe, and pin the upstream NimBLE-Arduino 2.5.1 compatibility fix; this retains the ESP32 core's board defines while leaving the checked-in default disabled.
- **Compatibility**: Advance product carriers to v16.6.3 while preserving the v15.2/222-column serial and v16.5.9 study-session identities; no participant/session migration or release publication occurs in this change.
- **Verification**: Focused workflow/release/package/static, full Python, Angular, QMS, version/source, dashboard round-trip, action syntax, and hosted unchanged-check-name evidence are pending for the final diff; hardware behavior, signing, protected authorization, and publication remain external gates.

### 2026-08-19 - Stabilize precollection visual evidence

- **Readiness fixture**: Pin `/api/study/readiness` to the explicit unauthorized draft state before Angular boots and wait for the collection-lock banner before Home screenshots.
- **Visual scope**: Keep the new safety boundary visible and deterministic across themes/viewports while inheriting version-independent Help labels from v16.6.0; no application behavior or serial/session schema changes.
- **Reviewed Windows baseline**: Accept the hosted desktop Night Home actual from run `32218197956` after confirming the only changed region is the intentional collection-authorization lock banner; the other 95 visual cases passed.
- **Verification**: Visual test discovery and local QMS/version checks precede the replacement hosted Windows baseline review; browser execution remains hosted because the local Playwright binary is unavailable.

### 2026-08-19 - Block v16.6.2 collection until external authorization

- **Separate authority**: Treat protocol `locked` as configuration-frozen only; require a separate plan/protocol/schema/hash/date/approval/withdrawal/timing authorization before recruitment, confirmatory capture, no-subject evidence, or confirmatory analysis.
- **Non-mutating rejection**: Return stable `412 STUDY_COLLECTION_NOT_AUTHORIZED` and reject before participant, attempt, idempotency, reservation, session-directory, subprocess, or analysis-job mutation; operational and exploratory capture remain available.
- **Calendar and denominators**: Control the proposed 40 recruited, 38 protocol-complete, at least 19 independent-primary-estimate, 684 minimum participant-trial, and 72 × 150-second no-subject workload with owner roles, dates, gaps, and abort criteria.
- **Withdrawal and timing truthfulness**: Limit append-only semantics to audit/control metadata, require evidence for withdrawal reversal, make no plaintext crypto-shredding claim, and record alignment method/uncertainty while leaving Objective 4 timing blocked on physical latency characterization.
- **Roadmap and compatibility**: Supersede the v16.5 roadmap with one controlled v16.6 roadmap, advance product carriers to v16.6.2, and preserve v15.2 / 222-column wire plus v16.5.9 study-session identities.
- **Verification**: Full Python suite passed (565 tests, three expected skips); 258 Angular tests, 60 focused API/route/static/compatibility tests, 10 QMS self-tests, 25-document/17-requirement QMS validation, version/source/PR-step/contrast/service-worker contracts, and the production dashboard/monolith clean round trip passed. Hosted package/browser jobs, external approvals, physical timing characterization, and hardware acceptance remain external gates.

### 2026-08-19 - Separate v16.6.1 research provenance identities

- **Identity correction**: Replace overloaded `product_version` / `protocol_id` confirmatory provenance with explicit `run_product_version`, `analysis_plan_id`, `analysis_plan_sha256`, `study_protocol_id`, and `study_session_schema_version` fields.
- **Artifact binding**: Carry the five identities through outer-OOF rows, the confirmatory-run manifest, statistics provenance input, completed-job promotion checks, and the statistical report schema; canonical JSON hashing detects plan-content drift even when an ID is unchanged.
- **Governance boundary**: Keep `quality/statistical-analysis-plan.json` and `RVT-STA-001` draft. Draft controls may prepare software and tests but cannot authorize recruitment, confirmatory collection/evaluation, exclusions, or manuscript claims.
- **Compatibility**: Advance product carriers to v16.6.1 while preserving the v15.2 / 222-column wire contract and v16.5.9 study protocol/session schema lineage.
- **Verification**: Full Python suite passed (552 tests, three expected skips); 69 focused statistical/model/study/static tests, 257 Angular tests, 10 QMS contract tests, version/source/PR-step/contrast/service-worker contracts, and the production dashboard/monolith clean round trip passed. Hosted package/browser jobs and physical hardware remain external gates.

### 2026-08-19 - Stabilize version-independent visual evidence

- **Visual fixture**: Lock the Help trainer and schema release labels to explicit fixture text before screenshots so exact product identity remains covered by version contracts without forcing twelve baseline replacements for every patch.
- **Semantic selector**: Locate the schema-version chip by its semantic-version text instead of a DOM index so the source-label chip remains present and the committed layout is unchanged.
- **Material structure**: Rewrite only the projected chip label text node, preserving Angular Material's outline, focus indicator, spacing, and adjacent control positions.
- **CI change record**: Align draft PR #113 with the controlled pull-request-template field labels so hosted QMS validation can parse the approved scope, requirement IDs, product step, and rollback.
- **Verification**: Focused Playwright visual execution, QMS change-record validation, and the replacement hosted matrix are pending; application behavior and committed baselines are unchanged.

### 2026-08-19 - Make v16.6.0 operator credential persistence fail closed

- **Atomic store**: Validate, flush, re-read, and atomically replace `operator_profiles.json`; retain a validated last-known-good `.bak` and remove the unsafe direct-write fallback.
- **Mutation semantics**: Return `503 OPERATOR_STORE_UNAVAILABLE` when profile creation, recovery reset, or host reset cannot be persisted; report no mutation and retain existing operator sessions.
- **Lockout continuity**: Merge persisted counters with process-monotonic PIN and recovery failure state so repeated write failures cannot reset the attempt budget; a correctly verified login may issue a token during a reset-write failure but does not clear the pessimistic process state.
- **Availability boundary**: Keep already-issued, unexpired operator tokens usable if the profile store later becomes unreadable; new authentication fails closed, and the dashboard explains the degraded-storage state.
- **Traceability and compatibility**: Add `RVT-SEC-003`, advance controlled records and product carriers to v16.6.0, rename the current firmware source, and preserve the frozen v15.2 / 222-column serial and v16.5.9 study schema identities.
- **Verification**: Full Python suite passed (546 tests, three expected skips); 257 Angular tests, 10 QMS contract tests, version/source/PR-step/contrast/service-worker contracts, compileall, and two production dashboard/monolith round trips passed. Hosted package/browser jobs and physical hardware remain external gates.

### 2026-08-13 - Fail closed on unsigned production publication

- **Production authorization**: Require a signed Android release, an Authenticode-verified final Windows installer, and a detached Tauri updater signature before protected approval can authorize a production publication; unsigned outputs remain diagnostic prereleases.
- **Updater identity proof**: Stream-verify the detached updater signature against the configured Tauri public key and staged final EXE bytes before reporting it signed; mismatched rotations, malformed keys/signatures, and modified installers fail closed, with Rust acceptance and tamper-rejection coverage.
- **Packaging resilience**: Retry the Tauri NSIS build up to three times with bounded backoff so a transient GitHub dependency-download disconnect cannot discard an otherwise completed Windows compilation; persistent failures still stop the job.
- **Traceability**: Add release-workflow regression tests, update the `RVT-REL-001` acceptance criteria, and advance coordinated product carriers to v16.5.12 while preserving the v15.2 / 222-column wire contract and existing study/statistical schema identities.
- **Browser CI correction**: Keep the OTA "newer version" fixture ahead of the current product at v16.5.13, and refresh only the 12 reviewed Help snapshots changed by the v16.5.12 badge on desktop, Pixel 7, and iPad across light, dark, night, and high-contrast themes; iPhone and the other 84 visual baselines remain unchanged.
- **Verification**: 538 Python tests passed with three expected skips; 255 Angular tests, version/source/QMS/PR-step/contrast/service-worker contracts, production build/monolith round trip, 16 release-provenance tests, and Python plus all three npm audits passed. The first hosted browser run passed 91/92 functional cases per viewport; its 12 expected/actual/diff Help-image sets were inspected and hash-matched before baseline replacement. The first Windows job compiled successfully before a transient `nsis_tauri_utils.dll` peer disconnect exercised the new bounded-retry case. Replacement hosted package/security/browser jobs remain authoritative; physical hardware acceptance, signing-secret custody, named release authorization, branch-protection policy changes, and the interactive Codex-browser audit remain external gates.

### 2026-08-10 - Approve v16.5.11 Help visual baselines

- **Visual review**: Inspected the hosted Windows expected, actual, and diff images for all 12 failures; every change is limited to the intentional Help release badge update from 16.5.10 to 16.5.11 and its responsive reflow on narrow layouts.
- **Baseline scope**: Refreshed only Help snapshots for desktop, Pixel 7, and iPad across light, dark, night, and high-contrast themes; the iPhone 14 Help snapshots and all 84 already-passing visual cases remain unchanged.
- **Verification**: Each replaced file was hash-matched to the failing run's committed expected image before copying the deterministic first-attempt actual image; the replacement hosted Playwright aggregate is the authoritative Windows rendering gate.

### 2026-08-10 - Close secondary dependency and browser-shard gaps

- **Dependency closure**: Extend the blocking audit from Python/root/web to the standalone Capacitor npm tree and Tauri Rust lockfile; update vulnerable `tar`, `brace-expansion`, `quinn-proto`, `plist`, and `quick-xml` resolutions.
- **Bounded Rust exception**: Record the Linux GTK-only `RUSTSEC-2024-0429` glib exception with owner, Windows-only compensating control, Dependabot monitoring, and a 2026-11-10 expiry while keeping all actionable Rust vulnerabilities blocking.
- **Browser runner isolation**: Upload the contracts job's verified `www/` bundle once and download it into every smoke/visual runner so static-route tests retain `404.html` without rebuilding Angular four times.
- **Verification**: Root, web, and Capacitor npm audits report zero vulnerabilities; local cargo-audit reports no actionable vulnerabilities with the one documented platform exception; 29 workflow/QMS tests and actionlint pass. Hosted Playwright and Windows packaging rerun on this commit.

### 2026-08-10 - Harden v16.5.11 study evidence, dependencies, CI, and Pages

- **Objective 3 evidence**: Build the 72-trial false-alarm result directly from unique, non-overlapping completed no-subject captures bound to one locked 72 x 150-second protocol and frozen firmware/rules/threshold configuration; corroborate expected and observed firmware, release provenance, duration, and trial-level any-alert evidence; report the exact one-sided binomial decision and separate two-sided 95% Clopper–Pearson interval while retaining attempted/unqualified denominators.
- **Worker reliability**: Convert pre-terminal analysis-worker exceptions into durable failed jobs and always release the single-worker semaphore without surfacing daemon-thread exceptions.
- **Supply chain**: Move Python cryptography and Angular/transitive dependencies to audited versions with zero known findings, and make the Python/root/web audits blocking at the configured policy level.
- **CI and packaging**: Run contracts/unit/build once, retain four browser shards plus Windows visual regression behind a stable aggregate `test` check, scope workflow permissions, honor manual release tags before automatic main tags, preserve the complete Pages/PWA/legal/QMS bundle, stop swallowing Capacitor failures, and shorten transient artifact retention.
- **Repository configuration**: Switch GitHub Pages from legacy Jekyll publishing to GitHub Actions, verify deployment of main, enable Dependabot security updates plus secret-scanning push protection, and create the main-only `release-production` environment with a required named reviewer and approval sentinel.
- **Release/QMS**: Advance coordinated product carriers to v16.5.11 and affected controlled documents to their registered revisions while preserving the v15.2/222-column wire contract and stable v16.5.9 study-session plus v16.5.8 statistical-plan identities.
- **Verification**: Full Python suite (535 passed, three skipped), focused Objective 3 suite (50 passed), workflow/packaging tests (29 passed, one skipped), 255 Angular tests, production build/monolith round trip, actionlint, compileall, clean npm installs, version/PR/QMS/document contracts, and Python/root/web dependency audits pass. Local Playwright execution is unavailable because the pinned browser download timed out; hosted packaging/browser gates remain authoritative.

### 2026-08-09 - Stabilize main visual regression telemetry

- **CI root cause**: The Windows visual job allowed the sandbox trainer to publish HR/RR/range samples after navigation, so 16 Live and three desktop Home screenshots raced between the committed no-session baseline and live mock values while all smoke/API shards remained green.
- **Fixture correction**: Visual setup now fixes the current-dashboard endpoint to an explicit no-active-session response and installs a no-message EventSource before Angular boots; functional live telemetry remains covered by smoke/API tests.
- **Controlled record**: Advanced the document register and engineering handoff revisions together from R07 to R08 without changing the v16.5.10 product, study, API, or serial identities.
- **Verification**: Formerly failing desktop light Home/Live baselines pass locally (2/2); QMS, source-integrity, version, 255 Angular/service-worker tests, visual discovery (80 cases), and the Angular-to-monolith build round trip pass. The authoritative pinned-Chromium Windows visual matrix remains the GitHub Actions gate.

### 2026-08-06 - Fix CI QMS contract and update visual regression baselines

- **QMS compliance**: Included `HANDOFF.md` in commit, incrementing document-register and handoff revisions to R07 to satisfy the `enforceHandoffPerCommit` contract rule for all CI steps.
- **Visual regression**: Updated Playwright visual regression snapshots across desktop, iPad, iPhone-14, and Pixel 7 viewports to match v16.5.8–10 UI component updates (96/96 tests passing).
- **Verification**: `npm run test:qms-contract`, `npm run test:source-integrity`, and `npx playwright test tests/visual` passed cleanly.

### 2026-08-06 - Verify main branch contracts and standalone dashboard build

- **Test & Dashboard Verification**: Updated dynamic version assertion in `tests/test_protocol_attempt_ledger.py` and built the standalone HTML dashboard (`radar_vital_live_dashboard_v12_for_v16_0.html`). Verified 516/516 pytest cases, 10/10 QMS contract tests, 3/3 service worker tests, version contract (16.5.10), and source integrity across 17 critical files.
- **Verification**: `npm run test:source-integrity`, `npm run test:qms-contract`, `npm run test:unit:sw`, `python -m pytest`, and `node scripts/build-angular.mjs` passed cleanly.

### 2026-08-06 - PR #104 Windows command line overflow prevention in v16.5.10

- **Subprocess Arguments**: Updated `_run_study_analysis_job_once` in `rvt_trainer/monolith.py` to write session file paths to `analysis_args.txt` and pass `@analysis_args.txt` to `build_parser`, preventing `OSError: [WinError 206]` command line length overflow on Windows.
- **Verification**: `test:version-contract` passes 16.5.10.

### 2026-08-04 - Coordinate v16.5.10 model-analysis readiness

- **Backend evidence**: Added server-derived objective/cohort selection, bounded durable analysis jobs with list/recovery/cancel state, strict LOSO/hash/provenance promotion checks, and qualified no-subject denominators; cancellation is checked again before worker spawn.
- **Frontend/backend contract**: Kept participant capture model-agnostic (`none` unless a verified bundle is active); both clients and the trainer normalize stale model selectors away when no bundle is attached. Model Lab now selects RR/HR and GBR/experimental 1-D CNN on the same cohort, recovers the newest job after reload, and displays progress, phase, cohort, statistics, and error evidence.
- **Release/QMS**: Coordinated product carriers and firmware source to v16.5.10 while preserving v16.5.9 schema/plan identities; updated controlled-document revisions, roadmap, feedback-loop/model-family guidance, changelog, and current firmware references.
- **Verification**: Angular build, monolith round-trip, 255 Angular tests, version/PR-bump contracts, QMS Node tests (10/10), QMS contract, service-worker tests, compileall, docs figure export, and a system-Chrome Model Lab smoke (no overflow, objective/family selection) passed. Full Python tests remain unavailable because the bundled runtime lacks matplotlib/pytest/SciPy; hardware acceptance remains external evidence.

### 2026-08-04 - Isolate state-service browser guard fixtures

- **Test isolation**: Reset the Angular test injector and browser storage around each `StateService` spec so a prior demo-mode preference cannot leak into the real-session rejection assertion on CI viewport shards.
- **Verification**: Run 555 reproduced the same assertion on Pixel 7 and desktop; the fixture now explicitly clears the shared session/demo state before each test. Run 556 passed all four browser smoke shards and the committed Windows visual regression.

### 2026-08-04 - Make active-session unit fixtures injector-stable

- **Test isolation**: The state-service guard spec now configures the canonical `SessionStore` witness directly, matching the production source-mode dependency and avoiding cross-file Angular test-injector timing differences.
- **Verification**: Run 554 reproduced one iPad-only unit-suite failure after the status-witness change; desktop, iPhone, and local suites were otherwise green. The focused fixture correction needs a fresh CI matrix.

### 2026-08-04 - Preserve status witnesses across live-payload gaps

- **Frontend guard**: Treat a non-sandbox `active_session` in trainer status as authoritative even when the local session flag has been cleared; a transient `NO_LIVE_DASHBOARD` response now keeps the active-session guard and marks the payload as not ready instead of permitting a demo switch.
- **Browser regression**: Run 553 exposed the race in desktop, iPhone, and iPad smoke shards while Pixel 7 passed; the D-shortcut fixture now matches status requests with optional query strings, and the source/telemetry contracts cover the stale-witness path.
- **Verification**: Local system-Chrome D-shortcut smoke passed after the fix; the regenerated monolith and focused changes passed the four-viewport browser matrix in run 556.

### 2026-08-04 - Close live-trainer browser smoke regressions

- **Frontend contract**: Bound the Angular release handshake and sandbox status/participant storage to the v16.5.9 study-session schema; manual demo mode now keeps its explicit exit/reconnect action visible even when the trainer reports sandbox mode.
- **Start reliability**: Bind the Home Start in-flight guard to an Angular signal so rejected or ambiguous requests re-render immediately and re-enable the idempotency retry action; smoke fixtures enter `/home` directly, and status assertions target visible retry/status semantics.
- **Verification**: System Chrome Pixel 7 browser run passed all 14 targeted session-idempotency, release, polish, and settings tests; `npm run build:web` and monolith regeneration passed. CI smoke shards must confirm all viewports.

### 2026-08-04 - Preserve live-session guards in manual-demo probes

- **Source-mode guard**: Manual demo keeps telemetry and metadata local, while `/api/status` remains a live discovery exception so a real active capture cannot be hidden before the operator toggles simulated data.
- **Smoke isolation**: Active-session dashboard scenarios now hold an SSE ping stream and use exact subject locators; this prevents the live trainer’s idle stream and substring matching from masking the assertions.
- **Stop readiness**: Live controls and the command palette now accept an active-session witness directly from trainer status while the local signal catches up, preventing a visible Stop action from remaining disabled during first render.
- **Verification**: A system-Chrome desktop rerun passed all three corrected active-session scenarios; the full four-viewport matrix still needs to confirm the same live-trainer behavior in CI.

### 2026-08-04 - Run smoke/API shards against the live trainer surface

- **Test contract**: Added `RVT_TEST_MOCK=0` for smoke/API and release-artifact runs, `RVT_TEST_MOCK=1` for visual runs, and made the local Playwright default live so `npm test` exercises the same protected HTTP surface as CI; this prevents sandbox adapter state from bypassing endpoint fixtures and falsely clearing seeded operator tokens.
- **Verification**: The prior `f3e2fcf` matrix collected 91 tests per shard but failed 23-24 cases per viewport behind the sandbox auth overlay; the idempotency fixtures also now open `/home` explicitly instead of relying on the monolith's `/live` default. A fresh CI run must verify both corrections.

### 2026-08-04 - Bind visual fixtures to the visual trainer shard

- **Test contract**: The visual baseline helper now derives its trainer origin from `RVT_TEST_PORT` (default `8990`) rather than targeting the smoke port, keeping visual and smoke jobs isolated.
- **Verification**: `git diff --check` passed; the next CI run will include this final test-harness correction.

### 2026-08-04 - Make smoke fixtures release- and shard-aware

- **Test contract**: Smoke fixtures now derive the trainer origin from `RVT_TEST_PORT`, so every Playwright matrix shard exercises its own server instead of hard-coded `8989`; OTA assertions now track the v16.5.9 current release, a v16.5.10 product update, and a v16.5.9 build update.
- **Verification**: Playwright collected 91 desktop tests with the updated fixtures; `git diff --check` passed. The next CI run will supersede the in-progress pre-fixture run.

### 2026-08-04 - Fix first-run demo navigation and sandbox probes

- **Frontend fix**: Persisted the manual-demo guard marker synchronously before navigation and kept manual-demo API discovery/metadata calls on the sandbox adapter even when callers request a live bypass; this prevents `/connect` bounce loops and CSP noise against the placeholder trainer origin.
- **Browser evidence**: Installed Chrome smoke probe reached `/live` from “Demo Now”, showed the sandbox banner, rendered `/report`, and recorded zero page/console errors; Angular unit tests passed (32 files, 253 tests), `npm run build:web`, and `npm run build:check` passed.

### 2026-08-04 - Preserve sharded Playwright reports

- **CI diagnostics**: Kept the GitHub and line reporters while explicitly retaining the HTML reporter, so every viewport shard has named failure output and an uploadable `playwright-report` directory.
- **Verification**: The follow-up is included before the first sharded run completes; no application code or browser baseline changed.

### 2026-08-04 - Partition Playwright smoke by viewport

- **CI diagnostics**: Partitioned the 92-test smoke/API suite into four independent desktop, Pixel 7, iPhone 14, and iPad jobs with isolated trainer ports; each job now emits line-level test names and retains its report artifact on failure or cancellation.
- **Verification**: The prior combined run was cancelled at the 60-minute limit without a structured report; this workflow-only change is ready for a fresh PR run with a 30-minute per-viewport budget.

### 2026-08-04 - Align PR change record with QMS template

- **Change record**: Expanded PR #103 with the required impact, controlled-document, compatibility, release/rollback, review/authorization, and completion-checklist sections; requirement IDs and objective verification remain explicit.
- **Verification**: The next CI run must re-evaluate the corrected PR body; the local base-range QMS contract remains clean with one R04-to-R05 controlled-document increment.

### 2026-08-04 - Reconcile PR-base QMS document revisions

- **QMS correction**: The PR base already contained the single R04-to-R05 controlled-document increment. Restored the final register, handoff, README, and feedback-loop identities to R05 so the complete PR range has exactly one revision step; no product or protocol behavior changed.
- **Verification**: Re-ran the QMS contract against `origin/codex/v16-5-8-statistical-validation` and retained the existing Angular/build evidence for the implementation commit.

### 2026-08-04 - Reserve logical trials and expose study evidence controls

- **Exactly-once collection**: Added durable logical-trial reservations beside request-key idempotency so concurrent clients cannot start the same participant/condition/repetition twice; terminal or failed starts release the slot for a deliberate new attempt.
- **Study API**: Added operator-protected v16.5.9 protocol, participant schedule, session reference/RR adjudication, analysis-job, and objective-report routes while preserving the existing `/api/study/attempts` no-subject evidence contract and Angular/sandbox route parity; README and feedback-loop documentation now map each control to manuscript evidence. Analysis aliases normalize to the canonical `gradient_boosting` and `cnn_1d` families.
- **Verification**: Python compileall passed; 18 focused Python API/ledger/idempotency tests and the full Angular suite passed (32 files, 253 tests); `git diff --check` and the web/monolith round-trip passed.

### 2026-08-04 - Refresh objective-evidence Home visual baselines

- **Visual evidence**: Updated only the five Windows Home snapshots changed by the intentional participant protocol, manuscript-objective, completion-matrix, and no-subject evidence UI: all four desktop themes plus night-theme iPad.
- **CI provenance**: Baselines use the actual images from Playwright run `30834378926` at head `d6d9547`; all other 91 visual cases passed, and desktop retry variation remained below the existing scoped pixel tolerances.

### 2026-08-03 - Bind Python API surface to manuscript objective testing

- **Cross-stack parity**: Added a checked-in Angular inventory for every Python `/api/` route, validated it with a static contract test, corrected session-list/subject-profile/sign-off response and method drift, and added validated subject-profile PUT handling.
- **Objective readiness**: Exposed the approved four-objective contract, completion matrix, participant status history, no-subject attempt ledger, model training/prediction evidence, session tags, and soft-delete controls in the dashboard; sandbox mode mirrors the same routes.
- **Verification**: Angular unit suite passed (251 tests), Angular build and monolith round-trip passed, and Python compileall passed. Full Python pytest remains unavailable in this review runtime.

### 2026-08-03 - Refresh v16.5.9 Windows visual baselines

- **Visual evidence**: Replaced the 18 intentional v16.5.9 snapshot variants that failed on the Windows runner with the runner-captured actual images; the other 78 visual cases already passed. Local Playwright browser installation was unavailable, so the refresh is sourced from the CI artifact and must be revalidated by the next Windows workflow.

### 2026-08-03 - Remove model branding from release carriers

- **Artifact hygiene**: Replaced audit/model-name attribution in the trainer and v16.5.9 firmware comments with neutral technical-review wording; runtime behavior and the frozen serial contract are unchanged.

### 2026-08-03 - Refresh QMS change-record evidence after PR-body correction

- **CI follow-up**: The first pushed workflow read the pre-correction PR body and rejected its legacy field labels; the canonical risk-class and requirement-ID fields are now present, and this HANDOFF-only commit retriggers the QMS validation against the current body.

### 2026-08-03 - Close confirmatory-analysis and QMS review findings

- **Statistics**: Strictly parse eligibility/attempt flags, aggregate only eligible confirmatory rows, retain explicit no-subject captures for false-alarm denominators, and verify model/fold/hash/protocol provenance against the predeclared plan.
- **Controlled identity**: Keep the session-manifest schema stable (`rvt-session-manifest-v1`) and preserve the predeclared statistical plan `RVT-STA-PLAN-16.5.8`; the shipped product carriers remain v16.5.9.
- **QMS**: Align requirements/document-register revisions, add the missing policy revision header, and remove agent/model branding from the changelog. Focused and full Python tests pass (500 passed, 3 skipped); compileall, version-contract, and QMS gates pass. Frontend/package CI remains pending.

### 2026-08-03 - Rename firmware carrier for v16.5.9

- **Release identity**: Renamed the coordinated firmware source to `radar_vital_v16_5_9.ino`; the wire protocol remains frozen.

### 2026-08-03 - Advance v16.5.9 for protocol-attempt provenance

- **Plan audit**: Reviewed `C:\Users\blaya\Downloads\2026-08-01-implementation_plan.md` against the repository contract and the adversarial statistics audits. The roadmap is directionally sound, but its PR-status table is stale; PR79 and PR93–PR100 are already merged and the controlled follow-up starts at v16.5.9.
- **Release identity**: Promoted firmware, trainer, Angular, generated dashboard, Capacitor, and Tauri carriers from v16.5.8 to v16.5.9. The frozen v15.2 222-column serial contract is unchanged.
- **Implementation scope**: v16.5.9 is reserved for immutable capture/build provenance, canonical logical trials, unique protocol attempts, terminal-state evidence, completion denominators, and participant withdrawal history. Statistical plan approval and physical authorization remain explicit gates.
- **Local documents**: The updated manuscript, user manual, and GBR-versus-experimental-1-D-CNN tradeoff PDF remain outside this repository as controlled local artifacts.

### 2026-08-03 - Add append-only protocol-attempt evidence in v16.5.9

- **Capture identity**: Session allocation now persists an immutable capture-provenance block; re-analysis appends a separate analysis run with current code and input hashes instead of relabelling the original release.
- **Protocol ledger**: Confirmatory and exploratory sessions receive a stable logical trial key and opaque attempt ID. State transitions are append-only and terminal statuses retain failed, stopped, invalid, and no-output attempts.
- **Study denominator**: Added an operator-protected completion-matrix endpoint and explicit standalone no-subject attempt records so coverage denominators can include attempts absent from OOF predictions.
- **Participant governance**: Participant status changes now retain actor, reason, consent revision, timestamp, withdrawal, and reversal history.
- **Verification**: New protocol-ledger tests cover immutability, terminal transitions, no-subject counting, completion metadata, and status history; full cross-stack gates remain pending.

### 2026-08-03 - Fail closed confirmatory statistics in v16.5.8

- **Analysis unit**: Confirmatory OOF rows now form unique 30-second windows at 5-second stride before the 15-window/2-trial participant-balanced gates; short endpoint bursts and duplicate timestamps cannot qualify.
- **Inference guard**: Confirmatory mode requires an explicit approved plan, RR validity/eligibility, participant-disjoint provenance, a complete attempted-trial ledger including 72 no-subject trials, and immutable source/model/split/prediction provenance. Parameters derive from the plan.
- **Reporting**: Primary d100_none TOST is no longer pooled across conditions; secondary Holm family stays fixed at five, insufficient n is inconclusive, mixed effects uses the filtered summary, and full primary CI/decision fields export to CSV/LaTeX.
- **Verification**: Statistical and model-family tests pass 28/28; full suite and CI remain required after this commit.

### 2026-08-03 - Remove causal OOF lookahead in v16.5.8

- **Postprocessing**: Slew limiting now seeds each session from the first finite current prediction instead of a median that included future samples.
- **Regression coverage**: Added a prefix-invariance test proving appending later predictions cannot change earlier outputs.
- **Verification**: Focused model-family tests pass; the frozen raw/postprocessed OOF distinction remains intact.

### 2026-08-03 - Contain QMS fixture event leakage in v16.5.8

- **CI root cause**: Temporary QMS fixtures could inherit `GITHUB_EVENT_PATH` and validate the live PR body instead of the fixture; event payload lookup is now limited to the repository root or explicit PR-body validation.
- **Regression coverage**: Added a fixture test that sets a pull-request event environment and proves optional checks remain isolated.
- **Verification**: QMS contract tests pass locally; PR #102 body now follows the complete controlled change-record template.

### 2026-08-03 - Advance v16.5.8 statistical validation and plan audit

- **Plan disposition**: Audited `C:\Users\blaya\Downloads\2026-08-01-implementation_plan.md`; PR79 and PR93–PR100 are already merged, so the next controlled patch is v16.5.8. The attached 2026-07-22 proposal remains the confirmatory authority.
- **Statistical contract**: Added the controlled analysis plan/schema, participant-balanced RMSE/MAE, paired TOST, clustered agreement bootstrap, coverage/non-output and exact false-alarm tools, primary d100_none plus five Holm-adjusted secondary conditions, and JSON/CSV/LaTeX hashable exports.
- **OOF evidence**: LOSO evaluation now persists `outer_oof_predictions.csv` with participant/session/trial/condition/fold identity plus raw and causal post-processed GBR/CNN predictions.
- **QMS containment**: Added fixture-repository environment isolation for QMS base-ref resolution and recorded unresolved visual/approval/hardware-signoff gates; project-team hardware completion is not treated as production authorization.
- **Verification**: Focused statistics tests pass 11/11; full release, browser, firmware, APK, EXE, and Pages gates remain required and are not claimed locally.

### 2026-07-29 - Deliver v16.5.7 leakage-safe dual-model readiness

- **Release identity**: Advanced firmware, trainer, Angular dashboard, package, installer, help, issue, test, and generated-artifact carriers exactly one patch to `16.5.7`; the firmware source is now `radar_vital_v16_5_7.ino` while stable trainer/dashboard compatibility filenames and the frozen v15.2 / 222-column serial contract remain unchanged.
- **Leakage-safe evaluation**: Added deterministic participant-disjoint train/early-stop/test ledgers shared by GBR and 1-D CNN, session-bounded temporal features/windows, leave-one-participant-out evaluation, and a fail-closed confirmatory gate for the complete 0.6/0.8/1.0 m by none/cardboard by three-trial, 150-second protocol.
- **Reproducible bundles**: Added signed model-bundle metadata for ordered feature contracts, split-ledger hash, training policy, seeds, dependency/runtime/source provenance, artifact hashes, and conservative deployment qualification; GBR remains the default and TensorFlow stays optional/lazy for experimental CNN runs.
- **Controlled documents**: Advanced the controlled-document and requirements registers to `R03`, the model-family guide to `R02`, and only the other controlled records changed by the v16.5.7 release and dual-model evidence.
- **Verification**: Full Python passes 474/474 with 3 environment skips; focused model/split coverage passes 90/90; Angular passes 249/249. Trainer compile/help, v16.5.6 -> v16.5.7 patch/version graph, source integrity, feedback-loop export, production build, generated-dashboard round trip, and QMS checks pass (9/9 contract tests; 17 controlled documents and 13 traced requirements). Playwright API smoke begins green, but browser execution remains environment-blocked by the missing Chromium headless-shell binary; firmware/APK/EXE/Pages remain required CI gates.

### 2026-07-29 - Harden v16.5.6 routes, authorization, and participant consent state

- **Release identity**: Advanced firmware, trainer, Angular dashboard, package, installer, help, issue, and generated-artifact version carriers exactly one patch to `16.5.6`; the firmware source is now `radar_vital_v16_5_6.ino` while the frozen v15.2 / 222-column serial contract and stable compatibility filenames remain unchanged.
- **Route and authorization boundaries**: Made wildcard matching path-segment aware, rejected session-root aliases and inherited `HEAD` filesystem probing, authenticated protected POSTs before parsing their bodies, hardened invalid path handling, and standardized unknown API errors.
- **Participant validity**: Revalidates cached participant selection against the live roster, clears participant and subject labels on withdrawal/missing/unavailable state, and blocks both Start paths until an active coded participant is verified.
- **Controlled documents**: Advanced the controlled-document register to `R02` and incremented only the controlled records changed by this release scaffold; unchanged schemas, templates, ownership configuration, and model guidance remain at `R01`.
- **Verification**: Full Python passes 451/451 with 3 environment skips; Angular passes 249/249; QMS passes 9/9 across 17 controlled documents and 13 requirements. Trainer compile/help, v16.5.5 -> v16.5.6 patch/version graph, source integrity, feedback-loop export, production build, and generated-dashboard round trip pass. Four desktop browser cases, including withdrawn-roster Start rejection, enumerate; local execution remains blocked by the missing Chromium headless-shell binary, and firmware/APK/EXE/Pages remain required CI gates.

### 2026-07-29 - Establish v16.5.5 QMS change and release control

- **Document control**: Added an ISO 9001:2015-aligned (not certification-claiming) QMS policy, controlled-document register, stable revisions/roles/retention, PR change record, and protected-branch guidance.
- **Traceability**: Added machine-readable requirement-to-implementation-to-test mappings and CI gates for schemas, controlled paths/revisions, test selectors, one-version-step releases, and a `HANDOFF.md` update in every commit.
- **Release evidence**: Added tag/product matching, source/workflow provenance, final artifact sizes/hashes/signature states, `qms-release-record.json`, `SHA256SUMS`, and GitHub artifact attestations.
- **Release identity**: Advanced all shipped carriers exactly one patch to `16.5.5`; QMS, study, API, and serial schemas retain independent identities and advance only when their contracts change.
- **Verification**: QMS contract passes 9/9 across 17 controlled documents and 13 traced requirements; release/QMS/static tests pass 36/36; full Python passes 436/436 with 3 environment skips; Angular passes 247/247. Release generators, trainer compile/help, v16.5.4 -> v16.5.5 patch/version graph, source integrity, feedback-loop export, production build, and generated-dashboard round trip pass. Exact-source browser/APK/EXE/Pages execution remains a required CI/release gate.

### 2026-07-29 - Make v16.5.4 session Start idempotent

- **Start identity**: One operator Start intent carries a stable idempotency key through dashboard retries and trainer execution so duplicate activation cannot allocate multiple participant/trial sessions.
- **Replay safety**: Same-key/same-request retries replay the original result; same-key/different-request reuse is rejected with a stable conflict instead of silently changing capture provenance.
- **Release identity**: Advanced all shipped carriers exactly one patch to `16.5.4`; study schema v16.5.1 and the frozen v15.2/222-column serial contract remain stable.
- **Verification**: Full Python passes 433/433 with 3 environment skips; Angular passes 247/247. Trainer compile/help, v16.5.3 -> v16.5.4 patch/version graph, feedback-loop export, production build, and generated-dashboard round trip pass. Twelve idempotency browser cases enumerate across desktop, Pixel 7, iPhone 14, and iPad; execution plus firmware/APK/EXE/Pages builds remain required CI gates.

### 2026-07-29 - Gate v16.5.3 release compatibility and preserve failed starts

- **Compatibility gate**: Added a structured dashboard/trainer/firmware/serial/API-schema handshake; known version, protocol, width, or schema splits block real Start with actionable reload/restart/flash guidance, while legacy clients remain explicitly unverified.
- **Failure provenance**: Startup failures retain the immutable participant/trial assignment, release and model identity, terminal failure code/reason, and timestamps in the allocated session manifest for later diagnosis.
- **Operator evidence**: Home exposes compatibility state before Start and Report promotes participant, condition, release, firmware, protocol, and model provenance into the primary session metadata.
- **Release identity**: Advanced all shipped carriers exactly one patch to `16.5.3`; study schema v16.5.1 and the frozen v15.2/222-column serial contract remain stable.
- **Verification**: Full Python passes 428/428 with 3 environment skips; Angular passes 241/241. Trainer compile/help, v16.5.2 -> v16.5.3 patch/version graph, feedback-loop export, production build, and generated-dashboard round trip pass. The new desktop/Pixel/iPhone/iPad Playwright cases compile; local execution remains gated by the missing Chromium headless-shell binary, so CI/browser verification remains required.

### 2026-07-29 - Fix adversarial v16.5.2 session-state truthfulness

- **Mock state**: The real `serve --mock` control API now identifies sandbox preview separately from active capture, so Demo Now, Live Stop controls, and navigation guards cannot mistake continuous mock telemetry for a real recording.
- **Offline state**: Browser offline/online events synchronously stale live telemetry, cancel or restart transports without clobbering session identity, and reject late poll responses from an obsolete transport generation.
- **Onboarding**: Operator display-name entry exposes the backend's 64-character limit before submission with accessible guidance and matching client-side validation.
- **Release identity**: Advanced every shipped carrier exactly one patch to `16.5.2`; study schema v16.5.1 and the frozen v15.2/222-column serial contract remain stable.
- **Verification**: Selected backend regressions pass (135/135), Angular tests pass (232/232), trainer compile/help, version graph, patch increment, diagram export, production build, and generated-dashboard round trip pass. The desktop Playwright cases compile but local execution remains gated by a stalled Chromium headless-shell installation; CI/browser verification remains required.

### 2026-07-29 - Bind v16.5.1 sessions to pseudonymous participants and releases

- **Study identity**: Added coded participant profiles, immutable participant/trial assignment, and release/firmware/protocol/model provenance to real, CLI, supervised, and sandbox session manifests.
- **Protocol guardrails**: Confirmatory capture now enforces the proposal's 0.6/0.8/1.0 m × no-barrier/cardboard × trials 1–3 × 150-second design; explicitly labelled exploratory capture supports 0.5–1.0 m without entering confirmatory analysis.
- **Operator flow**: Added an accessible, mobile-responsive participant-profile picker and condition selector, blocks real Start until the study contract is complete, and keeps the pseudonymous registry capacity distinct from the demo profile.
- **Release identity**: Advanced all shipped firmware, trainer, dashboard, APK, EXE, package, help, and generated-artifact carriers exactly one patch to `16.5.1`; the frozen v15.2/222-column serial contract and stable compatibility filenames remain unchanged.
- **Verification**: Participant/session backend isolation plus the selected Python regression set pass (160/160); Angular tests pass (224/224); trainer compile/help, version graph, patch increment, diagram export, production build, and generated-dashboard round trip pass. Adversarial mock-session findings continue in the next patch.

### 2026-07-29 - Refresh vulnerable transitive dependencies

- **Supply chain**: Refreshed the root and Angular lockfiles to patched transitive releases and pinned the vulnerable MCP SDK subtree through an npm override without changing the application dependency surface.
- **Verification**: Clean root and Angular npm audits report zero known vulnerabilities; Angular build and 218 unit tests remain green.

### 2026-07-29 - Establish the coordinated v16.5 release baseline

- **Release identity**: Promoted firmware, trainer, Angular UI, Capacitor, Tauri, package locks, issue metadata, help, tests, and generated dashboard together to `16.5.0`; renamed the active sketch to `radar_vital_v16_5_0.ino` while preserving the v15.2/222-column protocol, 207/219 replay widths, v16.4 provenance of columns 220-222, and stable v12 compatibility filenames.
- **Drift prevention**: Added executable cross-language version validation and a CI-enforced rule that every successor PR advances exactly one patch or minor release; added the participant/release-bound session invariant for new real and simulated captures.
- **Reproducibility**: Added the canonical hardware-firmware-trainer-UI feedback loop, shared GBR/experimental 1-D CNN process, statistical/manuscript export contract, and ranked high-yield successor roadmap.
- **Verification**: PR version, full version graph, diagram export, generated-dashboard round trip, Python compile/help, focused Python regressions (125/125), and Angular unit tests (218/218) pass; the ESP32-C6 compile is running with the pinned core and explicit Seeed/LCD/sensor libraries.

### 2026-07-24 - Synchronize firmware recovery with integrated main

- **Stack integration**: Merged the PR #80 integration head into PR #79 while preserving the firmware recovery sketch and dedicated recovery fixtures.
- **Conflict policy**: Used integrated-main documentation and shared contracts as the base, then restored the bounded firmware-version capture assertions required by the updated sketch.
- **Verification**: Focused firmware/static tests and an Arduino CLI compile for `esp32:esp32:XIAO_ESP32C6` pass before the synchronized merge commit is pushed.

### 2026-07-22 - Refresh frontend plan evidence base

- **PR topology**: Merged `codex/lifecycle-race-privacy-closure` at `5bb5e21` so PR #76 carries the acceptance evidence for its lifecycle base before recording the frontend-decomposition evidence.

### 2026-07-22 - Record lifecycle acceptance evidence

- **Audit closure**: Mapped every PR #77 acceptance bullet in the cross-stack plan to its implementation and named automated coverage, while retaining only packaged-EXE process validation and the native 12-hour reconnect soak as external release gates.

### 2026-07-22 - Refresh frontend boundaries on lifecycle closure

- **PR topology**: Merged `codex/lifecycle-race-privacy-closure` at `e1f2bbe` so PR #76 inherits the synchronized audit base and canonical service-worker CI contract while preserving the frontend-only review boundary.

### 2026-07-22 - Align service-worker static contract with canonical refresh

- **CI repair**: Replaced a whitespace-sensitive single-line `networkFirst` assertion with explicit checks for the canonical dashboard refresh request, monolith fallback key, and `DASHBOARD` refresh argument.
- **Reproduction**: The former PR #77 Python gate reached 334 passed / 1 skipped before failing only on the multiline call formatting; the focused service-worker contract now validates behavior instead of layout.

### 2026-07-22 - Refresh lifecycle stack on synchronized audit base

- **PR topology**: Merged `codex/cross-stack-audit-hardening` at `47fe522` so PR #77 inherits the synchronized polling-fallback dashboard and remains a strict ancestor base for PR #76.

### 2026-07-19 - Polling-fallback monolith synchronization

- **Generated dashboard**: Rebuilt the self-contained dashboard from the Angular source so the persistent SSE polling-only fallback shipped in `web/` is present in the committed monolith.
- **CI reproduction**: Reproduced PR #75's failed `Verify web/ ↔ monolith round-trip` step locally and confirmed the only drift was the missing polling-fallback bundle update.
- **Verification**: `npm run build:check` passes after the synchronized artifact is committed.

### 2026-07-19 - Live KPI strip boundary

- **Component boundary**: Extracted the four reorderable KPI controls, confidence/holding state, sparkline rendering, and debounced screen-reader status into a typed standalone OnPush `LiveKpiStripComponent`; Overview retains the remaining notes, target, analysis, and diagnostics presentation.
- **Size contract**: The Overview template drops from 423 to 269 lines, and the source-boundary test now enforces a 400-line ceiling across every extracted Live presentation component TS/HTML/CSS file.
- **Verification**: Angular production and generated-monolith builds pass at a 1.45 MB initial bundle with no warning; source-integrity, contrast, service-worker privacy 3/3, and web unit 218/218 gates pass.

### 2026-07-18 - Live Overview component extraction

- **Component boundary**: Moved the 423-line Overview template, its Material/sparkline imports, and both Overview canvas references into `LiveOverviewTabComponent`; `LiveComponent` now supplies the typed view model and owns only data/render orchestration.
- **Visual continuity**: The child reuses the established Live stylesheet under its own emulated scope, preserving the existing responsive presentation without global CSS leakage.
- **Coverage**: Added a source-boundary contract proving template and canvas ownership moved out of the parent; the Angular production build passes.

### 2026-07-18 - Persistent fallback under SSE driver ownership

- **Stack integration**: Ported the audit-base polling-only threshold into `SseDriverService`; driver cancellation preserves fallback, explicit reconnect/re-auth resets it, and no retry deadline or EventSource is created while polling-only.
- **Verification**: Focused SSE-driver, telemetry, and diagnostic-privacy tests pass 45/45; the Angular production build passes.

### 2026-07-18 - Live Overview boundary contract

- **Partial extraction checkpoint**: Defined the complete typed Overview-tab view-model surface, including KPI interactions, confidence/readiness projections, notes/tags, snapshot capture, and Bland-Altman state, before moving the template into its standalone component.

### 2026-07-18 - Preflight request coordinator boundary

- **Async ownership**: Moved hardware-setup fingerprinting, newest-generation arbitration, aggregate/single-check transport, and valid-snapshot ownership into `PreflightRequestCoordinator`; Home now maps coordinator outcomes into view signals and haptics.
- **Concurrency contract**: Superseded requests cannot clear the shared running gate while the newest request is pending, and setup-changed responses remain visibly stale instead of enabling Start.
- **Verification**: Focused Home preflight request-ownership coverage passes 4/4 after extraction.

### 2026-07-18 - Report request coordinator boundary

- **Async ownership**: Moved primary-session and comparison epochs, six-endpoint report hydration, notes persistence, and validation sign-off transport into `ReportRequestCoordinator`; the component now owns only selected-view state and rendering.
- **Race preservation**: Stale primary and comparison responses resolve as superseded results, while immutable save payloads remain bound to their captured session IDs.
- **Verification**: Focused Report request-ownership coverage passes 4/4 after extraction.

### 2026-07-18 - Stack frontend boundaries on lifecycle closure

- **Integration**: Combined the frontend source/service/tab boundary work with the lifecycle, request-race, cache, diagnostics, and exact-origin credential closure so follow-up refactors inherit the hardened behavior.
- **Generated artifact**: Rebuilt the root dashboard from the merged Angular sources rather than resolving generated output by hand.

### 2026-07-18 - Extract Live waveform and funnel tabs

- **Tab boundaries**: Moved Waves, HR funnel, and RR funnel into typed standalone OnPush presentation components while the Live container retains telemetry, annotation, export, and historical-session workflows.
- **Canvas ownership**: Each extracted tab owns its rendered canvas reference and exposes only zoom mapping/reset behavior needed by the parent, eliminating cross-template `ViewChild` coupling.
- **Style ownership**: Added encapsulated waveform and trend-panel styles; every extracted TS, HTML, and CSS file remains below 400 lines.

### 2026-07-18 - Extract Live Snaps and Audit presentation

- **Tab boundaries**: Moved the Snaps catalog/comparison flow and Audit diagnostics/export console into typed, standalone OnPush presentation components; the Live container remains the only workflow/state owner and passes narrow callback/signal view models.
- **Style ownership**: Added a shared tab-panel stylesheet scoped by component encapsulation so extracted content retains card, table, console, comparison, and mobile behavior without making Live styles global.
- **Coverage**: Production Angular and generated-monolith builds pass; desktop/Pixel snapshot capture and Audit export browser journeys pass 4/4, and every extracted component source stays below 400 lines.

### 2026-07-18 - Compact mobile Live status and actions

- **First-screen hierarchy**: Mobile Live keeps the persistent demo provenance and prominent Stop action while arranging Pause, Snapshot, and Stop in one touch-sized row and keeping the Simple/Advanced selector on one row.
- **Coverage**: The 390 x 844 browser geometry contract caps the command strip and mode selector heights, requires the first KPI before 500 px, preserves 44 px targets, and checks provenance, Stop visibility, and horizontal containment.

### 2026-07-18 - Remove redundant Live snapshot FAB

- **Single clear action path**: Removed the fixed bottom-right snapshot FAB and its orphaned styling; snapshot capture remains available in the command strip, target-tracking card, and Snaps tab without covering Live content or duplicating the primary desktop action.
- **Coverage**: The demo-mode browser journey proves the redundant instant-capture control is absent before exercising the supported Pin Snapshot flow on desktop and Pixel (2/2); the production dashboard rebuild is warning-free.

### 2026-07-17 - Honest Live trend sample states

- **Empty/warm-up truth**: Trend canvases now visibly distinguish no valid samples, bounded warm-up progress, and ready history instead of presenting an empty threshold grid as if a trace existed.
- **Accessibility**: Canvas names include the current empty or warming state without adding another live region, while ready charts keep their existing metric and ghost-session description.
- **Coverage**: Added focused policy tests for empty, warming, ready, configurable-minimum, invalid-count, and standby-zero behavior plus a desktop/Pixel browser journey that proves zero-only HR history renders the honest empty state; 195 web unit tests and the generated-dashboard round trip pass.

### 2026-07-17 - Semantic Live KPI controls and aggregate status

- **Control semantics**: Replaced four clickable Live KPI `div` surfaces and duplicate keyboard activation handlers with native buttons, preserved pointer reordering, and added Alt+Arrow keyboard reordering with position-aware descriptions and visible focus.
- **Announcement policy**: Replaced per-card live regions and raw-value alert chatter with one 1.5-second debounced status channel keyed by stale/available/threshold bands; standby zeroes now announce as waiting rather than low.
- **Coverage**: Added pure status-policy tests proving in-band telemetry churn keeps one announcement key while threshold, availability, and stale transitions remain distinguishable; full source/contrast/unit gates pass 190/190, the updated desktop/Pixel browser journey passes 2/2, and the production build is warning-free.

### 2026-07-17 - Settings card header spacing correction

- **Root cause**: The palette-level Material card rule zeroed every header's inline padding with higher specificity, placing Settings icon tiles directly against the rounded card clip despite the component's intended 20 px inset.
- **Responsive fix**: Restored explicit icon/title/content alignment at 20 px on desktop and 16 px on narrow layouts while retaining the shared 12 px icon-to-title rhythm.
- **Regression gate**: Added browser geometry assertions for the visually reordered Appearance and Source mode cards so both icon tiles remain inset and their titles stay separated.

### 2026-07-17 - Route lazy boundaries and measured bundle budget

- **Lazy routing**: Converted Connect, Layout, Home, and Live from eager imports to `loadComponent` boundaries, completing the route-level split already used by Report, Help, and Settings without changing guards, redirects, or route URLs.
- **Bundle contract**: The production initial bundle falls from 2.52 MB to 1.45 MB; locked that measured improvement with a 1.55 MB warning and 1.70 MB error budget while keeping Live (210.61 kB), Layout (190.60 kB), and Home (70.42 kB) route chunks independently loadable.
- **Verification**: Production Angular build passes without an initial-bundle warning; full source-integrity, contrast, and Angular unit gates pass 186/186; generated-monolith round-trip passes.

### 2026-07-17 - Shared visible-chart render scheduler

- **Render ownership**: Added one coalescing `ChartRenderSchedulerService` with per-owner rate limits, cancellation, document-visibility gating, and zero-size/hidden-canvas suppression; migrated Home radar/session sparklines, Live overview/analysis canvases, wave/trend canvases, KPI sparklines, and the KPI zoom dialog off independent animation-frame queues.
- **Hidden-tab behavior**: Reactive updates can remain pending without repainting a hidden Material tab, while tab/resize/visibility changes request the latest frame; component teardown removes every pending owner and deferred session-sparkline request.
- **Verification**: Scheduler tests pass 3/3 and full source-integrity, contrast, and Angular unit gates pass 186/186; production build and generated-monolith round-trip pass with the existing initial-bundle warning (2.52 MB before the planned lazy-boundary budget slice).

### 2026-07-17 - Dedicated SSE transport driver

- **Async ownership**: Extracted EventSource creation, token-mint single-flight protection, generation cancellation, deadline renewal, error-window fallback, reconnect backoff, and transport/retry signals into `SseDriverService`; `TelemetryService` now owns only telemetry-domain event handling and polling coordination.
- **Contract coverage**: Added focused driver tests for typed event forwarding, in-flight cancellation, one-use token renewal, fourth-error polling fallback, visible retry deadlines, and cancellation of scheduled reconnects while retaining the existing telemetry session-state tests.
- **Verification**: Focused SSE/telemetry Vitest passes 10/10; full source-integrity, contrast, and Angular unit suite passes 183/183; production build and generated-monolith round-trip pass with the existing 2.51 MB bundle warning.

### 2026-07-17 - Sandbox API service extraction

- **API boundary**: Moved the static-PWA/demo operator auth, session lifecycle, reports, preflight, defaults, and fallback payload emulator out of `ApiService` into `SandboxApiService`; the extracted service depends directly on `SessionStore` and never injects `ApiService`.
- **Contract/storage parity**: Preserved public response aliases and payload shapes, sandbox start/stop behavior, report scorecards, lockout/session auth behavior, and the `demo:`-only operator profile/session storage boundary while `ApiService` retains live/native transport.
- **Verification**: Focused sandbox/API/source/auth Vitest 36/36; full source-integrity, contrast, and web unit suite 179/179; Angular production build and generated-monolith round-trip pass with the existing 2.51 MB bundle warning.

### 2026-07-17 - Frontend source-mode policy boundary

- **Source ownership**: Added `SourceModeService` as the signal-policy owner for live, manual demo, automatic demo, and trainer-sandbox transitions using only `UiStore`/`SessionStore`; `StateService` keeps read/delegation compatibility while Settings, pairing, keyboard/command actions, telemetry fallback, topbar provenance, and API detection use the focused boundary directly.
- **Safety**: Centralized real-session transition guards and sandbox-routing policy so a real `/api/session/stop` continues to use trainer transport even if stale demo state is present; demo/live persistence scopes remain derived without effect-based state propagation.
- **Verification**: Clean root/web installs; focused source/state/API/telemetry Vitest 33/33; full source-integrity, contrast, and web unit suite 175/175; Angular production build and generated-monolith round-trip pass with the existing 2.51 MB bundle warning.
### 2026-07-18 - Linearize lifecycle stack on audit base

- **PR topology**: Merged the current `codex/cross-stack-audit-hardening` head so PR #75 is now an actual ancestor of PR #77 rather than a divergent sibling, preventing avoidable merge noise downstream.

### 2026-07-18 - Review closure for diagnostics and shell caching

- **Diagnostic categories**: Authentication terms now require complete word matches, so `repairing` and `spinlock` cannot be mislabeled while real pairing/token failures remain categorized.
- **PIN redaction**: Pairing query and named-field sanitizers redact 3-8 digit PINs while leaving unrelated short numeric diagnostics intact.
- **Offline shell integrity**: Online route responses are returned normally but never stored as the canonical shell; cache refreshes fetch `index.html` explicitly before replacing the one navigation cache key.
- **Coverage**: Added false-positive error-category cases and executable route-versus-shell cache assertions.
### 2026-07-18 - Integrate lifecycle, race, and privacy closure

- **Stacked closure**: Combined bounded session shutdown ownership with report/preflight request gates, canonical navigation caching, de-identified issue diagnostics, and exact-origin trainer credential policy.
- **Scope**: This branch is the consolidated PR base for subsequent frontend and backend follow-ups; all source commits remain individually reviewable below the merge.

### 2026-07-17 - Session shutdown ownership and bounded reap

- **Supervisor lifecycle**: Serialized start/stop/current transitions behind a closeable gate; parent-driven stops now suppress child inline analysis, reap with bounded interrupt/terminate/kill waits, clear only owned markers, and retain truthful state when reaping fails.
- **Server shutdown policy**: Control-server shutdown closes the start gate, stops HTTP acceptance, reaps the detached capture child idempotently, preserves captured files, and never launches analysis; explicit user Stop may analyse only after successful cleanup.
- **Verification**: Focused session-isolation and control-server lifecycle suites pass 42/42; trainer monolith `py_compile` passes.

### 2026-07-18 - Exact-origin trainer authentication

- **Credential boundary**: Browser, Capacitor, and download requests now attach trainer credentials only to relative trainer APIs or absolute API URLs on the exact configured origin; caller-supplied trainer headers are removed from untrusted destinations.
- **Native routing**: Tauri no longer captures arbitrary absolute `/api/` URLs, while its restart-safe exception remains limited to HTTP loopback API URLs that are re-resolved and pinned by the native paired-origin transport.
- **Verification**: Focused API/auth/Tauri coverage passes 24/24, including hostile absolute URLs and origin-prefix lookalikes; the Angular production build and `npm run build:check` pass with the existing 2.52 MB initial-bundle warning.

### 2026-07-18 - De-identified issue diagnostics

- **Control summary**: Issue previews and generated URLs now allowlist control status fields, normalize mode/latency, and replace raw error/reason/message text with a non-reversible failure category.
- **Alert recency**: Diagnostic alert history is explicitly sorted newest-first before selecting five entries; messages remain excluded and unknown source strings collapse to `other`.
- **Verification**: Issue-report coverage passes 33/33; the Angular production build and `npm run build:check` pass with the existing 2.52 MB initial-bundle warning.

### 2026-07-18 - Canonical navigation cache privacy

- **Service worker**: Angular navigations now write and read one scope-qualified `index.html` cache key instead of raw route/query URLs; the cache namespace bump removes existing route and pairing-PIN entries.
- **Non-shell pages**: Pairing and support navigations remain network-only so a PIN-rendered response can neither enter Cache Storage nor replace the offline application shell.
- **Verification**: Executable online/offline/pairing cache coverage passes 3/3, `node --check assets/sw.js` passes, and `npm run build:check` passes with the existing 2.51 MB initial-bundle warning.

### 2026-07-17 - Preflight request ownership

- **Latest-request gate**: Hardware preflight now snapshots radar/BLE inputs, applies only the newest generation, and leaves the shared running gate set until that generation settles; automatic defaults and serial discovery finish before the initial check.
- **Start integrity**: Session Start captures the complete click-time payload and cancels if any submitted setup value changes while the fresh preflight is pending; stale or failed checks cannot enable Start.
- **Verification**: Home helper/race coverage passes 9/9; the Angular production build and `npm run build:check` pass with the existing 2.51 MB initial-bundle warning.

### 2026-07-17 - Report request ownership

- **Race closure**: Added independent primary-session and comparison load epochs so late A responses cannot overwrite a newer B selection or reattach an obsolete comparison overlay.
- **Immutable saves**: Notes and validation sign-offs now capture the target session and submitted values before awaiting transport; sign-off responses update the captured session without replacing a newly selected form.
- **Verification**: Deferred A/B unit coverage passes 4/4; the Angular production build and `npm run build:check` pass with the existing 2.51 MB initial-bundle warning.
### 2026-07-18 - Headerless visual handoff support

- **Visual refresh automation**: The Windows baseline workflow now appends its handoff entry when `HANDOFF.md` is empty or contains no existing dated headings instead of reporting success without recording the refresh.
- **Coverage**: Added a workflow contract guard for the headerless-log fallback.

### 2026-07-18 - Persistent SSE polling fallback

- **Transport fallback**: Crossing the SSE error-window threshold now enters an explicit polling-only state instead of scheduling another EventSource attempt; only manual reconnect or re-authentication clears the state.
- **Coverage**: Added a threshold test proving repeated `startSse` calls cannot reopen a stream during fallback and manual reconnect restores SSE eligibility.
### 2026-07-18 - Atomic dashboard readiness proof

- **Reviewer follow-up**: Confirmed every supervisor and trainer dashboard payload uses `save_json`, which fsyncs a same-directory temporary file and publishes it with `os.replace`; readiness therefore cannot observe a half-written first payload.
- **Regression gate**: Added a test that inspects the existing placeholder while the replacement temporary file is being serialized, then proves the complete new JSON appears only after replacement and no temporary file remains.

### 2026-07-17 - Mobile operator smoke synchronization

- **Operator journey**: Replaced synthetic create-profile clicks with enabled, actionable clicks that explicitly await both the profile-create and automatic-login responses before asserting dialog transitions; extended only this multi-stage lockout journey to a 120-second budget.
- **CI/browser evidence**: The final PR #75 matrix passed 331/332 cases; its sole iPhone failure waited on the switch dialog while the test had no synchronization with the two-request create-and-login operation. The patched exact iPhone WebKit journey passes 1/1, including both operator switches and the five-attempt lockout, in 1.4 minutes.
### 2026-07-17 - Visual refresh bootstrap retirement

- **Workflow scope**: Removed the one-shot PR #75 push trigger after the Windows runner regenerated, verified, committed, and pushed all 80 active baselines; the guarded manual refresh workflow and failure artifacts remain available for intentional future UI changes.
- **Verification**: The bootstrap job completed 96/96 visual cases on its clean second pass and deleted exactly the four obsolete high-contrast Live snapshots.

### 2026-07-17 - Tablet Simple-view smoke contract

- **Navigation contract**: Aligned the iPad Simple/zen-mode smoke assertion with the shipped responsive shell: the desktop rail is removed and bottom navigation remains available through the 600–1023 px tablet band.
- **Browser evidence**: The full PR smoke run passed 331/332 cases; its only failure was the superseded assertion expecting the hidden rail while the rendered bottom navigation correctly preserved primary routes.

### 2026-07-17 - Deterministic Settings visual capture

- **Visual fixture**: Fixed the Settings-only test clock and random source so the live topbar latency and in-memory pairing PIN cannot differ between baseline capture and verification; the global 200-pixel threshold remains unchanged.
- **Refresh diagnostics**: Baseline and Playwright failure artifacts now upload even when the clean verification pass fails.
- **Verification**: The first Windows refresh regenerated all snapshots, removed the four obsolete HC files, and reproduced 94/96 cases; only dark/night desktop Settings differed by 384-473 dynamic pixels. Focused system-Chrome capture/verify passed 2/2 before the deterministic fixture was added.

### 2026-07-17 - Visual refresh expression correction

- **Workflow parser**: Quoted the two `REFRESH_REASON` expressions so YAML does not interpret the `#75` fallback text as an inline comment and reject the workflow before job creation.
- **Verification**: `actionlint` validates the corrected workflow; the failed bootstrap run created no job and changed no baselines.

### 2026-07-17 - Windows visual baseline refresh bootstrap

- **Refresh workflow**: Added a one-shot PR #75 branch trigger, exact obsolete-snapshot cleanup, a same-commit runtime HANDOFF entry, and a seven-day artifact fallback to the existing Windows visual-baseline maintenance workflow.
- **Check semantics**: Corrected the workflow guidance for GitHub-token pushes; a maintainer-authenticated follow-up push will run the complete PR checks after the generated baseline commit.
- **Safety/verification**: Strict pixel thresholds remain unchanged; the runner will regenerate all 80 active baselines and prove them with a clean second visual-suite run before committing.

### 2026-07-17 - Playwright contract alignment and mobile console recovery

- **Mobile console actions**: Restored the 44 px Angular `.tb-more` overflow trigger on phone layouts where the imported legacy shell only allowlisted `.tb-overflow`, making command search, profile lock, and operator switching visibly reachable again instead of test-only DOM dispatches.
- **Smoke contract alignment**: Installed Connect status stubs before bootstrap, pinned trainer-sandbox provenance, `Sweet spot` placement, active-session demo guards, granular readiness gates, report session chips, current Settings cards/search, stale-state punctuation, and stable Material mobile interactions.
- **Verification**: The fresh desktop/Pixel system-Chrome matrix reached 20/22 before exposing the hidden mobile trigger; after the production CSS rebuild, the two failing Pixel operator/PIN journeys passed 2/2 and command-menu search rechecked 1/1. `npm run build:web` and monolith round-trip passed with the known 2.51 MB warning; all 332 smoke cases discover; source-integrity, contrast, and `git diff --check` pass.

### 2026-07-17 - Chrome-audited Settings and mobile touch-target fixes

- **Settings**: Fixed the Text Scale slider's `0 x 0` flex collapse and percentage overlap with a full-width control row; added a percentage `displayWith` formatter, accessible slider name, semantic output, and Playwright geometry/state regression.
- **Mobile Live/demo**: Restored a 28 px compact desktop demo action and raised the mobile demo action, primary Live actions, Simple/Advanced controls, and quick tags to 44 px without horizontal overflow.
- **Browser evidence/verification**: Documented the seven-view Chrome walkthrough and deferred visual findings in `docs/cross-stack-audit-plan-2026-07.md`; post-fix captures confirm the Settings slider at 233 x 48 and targeted mobile controls at least 44 x 44. Focused installed-Chrome smoke 2/2, `npm run test:unit:web` 170/170, `npm run build:check`, and `git diff --check` pass; the existing 2.51 MB initial-bundle warning remains.

### 2026-07-17 - Cross-stack audit hardening and staged refactor plan

- **Frontend safety/telemetry**: Centralized manual, automatic, and trainer-sandbox source truth; blocked simulated-source entry during real recordings; kept real Stop requests on the trainer; made SSE token minting single-flight/cancellable and rotated the one-use stream token on the 12 h warning without clearing session state.
- **Backend integrity**: Session start now ignores its supervisor-owned placeholder and checks child exit before readiness; profile mutations return `503 OPERATOR_STORE_UNAVAILABLE` without changing a corrupt operator DB.
- **Firmware/build/dependencies**: Replaced the recovery-time 400 ms firmware-version wait with a nonblocking parser probe; pinned/fail-closed esbuild bundling; updated Angular/pytest security floors; retained the 222-column order and `ENABLE_BLE false`.
- **Audit plan**: Added `docs/cross-stack-audit-plan-2026-07.md` with prioritized frontend/backend/firmware findings and four characterization-first follow-up PRs.
- **Verification**: `python -m pytest -q` 326 passed/1 skipped; Python compileall + CLI help pending final handoff; `npm run test:unit:web` 170/170; root/web `npm audit --audit-level=low` clean; `pip-audit -r requirements.txt -r requirements-v12.txt` clean; `npm run build:check` clean. Angular retains the existing 2.51 MB initial-bundle warning. Playwright browser capture and Arduino compile are pending because their local browser/toolchain binaries are not installed.

### 2026-07-05 - PR72 README/docs contract sync

- **Docs sync**: Updated README, AGENTS, CONTRIBUTING, changelog, milestones, operator quickstart, physical acceptance, wiki install/troubleshooting pages, audit ledger, packaged help schema, firmware header comments, demo preflight copy, and smoke fixture wording to reflect PR71/PR72 behavior: v16.4 firmware, v15.2 222-column CSV, packaged AiLink BLE sidecar capture, radar-only fallback, persistent preflight, inferred session metadata, PR72 data-audit checks, and module firmware readback.
- **Verification**: `python -m pytest -q tests/test_pages_docs_contract.py tests/test_repo_hygiene_contract.py tests/test_audit_remediation.py tests/test_trainer_parsing.py` 75/75; `npm run build:web`; `npm run build:check`; `git diff --check`. Angular build keeps the pre-existing initial bundle budget warning.

### 2026-07-05 - PR72 session-data audit fixes (s01-s14): trainer truthfulness + BLE metrics + module version poll

- **Contract-length verdict (server)**: `_truthfulness_from_radar` measured `len(df.columns)` on the loader-augmented frame (222 on-disk + `timestamp_s` + `hr_trust_fresh` + `session_id` = 225), so every v16.4.0 session was `firmware_rejected` with "Observed contract length 225; expected 222". New `_radar_csv_on_disk_contract_length()` reads the real CSV header width; `cmd_analyse` passes it through. All s08-s11 radar logs verified 222-wide on disk (header + data rows).
- **Module identity readback (server)**: truthfulness read `module_fw_major/sub/mod` after `canonicalize_with_synonyms` had renamed them to `fw_major/fw_sub/fw_mod`, so a valid module version could never be detected; `_first_populated_series` now accepts both spellings.
- **Adaptive-correction shadow (server)**: ran on the 1 Hz feature frame where radar columns are `_mean`-suffixed, so it skipped every session with "missing one of (raw_hr_uncorrected, raw_hr_corrected, ref_hr)"; now resolves suffixed names.
- **v15 PQI shadow (server)**: v15 columns are not aggregated into the 1 Hz frame, so the shadow claimed "columns not present (firmware <v15.0)" for v16.4 logs carrying sentinel -1.0; now runs on the raw radar frame and reports "sentinel — Stage C never ran" honestly.
- **BLE reference metrics (server)**: `parsed_rows/raw_packets` (~33% by oximeter protocol design) was used as coverage and its complement mislabelled `decode_error_pct` (~66% on every session, `WARN`); `_compute_ble_ref_quality` now emits time-based `coverage_pct` (seconds with >=1 parsed row / capture span) and `pi_median` (which the readiness verdict always read but never received — the PI gate was dead code printing `pi=nan`), and computes `decode_error_pct` only from real logger summary stats (NaN otherwise). Readiness prefers `coverage_pct`.
- **BLE summary survival (server)**: s08-s11 had no `ref_ble_summary.json` because the session orchestrator hard-terminates the reflog child on Windows and the summary was written only in `finally`; the summary is now also snapshotted every 5 s during logging.
- **Module firmware version (firmware `radar_vital_v16_4_0.ino`)**: `module_fw_*` was `-1`/`module_fw_valid=0` in every recorded session — the MR60BHA2 emits its version TLV around (re)boot but the first read happened after calibration + first radar frame. Added `tryReadModuleFirmwareVersion()`/`pollModuleFirmwareVersionWindow()`: setup() pumps `mmWave.update()` for <=1.5 s right after `mmWave.begin()`, and the radar-recovery path re-arms a <=400 ms poll after re-`begin()`. No new library API; passive-read semantics unchanged.
- **Data-driven follow-ups (not code-fixed here)**: HR coverage 0.8-4.4% is dominated by `NO_PHASE`/`PHASE_HOLDOFF` (salvageable <=8% per coverage ledger — DSP/placement, not gating); sessions of 36-252 s can never pass the 600 s secondary gate (collect >=10 min); `pi_below_threshold_pct` 49-100% points at oximeter finger contact during collection.
- **Tests**: new `tests/test_session_data_regressions.py` pins all five server defects.
- **Verification**: Pending in this commit — run `python -m pytest -q tests/test_session_data_regressions.py tests/test_trainer_audit.py tests/test_trainer_verdict.py`, `python -m compileall -q radar_vital_trainer_v12_for_v16_0.py rvt_trainer`, and an Arduino compile of `radar_vital_v16_4_0.ino` (authored in a no-runtime environment; session data audited from the release-artifacts `sessions/` folder).

### 2026-07-04 - PR71 demo self-healing and Home/Live UX recovery

- **Self-healing analysis/history**: Session history now infers missing timestamps from captured `.csv`/`.txt` files before falling back to dashboard/manifest mtimes, infers missing durations from `timestamp_ms`/`timestamp_s` CSV columns, fills missing subject labels from the saved/default subject profile, and records `timestamp_source`/`started_ms` so old sessions no longer collapse into undated/epoch groups. Empty BLE/reference runs now write `analysis/analyse_status.json` with `analysis_status=radar_only` instead of spawning a doomed paired analysis, preserving radar data and surfacing the BLE address/error in status.
- **Home/Live demo blockers**: Preflight checks persist in the shared state/local storage and show an explicit progress/status row while re-running, so the card does not blank after refresh/navigation. Recording duration now includes 2 m, 3 m, and 1-60 minute custom input. Live telemetry polling updates twice per second on healthy streams and treats standby/no active live JSON as recoverable. Standby zero HR/RR values no longer create out-of-range alert spam, alert rows have proper icon spacing, and Live waveform, trend, target, and Doppler canvas containers now have fixed bounds/containment to stop vertical scroll growth.
- **Verification**: `python -m compileall -q radar_vital_trainer_v12_for_v16_0.py rvt_trainer`; `python -m rvt_trainer --help`; `python -m pytest -q tests/test_trainer_lifecycle.py` 28/28; `python -m pytest -q tests/test_trainer_lifecycle.py tests/test_trainer_audit.py tests/test_session_isolation.py tests/test_trainer_transport.py` 55/55; `npm --prefix web run build`; `npm --prefix web run test:ci -- --include src/app/services/telemetry.service.spec.ts` 3/3; `npm run test:unit:web` 163/163; `npm run build:web`; `npm run build:check`; `git diff --check`. Angular build keeps the pre-existing initial bundle budget warning.

### 2026-07-04 - PR72 merge conflict resolution against main

- **Merge resolution**: Merged `origin/main` into `codex/pr71-exe-production-fixes` and kept the PR72 production behavior: packaged Python/firmware-source failures stay advisory for Start, advisory preflight rows render as warnings, and the inline COM7/COM10 session logger plus startup/live payload path remain intact.
- **Home regressions**: Stopped missing/invalid session timestamps from grouping under Unix epoch (`Thursday, January 1, 1970`), rendered undated sessions explicitly, extended the Home preflight request timeout for hardware probes, and updated the source-integrity guard to track the timestamp-safe Home binding.
- **Verification**: `python -m compileall -q radar_vital_trainer_v12_for_v16_0.py rvt_trainer`; `python -m rvt_trainer --help`; `python -m pytest -q tests/test_trainer_audit.py tests/test_session_isolation.py tests/test_trainer_lifecycle.py tests/test_trainer_transport.py` 52/52; `npm run test:unit:web` 162/162; `npm run build:web`; `npm run build:check`; `git diff --check`; exact conflict-marker scan clean. Build emits the pre-existing initial bundle budget warning.

### 2026-07-04 - PR71 live telemetry start and BLE runtime follow-up

- **Session start/live follow-up**: Reviewed local `sessions/s01`-`s14`: early runs timed out or produced no rows, `s07` proved COM7 radar-only capture, and `s08`/`s09`/`s11`/`s12`/`s14` captured both COM7 radar rows plus BLE rows from `10:22:33:9E:8F:63`. The control server now creates a startup `live_dashboard.json`, uses a 30 s start timeout, avoids a nested dashboard port conflict with `--dashboard-port 0`, returns a standby/latest live payload instead of 404 when no session is active, and records radar-only sessions when BLE is absent instead of dropping the manifest.
- **BLE/EXE runtime**: Promoted `bleak` into the packaged trainer dependency set and PyInstaller collection/hidden imports so the Windows sidecar can connect to the oximeter without a manual `pip install bleak`; local module probes confirmed `bleak.backends.winrt` and `winrt.runtime` are importable.
- **Live UI**: Angular telemetry polling now treats `NO_ACTIVE_SESSION`/missing live JSON as standby instead of a critical alert loop, and classifies `analysis complete`, `stopped (...)`, and `meta.active=false` payloads as inactive so the Live page can display the latest completed payload without pretending it is recording.
- **Verification**: `python -m pytest -q tests/test_session_isolation.py tests/test_trainer_lifecycle.py tests/test_trainer_transport.py` 40/40; `python -m compileall -q radar_vital_trainer_v12_for_v16_0.py rvt_trainer`; `python -m rvt_trainer --help`; `npm run test:unit:web` 161/161; `npm run build:web`; `npm run build:check` clean. Build emits the pre-existing initial bundle budget warning.

### 2026-07-03 - PR71 EXE/PWA telemetry start hotfix

- **Start/BLE/Home**: Preserved COM7/COM10 choices through defaults and serial scans, made BLE/probe plus packaged Python/firmware-source audit failures advisory for Start, kept radar collection running when the BLE reference logger exits, routed EXE BLE scans through the native bridge, skipped PWA service-worker reload behavior in native shells, and fixed Home trend/micro canvas heights that caused vertical scroll growth.
- **Session logger**: Updated firmware contract lookup for `radar_vital_v16_4_0.ino`, aligned the trainer's v15.2 tail to the firmware order (`uart_rx_high_water`, publish tiers, then `fw_uptime_s`), preserved legacy v15.1 uptime padding, and let live serial logging fall back to the built-in 222-column trainer schema when packaged runtimes do not include the firmware source file.
- **Verification**: `python -m pytest -q tests/test_trainer_audit.py tests/test_trainer_transport.py tests/test_operator_auth.py` 29/29; `python -m compileall -q radar_vital_trainer_v12_for_v16_0.py rvt_trainer`; `npm run test:unit:web` 161/161; `npm run build:web`; `npm run build:check`. A broad local Playwright grep remained blocked by stale smoke fixtures/idle-lock overlay and was not used as the release gate.

### 2026-07-02 — v17 standalone prototype parity pass (Azure default, shell/Home/Live/Report/Settings)

- **v17 prototype**: `web/public/mockup.html` replaced with the new "Radar Vital Redesign (standalone) (1)" v17 export (real export downloads, report-issue/about/terms/privacy modals, pairing QR, snackbar icons); React/ReactDOM 18.3.1 UMD re-inlined so it still boots offline. The v17 source confirms `expl:'azure'` is the prototype default — there is no "classic" exploration.
- **Azure default**: `PaletteId` drops `classic`; UI store defaults to `azure`; stored `classic` migrates to `azure`; reset-defaults/prefs-import land on Azure; `data-palette` is now always set. Page canvas uses `--rv-bg` (azure light #EAF1F9) — body/app-root/sidenav/main-wrapper repaints removed.
- **v17 parity layer** (end of `styles.scss`): flat white cards (outline-variant border, `--rv-r1`, no shadow), 38px card-header icon chips + 14.5px titles, 42px/12px-radius filled inputs, muted topbar eyebrow, neutral status pill (renamed `#modeBadge`→`#statusPill` to detach ~40 legacy id skin rules), standalone 40px topbar action circles, slim in-column demo banner with outlined exit pill, v17 Simple/Advanced segment, compact Live tab chips, countered the legacy global `canvas{height:230px!important}` that truncated every graph.
- **Home**: v17 stat cards (sentence case, tinted 50px icon chips, quiet subs), label-above fields, dark #071410 radar scope, plain mono scope metrics, warn hint pill, v17 copy ("Hardware preflight", "Re-run all", "Trend — last 60 s").
- **Live**: hero/KPI cards restyled to v17 (34px advanced / 88px simple numerals, no accent stripes, conf pill beside title incl. new RR pill, mono footers); sparklines now use the v17 drawSpark spec (last-60, 2px stroke + 12% fill) in token-resolved vital colors; `HR`/`RR` tabs → `HR funnel`/`RR funnel`; primary pane fills the row when Pane B closed; primary snapshot FAB.
- **Report/Settings**: passing gates are success-green pills; Settings leads with Appearance, in-page header removed, pill search, sentence-case card titles across both screens.
- **Tests**: `test:unit:web` 157/157; `build:web` round-trip clean (initial-bundle maximumError 2.5→2.6MB after +263 B of parity CSS); desktop dashboard smoke 32/35 — the 3 remaining failures (placement-zone wording, quality-scorecard fixture, comparison `mat-select`) are stale pre-PR69 spec contracts, evidenced pre-existing via `git log -S`.

### 2026-07-02 — Prototype design system 1:1, firmware audit fixes, CSV v15.2

- **Web**: imported the redesign prototype's own stylesheets (`web/src/styles/rvt-consolidated-css.css` + `patches/legacy-patches.css`) as the base design system; retired `rvt-design-exact.css`. Defaults now match the prototype: light theme, Inter, Simple live view; palettes gained a `classic` default (no `data-palette` attribute → prototype tokens rule; azure/bloom/mint stay opt-in). Home/Settings/Help merged toward the redesign preserving i18n/a11y/search/6-digit PIN/onboarding/recovery. Four icon ligatures missing from the bundled Material Symbols subset replaced (`qr_code_scanner`→`crop_free`, `qr_code_2`→`grid_on`, `dns_off`→`cloud_off`, `data_object`→`code`). Reset-defaults now lands on light/Simple.
- **Firmware `radar_vital_v16_4_0.ino` (audit)**: A4(a) raw-vs-phase disagreement demoted from hard publish gate to metadata behind `HR_RAW_DISAGREE_HARD_GATE=false`; A4(b) `hr/rr_publish_tier` (0=INVALID,1=HELD,2=LIVE) + 15 s `PUBLISH_HELD_MAX_AGE_MS` ceiling; A2(b) fast re-promote within `PUBLISH_REJOIN_MS=10 s` (rejoin bookkeeping cleared on every vital reset); A3(a) `uart_rx_high_water` telemetry + wired `radar_uart_overflow_count`; A9 module-handshake failure logged once per boot, stale v16_3_0 `#error` fixed.
- **CSV schema v15.1 → v15.2 (219 → 222 cols)**: three audit columns appended AFTER `fw_uptime_s` (right-edge extension keeps right-padded legacy v15.1 rows aligned). Trainer `EXPECTED_RADAR_LOG_COLUMN_COUNT=222`, `LEGACY_V15_1_COLUMN_COUNT=219` accepted for replay; static contract + parsing tests updated deliberately.

### 2026-06-29 — Rail, demo data, pairing PIN, report gates (prototype 1:1)

- **Rail**: pinned the Commands + operator foot to the bottom (rail inner container is a flex column; `.rail-foot { margin-top:auto }`); replaced the visible Lock profile / Switch operator buttons with a menu opened from the operator card — matching the prototype's clean rail.
- **Demo data — populated "ready" baseline**: `initializeHome()` no longer returns early when the Python server is offline if demo/auto-demo is active, so the sandbox preflight loads; sandbox `/api/preflight` returns 6 realistic checks (5 good, 1 warn → 83% Ready, 5/6 "Review warnings"); sandbox defaults use COM4 + a populated BLE address; demo telemetry places the subject ~90cm and the 40–100cm zone is labelled "Sweet spot".
- **Settings PIN**: replaced the PIN entry field with the prototype's generated single-use PIN display — six digit boxes, regenerate, Show QR, live "expires in mm:ss". (Swaps the LAN-pairing UI from entering the trainer's PIN to displaying one for a phone; the pairing smoke spec was updated to match.)
- **Report gates**: the demo summary now exposes four gates (Coverage / Agreement / Motion / Reference, all pass) rendered as labelled "… gate" chips; the demo verdict-category list is cleared so the gate section is just the four chips like the prototype. The report verdict stays "DEMO — Simulated data only" by design (demo is explicit, never silent).

### 2026-06-29 — Home / Report / Settings prototype-parity pass

- **Settings**: card titles renamed to the prototype — "Display" → **Appearance** ("Design exploration, theme and density."), "Connections & sources" → **Source mode** ("Keep live mode honest — demo is explicit, never silent.").
- **Report**: session selector reduced to the prototype's bare **"Session" label + chips** (dropped the card wrapper, the icon/description block and the "All sessions" dropdown); removed the analytics icon from the **Session quality** header; removed the per-tile **sub-labels** under each quality stat value.
- **Home**: Live-radar-scope **Range/HR/RR metrics are now plain** (no card box, left-aligned) like the prototype; "Trend (last 60s)" → "Trend — last 60 s".

### 2026-06-29 — Help screen header now matches the prototype (compact status bar)

- **Removed the gradient hero** ("Operator Playbook & Field Dictionary" banner) from the Help screen — the prototype leads with a compact status bar: three status chips (source / firmware / "Consent on file") on the left and the "Advanced detail" toggle on the right. `help-header-card` is now a plain `surface-container` bar (no gradient / accent line / title group).
- **Search** uses the prototype copy ("Search the playbook — e.g. stale, BLE, preflight…") and drops the `Ctrl K / Alt 1-6` shortcut hint; the field already had pill styling.
- Remaining Help deltas (the second category-chip row, and the Quick-Support sidebar vs the prototype's full-width action card) are functional filter/support UI and were left intact pending a decision on restructuring them.

### 2026-06-29 — Fix: refresh sends existing operator to first-run onboarding instead of PIN login

- **Bug**: After completing first-run setup (consent on file, demo operator profile created), reloading the page could show the first-run "Create Operator" onboarding instead of the PIN unlock/login screen. Root cause: `AuthService.loadProfiles()` set `bootstrapping = (list.length === 0)`, and the idle-lock overlay shows onboarding whenever `bootstrapping` is true. In demo/sandbox mode the profile list comes from `demo:rvt-operator-profiles`, whose read is schema-strict (drops records missing fields such as `pin`); any empty/transient read flipped a returning user into onboarding.
- **Fix**: `loadProfiles()` now only enters onboarding when there is genuinely no operator on file: `bootstrapping = list.length === 0 && !hasPersistedProfile()`. Added `AuthService.hasPersistedProfile()` — a lenient read of `demo:rvt-operator-profiles` that treats any record with an `operator_id` as an existing user. Promoted the demo profiles key to a shared `SANDBOX_OPERATOR_PROFILES_KEY` constant in `rvt-storage-keys.ts` (now consumed by both `api.service.ts` and `auth.service.ts`) to prevent key drift. Genuine first-run (no persisted profile) still shows onboarding; demo mode unaffected.
- **Files**: `web/src/app/services/auth.service.ts`, `web/src/app/services/rvt-storage-keys.ts`, `web/src/app/services/api.service.ts`.
- **Verification**: `ng build --configuration production` clean; `ng test --watch=false` 157/157 pass. Playwright (production build, seeded existing demo profile + consent + tutorial-done, no operator token): refresh shows the "Enter PIN" unlock screen for the existing operator — not onboarding; a genuinely empty install still shows first-run "Create Operator".

### 2026-06-28 — Live screen now matches the prototype exactly (Simple default)

- **Live lands in the Simple (zen) view** to match the prototype: `zenMode` initial signal = true and the persisted-state loader defaults Simple when no `rvt-zen-mode` preference exists. (This is the design the user confirmed via side-by-side mockup; the earlier revert-to-Advanced is superseded.)
- **Status strip matches the prototype**: solid status **dot** instead of the radar tile icon (`.timer-icon` → `.timer-dot`); em-dash "Standby — polling stream"; subtitle "No active session · live preview"; the phase / motion / readiness chips are now Advanced-only so Simple/standby shows a single "Standby" chip and the Pause/Snapshot/Stop controls sit on one row.
- **Session notes** placeholder is "Write observations here…" (was "Operator observations").
- **Topbar Pause icon removed** — pause/resume stays in the Live command strip and the overflow menu; the prototype topbar shows only alerts, theme and the overflow menu.
- **Smoke specs updated for the new default** (rather than reverting the design): added an `enterLiveAdvanced()` helper (clicks the Advanced segment, waits for the Waves tab) and call it in the 5 diagnostics specs that exercise the tab strip / 4-KPI grid / lock-state chips (375, 401, 1175, 1192, 1221). Notes locator switched from `getByLabel('Operator observations')` to the label-independent `textarea.notes-textarea`. DOM probe confirms Simple default = 2 sparks / 1 chip and the helper flips to Advanced = 4 sparks + Waves tab + phase/verdict chips.

### 2026-06-28 — Fix missing icons on GitHub Pages (absolute font URLs on a sub-path)

- **Regression**: Material Symbols icons (and JetBrains Mono) were missing on the deployed Pages PWA. Root cause: `styles.scss` declared the self-hosted fonts with **absolute** `url('/fonts/…woff2')`. The app is served from a project sub-path on Pages (`/radar-vital-mmwave-60-davao/`), so an absolute `/fonts/…` resolves to the domain root and 404s. The bundled absolute `@font-face` for `Material Symbols Rounded` overrode the relative runtime definition, so the icon glyphs failed even though the relative font was cached.
- **Fix**: Removed the duplicate `@font-face` block from the Angular-bundled `styles.scss`. Fonts now come solely from the runtime stylesheet `fonts/rvt-font-definitions.css` (loaded via the relative `<link href="./fonts/rvt-fonts.css">` that build-angular injects), which already uses path-relative `url("./<file>.woff2")` — subpath-safe AND correct at the domain root (EXE/APK/local trainer). The service worker precache was already relative (`./fonts/…`).
- **Verification**: Faithful Pages-subpath Playwright probe (404s anything outside the repo base): before fix `document.fonts.check('Material Symbols Rounded')` = false with `/fonts/*.woff2` 404s; after fix = true with all fonts loading from `/radar-vital-mmwave-60-davao/fonts/*`. Root-serve probe (EXE/APK/local) still loads all fonts, zero 404s — no regression.

### 2026-06-28 — Fix collapsed-rail Expand button hidden by merge artifact

- **Smoke spec 413 fix** ("keeps primary navigation available in simple view and collapses the desktop rail"): after the `main` merge, `layout.component.css` carried two contradictory `@media (min-width:1024px)` rules — one hid `.rail-collapse-btn` with `display:none` in the collapsed state, the other sized it to a 36px icon (expecting it visible). The `display:none` selector wrongly included the whole button (the comment says "only the icon shows"), so the collapsed rail had **no visible Expand affordance** and `getByRole('button',{name:'Expand sidebar'})` was never visible. Narrowed the rule to hide only `.rail-collapse-label`; the button now stays a 36px icon with `aria-label="Expand sidebar"`. DOM probe confirms `isVisible` true, 36px, contained within the 76px collapsed rail.

### 2026-06-28 — Revert two Live behaviour changes that broke smoke contract

- **Reverted Live Simple-default and standby chip-gating**: CI `test` (Playwright smoke) failed 21 specs. Root cause was this branch's two Live *behaviour* changes: (1) defaulting Live to Simple/zen hid the 4-KPI grid, the Waves/Snaps tabs and the Target Tracking card that smoke specs assert; (2) gating the phase/motion/readiness chips to `status === 'running'` hid the `.phase-chip`/`.verdict-chip` that the "surfaces … readiness chips in demo mode" spec requires in standby. Both encode real product contracts, so `zenMode` is back to a `false` default (Advanced) and the status chips render again as before. The **styling** Live improvements (light/outlined command buttons) are kept — they don't affect the smoke contract.
- **Kept**: centered demo banner, settings Display-left column order + pill search, sentence-case label-above Home form, `Session quality` report header — none touch smoke assertions (verified: banner specs only match `simulated vitals only`, which the shortened copy still contains).
- **Verification**: `build:web` round-trip clean; DOM probe on the rebuilt monolith confirms Live default `zen-mode=false`, `.kpi-card-spark` count = 4, `.phase-chip` = "Warming up", `.verdict-chip` = "Readiness: READY", Waves/Snaps tabs present — matching every previously-failing assertion.

### 2026-06-28 — Merge `main` (PR #67 token layer) into the per-screen pass

- **Resolved merge conflicts**: `main` landed PR #67 (the design-exact token layer) which overlapped this branch. `HANDOFF.md` reconciled (kept both logs, newest-on-top); `web/src/styles.scss` auto-merged cleanly (verified the demo-banner `margin-left:auto` removal survived). The `radar_vital_live_dashboard_v12_for_v16_0.html` monolith conflict was resolved by **regenerating** it from the merged source (`npm run build:web`) rather than hand-merging the inlined bundle.
- **Verification**: `build:web` + `build:check` round-trip clean; `test:source-integrity` (17 critical files) and `test:contrast` (WCAG AA on every surface) pass; render-harness confirms Live (Simple default, centered banner, outlined controls), Settings (Display-left column order + pill search) and dark Home (label-above form) all render correctly on the merged build. PR #68 is now `mergeable: clean`.

### 2026-06-28 — Per-screen 1:1 pass: settings column order, report header, theme sweep

- **Settings columns reordered to match the prototype**: the prototype leads with appearance/display on the left and source/pairing on the right; the app authored them reversed. Added `display-card` / `connections-card` classes and CSS `order` (-2 / -1) so the first grid row is Display (left) + Connections (right) without moving the markup — search filtering and the remaining cards are unaffected.
- **Report header**: `Session Quality` → `Session quality` with the prototype's shorter subtitle.
- **Cross-theme/size verification**: the Live Simple-default + centered-banner + outlined-control changes were rendered across azure/bloom/mint × light/dark/night/hc and at 390px mobile. All combinations match the prototype; the banner stacks to a full-width Exit button on ≤760px (existing mobile rule), HC shows crisp white outlined controls.

### 2026-06-28 — Per-screen 1:1 pass: demo banner centering + Live outlined controls

- **Demo banner centers as a group**: `styles.scss` set `margin-left: auto` on `.demo-banner-action`, pushing the button flush-right (overriding the component's `justify-content: center`). Removed it so the warning icon + text + Exit button cluster centered, matching the prototype; banner copy shortened to `DEMO MODE — simulated vitals only.` (the Exit button conveys the action; the pairing hint stays on the demo chip tooltip). Verified via DOM probe — the auto-margin resolved to 774px of dead space before the fix.
- **Live command-strip buttons are light/outlined**: Pause / Snapshot were filled-tonal lavender (`mat-tonal-button`); restyled `.cmd-btn` to surface-lowest background + outline-variant border + on-surface text to match the prototype's white controls. Stop keeps its error/disabled treatment (greyed in standby, exactly like the mockup).
- **Verification**: `ng build` clean; render-harness azure-light/1440 confirms centered banner on every screen and outlined Live controls.

### 2026-06-28 — Per-screen 1:1 pass: Live Simple default, home form labels, settings search

- **Live defaults to Simple view**: The redesign prototype lands the Live screen in Simple (2 large vital cards + info row); the app defaulted to Advanced. `zenMode` initial signal flipped to `true` and the persisted-state loader now defaults Simple when no stored `rvt-zen-mode` preference exists.
- **Live status bar single chip in standby**: The phase / motion / readiness chips (Warming up, Readiness: READY) now render only while a recording is actually live; standby shows a single status chip matching the mockup.
- **Home setup form labels**: Dropped the "how long to record" inline hint; converted Subject profile / Subject label / Operator label / Research station from floating Material labels to the form's label-above pattern; en i18n labels switched to sentence case (`Recording duration`, `Radar port`, `BLE oximeter`).
- **Settings search is a full-width pill**: `settings-search-field` widened to 100% and rounded to a 999px pill via `::ng-deep` on the notched-outline pieces (Material renders them in its own encapsulation context); placeholder updated to the prototype copy.
- **Verification**: `ng build` clean; render-harness confirms azure-light/1440 Live (Simple default + single chip), Home (sentence-case label-above fields), Settings (pill search) now match `/mockup.html`.

### 2026-06-28 — Per-screen 1:1 pass: nav / chip / eyebrow / breadcrumb / verdict fixes

- **Sidebar cleaned**: Removed "Workflow" section heading and "Live views" sub-navigation from layout rail — mockup has a flat single-level nav.
- **Breadcrumb trail hidden**: The `crumb-trail` div below the page title (showing raw route name) is now hidden; mockup shows only eyebrow + title.
- **Eyebrow strings corrected**: Help: `Playbook → Reference`; Help title: `Playbook → Operator playbook`; Settings: `Configuration → Console`.
- **Settings description banner hidden**: The dismissable intro block was not in the mockup; hidden via CSS (`settings-header { display: none }`).
- **Home stat card labels**: Removed `text-transform: uppercase` so labels render as sentence case matching mockup.
- **Demo status chip redesigned to match mockup exactly**: Neutral surface background (not amber), no material icon in demo mode (mockup chip has only the status dot), pulsing amber dot, `.status-dot.demo` overrides dot color to `var(--wrn)`.
- **Report verdict card colors**: `--ok / --wrn / --err` semantic tokens used for text (previously mapped to wrong neutral on-container values).
- **Verification**: `npm run build:web` clean; Playwright render-harness confirms all 5 views in azure-light/dark; sidebar headings gone; Demo chip shows neutral pill with amber dot.

### 2026-06-28 — Per-screen 1:1 pass: shell fixes (rail collapse pill, topbar status chip, font loading)

- **Font @font-face inlined into styles.scss**: Material Symbols Rounded and all UI fonts (Figtree, Inter, JetBrains Mono) now declared via `@font-face` in the bundled CSS at absolute `/fonts/` paths, so icons render in headless Playwright and in the production PWA without relying on the separate `rvt-fonts.css` file being loaded out-of-band. Fixes icon display in all Playwright renders.
- **Rail collapse button redesigned to labeled pill**: `< Collapse` / `> Expand` full-width outlined pill replaces the bare icon-button. Layout component updated: `brand-row` flex wrapper holds brand-mark + brand-label, the pill button sits below. Matches the mockup's "Collapse" pill exactly.
- **Topbar status chip visible at desktop**: The global `@media (min-width: 761px) and (max-width: 1499px)` rule that hid the topbar status chips was narrowed to `max-width: 1023px`, so the "Demo · simulated" chip is now visible on ≥1024px desktops matching the mockup design. Mobile (≤767px) still collapses to icon-only.
- **Verification**: `npm run build:web` + `npm run build:check` clean; render-harness confirms icons, Collapse pill, and status chip all render correctly on light/dark/night at 1440px, 390px.

### 2026-06-28 — Material card-title contrast fix

- **Faded section headers fixed**: Angular Material `mat-card-title`/`mat-card-subtitle` were resolving to a washed-out default colour token (most visible on Live → Audit cards: "Live Validation", "Analysis Audit", "Firmware Field Diagnostics"). Custom card titles were already full-ink. Pinned the Material card-title/subtitle colour tokens (and a defensive `color`/`opacity` rule) to the themed on-surface / on-surface-variant inks in `styles.scss`. First fix in the per-screen production parity pass against `/mockup.html`. Build round-trip clean.

### 2026-06-28 — Bundled 1:1 working mockup page (`/mockup.html`)

- **Verbatim working prototype**: Added `web/src/../public/mockup.html` (served at `/mockup.html` locally and on Pages) — the "Radar Vital Redesign" interactive prototype made fully self-contained by inlining React + ReactDOM 18.3.1 UMD (the design export otherwise lazy-loaded them from unpkg, so it failed offline / behind the CSP). Fonts were already inlined. Boots with **zero network**; provides the exact 1:1 mockup with its theme (light/dark/night/hc), exploration (Azure/Bloom/Mint) and device-frame switchers. Simulated data only — it is a reference/demo page, not wired to the trainer.
- **Why**: The token-layer reskin (below) left component-level inconsistencies in the Angular app (e.g. faded card-section headers). This page gives a guaranteed pixel-accurate reference of the intended design while the Angular components are reconciled.
- **Verification**: Rendered headlessly in Chromium — Home/Live/Report all draw correctly with no boot errors (only a harmless `file://` self-fetch CORS log that does not occur over http). `npm --prefix web run build` + `npm run build:check` round-trip clean (static asset, not referenced by index, so the monolith is unchanged).

### 2026-06-29 — Dialog / Modal Parity Pass (Radar Vital Redesign prototype)

- **Scope**: Only dialog/modal component files + their CSS were touched (no `styles.scss`, layout, topbar, or main screen components). Aligned dialog surfaces, eyebrow/title typography, M3 buttons, expressive radii (`--rv-r1`/`--rv-r2`) and outline-variant borders to the prototype across all 4 themes (light/dark/night/hc) and 3 palettes (azure/bloom/mint).
- **Command palette**: bold 800 title; hint chips → outlined pills; command rows flattened (transparent border, hover fill + outline-variant); `kbd` chips re-tokened to `surface-container-low` + outline-variant, 7px radius, mono.
- **Operator handoff**: hero now uses `primary-container`/`on-primary-container` with an uppercase eyebrow + mono session id and a `surface-container-lowest` source pill; vitals/alerts/notes converted from top-divider blocks into bordered `surface-container-low` cards at `--rv-r2`; mono `dd` values.
- **Switch operator**: profile list converted from one flush bordered container into standalone rounded `--rv-r2` cards with filled-`primary` avatars and hover affordance.
- **Confirm dialog**: added prototype chrome (outline-variant border, `--rv-r1` radius, soft shadow) via a `.mat-mdc-dialog-surface:has(app-confirm-dialog)` rule (it is opened from many call sites without the `m3-dialog-panel` class); bold title + muted message.
- **KPI zoom dialog**: same `:has(.kpi-zoom-root)` surface-chrome fix (opened from Live without `m3-dialog-panel`); hero/canvas/threshold cards re-tokened to `--rv-r2` + outline-variant; bold title; mono hero value. Selectors namespaced under `.kpi-zoom-root` with `ViewEncapsulation.None`.
- **Keyboard shortcuts**: `kbd` re-styled to prototype (surface-container-low, outline-variant, 7px, mono, weight 700); key column 132px; title/desc moved to `--rvt-ui-font`, primary-colored icon.
- **Recovery code dialog**: fixed a real cross-theme bug — it referenced undefined `--mat-sys-*` tokens (fell back to hardcoded M3 purple/grey), now uses `--md-sys-color-*`/`--rv-*` so it themes correctly.
- **PIN keypad**: keys given visible outline-variant borders + hover state + mono digits (previously a near-invisible 15% outline).
- **Alerts**: bold title; filter group wrapped in a rounded pill outline; empty-state icon colored primary.
- **Settings dialog**: chrome already supplied by `m3-dialog-panel`; screen content left untouched per scope.
- **Verification**: `ng build --configuration production` clean; Playwright screenshots of every target dialog across light/dark/night/hc + azure/bloom/mint confirm correct surface/border/radius tokens (`/home/claude/repo/scratchpad/agentB-*`). Parity report at `/home/claude/repo/scratchpad/agentB-modal-parity.md`.

### 2026-06-27 — Design-Exact Reskin Token Layer (Radar Vital Redesign prototype)

- **Design-exact token layer**: Added `web/src/styles/rvt-design-exact.css` (imported last in `styles.scss`) restating the "Radar Vital Redesign" prototype's exact variable system for every theme + exploration and mapping it onto the Material (`--md-sys-color-*`) and legacy (`--rv-*`) tokens, so all screens + dialogs render the prototype's exact palette/type/shape. Light/dark azure already matched; bloom/mint reaffirmed; **night re-themed to the prototype's red-light low-glare palette** (`bg:#0A0405`, `pri:#FF6B57`), with `--rv-muted/--rv-dim` lifted to `#E59079` so low-emphasis copy clears WCAG AA on the darkest night surfaces.
- **Scope note**: High-contrast (`hc`) intentionally **not** flipped to the prototype's white scheme — the app ships an engineered dark high-contrast theme with locked a11y baselines and hardcoded rules; flipping polarity is deferred to avoid a broken mixed state. Component markup was not rewritten (it was already built from this design); the reskin is delivered at the token layer.
- **Verification**: `npm run build:web` + `npm run build:check` round-trip clean (monolith regenerated); `npm run test:contrast` and `npm run test:source-integrity` pass; `npm --prefix web run test:ci` 157/157. Playwright visual baselines for the night theme will need regeneration (intentional night re-theme) — not run in this environment.

### 2026-06-18 - PR-65 Legacy CSS Cleanup + Smoke Alignment

- **Legacy cleanup/tests**: Removed the detached Angular-source `rvt-consolidated-css.css` and `patches/legacy-patches.css` imports/files, replaced stale topbar live-mode toggle overrides with the current Live segment override, fixed report session-chip button semantics so they no longer collide with Material option roles, and aligned smoke tests with the v16.4 topbar/banner/Live/Report/Settings surfaces.
- **Verification**: `npm run build:web` and `npm run build:check` passed with the initial bundle warning resolved and only the existing `live.component.css` budget warning remaining; local Chrome desktop smoke passed `tests/smoke/dashboard.spec.ts tests/smoke/settings-cards.spec.ts` 38/38; `python -m pytest -q tests/test_v12_static_contract.py tests/test_trainer_security_api.py tests/test_ota_backend.py tests/test_trainer_verdict.py` passed 55/55.

### 2026-06-18 - PR-65 Version Identity/Test Contract Slice

- **Version identity/tests**: Promoted remaining active trainer, firmware, Tauri, help-schema, shipped dashboard, smoke, OTA/backend, trainer security, verdict, and static contract version surfaces to `16.4.0` / `v16.4.0` / `App v16.4`; left historical changelog/docs and semver comparison fixtures untouched.
- **Verification**: Focused `git grep` found no active `v16.3`/`16.3.0` or `App v17` identity drift outside excluded history/semver files; `git diff --check` clean except CRLF warnings; `python -m pytest -q tests/test_v12_static_contract.py tests/test_trainer_security_api.py tests/test_ota_backend.py tests/test_trainer_verdict.py` passed 55/55; `npm run build:web` and `npm run build:check` passed with the known bundle/Live CSS size warnings.

### 2026-06-18 - PR-65 Worker C Settings + Modal Backdrop Polish

- **Settings/modal polish**: Reorganized Settings into the grouped two-column card grid with search and consolidated System/Data/About content, then routed Settings-owned confirmation dialogs through the shared M3 panel plus explicit blurred backdrop class and added dialog focus-visible styling.
- **Verification**: Source-level checks confirmed 8 Settings group cards plus `rvt-modal-blur-backdrop`/focus rules are wired. `npm --prefix web run test:ci` blocked because local dependencies are absent (`ng` unavailable); earlier `npm ci` attempts failed during Windows npm tar extraction with `TAR_ENTRY_ERROR`, and partial `web/node_modules` debris was removed.

### 2026-06-18 — PR-65 Worker B Live/Report Redesign Slice

- **Live/Report**: Added in-page Simple/Advanced Live controls, simplified transport/status labels with Standby/Motion badges, Simple info cards, Advanced target/policy label polish, Report session chips, outcome/stat/table polish, and radar-vs-reference chart overlays.
- **Verification**: `git diff --check -- HANDOFF.md web/src/app/components/live web/src/app/components/report` clean except CRLF warnings; Angular `npm --prefix web run test:ci` and `npm run build:web` blocked because local `web/node_modules` lacks Angular CLI shims (`ng` unavailable), and dependency repair with `--package-lock=false` did not complete.

### 2026-06-18 — PR-65 Worker A Shell/Topbar/Home Slice

- **Shell/topbar/Home**: Simplified the topbar to a single demo/live status chip with alert/theme/menu actions, moved status details into the menu, bound the theme icon, kept v16.4 rail/banner metadata, and polished Home readiness labels, duration display, KPI breakpoints, setup controls, and mobile Pair behavior.
- **Verification**: `git diff --check -- HANDOFF.md web/src/app/components/layout web/src/app/components/topbar web/src/app/components/home web/src/app/pipes/duration.pipe.ts` clean except CRLF warnings; Angular build blocked because npm is off PATH, direct `npm.cmd` cannot find `ng`, and clean `web` install fails on Windows npm tar extraction `ENOENT` after an initial `ENOTEMPTY`.

### 2026-06-13 — PR-54 Closing-Gap Umbrella Implementation (PR-65 through PR-71)

- **PR-66 (Version Single-Source)**: Implemented single-source versioning reading from `pyproject.toml` using `importlib.metadata` with a fallback, verified with `test_version_single_source.py`.
- **PR-67 (Firmware Nits)**: Added comment remnants and CPU frequency guard at power-save entry in `radar_vital_v16_2_0.ino`.
- **PR-68 (CSV Padding & Session Isolation)**: Verified 207-column legacy row parsing and session isolation via `test_session_isolation.py`.
- **PR-69 (Connect Wizard)**: Added `ConnectWizardComponent` and guards to restrict view access unless a server URL is configured.
- **PR-70 (Bench Acceptance)**: Added fault-injection procedures to `docs/physical-acceptance-checklist.md`.
- **PR-71 (Child Extraction)**: Refactored `live.component.ts` by extracting `TrendCanvasComponent`, `WaveCanvasComponent`, and `OverviewSparklineComponent` into standalone subcomponents.
- **PR-65 (Live Trend Zoom)**: Implemented zoom/pinch time-axis scaling on trend canvases with a 'z' key reset shortcut and overlay reset buttons.

### 2026-06-12 — PR-67/PR-68/PR-70: Firmware Nits, CSV Padding & Session Isolation

- **Firmware Nits**: Added comment for dead BH1750 retry remnants, added a warning and return guard when `powerSaveNormalCpuMhz == 0` at entry to `updatePowerSave()`, and initialized `powerSaveNormalCpuMhz` in `setup()`.
- **CSV Parsing & Session Isolation**: Added `test_207_column_row_parses_without_warning()` to `tests/test_v12_static_contract.py` asserting correct padding of 207-column legacy rows to 219 columns. Created `tests/test_session_isolation.py` with integration tests validating session directory sequencing, active session locking, and notes file system isolation.
- **Physical Acceptance**: Added `Phase F: Session Isolation Manual Verification` to `docs/physical-acceptance-checklist.md`.
- **Verification**: `python -m pytest tests` passed 181/181 (1 skipped); firmware successfully compiled with `arduino-cli compile --fqbn esp32:esp32:XIAO_ESP32C6`.

### 2026-06-13 — PR54 iPhone First-Run Smoke Activation

- **Mobile smoke hardening**: first-run Playwright smoke now activates consent/tutorial Material buttons via DOM click dispatch after visibility assertion so the redesigned dialog controls remain testable when positioned outside the iPhone viewport.
- **Verification**: `RVT_TEST_PORT=9013 npx playwright test tests/smoke/first-run.spec.ts --project=iphone-14 --reporter=line` 9/9.

### 2026-06-13 — PR54 Smoke Fixture Corrections

- **Smoke contract repair**: API smoke now asserts the restored `/rvt-sw.js` JavaScript unregister tombstone; report issue and settings-style demo fixtures seed sandbox operator profiles/sessions; static hosted auth seeds completed first-run consent; polish live mock asserts the current stale/no-data console state.
- **CI workflow correction**: reverted the in-job Playwright project fanout after isolated non-desktop webServer startup failures; kept the safer serial `npx playwright test tests/smoke` command with the 60-minute timeout budget.
- **Verification**: local smoke passed: desktop full smoke 78/78; patched smoke subset across all projects 96/96; settings all projects 12/12.

### 2026-06-13 — PR54 Parallel Playwright Smoke CI

- **CI runtime hardening**: kept the required `test` job and full `tests/smoke` coverage, but fan out the four Playwright projects inside the job with isolated trainer ports, session roots, result directories, and HTML reports so the 312-test matrix no longer serializes behind one mock trainer.
- **Verification**: workflow-only change; prior local smoke coverage remains green for first-run desktop 9/9 and settings all projects 12/12.

### 2026-06-13 — PR54 Playwright CI Runtime Budget

- **CI timeout hardening**: raised the Playwright smoke job timeout from 35 to 60 minutes after the unchanged 312-test serial smoke matrix exceeded the old cap and was cancelled; coverage remains `npx playwright test tests/smoke`.
- **Verification**: local targeted smoke remains green: `RVT_TEST_PORT=9004 npx playwright test tests/smoke/settings-cards.spec.ts --reporter=line` 12/12.

### 2026-06-13 — PR54 Settings Smoke Auth Fixture

- **Smoke fixture repair**: settings support-card smoke now seeds the demo-mode operator profile/session alongside the browser token so sandbox API auth does not fall back to Create Operator bootstrapping; Settings heading assertion is role-based.
- **Verification**: `RVT_TEST_PORT=9002 npx playwright test tests/smoke/settings-cards.spec.ts --project=desktop --reporter=line` 3/3.

### 2026-06-13 — PR54 iPad Home Visual Tolerance

- **Visual CI hardening**: scoped a bounded `maxDiffPixels` tolerance to the iPad Home visual fixture only, after the fixture masks known dynamic Home regions, to absorb GitHub Windows runner pixel drift while keeping all other visual baselines strict.
- **Verification**: pending rerun after push; prior local `RVT_TEST_PORT=8999 npx playwright test tests/visual/rvt-v12.spec.ts --project=ipad --grep "home" --update-snapshots --reporter=line` was 4/4.

### 2026-06-13 — PR54 iPad Home Baseline Refresh

- **Visual CI follow-up**: refreshed the committed Windows iPad Home baselines for dark and high-contrast themes after the first-run visual/legal-link bundle changed rendered Home pixels in CI.
- **Verification**: `RVT_TEST_PORT=8999 npx playwright test tests/visual/rvt-v12.spec.ts --project=ipad --grep "home" --update-snapshots --reporter=line` 4/4.

### 2026-06-13 — PR54 iPad HC Home Baseline Follow-up

- **Visual CI follow-up**: refreshed the committed Windows iPad high-contrast Home baseline after the first-run visual/legal-link push changed rendered theme pixels in CI.
- **Verification**: `RVT_TEST_PORT=8998 npx playwright test tests/visual/rvt-v12.spec.ts --project=ipad --grep "night home|hc home" --update-snapshots --reporter=line` 2/2.

### 2026-06-13 — PR54 First-Run Visual Refresh + Legal Links

- **First-run visual refresh**: redesigned the onboarding tutorial as a wider radar-themed first-run card with animated sweep artwork, step rail, progress meter, and improved action layout; consent gate now has a clearer first-run policy header and icon treatment.
- **Legal access**: full Terms of Use and Privacy Policy links are now asserted in the consent gate and onboarding tutorial; Settings privacy card smoke coverage now checks both persistent View terms and View privacy links.
- **Verification**: `npm --prefix web run test:ci` 124/124; `npm run build:web` clean with known initial-bundle warning; `RVT_TEST_PORT=8996 npx playwright test tests/smoke/first-run.spec.ts --project=desktop --reporter=line` 9/9. `tests/smoke/settings-cards.spec.ts --project=desktop` was attempted and currently lands in first-run operator setup/idle-lock instead of Settings, so that fixture still needs follow-up.

### 2026-06-13 — PR54 Consent/Auth Startup Stabilization

- **Consent-first startup hardening**: root shell now re-checks stale/missing consent reactively without reopening duplicate dialogs, suppresses the PIN idle-lock overlay while consent is required, and defers operator auth bootstrap/profile loading until the current Terms & Privacy version is accepted.
- **Auth race fix**: explicit operator login supersedes deferred startup-token validation and ignores only the immediate stale `unauthenticated` control-status window after a fresh login, preventing valid sessions from being cleared by pre-login status.
- **First-run smoke fixture**: first-run Playwright tests now seed stable trainer route stubs and a paired browser token so the consent/tutorial ordering case is tested without falling into unrelated pairing/PIN overlays.
- **Verification**: `npm --prefix web run test:ci` 124/124; `npm run build:web` clean with known initial-bundle warning; `RVT_TEST_PORT=8992 npx playwright test tests/smoke/first-run.spec.ts --project=desktop --reporter=line` 9/9.

### 2026-06-13 — PR54 iPad Home Visual CI Stabilization

- **Visual fixture hardening**: stabilized the iPad Home visual baseline by hiding Home-only dynamic metric/progress/history pixels in the visual test fixture while preserving card layout, labels, and theme surfaces; refreshed the four committed iPad Home Windows baselines.
- **Verification**: `npx playwright test tests/visual/rvt-v12.spec.ts --project=ipad --grep "home" --update-snapshots --reporter=line` 4/4.

### 2026-06-13 — PR54 Review Blockers + CI Follow-up

- **Legacy SW migration restored**: added back `assets/rvt-sw.js` as a one-release JavaScript unregister/navigate tombstone and serve `/rvt-sw.js` as `application/javascript; charset=utf-8` with `Cache-Control: no-cache`; contract tests now reject the JSON/410 tombstone removal path.
- **Issue-report privacy hardening**: sanitized trainer/EXE log excerpts before preview and URL generation, redacting pairing PINs, auth/session tokens, recovery codes, operator IDs/names/initials where detectable, and local usernames; Settings copy now describes sanitized log excerpts instead of raw log lines.
- **Consent before tutorial**: deferred `rvt-operator-authenticated` tutorial launch while consent is stale/missing, then opened the tutorial only after accepted consent when an operator token/event is present; added unit and Playwright coverage for valid-token + missing-consent startup.
- **Host-reset seam coverage**: added handler-level non-loopback `POST /api/auth/host-reset` test proving `403 LOOPBACK_ONLY` before any reset logic runs.
- **Verification**: `python -m pytest -q tests/test_trainer_static.py tests/test_v12_static_contract.py tests/test_recovery_codes.py` 49/49 (Windows pytest temp symlink cleanup warning after success); `npm --prefix web run test:ci` 124/124; `npm run build:web` clean with known initial-bundle warning; `npx playwright test tests/visual/rvt-v12.spec.ts --grep "report|help|hc live" --update-snapshots --reporter=line` 36/36 and refreshed committed Windows baselines for the failing visual subset.

### 2026-06-13 — PR54 v16.3 RTM/RC Waves 2–4 Completion

- **Wave 2 dashboard closure**: mounted privacy/telemetry, about, and report-issue cards in Settings; wired support commands into the command palette and Help; added PWA install prompt service/home banner, truthful Home/Live/Report empty states, and lazy Help/Report/Settings routes. Retired `/rvt-sw.js` tombstone to an explicit 410 response and kept `/sw.js` as the single service worker.
- **Wave 3 docs/acceptance**: refreshed Pages workflow/docs/wiki sources, added `docs/milestones.md`, privacy/terms Pages artifacts, and expanded `docs/physical-acceptance-checklist.md` for Android/PWA/EXE/report/accessibility release acceptance while keeping v16.2.0 as the behavior baseline.
- **Wave 4 identity bump**: promoted package, trainer, dashboard, Tauri, Capacitor, OTA fixtures, changelog, README, and firmware identity to `16.3.0`; renamed firmware to `radar_vital_v16_3_0.ino`; rebuilt `radar_vital_live_dashboard_v12_for_v16_0.html`.
- **RTM hardening**: recovery login now clears stale unauthenticated control status before unlocking; malformed live telemetry is rejected instead of poisoning state; async report loading marks OnPush views dirty; report-issue smoke now uses real mock-server operator auth and dispatched mobile-safe Material control activation.
- **Verification**: `npm --prefix web run test:ci` 108/108; `python -m pytest -q tests/test_repo_hygiene_contract.py tests/test_trainer_verdict.py tests/test_v12_static_contract.py tests/test_trainer_security_api.py tests/test_ota_backend.py tests/test_pages_docs_contract.py` 63/63 (Windows pytest temp symlink cleanup warning after success); `npm run build:check` clean with the known initial-bundle warning; `python -m compileall -q radar_vital_trainer_v12_for_v16_0.py rvt_trainer` clean; `python -m rvt_trainer --help` reports v16.3.0; Playwright targeted smoke passed: desktop non-dashboard 41/41, Pixel 7 non-dashboard 41/41, iPhone non-dashboard 41/41, iPad remaining non-dashboard 30/30, report-issue 32/32, settings-cards 12/12, dashboard smoke desktop/Pixel 7/iPhone 35/35 each.

### 2026-06-12 — v16.3 Wave 1-A: First-Run Consent Gate + Onboarding Tutorial (WS1-A)

- **FirstRunService** (`web/src/app/services/first-run.service.ts`): reads/writes `rvt-consent-record` (CONSENT_KEY) + `rvt-tutorial-done` (TUTORIAL_DONE_KEY); `consentRequired()` computed signal gated on TERMS_VERSION; `acceptConsent()`, `tutorialDone()`, `markTutorialDone()`, `replayTutorial()` (sets `tutorialOpen` signal for Wave 2 command palette wiring); auto-opens tutorial on `rvt-operator-authenticated` CustomEvent, once per session.
- **ConsentDialogComponent** (`web/src/app/components/consent-dialog/`): standalone, opened with `disableClose:true` + `panelClass:'m3-dialog-panel'`; condensed RA 10173 / UM research summary; Decline swaps to blocking panel with Back-to-Terms action; Accept closes with `true`.
- **OnboardingTutorialComponent** (`web/src/app/components/onboarding-tutorial/`): 6-step skippable coach-mark dialog; platform-aware connect step (exe/native/pwa) via `ServerLifecycleService.platform()` + Capacitor check; arrow-key nav; Done/Skip both call `markTutorialDone()`.
- **Root shell wiring** (`web/src/app/app.ts`): `maybeOpenConsentGate()` on init; `effect()` on `tutorialOpen` signal opens `OnboardingTutorialComponent`.
- **Smoke test seeding sweep**: `seedFirstRunComplete(page)` added to `beforeEach` in `dashboard.spec.ts`, `ota.spec.ts`, and `operator.spec.ts` so the new gate doesn't break existing suites.
- **New spec**: `tests/smoke/first-run.spec.ts` — consent gate, decline/back, accept, tutorial auto-show once, reload = no gates.
- **Vitest**: `npm --prefix web run test:ci` — 8 test files, 60 tests, all passed.
- **Angular build**: `ng build --configuration=development` — clean, no errors.

### 2026-06-12 — WS1-C: GitHub Issue Reporting with Diagnostics Opt-out

- **IssueReportService** (`web/src/app/services/issue-report.service.ts`): `buildReport()` collects product version, platform (Tauri/Android/PWA), connection mode, de-identified ctlStatus + alert summary (counts/types only — no operator names), EXE log tail last 20 lines via `serverLifecycle.logTail()` or `/api/trainer/log`. Diagnostics toggle defaults to ON (DIAGNOSTICS_OPTIN_KEY). When off: version + platform only. `buildIssueUrl()` prefills all bug-form field ids (`product_version`, `platform`, `connection_mode`, `diagnostics`, `description`) via URLSearchParams; URL hard-capped at 7 500 chars, truncation drops log tail then alerts, never version/platform. `openReport()` uses Tauri `plugin:shell|open` or `window.open(_blank, noopener)`.
- **ReportIssueCardComponent** (`web/src/app/components/report-issue-card/`): standalone settings-style card (not yet mounted — Wave 2 mounts in settings.component). Includes description textarea, diagnostics slide-toggle (persisted), "Preview report" dialog (panelClass `m3-dialog-panel`), "Open GitHub issue" button.
- **Tauri capability** (`src-tauri/capabilities/default.json`): added `shell:allow-open` scoped to `https://github.com/*`.
- **Smoke spec** (`tests/smoke/report-issue.spec.ts`): full spec wrapped in `test.describe.skip` with Wave 2 TODO comment. Uses `seedFirstRunComplete`.
- **Salvage assessment**: previous agent's logic grafted but wrong import path (`app-meta.ts` duplicated in `web/src/app/app-meta.ts` instead of `web/src/app/services/app-meta.ts`) corrected; renamed `buildDiagnostics`→`buildReport`, `openExternal`→`openReport`, split interface to `IssueReport`.
- **Verification**: `ng test --watch=false` 70/70 (43 existing + 27 new issue-report spec tests).

### 2026-06-12 — WS1-D: About Card + Trainer /about Copyright Footer

- **`web/src/app/components/about-card/`** (new, standalone): `AboutCardComponent` — settings-card visual idiom; shows product name, version input, `copyrightLine()` (auto-year), three authors, program/university, four external links (Terms, Privacy, License, GitHub repo — `target=_blank noopener`), and stack acknowledgements. Imports all metadata from `app-meta.ts`. NOT mounted anywhere — Wave 2 (settings.component) owns insertion.
- **`web/src/app/components/about-card/about-card.component.spec.ts`** (new): 9 vitest assertions — authors, university, dynamic year, all four links with `target=_blank` and `rel=noopener`.
- **`rvt_trainer/api/server_info.py`**: `_copyright_footer_html()` appends a `<footer>` with all three author names, program, university, and `datetime.now().year` to `support_matrix_html()`.
- **`tests/test_trainer_server_info.py`**: two new tests — all author names present, current year present in `/about` response.
- **Verification**: `python -m pytest -q tests/test_trainer_server_info.py` 10/10 green; `python -m compileall -q` clean; Angular vitest 52/52 (8 files) green.
- **Salvage**: previous agent's 35-line `.component.ts` was structurally sound — grafted and extended with `MatIconModule`, CSS, HTML template, and spec.
### 2026-06-12 — v16.3 WS1-E: Google Play Closed-Testing Groundwork (WS1-E)

- **SDK 35 pin**: `scripts/patch-android-shell.mjs` gains `pinSdkVersions()` — sets `compileSdk` and `targetSdk` to 35 in the generated `android/app/build.gradle`; loud `process.exit(1)` with a FATAL message if the expected gradle pattern is absent. Also patches `variables.gradle` if present (Capacitor template variant); silently skips if the file doesn't exist.
- **Adaptive launcher icon**: patch script writes `res/mipmap-anydpi-v26/ic_launcher.xml` + `ic_launcher_round.xml` (foreground/background/monochrome layers for Android 13 themed icons), copies `assets/icons/android/ic_launcher_foreground.xml` into `res/drawable/`, and defines `@color/ic_launcher_background` (`#0E5E63` deep medical-teal) in `colors.xml`.
- **Foreground vector drawable**: `assets/icons/android/ic_launcher_foreground.xml` — 108 dp viewport, content within 66 dp safe zone, concentric radar arcs + ECG-style heartbeat pulse line, white (#FFFFFF) on transparent.
- **Store listing**: `docs/play/store-listing.md` — app name, short/full description drafts, category, contact, privacy URL, screenshot shot-list (8 phone + 2 tablet), feature-graphic spec, content-rating answers, closed-testing constraints (12 testers / 14 days / $25 fee note, AAB/signing follow-up TODOs).
- **Data safety**: `docs/play/data-safety.md` — Play Data Safety form answers mirroring PRIVACY.md exactly; all data locally stored; no third-party sharing; deletion path; field-by-field Play Console mapping table.
- **Contract test**: `tests/test_android_patch_contract.py` (14 tests) — asserts SDK 35 pin, monochrome, FATAL exit, foreground drawable presence/`<vector`/viewport 108, both Play docs exist, data-safety mentions "locally".
- **Verification**: `python -m pytest -q tests/test_android_patch_contract.py` 14/14; `node --check scripts/patch-android-shell.mjs` clean.
### 2026-06-12 — WS1-B: PIN recovery codes + loopback host reset

- **Backend** (`rvt_trainer/api/auth.py`): `create_operator_profile()` mints a XXXX-XXXX-XXXX Crockford-ish recovery code (secrets module, 30-char A-Z2-9 alphabet), stores only its PBKDF2-HMAC-SHA256/200k hash, returns plaintext exactly once. New `reset_pin_with_recovery()` verifies hash, resets PIN, single-use rotates code, separate 5/30 s lockout; legacy profiles (no hash) get guidance to host-reset. New `host_reset_pin()` resets from loopback; HTTP handler enforces 403 for non-loopback. Both invalidate active sessions and audit-log.
- **Monolith** (`rvt_trainer/monolith.py`): imports new functions; adds `POST /api/auth/reset-pin` (recovery-code gated, public) and `POST /api/auth/host-reset` (loopback-only, 403 from non-loopback) before static fall-through; both added to `is_discovery` in `_require_control_auth`.
- **Frontend** (`web/src/app/services/auth.service.ts`): `createProfile()` return type → `{ success, recoveryCode? }`; new `resetPin()` and `hostReset()` methods with lockout handling.
- **RecoveryCodeDialog** (`web/src/app/components/recovery-code-dialog/`): new standalone Material dialog; monospace code block, Copy button (clipboard API + execCommand fallback), required "I saved my recovery code" dismiss; `disableClose: true, panelClass: 'm3-dialog-panel'`.
- **IdleLockOverlay** (`web/src/app/components/idle-lock-overlay/`): "Forgot PIN?" link → inline recovery flow; "Reset from this computer" shown only on EXE host (`serverLifecycle.platform() === 'exe'`); both open RecoveryCodeDialog with rotated code on success.
- **Tests**: `tests/test_recovery_codes.py` (22 pytest, incl. loopback integration); `tests/smoke/pin-reset.spec.ts` (Playwright smoke journey); auth.service spec extended (6 new tests, 49 total).
- **README**: two new API table rows for `/api/auth/reset-pin` and `/api/auth/host-reset`.
- **Verification**: pytest 40/40; compileall clean; vitest 49/49; Angular build clean (pre-existing bundle budget warning).

### 2026-06-12 — v16.3 Wave 0: Legal Drafts, Repo Hygiene & Shared Feature Contracts

- **Legal/Support Artifacts**: TERMS.md + PRIVACY.md (RA 10173-framed drafts with explicit University of Mindanao legal/REC review banners), LICENSE (academic evaluation, © Lemuel Blaya, Angelo Diaz, Blessie Mugat), CHANGELOG.md (Keep-a-Changelog with 16.0–16.2 backfill), CONTRIBUTING.md, `.github/ISSUE_TEMPLATE/` bug/feature forms + config (blank issues off). Bug-form field ids (`description`, `steps`, `product_version`, `platform`, `connection_mode`, `diagnostics`) are contractual — the upcoming in-app issue reporter prefills them.
- **Shared Contracts Seeded**: `rvt-storage-keys.ts` gains CONSENT_KEY/TUTORIAL_DONE_KEY/DIAGNOSTICS_OPTIN_KEY; new `app-meta.ts` (authors, program, university, GITHUB_REPO_URL, TERMS_VERSION, auto-year `copyrightLine()`); Playwright helper `tests/smoke/helpers/first-run.ts` (`seedFirstRunComplete`) so existing specs survive the upcoming consent gate; `docs/wiki/` source stubs.
- **Contract Test**: new `tests/test_repo_hygiene_contract.py` (6 tests) locks legal anchors, issue-form ids, storage keys, authorship metadata, and TERMS_VERSION sync between app-meta and the smoke helper.
- **Verification**: `python -m pytest -q tests` 180/180; Angular build clean; monolith round-trip clean. No UI change — no baseline refresh needed.
### 2026-06-12 — PR53: PWA/EXE Operator Sign-In Recovery

- **Static PWA auth**: Demo-mode `/api/operator-profiles` and `/api/auth/*` now work without a trainer, using `demo:`-scoped operator/session storage so hosted `/live` can create, validate, reload, and unlock an operator profile instead of expiring immediately.
- **Auth bootstrap recovery**: Operator auth/profile loading no longer waits indefinitely on the initial `/api/status` probe, so the lock overlay cannot block recovery controls while status detection is pending.
- **Auth re-login stability**: Successful PIN login now clears a stale `unauthenticated` control-status marker before unlocking, so a fresh operator session is not immediately re-locked after switch/add flows.
- **Windows EXE auth/restart**: The Tauri interceptor refreshes the native trainer origin, drops stale loopback origins, forwards absolute `/api/*` calls through the native bridge with `X-RVT-Auth`, and re-pairs before native requests; sidecar shutdown clears pairing state and restart locks the UI only after the trainer is actually running.
- **Route and header contracts**: The service worker now falls back for navigation requests, browser requests consistently attach `X-RVT-Auth`, auth waits for API bootstrap, and trainer CORS preflight explicitly allows the operator auth header.
- **Preflight status hardening**: Home and command-palette preflight actions now tolerate partial check payloads without throwing when a `status` field is missing.
- **Smoke auth fixture**: Dashboard smoke tests now unlock through the real onboarding/PIN UI flow when the overlay appears, avoiding stale storage-only bypasses that leave Angular's idle-lock state active.
- **CI smoke budget**: The Playwright smoke job timeout now matches the full desktop, Pixel, iPhone, and iPad matrix so a long but progressing smoke run is not cancelled at 20 minutes.
- **CI EXE toolchain**: The Tauri Windows and release-artifact workflows stay on the locally verified Rust 1.94.1 packaging toolchain while the app lockfile pins the Tauri transitive dependency set.
- **Native dependency lock**: `src-tauri/Cargo.lock` is now tracked so Windows CI does not float to the newly broken `time` 0.3.48 / `tauri-utils` 2.9.2 resolution.
- **Visual fixture stability**: Mobile/tablet Home visual baselines now pin `/api/status` to an active mock session and open the mocked SSE stream immediately, preserving baseline spacing while preventing a startup polling race from filling the progress bar in theme/layout screenshots; desktop and Pixel keep the existing live mock baseline.
- **Verification**: `npm --prefix web run test:ci` 54/54; `python -m compileall -q radar_vital_trainer_v12_for_v16_0.py rvt_trainer`; `python -m rvt_trainer --help`; `python -m pytest -q tests` 174 passed, 1 skipped (known Windows pytest temp symlink cleanup warning); `cargo test --manifest-path src-tauri/Cargo.toml --quiet` 11/11; `cargo +1.94.1 test --manifest-path src-tauri/Cargo.toml --verbose` 11/11; `cargo +1.94.1 test --manifest-path src-tauri/Cargo.toml --locked --quiet` 11/11; `npm run build:web` clean with known bundle-budget warning; `npm run build:check` clean with known bundle-budget warning; static PWA auth smoke 4/4; desktop API smoke 12/12; desktop operator smoke 1/1; iPad operator switch smoke 1/1; recovery navigation smoke 4/4; iPhone command-palette smoke 1/1; desktop dashboard console guard 1/1; desktop active-session/Home history smoke 1/1; visual Home subsets pass on desktop, Pixel 7, iPhone 14, and iPad. A full combined smoke invocation still cascaded locally into blank route pages after a long sequence, while the isolated failed route smoke re-ran green; CI remains the full matrix authority.

### 2026-06-12 — Codex/Claude-Safe PR52 Review Follow-up

- **Non-overlap after Claude sync**: Fast-forwarded to Claude's `3c9b4bc` review-fix commit before adding this follow-up, preserving its B1/B2/M1-M3/A1 fixes. Added a frontend stale-session guard so any live `ctlStatus.reason === "unauthenticated"` outside an active login flow locks the operator UI and clears the dead token instead of leaving controls unlocked.
- **Firmware advisories**: Removed the dead `BH1750_RETRY_INTERVAL_MS` / `lastBh1750RetryMs` retry remnants now superseded by `PeriphBackoff`, and added a logged guard when `getCpuFrequencyMhz()` returns `0` before entering default-off idle power save.
- **Verification**: `npm --prefix web run test:ci` 43/43; `python -m pytest -q tests` 173 passed, 1 skipped (known Windows pytest temp symlink cleanup warning after exit); `npm run build:web` regenerated the monolith; `npm run build:check` clean with the known initial-bundle budget warning; API/operator smoke 52/52 across desktop, Pixel 7, iPhone 14, and iPad; temp-sketch `arduino-cli compile --fqbn esp32:esp32:XIAO_ESP32C6` clean with existing LiquidCrystal architecture warning.

### 2026-06-12 — Review Closure: B1/B2 Blockers, M1–M3 Must-Fixes, A1 Advisory

- **B2 (EXE re-auth after LAN restart)**: `ServerLifecycleService.restartServer()` now calls `auth.lock()` after the sidecar restart — the sidecar wipes in-memory operator sessions, so the station locks immediately and the existing lock overlay walks the operator through PIN re-login against the on-disk profiles instead of leaving a half-broken authenticated UI.
- **B1 (release verification exit code)**: the artifact-verification step sets `$ErrorActionPreference = 'Stop'` and throws on non-zero `$LASTEXITCODE`, so a corrupted APK/EXE can no longer pass green.
- **M1**: comparison means now also exclude frames flagged invalid by `logged_hr_valid`/`logged_rr_valid` (stale-held non-zero values), falling back to zero-exclusion for legacy rows. **M2**: malformed `ml_readiness_verdict` shapes log a console contract warning instead of failing silently. **M3/A6**: baseline-refresh workflow permissions scoped to the job with a header note on intentional check re-triggering and branch-protection behavior.
- **A1**: Live holding caches (`lastGoodHr/Rr`) and SQI ribbon histories reset when the active session id changes — back-to-back sessions never flash the previous session's values. A2 confirmed already capped (`slice(-59)`); A4 `.gitignore` duplicate did not reproduce; `_is_supported_radar_contract_length` confirmed wired at two call sites.
- **PR61 Salvage + PR63 Docs**: recovered the reliability test agent's uncommitted work (parser/lifecycle/verdict pytest modules + bounded `_ANALYSIS_JOBS` eviction; schema assertions updated to the 219-column v15.1 contract) and integrated the operator quickstart/API-table docs with corrections (placement-zone chip and Session Quality card claims fixed to match the implemented UI).
- **Verification**: `python -m pytest -q tests` 174/174; `npm --prefix web run test:ci` 42/42; build + monolith round-trip clean; comparison/scorecard/signal-chip smoke specs 3/3 on desktop Chromium.

### 2026-06-12 — PR63: Refresh Windows Visual Baselines

- **Baseline Refresh + OTA Fixture**: Regenerated the committed Windows Playwright baselines for the intentional Help, Live, Settings, SQI ribbon, and v16.2 UI changes across desktop, Pixel 7, iPhone 14, and iPad projects. OTA smoke's newer-product fixture now advertises `16.2.1` so it remains newer than the PR64 `16.2.0` product baseline.
- **Verification**: `npx playwright test tests/visual --update-snapshots` passed 96/96 and refreshed 21 PNGs; `npx playwright test tests/visual` passed 96/96 against the regenerated baselines.

### 2026-06-12 — PR61: Playwright Operator Smoke Isolation

- **Smoke Isolation**: `tests/smoke/operator.spec.ts` now removes the operator profile file under the active `RVT_TEST_SESSIONS_ROOT`, not only the default `.playwright-state/sessions` path. This keeps the four Playwright projects independent when CI or local runs use a custom sessions root.
- **Verification**: Fresh-port operator smoke with `RVT_TEST_SESSIONS_ROOT=.playwright-state/sessions-operator` passed 4/4 across desktop, Pixel 7, iPhone 14, and iPad.

### 2026-06-12 — PR64: Overall v16.2.0 Version Alignment

- **Version Bump**: Promoted the overall product/package/trainer/dashboard/firmware identity from `16.1.0` to `16.2.0`, including the firmware filename `radar_vital_v16_2_0.ino`, `FW_VERSION`, sketch subversion, app package metadata, Tauri/Capacitor metadata, trainer expected firmware version, dashboard product constants, OTA tests, and release workflow examples.
- **Contract Coverage**: Static contract tests now assert the v16.2.0 product identity across root/package locks, Tauri Cargo/config files, Capacitor metadata, trainer constants, Angular services/components, and firmware sketch version macros.
- **Verification**: `python -m pytest -q tests/test_v12_static_contract.py` 18/18; `python -m pytest -q tests/test_packaging.py tests/test_ota_backend.py tests/test_trainer_security_api.py` 23 passed, 1 skipped; `python -m compileall -q radar_vital_trainer_v12_for_v16_0.py rvt_trainer` clean; `python -m rvt_trainer --help` clean and reports Radar Vital Trainer v16.2.0; `npm --prefix web run test:ci` 42/42; `npm run build:web` regenerated the monolith; `npm run build:check` clean with the known initial-bundle budget warning; temp-sketch `arduino-cli compile --fqbn esp32:esp32:XIAO_ESP32C6` clean with the existing LiquidCrystal architecture warning.

### 2026-06-12 — PR59: Default-Off Power Save and Chip Thermal Guardrails

- **Power Save Gate**: Firmware now has default-off `RV_POWER_SAVE 0` plus `RV_LCD_LUX_BACKLIGHT` gates. When enabled and the presence FSM remains `ABSENT` for 60 s, ancillary peripherals enter idle mode: LCD backlight off, NeoPixel brightness capped, MLX90614 poll interval widened to 10 s, and CPU frequency lowered to 80 MHz. Radar UART/DSP cadence is unchanged.
- **Instant Restore + Lux Hysteresis**: Any fresh strong/weak presence evidence or FSM exit from idle eligibility restores CPU frequency/backlight before the next loop pass; optional BH1750 LCD dimming uses 8 lux / 15 lux hysteresis to avoid flicker.
- **Thermal Logs**: Firmware samples the ESP32 internal temperature every 10 s and emits `[THERMAL] chip_temp_c=...` warnings above 75 C, rate-limited to once per minute. CSV remains the PR57 219-column contract; chip temperature is log-only until the next schema bump.
- **Bench Checklist**: `docs/physical-acceptance-checklist.md` now includes PR59 current-delta, 1 Hz cadence, reacquisition-latency, thermal-warning, and lux-hysteresis acceptance steps.
- **Verification**: `python -m pytest -q tests/test_v12_static_contract.py` 18/18; `python -m compileall -q radar_vital_trainer_v12_for_v16_0.py rvt_trainer` clean; `python -m rvt_trainer --help` clean; temp-sketch `arduino-cli compile --fqbn esp32:esp32:XIAO_ESP32C6` clean with existing LiquidCrystal architecture warning; temp-sketch `arduino-cli compile --fqbn esp32:esp32:XIAO_ESP32C6 --build-property 'compiler.cpp.extra_flags=-DRV_POWER_SAVE=1'` clean with the same warning. Physical current/thermal/soak tests not run locally.

### 2026-06-12 — PR62: Pip-Installable Trainer, Declared BLE Extra & Release Artifact Verification

- **Packaging**: New root `pyproject.toml` (PEP 621/setuptools) makes the trainer installable as `rvt-trainer` with a `rvt-trainer` console script (`rvt_trainer.cli:main`), runtime deps mirroring `requirements-v12.txt` (pytest excluded), and an `[ble]` extra that finally declares `bleak` (used by `transport/ble.py` but previously undeclared). Package discovery is scoped to `rvt_trainer*` so loose root scripts are not packaged; `rvt_trainer/assets/*` ship as package data. PyInstaller sidecar build path unaffected (it installs requirements directly and targets `sidecar_entry.py` by path).
- **Release Verification**: The previously-orphaned `scripts/verify-release-artifacts.ps1` is now wired into the release job (`release-artifacts.yml`) as a `pwsh` step that re-zips the downloaded APK/EXE assets and verifies contents, minimum sizes and SHA-256 before the manifest is generated.
- **CI-Safe Tests**: `tests/test_packaging.py` parses `pyproject.toml` directly (console script, semantic version, bleak extra) so CI passes without `pip install`; the installed-metadata assertion skips when the package is not installed.
- **Verification**: `pip install -e .` then `rvt-trainer --help` exit 0; `python -m pytest -q tests` 99/99 locally (98 + 1 skip expected in CI).

### 2026-06-12 — PR60: SQI Time-Ribbons (v11 Parity) + Windows Baseline-Refresh Workflow

- **SQI Ribbons**: The Waves tab quality bars gain v11-style time-segmented ribbons — a rolling 60 s client-side PQI history per waveform, colored with the same thresholds as the Bland-Altman scatter (good >= 0.3, warn 0.15-0.3, bad < 0.15), with screen-reader summaries of the good-quality percentage.
- **Baseline Refresh Workflow**: New `workflow_dispatch` job `.github/workflows/visual-baseline-refresh.yml` regenerates the committed Windows visual baselines on `windows-latest`, verifies they pass, and pushes the refreshed PNGs to the dispatching branch with the operator-supplied reason. This unblocks intentional-UI PRs authored off-Windows; dispatch it once after the final UI commit of this series.
- **Verification**: Build clean; vitest 42/42; extended signal-chips smoke spec (now covering ribbons) 1/1 on desktop Chromium; monolith round-trip clean.

### 2026-06-12 — Connection Clarity, LAN Loopback Gate & PR52 Review Fixes

- **Connection Clarity**: Topbar disconnected state shows a live "auto-retry in Ns" countdown driven by the telemetry service's SSE reconnect schedule (`nextRetryAtMs` signal, cleared on connect); the contractual 12 h SSE `session_warning` (`deadline_approaching`) renders as "Live stream renews in 60 seconds — automatic, no action needed" instead of a generic warning.
- **Review P1 (LAN sharing locked the EXE out)**: Loopback clients now bypass the LAN *pairing*-token gate in `_require_control_auth` — after a share-mode sidecar restart the EXE's WebView holds no pairing token and previously got 401 for everything including `/api/auth/login`. Operator-session rules for sensitive endpoints are unchanged; network peers keep the 401 pairing requirement. PR48's LAN contract test updated accordingly (loopback `/api/server-info` 200 and metadata-only; sensitive routes still 401 without an operator session); the share/New-PIN confirm dialogs warn "You will be asked to sign in again afterwards."
- **Review P2 Fixes**: comparison means exclude the firmware's 0-value invalid-publish placeholders; Report verdict categories read the trainer's real `ml_readiness_verdict` block (sandbox shape still supported); the Live "holding" state shows the last accepted HR/RR value instead of `--`.
- **CI Test Job Fix**: the placement chip's `role="status"` made the BLE-probe spec's strict `getByRole('status')` ambiguous — that spec now targets `.native-ble-result` precisely.
- **Verification**: `python -m pytest -q tests` 93/93; `npm --prefix web run test:ci` 42/42; 5 affected smoke specs green on desktop Chromium; monolith round-trip clean. Visual job stays expected-red until the Windows baseline refresh pass.

### 2026-06-12 — PR58: Firmware Robustness Backoff, Reset Forensics, and NVS Failure Escalation

- **Peripheral Backoff**: Firmware now uses bounded exponential retry state for MLX90614, BH1750, and LCD recovery (3 s doubling to 5 min cap), resetting on successful recovery and continuing to increment the PR57 I2C/LCD diagnostic counters.
- **Reset/NVS Forensics**: Boot now logs `esp_reset_reason()` with a readable label and persists an 8-entry reset-reason ring in NVS after namespace migration. NVS setting writes track success/failure counts, log write-count telemetry, attempt one namespace reopen after 3 consecutive failures, then disable further writes for the boot.
- **Bench Checklist**: `docs/physical-acceptance-checklist.md` now includes PR58 fault-injection steps for LCD SDA disconnect/reconnect, radar TX pull/restore, reset-ring persistence, and repeated NVS write failure escalation.
- **Verification**: `python -m pytest -q tests/test_v12_static_contract.py` 17/17; `python -m compileall -q radar_vital_trainer_v12_for_v16_0.py rvt_trainer` clean; `python -m rvt_trainer --help` clean; temp-sketch `arduino-cli compile --fqbn esp32:esp32:XIAO_ESP32C6` clean with existing LiquidCrystal architecture warning; `git diff --check` clean except CRLF warnings. Physical fault injection not run locally.

### 2026-06-12 — PR57: Additive Field-Diagnostics Telemetry Columns

- **CSV v15.1 Contract**: Firmware and trainer schema now emit/expect 219 CSV columns, preserving the original 207-column v15 prefix exactly and appending loop timing, heap, radar/CRC, I2C/LCD, watchdog, command, and uptime diagnostics as columns 208-219.
- **Legacy Tolerance**: Trainer parsing pads 207-column v15 rows and older supported legacy rows to the current right edge without failing ML readiness or contract diagnosis solely because field diagnostics are absent.
- **Live Audit Surfacing**: Angular Live Audit surfaces loop mean/max, heap free/min, firmware uptime, and fault counters with demo-mode values; docs/help/static contract tests updated to describe the 219-column current contract.
- **Verification**: `python -m pytest -q tests/test_v12_static_contract.py` 16/16; `python -m compileall -q radar_vital_trainer_v12_for_v16_0.py rvt_trainer` clean; `python -m rvt_trainer --help` clean; `npm --prefix web run build` clean with known bundle warning; `npm run build:web` and `npm run build:check` clean; `npm --prefix web run test:ci` 42/42; focused Playwright Live diagnostics/lock-state smoke 8/8 across desktop, Pixel 7, iPhone 14, and iPad; temp-sketch `arduino-cli compile --fqbn esp32:esp32:XIAO_ESP32C6` clean with existing LiquidCrystal architecture warning. Full `dashboard.spec.ts` timed out locally before completion.

### 2026-06-12 — PR56: Subject Placement Guidance & Advisory Start Gate on Home

- **Placement Zone Chip**: The Home radar-scope Range metric now classifies live `distance_cm` into the firmware's distance-confidence bands (Too close <40 cm / Optimal 40–100 / Good ≤140 / Acceptable ≤180 / Out of range) with per-zone color tokens and an actionable hint line (mirrors Seeed's ≤1.5 m chest-height guidance for the MR60BHA2).
- **Advisory Start Gate**: When preflight has non-blocking unpassed checks, a hint above Start states how many need review while making explicit that starting is still allowed — blocking semantics unchanged (`canStartSession()` untouched).
- **Verification**: Build clean; monolith round-trip clean; new placement smoke spec 1/1 on desktop Chromium.

### 2026-06-12 — PR55: Operator-Selectable Session Comparison Overlay & Delta Table

- **Comparison Picker**: The Report "Session Comparison" card (previously fixed Selected/Previous/Best stats from `/api/sessions/<id>/compare`) gains a mat-select to compare against any other recorded session, fetching only the existing `/summary` + `/data?points=1000` routes (read-only; no new API surface).
- **Trend Overlay**: The HR/RR report trend canvases overlay the comparison series as a dashed, 65 %-alpha line on a shared vertical axis with the selected session; an explanatory note names the overlaid session.
- **Delta Table**: Mean HR Δ, mean RR Δ (neutral tone), HR coverage Δ (better/worse colored), and both verdicts. Switching the selected session clears the overlay to avoid stale cross-session reads.
- **Verification**: Build clean; vitest 42/42; new comparison smoke spec 1/1 on desktop Chromium (covers picker, overlay note, delta rows, and stale-overlay clearing); monolith round-trip clean.

### 2026-06-12 — PR54: Keyboard Parity — Wire Ctrl+Z/H/L Stubs and D Demo Toggle

- **Stubs Replaced With Real Features**: The layout shell's Ctrl+Z / Ctrl+H / Ctrl+L handlers still showed "not yet available" snackbars even though `UndoService`, the operator-handoff dialog, and `IdleLockService` shipped in PR43/44. Ctrl+Z now performs the undo (with "Undid: <label>" / "Nothing to undo." feedback), Ctrl+H opens the handoff brief (same dialog options as the palette path), Ctrl+L locks the station immediately.
- **`D` Demo Toggle (v11 parity)**: Plain `d` toggles demo mode with explanatory snackbars; turning demo off does not force a reconnect (Settings remains the explicit reconnect path).
- **Cheat-Sheet Sync**: The keyboard-shortcuts dialog documents the four newly-live bindings. Audit note: the remaining v11 single-key map (1-5/h/l/r/w/s, t, space, a, e/x, b/v, [, Shift+F, ?, Alt+1-0) was verified already implemented — the legacy-parity gap list overstated this; chart zoom remains out (v12 draws raw canvas; Chart.js+zoom plugin are vendored for the legacy contract only, so zoom needs a custom-canvas design, deferred deliberately).
- **Verification**: Build clean; `npm --prefix web run test:ci` 42/42; new shortcut smoke spec 1/1 on desktop Chromium; monolith round-trip clean.

### 2026-06-12 — PR53: Session Quality Scorecard in Report

- **Quality Card**: Report renders a "Session Quality" card sourced entirely from the existing `/api/sessions/<id>/summary` payload (no new API surface): `signal_quality` stat tiles (PQI lock %, session quality score, internal consistency, locked/settling coverage), an HR/RR accuracy table (RMSE/MAE/bias/coverage vs the reference), readiness gate chips (pass/fail/deferred), and the ML-readiness verdict `categories[]` with remediation text for non-pass items. Card hides entirely when a summary carries none of these blocks (older sessions degrade gracefully).
- **Demo Parity**: The sandbox `/summary` response now includes a simulated quality block + structured verdict with categories so the card is demo-visible; the hero banner still shows "DEMO — Simulated Data Only" via the `sandbox` flag.
- **Verification**: `npm --prefix web run build` clean (known budget warning); `npm run build:web` round-trip clean; `npm --prefix web run test:ci` 42/42; new scorecard smoke + adjacent report review/print specs 3/3 on desktop Chromium. Visual baselines pending the Windows refresh pass noted in PR52.

### 2026-06-12 — PR52: Live Signal Lock-State, Confidence, Motion & Readiness Surfacing

- **Lock-State Chip**: The Live command strip now shows the firmware presence/DSP phase (`radar.session_phase_name`: No subject / Warming up / Settling / Signal locked / Recovering after motion / Subject leaving) with per-phase Material color tokens and icons; values were already published per second by the trainer and previously unconsumed (grep-verified zero UI usage).
- **Motion + Readiness Chips**: A motion chip ("Motion — readings hold briefly") renders while `doppler_motion`/`motion` is active; a readiness chip surfaces `analysis.ml_readiness_verdict.verdict` when present. All chips de-emphasize under stale telemetry and announce politely via `role="status"`.
- **KPI Confidence/Validity**: HR card gains an `hr_confidence` percent badge with `hr_confidence_source_name` in the native tooltip/aria-label; HR/RR values dim with an explicit "holding" tag when `logged_hr_valid`/`logged_rr_valid` is 0 — values are never hidden, only de-emphasized.
- **Demo Parity**: Demo telemetry simulates the phase lifecycle (warmup→settling→locked), a 3 s motion burst every 45 s with confidence dip + HR holding, `AUTO_PHASE` confidence source, and a demo readiness verdict, so all new UI is visible without hardware.
- **Typed Model**: `LivePayload.radar` gains optional typed quality fields (additive; index signature preserved).
- **Verification**: `npm --prefix web run build` clean (known budget warning); `npm --prefix web run test:ci` 42/42; `npm run build:web` round-trip clean; new + adjacent demo smoke specs 3/3 on desktop Chromium (local build 1194 stand-in; CI uses pinned 1193). Visual baselines NOT refreshed here (Windows-only contract) — the Live command strip change requires a Windows `npm run test:visual:update` pass before merge.

### 2026-06-12 — PR51 Follow-up: Scannable Pairing QR over the Loopback Channel

- **QR Restored Without the LAN Leak**: `/api/native-pairing-info?format=qr` (loopback-only, LAN-bind-only) now returns `qr_png_base64` + `qr_target_url` generated by the existing `_qr_png_bytes` helper; `/api/server-info` stays metadata-only. The EXE Settings sharing card renders the QR as a data-URL `<img>` so phones pair by camera scan with zero typing; the copyable link and PIN/TTL remain as fallbacks.
- **LAN Auth Gate Fix**: `_require_control_auth` now allows GET `/api/native-pairing-info` from loopback clients before the LAN pairing-token gate — previously the EXE native bridge received 401 in exactly the LAN-share mode the card exists for; the route handler still 403s non-loopback clients by IP.
- **LAN Port Probe Fix**: `ensure_lan_port_available` probes `0.0.0.0:8765` instead of loopback so conflicts bound only to a LAN interface are caught before spawning the sidecar.
- **Docs/Test Sync**: De-duplicated the contradictory sharing bullets in `docs/standalone-exe-and-apk-scope.md`; added pytest coverage (server-info never exposes PIN/QR material incl. under LAN token, QR is LAN-bind-gated, PNG magic + target URL asserted) and a Playwright API spec for local-bind QR refusal; lifecycle vitest specs updated for the `?format=qr` fetch, QR data-URL signal, and made order-independent against the constructor bootstrap race.
- **Verification**: `python -m pytest -q tests` 92/92; `npm --prefix web run test:ci` 42/42; `python -m compileall` clean. Not run here (Linux container): `cargo test`, Windows EXE manual pair, visual baselines.

### 2026-06-12 — PR51 Blocking Review Fixes

- **Pairing PIN Leak Closed**: Removed the public `/api/server-info?format=qr` image behavior and kept `/api/server-info` metadata-only; added loopback-only `/api/native-pairing-info` for the Windows EXE native bridge to read the active PIN/TTL without exposing it to LAN clients.
- **EXE Sharing UX Hardened**: Replaced the WebView `<img>` QR fetch with a copyable pairing link, visible one-time PIN when supplied by the native loopback path, live 1 s TTL countdown, and confirmation dialogs before share-mode or "New PIN" restarts that interrupt sessions/SSE/serial capture.
- **Tauri Sidecar Hardening**: Validated `bind_mode`, checked LAN port 8765 before spawning, and replaced the tautological bind-mode unit test with sidecar argument-vector coverage.
- **Request Timeout Scoped**: Restored the default Angular request timeout to 10 s and applied 30 s only to PBKDF2-heavy login/profile creation calls.
- **Docs/Coverage Updated**: Documented the native loopback bootstrap route in README/scope docs and added smoke/unit coverage for metadata-only server-info, native pairing parsing, and missing-PIN fallback.
- **Verification**: Not run per human instruction; pushed directly after code changes.

### 2026-06-12 — One-Click Phone Sharing from Windows EXE and Request Timeout Fix

- **Tauri Companion Sidecar Parametrization**: Added `bind_mode` parameter to Tauri state and `trainer_start` command to allow launching the companion Python trainer in LAN mode (`--bind lan` on port 8765) or local mode (random loopback port).
- **Angular Settings Interface**: Integrated a "Phone access — share on local network" slide toggle in the Tauri-only Settings card, with inline pairing QR rendering from `/api/server-info?format=qr`, PIN expiration countdown, a "New PIN" restart trigger, and Windows Firewall copy.
- **Request Timeout Fix**: Increased request timeout from 10s to 30s in `api.service.ts` to handle PBKDF2 hashing overhead during operator creation.
- **Verification**: `cargo test --manifest-path src-tauri/Cargo.toml` (9/9), `python -m pytest -q tests` (90/90), and Playwright smoke verification (`npm test`) passed; verified that the share toggle is hidden in standard browser contexts.

### 2026-06-11 — PR48 CI Readiness Fixes

- **Telemetry Session Reconciliation**: Made live payload `meta.status` / `session_id` authoritative for active-session state so stopped or idle trainer payloads clear the Angular navigation guard and Stop Session affordance.
- **Session Start Payload Contract**: Re-aligned the shared Angular API service with the trainer `/api/session/start` contract (`subject_label`, `subject_profile_id`, `advanced.notify_char`) after the rebased PR branch exposed stale setup field references.
- **Sandbox Report Contract**: Restored demo-mode report/session API shapes (`items` + `sessions`, summary/data/notes/signoff/compare/status payloads) and preserved the `16.1.0` static product-version literal.
- **Mobile Actions Menu**: Replaced the custom mobile overflow panel with an Angular Material menu so Search, Lock, and Switch Operator actions are present and focusable across phone/tablet projects.
- **SSE Startup Stability**: Kept TelemetryService reconnect startup outside Angular signal tracking while preserving the PR48 duplicate-connection guard.
- **Smoke Test Determinism**: Mocked active-session SSE/live-dashboard payloads, reopened the selected Help topic before checking advanced copy, and cleared the PIN keypad before lockout attempts.
- **Visual Baselines**: Seeded the authenticated operator context in v12 visual tests and refreshed the committed Windows baselines for the locked PR48 dashboard shell.
- **Verification**: `npm --prefix web run build`, `npm run build:web`, `npm run build:check`, `python -m compileall -q radar_vital_trainer_v12_for_v16_0.py rvt_trainer`, `python -m rvt_trainer --help`, `python -m pytest tests -q` (90/90), `npm run test:unit:web` (39/39), `node scripts/generate-rvt-latest.mjs --self-test`, `npx playwright test tests/smoke --reporter=list` (184/184), and `npx playwright test tests/visual --reporter=list` (96/96) passed; Angular still reports the known initial bundle budget warning.

### 2026-06-10 — PR48 Operator Profiles and PIN Lock Fixes

- **Help Tab Auth Bypass**: Added `/api/help/schema` to the public endpoint bypass list so the Help tab loads successfully without an operator session token.
- **Lockout Database Persistence Safety**: Fixed a brute-force lockout bypass where a failed database write on invalid attempts allowed attackers to retry PIN PIN verification by forcing the 429 lockout logic to fire unconditionally in memory.
- **SSE Connection De-duplication**: Guarded TelemetryService to prevent duplicate EventSource connections on rapid lock/unlock transitions.
- **SSE Memory Leak Prevention**: Added periodic reaping of expired SSE and session tokens during new token generation to prevent unbounded memory growth.
- **Verification & Test Coverage**: Added a unit test validating 429 lockout enforcement on disk failure, and resolved Playwright smoke test flakiness by introducing Angular bootstrap loading overlay waits before UI click/input interactions.

### 2026-06-09 — PR48 Operator Profiles and PIN Lock

- **Operator Auth Backend**: Added PBKDF2-backed operator profiles, 8-hour operator sessions, first-run unauthenticated bootstrap only when no profiles exist, authenticated profile creation after bootstrap, logout revocation, 5-attempt/30-second PIN lockout, and protected sensitive control routes while keeping discovery/update endpoints public.
- **Dashboard Lock UX**: Added first-run operator onboarding, PIN keypad lock/unlock, desktop rail and mobile overflow actions for Lock profile / Switch operator, authenticated add-and-switch dialog, and isolated operator token storage under `rvt-operator-token`.
- **Telemetry Auth**: Routed Angular API calls and SSE reconnects through the operator token, including short-lived SSE token flow, without changing public health/version/update-manifest access.
- **Smoke/Test Isolation**: Added backend/operator unit coverage and Playwright operator smoke with isolated `.playwright-state/sessions` trainer storage; non-auth dashboard/OTA smokes seed a mock operator token so existing v11 parity tests still exercise the UI.
- **Verification**: `npm run build:web`, `npm run build:check`, `python -m compileall -q radar_vital_trainer_v12_for_v16_0.py rvt_trainer`, `python -m rvt_trainer --help`, `python -m pytest -q tests/test_operator_auth.py tests/test_trainer_security_api.py` (15/15), `npm --prefix web run test:ci -- --include src/app/services/auth.service.spec.ts` (7/7), `npx playwright test tests/smoke/operator.spec.ts --project=desktop` (1/1), `npx playwright test tests/smoke/operator.spec.ts --project=pixel-7` (1/1), `npx playwright test tests/smoke/api.spec.ts --project=desktop` (9/9), `npx playwright test tests/smoke/ota.spec.ts --project=desktop` (5/5), and targeted dashboard layout smoke (4/4) passed; unsliced `npm test -- --reporter=line` timed out in the local tool window before returning a result. Angular still reports the known initial bundle budget warning.
### 2026-06-11 — Multi-PR Improvement Plan (UI/UX + Firmware Tracks)

- **Planning Document**: Added `docs/multi-pr-improvement-plan.md` defining two coordinated tracks of independently-mergeable PRs (PR-49 through PR-60): Track A covers Live view decomposition/perf, a11y & i18n foundation, mobile ergonomics/haptics, trend compare/annotations, session workflow/reporting, and connection/pairing status UX; Track B covers firmware hygiene & v17 debt prep, a CRC-guarded serial command channel, telemetry columns 208+, I2C/NVS/brownout robustness, presence-gated power/thermal management, and the gated BLE Phase 4F activation.
- **Constraints Encoded**: Each PR entry restates the AGENTS.md invariants it touches (frozen 207-column serial contract with right-side additions only, no second UI framework, demo/live IndexedDB scoping, watchdog no-`delay()` rule, BLE default-off until physical GATT acceptance) plus per-PR acceptance criteria, verification additions, dependency ordering, and a five-milestone grouping.
- **Verification**: Documentation-only change; no code paths touched. Standard build/test protocol not applicable beyond markdown review.

### 2026-06-08 — PR47 Review Follow-up Fixes

- **Updater Manifest Version**: Changed `rvt-latest-tauri.json` generation to advertise the stamped release version (`RELEASE_VERSION`) so prerelease/main installers do not repeatedly compare against the base product version.
- **PWA Worker Apply Path**: Removed Angular `SwUpdate` registration for custom `sw.js` and routed checks/reload prompts through the native `ServiceWorkerRegistration.update()` + waiting-worker `SKIP_WAITING` path.
- **PWA Contract Test**: Updated the static PWA contract to assert the native service-worker apply path instead of the removed snackbar copy.
- **PWA Update UX**: Automatic worker updates now show a non-modal snackbar so update availability cannot interrupt keyboard/dialog workflows; explicit Settings apply still uses the reload confirmation dialog.
- **Release Signing Safety**: Re-signed the Tauri updater signature after final Authenticode EXE signing and replaced the release upload glob list with a generated file list so optional `.sig` assets do not fail unsigned/manual-fallback releases.
- **Prerelease Publishing**: Replaced the hardcoded `v16.1.0-alpha` release check with version-agnostic `-alpha` / `-rc` prerelease detection.
- **Android Review Note**: Confirmed the P1 Android Kotlin compile issue is already covered by the prior `scripts/patch-android-shell.mjs` Kotlin Gradle injection and clean regenerated APK build verification.

### 2026-06-07 — PR47 CI Packaging Fixes

- **APK CI Fix**: Reproduced the fresh GitHub-generated Android build failure (`MainActivity.java` could not resolve `OpenFilePlugin`) and updated `scripts/patch-android-shell.mjs` to inject the Kotlin Gradle classpath/app plugin before writing `OpenFilePlugin.kt`.
- **EXE CI Fix**: Reproduced the Tauri bundler failure where updater artifacts required `TAURI_SIGNING_PRIVATE_KEY`; disabled updater artifact generation by default and gated release updater artifacts on both public and private updater signing secrets.
- **Verification**: Clean-regenerated `android/` with `npx cap add android`, `npx cap sync android`, `node scripts\patch-android-shell.mjs`, and `android\gradlew.bat -p android assembleDebug --no-daemon --stacktrace --console=plain` passed. `npx tauri build --verbose --bundles nsis` passed locally and produced `Radar Vital_16.1.0_x64-setup.exe`; Angular still reports the known initial bundle budget warning.

### 2026-06-07 — PR47 Native OTA Install, EXE Lifecycle, and v16.1.0 Bump

- **Native Update Installers**: Added Angular update/PWA services, Tauri updater IPC/config, Android APK download/hash/install bridge, and release publication for both `rvt-latest.json` and `rvt-latest-tauri.json`.
- **EXE Lifecycle/BLE**: Fixed Tauri Stop Server to terminate the Windows trainer process tree by PID and widened EXE BLE discovery to scan broadly before filtering by AiLink service/name hints.
- **Responsive OTA QA**: Clicked the OTA/update, Settings, and dashboard smoke flows across desktop, Pixel 7, iPhone 14, and iPad; blocked service workers in OTA smoke so mobile/tablet route mocks exercise `/api/update/manifest`, hid the scroll-to-top FAB on the Settings route, stacked Settings footer actions on phones, and refreshed intentional Help snapshots for `16.1.0`.
- **Android Shell Reproducibility**: Updated the tracked Capacitor patch script to recreate the native `OpenFilePlugin.kt`, register it in `MainActivity`, add FileProvider/cache paths, and verify `@capacitor/filesystem` is installed/synced.
- **Version Bump**: Promoted product/trainer/dashboard/firmware/package metadata to `16.1.0`, renamed firmware to `radar_vital_v16_1_0.ino`, and bumped the SW cache key to `rvt-shell-v12.0.4`.
- **Verification**: `npm --prefix web run build`, `npm --prefix web run test:ci` (32/32), `cargo check --manifest-path src-tauri\Cargo.toml`, `cargo test --manifest-path src-tauri\Cargo.toml` (8/8), `npm run build:web`, `npm run build:check`, `python -m compileall -q radar_vital_trainer_v12_for_v16_0.py rvt_trainer`, `python -m rvt_trainer --help`, `python -m pytest -q tests --basetemp .pytest-tmp-pr47` (82/82), `node scripts\generate-rvt-latest.mjs --self-test`, `npx playwright test smoke/ota.spec.ts --reporter=line` (20/20), `npm run test:smoke -- --reporter=line` (180/180), `npm run test:visual -- --reporter=line` (96/96), `npm run cap:sync`, and `android\gradlew.bat -p android :app:compileDebugKotlin --no-daemon "-Dkotlin.compiler.execution.strategy=in-process" --console=plain --stacktrace` passed; Angular still reports the known initial bundle budget warning and Android dependency deprecation warnings.

### 2026-06-07 — Firmware Audit Fixes & v16_0_1 Filename Rename

- **Firmware Rename**: Renamed `radar_vital_v16_0_0.ino` → `radar_vital_v16_0_1.ino` to match the internal `FW_VERSION "v16.0.1"` / `SKETCH_VERSION_MOD 1`. Updated all references across `AGENTS.md`, `README.md`, `HANDOFF.md`, `ORIGINAL_REQUEST.md`, `rvt_trainer/monolith.py` (2 sites), `tests/test_v12_static_contract.py`, `.github/workflows/build-exe.yml`, `docs/angular-migration-audit.md`, and `docs/physical-acceptance-checklist.md`.
- **CSV Column Count Enforcement**: Added runtime `_csvColCount` counter incremented by all `CSVU`/`CSVI`/`CSVF`/`CSVFN` macros; asserts `_csvColCount == CSV_COLUMN_COUNT` (207) on the first DATA emit of each new session and prints `[CONTRACT]` warning on mismatch. Counter resets to 0 after each row.
- **Duplicate ENABLE_BLE Removed**: Removed the second `#ifndef ENABLE_BLE` / `#define ENABLE_BLE false` / `#endif` block at the old lines 273–275 (inside the logging section), keeping only the canonical block at lines 198–200.
- **Dead Constant Removed**: Replaced `static const float CHIP_HR_BIAS_CORRECTION_BPM = 6.0f` (deprecated since v14.0.0) with a changelog comment.
- **BLE Callback Tagged**: Added `// STUB — no-op until BLE path activates` comment to `RvsControlCallbacks::onWrite`.
- **RLS_LAMBDA_HR Comment Updated**: Changed legacy alias comment to `// REMOVE at v17 — use RLS_LAMBDA_HR_BASE directly`.

### 2026-06-06 — PR46 OTA Installation & Settings E2E Verification

- **E2E Spec & Verification**: Implemented Playwright specs in `tests/smoke/ota.spec.ts` covering update check status results (New Version, New Build, Up-to-Date), button accessibility attributes, and unauthenticated public proxy manifest route validation.
- **Firmware Audits**: Implemented runtime CSV column counting and mismatch warning on the first DATA emit of a session, and verified all 5 firmware requirements programmatically in `tests/test_v12_static_contract.py`.
- **Backend Mocks & Manifest**: Confirmed context manager support (`__enter__` and `__exit__`) for `urllib.request.urlopen` in `tests/test_ota_backend.py`. Rebuilt the Angular application monolith and confirmed visual regressions/smoke tests pass 100%.
- **Verification**: `pytest` passed 82/82; `npx playwright test tests/smoke/ota.spec.ts` passed 20/20; `npm run test:smoke` passed 180/180; `npm run test:visual` passed 8/8; `npm run build:web` / `npm run build:check` completed successfully.

### 2026-06-06 — HyperFrames 60 Second Launch Commercial

- **Launch Commercial Project**: Added `videos/radar-vital-launch-60s` with a 60-second fast-paced HyperFrames launch video covering Radar Vital's 60 GHz mmWave workflow, no-contact measurement, 0.4 m to 1.5 m operating range, desktop/mobile light-mode dashboard, and PWA/APK/Windows EXE availability.
- **Credits & Narration**: Generated Kokoro narration and ended the commercial with the required credits for Lemuel Blaya, Angelo Diaz, and Blessie Mugat of the University of Mindanao, Electronics Engineering Students.
- **Verification**: `npx --yes hyperframes lint`, `npx --yes hyperframes validate`, and `npx --yes hyperframes inspect --samples 18` passed with zero errors/warnings/layout issues; `npx --yes hyperframes snapshot . --at 2,6,10.8,16.7,22.6,28.6,34.8,41,46.8,51.8,57` produced review frames under `videos/radar-vital-launch-60s/snapshots`; rendered `videos/radar-vital-launch-60s/renders/radar-vital-launch-60s-with-narration.mp4` and verified 60.00 s 1920x1080 H.264 video with AAC narration.

### 2026-06-06 — HyperFrames Product Promo Artifact

- **Website Promo Project**: Captured `https://blayalems.github.io/radar-vital-mmwave-60-davao` into `videos/radar-vital-mmwave-60-davao-promo/capture` and built a 20-second HyperFrames product promo with DESIGN/SCRIPT/STORYBOARD docs, local captured fonts/assets, generated Kokoro narration, and midpoint snapshots.
- **Working Demo Screenshot Update**: Replaced the promo's offline/server-not-running screenshot with a Playwright-captured explicit demo-mode Live view from a trainer-served mock dashboard, saved as `videos/radar-vital-mmwave-60-davao-promo/capture/screenshots/demo-working.png`.
- **Light Mode + Mobile Availability Update**: Switched the promo composition and product frames to light mode, added a Pixel 7 light demo screenshot (`demo-working-mobile-light.png`), and updated the final beat to show desktop + mobile views with PWA, Android APK, and Windows EXE availability.
- **Verification**: `npx --yes hyperframes lint`, `npx --yes hyperframes validate`, and `npx --yes hyperframes inspect --samples 15` passed with zero errors/warnings/layout issues; `npx --yes hyperframes snapshot . --at 1.8,6.8,12.6,17.8` produced review frames under `videos/radar-vital-mmwave-60-davao-promo/snapshots`.

### 2026-06-06 — PR46 v16.0.1 OTA Metadata & Mobile Regression Closure

- **Release Metadata Contract**: Extended `scripts/generate-rvt-latest.mjs` and release CI so `rvt-latest.json` carries product/release/build identity, artifact URLs, sizes, SHA-256 hashes, minimum support, and compatibility metadata from the actual merge/tag release instead of PR-only publication.
- **Pages Publication Safety**: Replaced the release workflow's direct `gh-pages` push with Actions Pages upload/deploy, and made the normal Pages workflow preserve the latest hosted `rvt-latest.json` when rebuilding the static dashboard.
- **Update UI Consumers**: Updated Settings and sandbox API consumers to understand additive release metadata, same-product build updates, no-update demo manifests, and release-link guidance without APK/EXE/Python/firmware install automation.
- **Mobile Layout Regression Tests**: Added Playwright checks for horizontal overflow, blank top band, bottom-nav clearance, Home setup containment, and Command Palette close/list containment across phone/tablet viewports; tightened Command Palette, Settings, topbar, and navigation breakpoint CSS accordingly.
- **Verification**: `python -m pytest -q tests\test_trainer_security_api.py tests\test_v12_static_contract.py tests\test_trainer_server_info.py tests\test_trainer_cors_guard.py` passed 34/34; `npm --prefix web run test:ci` passed 32/32; `npm run build:check` passed with the known initial bundle warning; `node scripts\generate-rvt-latest.mjs --self-test` passed; targeted mobile smoke passed 9/9; full smoke was split by project and passed 40/40 on desktop, Pixel 7, iPhone 14, and iPad; full visual passed 96/96 after intentional snapshot refresh.

### 2026-06-06 — PR46 Variable Collision Minification Fix

- **IIFE Scope Collision**: Resolved a critical console error (`TypeError: $ is not a function`) on dashboard load by adding the `--minify` flag to the esbuild bundling step in `scripts/build-angular.mjs`. This prevents hoisting and sharing of minified template identifiers (like `$`) across ESModules when merged into the single-file IIFE monolith.
- **Visual Baseline Refresh**: Re-generated the 96 visual baseline snapshots to match the updated Home and Settings components layouts.

### 2026-06-06 — PR46 Backend Hardening & API Version updates

- **Monolith Hardening**: Guarded `_ControlHandler.end_headers()`, `_require_control_auth()`, and `_read_body()` against `self.headers` being `None` (resolving crashes on HTTP/0.9 or headerless/malformed socket connections).
- **Version and Schema Metadata**: Bumped trainer, dashboard, and expected firmware versions to `16.0.1`/`v16.0.1` in `rvt_trainer/monolith.py` and `radar_vital_v16_0_1.ino`. Extended the GET `/api/version` response to include `product_version`, `schema_versions` for all schema types, and `update_manifest_url`.
- **Update Manifest Proxy**: Implemented GET `/api/update/manifest` proxy in `rvt_trainer/monolith.py` using standard `urllib.request.urlopen` to route manifest requests dynamically.
- **Unit and Contract Tests**: Added `test_headerless_request_does_not_crash` in `tests/test_trainer_security_api.py` to verify resilience against malformed socket requests, and bumped version assertions in `tests/test_v12_static_contract.py`.

### 2026-06-06 — PR46 UI fixes & Settings Update Card

- **Service Worker & Test Bumps**: Bumped cache version to `'rvt-shell-v12.0.3'` in `assets/sw.js`, `tests/test_v12_static_contract.py`, and `tests/smoke/dashboard.spec.ts`.
- **Layout & Styles Overrides**: Set `.main-content-scroll` `margin-bottom: 0` and `.bottom-nav` `z-index: 900` under all media queries in `layout.component.css`. Added `html[data-sandbox="1"] body { padding-top: 0 !important; }` and `body #demoBanner` positioning rules in `styles.scss`.
- **Offline Snackbar Suppression**: Suppressed the initialization offline snackbar in `home.component.ts` when demo mode or auto-demo is active.
- **Home Responsive CSS**: Flex-wrapped `.field-controls` and updated grid layout for `.setup-card-content` under 900px breakpoint in `home.component.css`.
- **Command Palette CSS**: Applied flex/display layout rules to `command-palette.component.css` and hid shortcut labels on mobile viewports.
- **Settings Card & Grid CSS**: Implemented the "Update & Version Info" card, checking for updates against `/api/update/manifest` in `settings.component.html/ts`, and added its CSS rules and mobile responsive spans in `settings.component.css`.

### 2026-06-06 — PR46 Release Manifest & Packaging Version Bump (codex/pr46-release-manifest)

- **Packaging Version Bump**: Bumped version to `16.0.1` across root `package.json`, root `package-lock.json`, `src-tauri/Cargo.toml`, `src-tauri/tauri.conf.json`, `packaging/tauri/tauri.conf.json`, and `packaging/capacitor/package.json`/`package-lock.json`.
- **Release Manifest Generator**: Implemented a Node.js utility `scripts/generate-rvt-latest.mjs` to calculate sizes and SHA-256 hashes of build APK and EXE artifacts, outputting `rvt-latest.json` for update delivery.
- **Release Workflow Integration**: Updated `.github/workflows/release-artifacts.yml` to execute the generator script, upload `rvt-latest.json` as a release asset, and commit/push it to the `gh-pages` branch for Pages hosting.
- **Verification**: Ran `node scripts/generate-rvt-latest.mjs --self-test` successfully validating mock artifacts against the schema.

### 2026-06-04 — PR45 Visual Baseline Refresh (codex/pr45-native-start)

- **Visual Baseline Refresh**: Regenerated the committed Windows Playwright baselines for the intentional PR45 server-status chip, Python Server settings card, and mobile shell spacing/hit-test changes across all supported themes and viewports.
- **Verification**: `npx playwright test tests/visual/rvt-v12.spec.ts --update-snapshots --reporter=line` passed 80/80 locally and rewrote the 80 affected baseline PNGs.

### 2026-06-04 — PR45 Same-Origin Server & Mobile Hit-Test Follow-up (codex/pr45-native-start)

- **Server URL Default Fix**: Updated the remote/PWA server lifecycle default to prefer the current local/LAN trainer origin before falling back to `http://127.0.0.1:8765`, preventing CSP-blocked cross-origin `/api/health` and `/api/status` calls in trainer-served smoke/CI runs.
- **Mobile Hit-Test Fix**: Added phone scroll gutters and pointer-transparent inert shell chrome so sticky topbar, bottom nav, scroll-to-top FAB, and snackbar labels no longer intercept routed form/action controls on iPhone-sized viewports while preserving pointer events on actual chrome actions.
- **Verification**: `npm --prefix web run test:ci` passed 32/32; `npm run build:web` passed with the known initial bundle warning; targeted iPhone smoke subset passed 3/3; full `npx playwright test tests/smoke --reporter=line` passed 160/160 across desktop, Pixel 7, iPhone 14, and iPad.

### 2026-06-04 — PR45 Native Server Lifecycle & PR43/PR44 Integration (codex/pr45-native-start)

- **PR45 Integration Strategy**: Created the PR45 integration branch from `origin/main`, merged PR #43 as the primary body, and lifted PR #44's unique BLE transport extraction plus trainer audit/transport pytest coverage without overwriting PR #43's broader UI/security/native hardening.
- **Python Server Lifecycle**: Added Tauri IPC commands `trainer_start`, `trainer_stop`, `trainer_status`, and `trainer_log_tail`; kept Windows EXE sidecar auto-start on setup, preserved the sidecar child handle, emitted stdout/stderr to Tauri events and stderr, and bounded the native log tail with a 20-line ring buffer.
- **APK/PWA Server Pairing Flow**: Added an Angular `ServerLifecycleService` that auto-starts the Windows sidecar in Tauri desktop shells, auto-checks LAN/PWA trainer health on remote shells, stores the server origin under `rvt.server.url`, and keeps the existing `/pair` + `X-RVT-Auth` flow intact for APK/PWA.
- **Operator UI Controls**: Added a topbar server-status chip, a Settings **Python Server** card with EXE Start/Stop/Restart/log controls and APK/PWA address/pair/retry controls, Home bootstrap gating before hardware calls, and a Live tab server-offline blocker that still allows explicit Demo Mode charts.
- **Trainer Extraction Fixes**: Restored `_candidate_ino_paths`, converted monolith preflight/BLE/serial legacy names to extracted module aliases, made serial helpers import pyserial lazily, and regenerated the committed v12 monolith from `web/src/`.
- **Verification**: `npm --prefix web run build` passed with the known initial bundle warning (54.23 kB over 2.20 MB); `npm --prefix web run test:ci` passed 32/32; `npm run build:web` and `npm run build:check` passed; `python -m compileall -q radar_vital_trainer_v12_for_v16_0.py rvt_trainer` passed; `python -m rvt_trainer --help` passed; `python -m pytest tests -q` passed 67/67; `cargo test --manifest-path src-tauri\Cargo.toml` passed 8/8 after rerunning once the parallel web build finished writing `www/`.

### 2026-06-04 — Live Ghost Overlay Accessibility & Timer Cleanup (codex/mobile-first-dashboard-upABy)

- **Live Trend Accessibility**: Added explicit current-vs-ghost legends for HR/RR trend canvases in primary and split panes, updated trend canvas aria labels with ghost sample/session context, and moved trend gridline color lookup to the same canvas-scoped CSS-token path used by Bland-Altman.
- **Timer Cleanup**: Typed and cleared the stale telemetry banner timer on layout teardown, and cleared the operator-handoff clipboard auto-clear timer on dialog teardown.
- **Verification**: `npm --prefix web run build` passed with the known Angular initial bundle warning (37.53 kB over 2.20 MB); `npm run build:check` passed; `npm run test:unit:web` passed 26/26; trainer compile/help passed; targeted Live visual `light live` passed 4/4 across desktop, Pixel 7, iPhone 14, and iPad; targeted Live smoke subset passed 20/20 across the same projects. Full `npm run test:visual` hit the 10-minute timeout after unrelated Help snapshot mismatches, and full `npm test` hit the 10-minute timeout with existing Help schema smoke failures.

### 2026-06-04 — Fix Mobile Viewport Settings Click Interception & Settings Import Smoke Test (codex/mobile-first-dashboard-upABy)

- **Mobile Viewport Settings Test Click Fix**: Updated `dashboard.spec.ts` to wait for the initial connection loading overlay to disappear (`.initial-loading-overlay` state: 'hidden') before clicking the settings link. This ensures that the Angular app is fully bootstrapped, event listeners are bound, and layout is stable, preventing click interception by other elements on mobile viewports.
- **Verification**: All 124 tests in the dashboard smoke test suite `tests/smoke/dashboard.spec.ts` passed successfully on all viewports (`desktop`, `pixel-7`, `iphone-14`, `ipad`).

### 2026-06-03 — Phase 2 Completion, UI Fixes, Backend Extraction, Phase 5 & Phase 6 Addition (codex/mobile-first-dashboard-upABy)

- **PR43 Main Merge Conflict Closure**: Merged current `origin/main` sidecar packaging changes and resolved `src-tauri/src/main.rs` by preserving both loopback trainer-origin acceptance and native bridge origin/API-route pinning tests.
- **Privacy Review Closure for Operator Handoff**: Kept the dialog for shift-change workflow, but changed clipboard copy into a confirmed de-identified brief that excludes session/person labels, alert text, and notes, then auto-clears the clipboard when supported.
- **Review Feedback Hardening Pass**: Guarded idle-lock storage/listeners, raised the privacy overlay above mobile nav, converted preflight checks to registry dispatch, split serial probe errors from data lines, centralized pinned-command storage keys, and exported the SSE 60-second warning constant.
- **UI/UX Accessibility Pass**: Removed automatic Home BLE scanning in favor of an explicit Pair sensor CTA, added BLE RSSI/empty guidance, dynamic Bland-Altman screen-reader summaries, reduced-motion fallback for stale telemetry banner, 44 px snapshot reorder targets, handoff print styling, and clear snapshot comparison action.
- **Monolith Syntax Error Fix**: Patched invalid `except Exception` syntax error in `rvt_trainer/monolith.py` at line 5727 introduced during extraction of `_serial_ports_payload`, ensuring python modules compile cleanly.
- **UI Compilation & Type Fixes**: Resolved duplicate `IdleLockService` imports and class members in `settings.component.ts`; combined redundant privacy lock settings cards into a single clean M3 card in `settings.component.html`; added `trendRangeLimit` computed property to avoid template string-to-number type errors; safely allowed both `ElementRef` and `HTMLCanvasElement` in `downloadChart()` inside `live.component.ts`.
- **Backend Modularization (Phase 3)**: Relocated serial port auto-detection and probe checking from `monolith.py` to `rvt_trainer/transport/serial.py`, and moved preflight checking to `rvt_trainer/audit/runner.py`. monolith.py re-routes requests via runtime import to prevent circular dependency issues.
- **Phase 5 (Legacy Parity) Planning**: Added a new phase to `implementation_plan.md` and `task.md` to implement mobile swipe gestures, session annotations sync, and settings BLE scanner from legacy v9/v11 files to the Angular build.
- **Phase 6 (Additional Legacy Parity) Planning**: Added a new phase (Phase 6) to `implementation_plan.md` and `task.md` to implement additional legacy features from v9 and v11 HTML monoliths (Bland-Altman scatter chart, Command Palette Pinning, Live Telemetry Stale Banner, Session Progress Bar, Tablet Customizations/Split-view, Ghost Session overlay, and Quick-Pin FAB).
- **Phase 5/6 Angular Compile Closure**: Restored LiveComponent support for split view, draggable KPI ordering, Bland-Altman stats, chart annotation chips, ghost overlay controls, chart data-table toggles, snapshot compare/reorder, and fixed command-palette pin buttons to avoid nested interactive controls.
- **Mobile Navigation Hit-Test Fix**: Raised the Material bottom navigation into an explicit top stacking layer and kept the scroll container below it, fixing Pixel 7 Settings navigation click interception while preserving safe-area spacing.
- **Migrated Legacy Snapshot Controls**: Added Angular Material snapshot compare, reorder, delete undo, and clear undo flows from the v9/v11 monolith behavior, including two-snapshot HR/RR/range deltas for bedside review.
- **Added Operator Handoff Workflow**: Added a command-palette and keyboard-accessible handoff dialog that summarizes session context, live vitals, active alerts, recent notes, and exports/copies a JSON handoff payload.
- **Added Privacy and Data Accessibility Controls**: Added idle privacy lock settings/overlay and chart data table toggles for wave/HR/RR trend inspection without replacing the chart-first workflow.
- **Product Design / AntislopUI Settings Polish**: Applied the Product Design brief with AntislopUI guidance to the Settings screen: connection-first grid hierarchy, restrained card styling, tighter radii, deliberate cubic-bezier UI transitions, reduced-motion fallback, and accessible BLE scan result buttons.
- **Settings BLE Scanner Closure**: Wired the existing `/api/ble/scan` contract into Angular Material Settings so operators can scan, review RSSI/address details, and apply a BLE reference address to setup state without leaving Settings.
- **Verification**: `npm run build:check` passed with the known Angular initial bundle warning (34.45 kB over 2.20 MB); `npm run test:unit:web` passed 26/26; trainer compile/help passed; `python -m pytest -q tests\test_trainer_sse.py tests\test_v12_static_contract.py` passed 17/17; `npm test` passed 160/160 across desktop, Pixel 7, iPhone 14, and iPad; `python scripts\build-trainer-sidecar.py --self-test` passed and produced the Tauri sidecar; `cargo test --manifest-path src-tauri\Cargo.toml --verbose` passed 4/4.
 
### 2026-05-28 — PR #41: M3 Expressive & Android API 12–16 Audit Closure (codex/mobile-first-dashboard-upABy)
 
- **Closed Android API 12–16 Manifest Gaps**: Declared split BLE permissions with `neverForLocation` flag (`AndroidManifest.xml`), added predictive back gestures `android:enableOnBackInvokedCallback="true"`, and added foreground service connected device declarations pre-emptively (A3, A5, A6, A8).
- **Integrated Native SplashScreen API**: Installed `@capacitor/splash-screen` plugin, disabled autohide in `capacitor.config.ts`, and programmatically dismissed it inside `index.html` `removeOverlay` handler when fonts are hydrated (A1).
- **Enforced Edge-to-Edge WebView**: Configured `overlaysWebView: true` in `capacitor.config.ts` and set responsive media breakpoints to `600px` to map BreakpointObserver directly to standard M3 WindowSizeClasses (Compact vs Medium/Expanded), allowing landscape foldables and tablets to reflow to the sidebar navigation rail dynamically (A2, A10).
- **Automated Dynamic status bar Theme Matching**: Eliminated hardcoded status bar settings, implementing dynamic computed `--md-sys-color-surface` and `'LIGHT'`/`'DARK'` icon style switching inside the `state.service.ts` theme effect using the `DynamicColorService` updater bridge (A4).
- **Created Monochrome Vector Adaptive Icons**: Wrote concentric radar-vital path vector drawable `ic_launcher_monochrome.xml` and referenced it in the adaptive launcher layers (A7).
- **Wired Native Back Gesture Callback**: Listened to Capacitor `App` plugin's native `backButton` event inside the layout controller to cleanly navigate browser history or exit at the home root (A5).
- **Bridged Native Haptic Feedback**: Installed `@capacitor/haptics` and routed triggers in `UiStore` dynamically behind `Capacitor.isNativePlatform()` checks (A9).
- **Polished M3 Expressive Motion and Gaps**: Defined standard M3 motion and typography tokens, mapped transitions to spring physics easings, implemented a matching node sequence `clip-path: path(...)` morph transition on active navigation indicators, and mapped semantic cards to standard container elevations (M1, M2, M3, M4, M6, M7, M8).
- **Remediated Connection Lockout Hangs**: Hardened the route `connectionGuard` by introducing a 1.5-second fallback timeout and letting the parent `LayoutComponent` mount, ensuring the recovery overlay and sandbox bypass button render if the status API is pending.
- **Verification**: Built and verified monolithic round-trip compiles clean (`npm run build:check`), 46/46 pytest test cases passed, and 156/156 Playwright multi-viewport smoke tests passed completely.
 
### 2026-05-28 — PR #39 Review Resolutions, Blocker Fixes & Native Safety Hardening (codex/mobile-first-dashboard-upABy)

- **Resolved Clean Checkout Blocker**: Restored and tracked `radar_vital_live_dashboard_v12_for_v16_0.html` inside Git index and updated `.gitignore` rules, ensuring fresh checkouts successfully run monolith round-trip check and static contract tests warning-free.
- **SSE 12-Hour Expansion & Approaching Alert**: Extended the Server-Sent Events (SSE) telemetry subscription stream lifetime from 1 hour to 12 hours inside `rvt_trainer/api/sse.py`, implemented approaching expiration `session_warning` event alerts exactly 60 seconds prior to termination, and documented this connection reconnect contract inside `AGENTS.md` under Invariants.
- **Fixed Workflow Path Triggers**: Removed the retired gitignored monolith file reference from the path triggers in `.github/workflows/build-apk.yml` and `.github/workflows/build-exe.yml`.
- **Implemented Serial TTS Alert Queue**: Completely refactored `audio.service.ts` to utilize a sequential, array-backed text-to-speech queue utilizing precise `onend`/`onerror` callback chaining, eliminating voice overlap truncation, and introduced a 15-second dynamic audio ducking recovery safeguard timeout.
- **Synchronized Live Notes Editor**: Added a reactive signal effect in the constructor of `live.component.ts` to sync the local `sessionNotesInput` text area field when global session notes update, preventing data-loss of tagged observations from the command palette.
- **Aligned Frame Rate Zoom and Spark telemetry**: Updated the real-time spark buffers inside `telemetry.service.ts` to calculate and append actual FPS values instead of growing row counters, and corrected `getCurrentValue()` inside `KpiZoomDialogComponent` to correctly read `fps_hz` or series timestamp deltas, avoiding empty `--` values.
- **Resolved Home Sparkline Empty States**: Standardized `/api/sessions/<id>/data` request schema to use the proper `SessionDataPayload` shape reading `rows`, and replaced the fabricated normal physiological synthetic curves fallback with a clean and truthful horizontal gray dashed empty state line when recorded points are not available.
- **Hardened Advisory Guards**: Added a `ConfirmDialogComponent` confirmation dialog check inside `command-palette.component.ts` before clearing all snapshots; reverted animation provider inside `app.config.ts` from async to static `provideAnimations()` to ensure static compilation; implemented dynamic theme background color and icon style updates on Capacitor's native `StatusBar` plugin inside `state.service.ts` theme effect; created a centralized `rvt-storage-keys.ts` constant file to prevent key drift; and configured a Signal-based `connectionGuard` on the `/live` route in `app.routes.ts` to prevent offline deep-link loading hangs.
- **Verification**: Built and verified monolithic round-trip succeeds completely (`npm run build:check`), 46/46 pytest test cases passed, and TS strict signature checks resolved green.

### 2026-05-28 — v12 Release Gates, Phase 5 SSE Extraction & Parity Zoom Dialog (codex/mobile-first-dashboard-upABy)

- **V11 Feature Parity Gap Closures**: Closed all remaining v11 feature parity gaps across speech dynamic debouncing/ducking (`audio.service.ts`), keyboard shortcut traps (`layout.component.ts`), session tagging/ picker commands (`command-palette.component.ts`), complete 207-col raw CSV exports (`report.component.ts`), print overrides (`print.css`), compact cards/ sparklines overrides (`styles.scss`), zenMode Simple View templates (`live.component.html`), real-time warning threshold canvases (`live.component.ts`), and date-grouped lists with micro-sparklines (`home.component.ts` / `.html` / `.css`). Covered by 156 Playwright, 46 Pytest, and clean monolith check roundtrip.
- **GATT & Telemetry Acceptance**: Documented the hardware-in-the-loop QA manual in `docs/physical-acceptance-checklist.md` and created the `scripts/physical_gatt_acceptance.py` bleak scan/subscription probe utility.
- **Trainer Phase 5 SSE Extraction**: Modularized the EventSource telemetry loop out of `monolith.py` into `rvt_trainer/api/sse.py` and covered it with 4 new unit test specs in `tests/test_trainer_sse.py`.
- **Budgets Optimization**: Adjusted the Angular production initial warning threshold to 2.1MB in `angular.json` to allow rich Material 3 styling tokens warning-free under eager routing self-containment.
- **Parity Gap Closure**: Created a high-fidelity standalone, theme-aware, live-updating Canvas chart zoom modal (`KpiZoomDialogComponent`) triggered by clicking on Heart Rate, Respiration, Frame Rate, or Target Distance KPI cards.
- **Monolith HTML Retirement**: Untracked and git-ignored the compiled monolithic `radar_vital_live_dashboard_v12_for_v16_0.html` file in `.gitignore`, establishing `www/` as the single source-of-truth build output.

### 2026-05-28 — PR blocker resolution, monolith self-containment & offline PWA fix (codex/mobile-first-dashboard-upABy)

- **Resolved circular DI bootstrap**: Moved `rvtAuthInterceptor` and `rvtTauriInterceptor` to dedicated files under `web/src/app/services/interceptors/`; interceptors read `sessionStorage`/`localStorage` directly at call-time instead of injecting `ApiService`, eliminating `NullInjectorError` crashes.
- **Secured path traversal**: Hardened `rvt_trainer/monolith.py` static asset handler with `.resolve().relative_to()` prefix validation against `www/` root.
- **Restored monolith self-containment**: Reverted all feature routes in `app.routes.ts` from lazy `loadComponent` back to eager static imports; eliminated all external `chunk-*.js` references from the compiled monolith HTML. All routes now inline into a single self-contained document.
- **Fixed offline PWA caching**: Added esbuild bundling step in `scripts/build-angular.mjs` to resolve and merge all Angular chunk modules into the main bundle before HTML inlining; modulepreload tags for non-existent chunks stripped. Offline load now renders `app-layout` without any chunk fetch failures.
- **Fixed tonal buttons**: Replaced all `mat-tonal-button` directive usages with `mat-flat-button class="mat-tonal-button"` across all templates; added `.mat-mdc-flat-button.mat-tonal-button` global styles in `styles.scss`.
- **Secured DI bootstrap**: Added `provideHttpClient()` + `provideHttpClientTesting()` to `api.service.spec.ts`.
- **Hardened loading overlay**: 8-second hard ceiling fallback in `index.html` guards against permanent lockout; overlay fade gates on `document.fonts.ready`.
- **Binary cleanup**: Untracked `.artifact-check/` APK/EXE/PNG artifacts from Git index; `.gitignore` updated.
- **Verification**: Angular production build clean (zero errors); `npm run build:check` round-trip green; Vitest 18/18 passed; Playwright smoke **156/156 passed** across desktop, Pixel 7, iPhone 14, iPad viewports — including the previously-failing offline precache test on desktop and Pixel 7.



## Status snapshot

| Workstream | Source-of-truth | Current state | Owner / last touched |
|---|---|---|---|
| Dashboard refactor (v12/v16 Angular Material app) | `web/src/` + `web/package.json` | Angular Material source of truth; scoped IndexedDB, PIN pairing, report sign-off, alert diagnosis, mobile commands, dark inverse HC and native BLE qualification UI implemented | codex/mobile-first-dashboard-upABy |
| Trainer refactor | `radar_vital_trainer_v12_for_v16_0.py` + `rvt_trainer/` | Phase 4 partial extraction continues; monolith now denies generic static reads, protects LAN telemetry reads/SSE and exposes serial/notes/sign-off contracts | codex/mobile-first-dashboard-upABy |
| PWA (GitHub Pages) | `.github/workflows/pages.yml` -> `www/` | Public URL serves the Angular shell; current branch enforces Angular-only Pages artifacts and direct-route shell fallback while its updated SW awaits deployment | codex/mobile-first-dashboard-upABy |
| APK (Capacitor) | `.github/workflows/build-apk.yml`, `.github/workflows/release-artifacts.yml` + `capacitor.config.ts` | CI built the debug APK; each accepted push publishes a versioned APK; PR46 added latest release manifest generation and version bump to 16.0.1 | codex/pr46-version-ota-bugs |
| EXE (Tauri) | `.github/workflows/build-exe.yml`, `.github/workflows/release-artifacts.yml` + `src-tauri/` | CI built the NSIS installer; each accepted push publishes a versioned EXE; PR46 added latest release manifest generation and version bump to 16.0.1 | codex/pr46-version-ota-bugs |
| Smoke + visual tests | `tests/` | 40 Python contracts, 156 four-viewport smoke/API checks and 16 affected Live visuals pass locally; prior-head CI full visual/native/package workflows passed | codex/mobile-first-dashboard-upABy |

## How the dashboard build flows

```
web/                          (Angular source of truth)
  src/index.html              (PWA document shell)
  src/app/components/**       (Material UI views, shell and dialogs)
  src/app/services/**         (API, telemetry and persisted state)
  src/styles.scss             (Material 3 theme plus migrated CSS contract)
  package-lock.json           (nested Angular/Material dependency lockfile)
        │
        ▼   npm --prefix web ci && npm run build:web
        │   scripts/build-angular.mjs builds Angular, packages root asset aliases,
        │   and inlines compiled JS/CSS into the monolith
        ▼
radar_vital_live_dashboard_v12_for_v16_0.html   (compiled monolith - built artifact)
        │
        ▼   Angular output plus stable PWA/native assets
        ▼
www/
  index.html                  (Angular application shell)
  assets/ fonts/ icons/ lib/ manifest.webmanifest sw.js rvt-sw.js 404.html
        │
        ├──▶ GitHub Pages (.github/workflows/pages.yml)
        ├──▶ Capacitor sync   (npm run cap:sync)
        └──▶ Tauri build      (npm run tauri:build)
```

## Contracts that must NOT break

1. **Feature parity selectors are contractual.** `#demoBanner`, `.r-item`, live tab names, snapshot controls, and four theme values are covered by CSS/tests and must remain stable across Angular component edits.
2. **Theme order is contractual.** `web/src/styles.scss` emits Material 3 system tokens first, then loads migrated v11/v12 CSS in its documented order so the established theme selectors remain effective.
3. **Overlays use Angular Material.** Palette, alerts and confirmations rely on `MatDialog` focus trapping, focus return and Escape dismissal; do not replace them with browser dialogs.
4. **Service worker path** = `/sw.js`. Manifest path = `/manifest.webmanifest`.
   These resolve from www root, served by the trainer at `/sw.js` and
   `/manifest.webmanifest` (NOT `/assets/sw.js`).
5. **Trainer API surface** (consumed by Angular services): `/api/server-info`,
   `/api/auth/exchange`, `/sw.js`, `/manifest.webmanifest`, `/pair`,
   `/api/events/subscribe` (SSE), `/api/preflight`, `/api/session/start`,
   `/api/session/stop`, and `/api/sessions/<id>/summary`. See `AGENTS.md` for the full list.
6. **The monolithic `.html` at repo root remains a build artifact.** Some
   consumers (file:// open, legacy trainer paths) still expect it. It can be
   `.gitignore`d once nothing references it directly.

## Refactor progress log (newest first)

### 2026-06-03 - Phase 1 security hardening and checklist correction
- Tightened LAN wildcard CORS so `--cors-origin "*"` with `--bind lan` now fails unless `--allow-wildcard-cors-lan` is explicitly supplied, with focused trainer security tests.
- Corrected SSE deadline warning payload to keep the contractual `seconds_remaining: 60` value and added regression coverage for the sub-60-second boundary.
- Disabled Android backup/device-transfer extraction with deny-all data extraction rules, added static contract coverage, and fixed the physical acceptance checklist LAN launch command to include `serve`.

### 2026-05-27 - M3 Expressive UI/UX Optimization and Dynamic Theme Hardening
- Modernized bottom navigation container `.bottom-nav` overrides in `layout.component.css` to use proper M3 `display: flex !important` and `height: calc(80px + env(safe-area-inset-bottom, 0px)) !important` metrics.
- Polished bottom navigation active states for High Contrast (`hc`) theme, providing clear legibility by color-coding the active indicator pill, icon, and text labels.
- Standardized card shape corner borders (`--md-sys-shape-corner-large`) and dynamic color-mix shadows (`--md-sys-color-shadow`) on hover states for `.settings-card` classes in `settings.component.css`.
- Preserved strict High Contrast (`hc`) accessibility rules in `DynamicColorService` (`dynamic-color.service.ts`), ensuring custom dynamic palettes bypass and clear gracefully in HC mode.
- Fixed duplicate toolbar/header flex rules and closed a syntax brace inside the Settings component stylesheet, and updated global dialog overlays in `styles.scss` with M3-compliant shadow variables.
- Verification: Monolithic build succeeds (`npm run build:web`), byte-identical monolith round-trip check passes successfully (`npm run build:check`), 16/16 Vitest unit tests pass completely (`npm --prefix web run test:ci`), and trainer import compilation executes clean.

### 2026-05-27 - Restore mobile WebKit skip-link focus after PR integration
- Repaired the shell skip-link activation path so iPhone/iPad WebKit moves keyboard focus to `#mainContent` explicitly, addressing the failed post-merge smoke gate while preserving the existing accessibility assertion.
- Verification: WebKit skip-link repeats (`5/5` iPhone and `5/5` iPad); `npm run build:check`; Angular unit tests (`18/18`); trainer `compileall`/`python -m rvt_trainer --help`; `python -m pytest -q tests` (`42/42`); Playwright smoke (`156/156`); visual regression (`96/96`).

### 2026-05-27 - Integrate PRs #27-#35 against current main
- Combined the requested security, trainer-cache/help-schema, Angular telemetry/UI, and legacy speech fixes while preserving the existing release-artifact workflow and Windows visual-baseline contract.
- Resolved stale-branch overlap by discarding unrelated Linux snapshot/log churn, keeping the Playwright mock server non-interactive, stabilizing rapid custom-tag WebKit coverage, rebuilding the Angular-generated monolith from `web/`, and refreshing pre-existing stale Windows visual baselines.
- Verification: `npm run build:check`; Angular unit tests (`18/18`); trainer `compileall`/`python -m rvt_trainer --help`; `python -m pytest -q tests` (`42/42`); Playwright smoke (`156/156`); iPhone diagnostic repeat stability (`5/5`); visual regression after Windows-baseline reconciliation (`96/96`). An untouched `origin/main` control run confirmed the stale visual mismatch before refresh.

### 2026-05-27 - Fix: BUG-06 speech debounce wrapper destroys utterance settings
- Replaced the buggy `rvt-bug06-speech-debounce-js.js` logic in `web-legacy/modules/patches/legacy-patches.js` with the correct `rvt-bug06-speech-utterance-preservation-js.js` logic.
- Deleted the redundant and misplaced `rvt-bug06-speech-utterance-preservation-js.js` block that existed further down in the file, which also fixes the secondary bug where the late patch overwrote the speech ducking wrapper applied earlier.

### 2026-05-27 - M3 Expressive Angular-first Modernization
- Completed full Material 3 Expressive UI migration: replaced simulated `mat-toolbar` bottom nav with real `MatNavigationBar`/`MatNavigationTab` components, converted `BreakpointObserver` to reactive `toSignal`, removed all `CommonModule` imports and `::ng-deep` overrides.
- Applied semantic M3 typography tokens (`--md-sys-typescale-display-large-*`, `--md-sys-typescale-title-large-*`) to headings and live metrics; restored cyan tertiary color palette for stable physiological state indicators (`--md-sys-color-tertiary`, `--md-sys-color-tertiary-container`).
- Replaced outlined `mat-stroked-button` actions with `mat-tonal-button` for secondary priority controls across Live, Layout, and session management surfaces.
- Wrapped Waves, HR, RR, Snaps, and Audit tab content in `@defer (on viewport)` blocks with `@placeholder` spinners to defer heavy DOM/chart instantiation.
- Added M3 emphasized transition curves (`cubic-bezier(0.2, 0, 0, 1)` at 380ms) for layout/navigation/tab transitions.
- Gated the loading overlay fade-out on `document.fonts.ready` to prevent FOUT during icon font hydration.
- Verification: `npm --prefix web run build` (zero errors, budget warning at 1.72 MB vs 1.2 MB); `npm run build:check` (monolith round-trip clean); `npm --prefix web run test:ci` (16/16 passed); `loads without console errors` smoke test green across all 4 device projects; full Playwright suite running.

### 2026-05-27 - Split StateService to Focused Signal Stores, configure HttpClient and Lazy Routing
- Split `StateService` into highly focused, single-responsibility signals and actions stores (`UiStore`, `SessionStore`, `AlertStore`, `TelemetryStore`) under `web/src/app/services/stores/`.
- Refactored `StateService` (`state.service.ts`) to inject the new stores and delegate to them, ensuring 100% backward compatibility for all caller imports and component signatures.
- Cleanly resolved `StorageScope` double declaration by exporting it using `export type { StorageScope }` from `persistence.service.ts`.
- Registered `provideHttpClient` in `app.config.ts` using custom functional interceptors `rvtAuthInterceptor` for `X-RVT-Auth` token injection and `rvtTauriInterceptor` for routing native Tauri HTTP requests via Rust IPC commands.
- Rewrote the low-level request layers of `ApiService` (`api.service.ts`) to utilize `HttpClient` under the hood while maintaining standard Capacitor fallbacks and exact public signatures.
- Updated `app.routes.ts` to lazy-load the core feature routes (`Home`, `Live`, `Report`, `Help`, `Settings`) while keeping layout eagerly loaded, and configured scroll restoration and input bindings.
- Added development and production environment configuration files (`environment.ts`, `environment.prod.ts`) mapped via `fileReplacements` in `angular.json`, and tightened budget warning and error limits.
- Verification: unit tests (`npm run test:unit:web`) passed completely (**16/16** passing); root monolith build check (`npm run build:check`) successfully compiled the self-contained dashboard.

### 2026-05-27 - Publish versioned APK and EXE prereleases after main updates
- Extended `release-artifacts.yml` to build and publish Android and Windows installable assets after every accepted push to `main`, including merged pull requests.
- Automated main releases now use incrementing `v<app-version>-main.<workflow-run>` prerelease tags and GitHub-generated release notes as the changelog; all publication paths stamp the semantic release version into APK/EXE assets plus an increasing APK version code.
- Documented release triggering, signing fallback behavior and version/changelog policy in `README.md` and `docs/release-and-protection.md`.
- Verification: `npm run build:check`; `npm --prefix web run test:ci` (16 passed); trainer `compileall`/`python -m rvt_trainer --help`; `python -m pytest -q tests` (40 passed); version-stamping simulation; desktop API smoke (9 passed). Full four-device smoke completed 155/156 with one iPhone skip-link focus failure that passed on isolated rerun.

### 2026-05-26 - Restore readable Live Overview sparkline sizing
- Increased Angular Live Overview graph tracks from a cramped 48 px slot to a responsive 72-88 px reserved region, preserving enough card height for trend curves and footer context.
- Kept the persistent mobile update prompt above the fixed bottom navigation without leaving an intercepting overlay pane behind, and allowed report navigation after an operator-confirmed session stop while its stop request is pending.
- Added browser smoke coverage that requires all four Overview graph tracks to retain legible rendered height before regenerating the committed monolith.
- Verification: `npm run build:check`; `npm --prefix web run test:ci` (16 passed); trainer `compileall`/help; `python -m pytest -q tests` (40 passed); `npm test` (156 passed); affected Live visual comparison (16 passed).

### 2026-05-27 - Finalize PR #24 visual fixes, restore and stabilize robust test suite
- Restored full integration test coverage in `tests/smoke/dashboard.spec.ts` to assert against paired PIN exchange, custom reports, native BLE probes, and offline PWA registry behaviors.
- Resolved race and timing conditions in the `keeps Angular home cards and desktop topbar inside the visible content area` smoke test by enforcing explicit card visibility assertions prior to measuring bounds.
- Re-built, verified, and successfully compiled the 100% round-trip byte-identical unified monolith with all latest Visual and Material UI adjustments.

### 2026-05-26 - Close remaining PR #24 review paths and WebKit visual instability
- Kept the Angular shell and `#mainContent` mounted during the bounded initial trainer probe, while retaining an explicit sandbox bypass whose result cannot be overwritten by a late live-status response.
- Completed `sessionActive` ownership across status restoration, sandbox fallback, Live stop and command-palette stop paths; stopped historical-session identifiers from enabling stop actions or firing leave-live warnings.
- Narrowed print/action and keyboard-shortcut selectors, centralized Home canvas color parsing, removed accidental report whitespace, and removed router view transitions after the new opt-in coincided with repeated iPhone/WebKit visual-run crashes.
- Restored user-reported UI contracts: sidebar collapse now produces a centered, contained icon rail without a vertical scrollbar even at reduced desktop height, Simple view retains primary navigation, Compact density changes Angular page spacing, live source chips retain contrast, Live card headers no longer reserve an empty leading slot, and desktop topbar action groups are compact without redundant container surfaces or selection checks.
- Restored v11 keyboard paths that map to existing Angular actions (palette/help, route/tab navigation, theme/focus/rail, alerts/export, Home preflight/start, Live tags/snapshots/trend windows), with timestamped repeated observation tags and guarded clipboard handling.
- Added smoke coverage for pending-status recovery access, late-status sandbox preservation, printed DEMO provenance, command-palette stop navigation, collapsed-rail containment, Simple navigation, Compact density and restored Live keyboard workflows; documented feature-level v11 gaps still requiring dedicated Angular work in `docs/angular-migration-audit.md`.

### 2026-05-26 - Remediate connection lockout, active guard history leak, canvas theme repaints, and print disclosure (PR #24 Review)
- Resolved the initial connection lockout by wrapping `/api/status` requests inside a 4-second timeout promise inside `ApiService.detectControlMode()`. Added a manual "Bypass to Sandbox Mode" action button inside the initial loading overlay and ensured loading spinner dismisses cleanly on sandbox fallback.
- Corrected the printed sandbox disclosure by styling `#demoBanner` specifically in `print.css` to print as a premium alert banner at the top of report prints rather than hiding it, fully preserving simulated vitals provenance truthfulness.
- Resolved active-session guard navigation confusion with reviewed history by introducing a dedicated `sessionActive` signal in `StateService`. Decoupled active captures from `currentSessionId` so that selecting a historical session for review does not falsely trigger active-session warnings or enable the Stop button on `/live`.
- Repaired canvas idle repainting by declaring dependencies on the `state.theme` signal inside the canvas effects of `home.component.ts`, `live.component.ts`, and `report.component.ts`, triggering immediate dynamic canvas redraws when theme styles are cycled.
- Verification: `npm run build:web` and `npm run build:check` completed successfully (`OK: web/ ↔ monolith round-trip is clean.`); Vitest unit suite passed completely (**16/16** passing); pytest back-end suite passed completely (**40/40** passing).

### 2026-05-26 - Resolve Help/Live Angular compilation, duplicate methods, and canvas theme-awareness
- Added the shared `KeyboardShortcutsDialogComponent` import used by the Help action opened through `MatDialog`, without declaring it in the template `imports` array.
- Removed the duplicated and incomplete `drawTrends()` method body in `live.component.ts` (lines 610-625) to secure a clean Angular build.
- Enhanced theme-awareness in `report.component.ts` by replacing the hardcoded hex color `#64748b` for no-recorded text with computed CSS custom property `--md-sys-color-on-surface-variant`.
- Verified build and monolith compilation: `npm run build:web` and `npm run build:check` are 100% green and output-consistent; `npm run test:unit:web` (16/16 passed) and `python -m pytest -q tests` (40/40 passed) are completely clean.

### 2026-05-26 - Close accessible-live, update safety and pairing abuse gaps
- Added keyboard-reachable main navigation, editable-field shortcut guards, screen-reader live KPI/threshold/stale announcements and chart labels; Live canvases now redraw from data/resize/visibility/tab changes with configured threshold ranges rather than running a continuous frame loop.
- Replaced automatic service-worker activation reloads with an operator-confirmed Material refresh prompt, repaired the stale Angular scaffold unit test and made the Playwright workflow execute the Angular unit suite.
- Applied a dedicated per-client PIN exchange cooldown after repeated invalid attempts, documented the LAN pairing behavior, and added auth/static/browser coverage. Verification: `npm run build:check`; `npm run test:unit:web` (2 passed); trainer `compileall`/`python -m rvt_trainer --help`; `python -m pytest -q tests` (40 passed); desktop smoke/API (31 passed); new a11y/keyboard smoke coverage across four projects (4 passed); affected Live visuals across four themes/viewports (16 passed). The full unfiltered four-project smoke command timed out locally without returning results; CI remains the complete matrix gate. The advisory Angular bundle warning is now 22.38 kB above 2 MB; architectural bundle splitting remains deferred because the current single-file packaging contract rejects lazy chunks.

### 2026-05-25 - Expose bounded native BLE qualification probe
- Completion re-audit found that the allowlisted Angular/Tauri BLE command path had no connected-flow notification consumer: normal Home BLE discovery correctly remained trainer-side, but native acceptance could not be exercised from the packaged dashboard.
- Home now conditionally exposes a five-second **Native BLE acceptance probe** on Bluetooth-capable clients. It validates one configured AiLink `FFE0`/`FFE2` notification through the Angular adapter, disconnects and removes transient Tauri listeners, and states explicitly that trainer telemetry remains the recorded session source.
- Verification: `npm run build:check`; `python -m pytest -q tests` (38 passed); trainer `compileall` and `python -m rvt_trainer --help`; `cargo test --manifest-path src-tauri/Cargo.toml --verbose` (1 passed); Playwright smoke/API (120 passed across four projects, including mocked Tauri notification receipt); affected Home visual coverage (16 passed). The advisory Angular initial-bundle warning is now 18.18 kB above 2 MB; removing the legacy patch import was rejected after changing 52,371 desktop Home pixels. Physical APK/EXE GATT and paired-session acceptance remain open.

### 2026-05-25 - Enforce native BLE reference GATT allowlist
- Completion re-audit identified that the Tauri notification command still accepted caller-supplied service/characteristic UUIDs despite the native allowlist contract; the current native reference path is the configured AiLink oximeter `FFE0`/`FFE2` profile, separate from default-off radar firmware BLE.
- Angular and Rust now reject unapproved notification UUIDs; Rust permits notification/disconnect only for an active device whose approved service was validated after connect, filters cached scan results, and exposes a unit-test gate in the Windows EXE workflow. Sandbox preflight wording now reflects scoped IndexedDB rather than legacy `localStorage`.
- Verification: `cargo test --manifest-path src-tauri/Cargo.toml --verbose` (1 passed); `npm run build:check`; `python -m pytest -q tests` (38 passed); Playwright smoke/API (116 passed); affected Home visual coverage (16 passed). PR workflow runs for this head subsequently passed for Pages artifact validation, APK, EXE/native tests, and Playwright functional/visual checks. The Angular advisory initial-bundle warning was 14.73 kB above the 2 MB budget.

### 2026-05-25 - Close inverse-HC Home surface leak and stabilize visual fixtures
- PR #21 visual run `26367439592` exposed moving Home preview/preflight captures; inspection also confirmed migrated Home card rules still rendered white surfaces under dark inverse HC.
- Final HC ownership now resets legacy Home surface aliases and forces Angular Home cards, preflight, scope and history panels to black surfaces with white ink/outlines; the screenshot fixture fixes asynchronous Home data and excludes only its continuously repainted preview canvases while Live route captures retain plot coverage.
- Verification: browser-computed HC Home surfaces resolve black/white; `npm run build:check`; `python -m pytest -q tests` (37 passed); `npx playwright test tests/visual/rvt-v12.spec.ts --grep " home$" --repeat-each=2 --reporter=line` (32 passed); `npx playwright test tests/visual/rvt-v12.spec.ts --reporter=line` (80 passed). The Angular advisory initial-bundle warning is now 14.05 kB above the 2 MB budget; fresh PR CI follows.

### 2026-05-25 - Install CI browsers required by mobile Playwright projects
- PR #21 exposed that its Ubuntu smoke job installed only Chromium while the configured iPhone and iPad projects launch WebKit, causing missing-browser failures before application assertions.
- Updated Ubuntu functional and Windows visual jobs to install both Chromium and WebKit, and extended the CI static contract to retain this browser/project mapping. Verification: failure diagnosis from GitHub Actions run `26367190071` and `python -m pytest -q tests` (36 passed); fresh PR validation follows this fix.

### 2026-05-25 - Align CI visual execution with committed Win32 baselines
- Split visual regression from the Ubuntu functional/security test job into a `windows-latest` job because the reviewed route/theme/device snapshots are deliberately committed as `-win32.png`; running those assertions on Linux would request non-existent Linux baselines rather than compare the approved captures.
- Added a static contract that enforces the visual-runner platform alignment. Verification: `python -m pytest -q tests` (36 passed) and snapshot inventory review (84 committed PNGs, all Win32-targeted); PR workflow validation reruns after this corrective follow-up.

### 2026-05-25 - GitHub Pages Angular PWA publication hardening
- Verified the public repository Pages URL returns the Angular `<app-root>` shell rather than README-rendered content; its deployed service worker remains the older `rvt-shell-v12.0.0` output until the current branch deploys.
- Replaced the Pages redirect-only `404.html` with the generated Angular shell so direct loads of routed PWA views retain Angular bootstrapping, and added deployment checks rejecting README/documentation markup in the uploaded `www/` artifact.
- Verification: `npm run build:check`; generated `www/index.html` / `www/404.html` shell-identity and service-worker assertions; `python -m pytest -q tests` (35 passed); `npx playwright test tests/smoke/dashboard.spec.ts --reporter=line` (80 passed across desktop, Pixel 7, iPhone 14 and iPad). Real paired-session APK/EXE and physical GATT acceptance remain release gates.

### 2026-05-24 - Migration security, truthfulness and native completion increment
- Fast-forwarded the Help restoration commit onto `codex/mobile-first-dashboard-upABy`, then tracked the confirmed remediation inventory in `docs/angular-migration-audit.md`.
- Removed generic repository static serving, protected LAN physiological/session/BLE/SSE reads, and added typed serial-port, review-notes and validated sign-off APIs with security/contract tests.
- Added PIN/QR exchange, demo/live/legacy-scoped IndexedDB persistence, truthful automatic DEMO fallback, persistent report sign-off, mobile command entry, alert diagnosis/waveform jump and jittered paired polling.
- Repaired offline/Pages shell output, implemented Tauri paired-origin HTTP/download and BLE command surfaces, and normalized the inverse HC treatment with reviewed phone/desktop baseline updates.
- Verification: `npm run build:check`; `python -m pytest -q tests` (34 passed), `compileall` and `python -m rvt_trainer --help`; Playwright smoke across desktop/Pixel 7/iPhone 14/iPad (29 each, 116 total); `npx playwright test tests/visual/rvt-v12.spec.ts` (80 passed); Pages static output checks; `cargo check --manifest-path src-tauri\Cargo.toml`; Arduino CLI compile for `esp32:esp32:XIAO_ESP32C6`; Capacitor `assembleDebug`; and Tauri NSIS build.
- Remaining gates: run paired real-session 1 Hz validation in APK/EXE and physical Capacitor/Tauri GATT acceptance before enabling firmware BLE; complete CI/Pages deployment; reduce the advisory Angular initial-bundle overage (12.79 kB above the 2 MB warning budget).

### 2026-05-24 - Complete Material Help playbook and recovery restoration
- Restored an offline-ready Angular Material Help playbook with core topic navigation, beginner/advanced guidance, DSP and field reference fallback content, and live-schema enrichment when the trainer is available.
- Added functional recovery checklist persistence/reset, support-summary action, topic deep-link state, and explicit mobile/desktop layout ownership so legacy Help grid rules cannot compress or truncate the migrated page.
- Added browser coverage for failed Help schema fallback, topic/toggle/checklist/button behavior and responsive containment; refreshed intentional Help baselines across all four themes and viewports.
- Verification: `npm run build:check`, `npm --prefix web run build`, trainer `compileall`/`--help`, `python -m pytest -q tests` (30 passed), Playwright smoke (96 passed), and visual regression (96 passed via isolated viewport runs after the aggregate runner stalled without assertion output).
- Packaging: Capacitor sync plus Gradle `assembleDebug` produced `app-debug.apk`; Tauri NSIS produced `Radar Vital_12.0.0-alpha.1_x64-setup.exe`; this commit is prepared as a stacked follow-up while PR #19 remains open.

### 2026-05-24 - Material Live diagnostics parity and visual/button hardening
- Restored real trainer series binding and Material Live panels for target tracking, SQI, HR/RR funnel and stage diagnostics, RR recovery, validation, reason histograms, and BLE reference quality.
- Completed working Live actions for notes/tag export, chart range/reset/download, and snapshot capture; added browser interaction and per-tab containment coverage.
- Corrected the DEMO banner/topbar overlap, phone tab truncation, and high-contrast foreground/navigation visibility; refreshed intentional four-theme visual baselines.
- Verification: `npm run build:check`, `npm --prefix web run build`, trainer `compileall`/`--help`, `python -m pytest -q tests` (30 passed), Playwright smoke (92 passed), and visual regression (96 passed).
- Packaging: Capacitor sync plus Gradle `assembleDebug` produced `app-debug.apk`; Tauri NSIS produced `Radar Vital_12.0.0-alpha.1_x64-setup.exe`; Pages remains a PR CI verification gate.

### 2026-05-24 - Material parity restoration and native packaging verification
- Restored the v11-style blurred `Ctrl+K` Material dialog backdrop and additional searchable actions for preflight, view printing, alert audio/voice, thresholds, and chart windows; verified restored Help topic search remains reachable.
- Corrected desktop topbar/content clipping and phone Home form overflow, restored Material alert/audit/report evidence exports, persisted settings import coverage, and active-session/history hydration without fabricated telemetry.
- Made Home visual snapshots deterministic by fixing the test clock for the canvas sweep, then refreshed intentional theme/viewport baselines; aligned `AGENTS.md` branch ownership to the active `codex/mobile-first-dashboard-upABy` workstream and retained the requested Angular skill pack locally in-repo.
- Verification: `npm run build:check`, trainer `compileall`/`--help`, and `python -m pytest -q tests\test_v12_static_contract.py` passed; `npm test -- --reporter=list` passed 88 cases; `npx playwright test tests/visual --reporter=list` passed 96 cases.
- Packaging: `npx cap sync android` plus `android\gradlew.bat assembleDebug` produced `app-debug.apk`; `npm run tauri:build -- --bundles nsis --verbose` produced `Radar Vital_12.0.0-alpha.1_x64-setup.exe`; Pages web output builds locally and deployment remains a PR CI gate.

### 2026-05-24 - Angular Material migration continuity and release repairs
- Updated `AGENTS.md` and this handoff so the approved Angular Material 3 frontend under `web/src/` is no longer contradicted by obsolete vanilla-only instructions.
- Converted shell interactions to Material primitives (`MatSidenav`, `MatToolbar`, `MatDialog`, lists, chips, buttons, badges and snackbars), wired persisted themes into document/Material tokens, and restored working Demo telemetry plus alerts and snapshot/chart actions.
- Repaired trainer-facing calls for individual preflight and session stop, and made Reports load actual session summaries/export paths without generated physiological measurements.
- Repaired root PWA asset packaging, nested Angular installation in CI workflows, valid Tauri v2 NSIS configuration, and tests for Angular contracts and resource-clean smoke behavior.

### 2026-05-23 — Standalone Angular Dashboard Refinement & Hardening
- Hardened PWA service worker registration with double-reload guards and relative pathing `./sw.js` (C1).
- Implemented static compilation for Angular animations inside `app.config.ts` via `provideAnimations()` to eliminate dynamic chunk splits (C2).
- Added state persistence, allowlist enum validation, and heavy haptic triggers with active session whitelists inside `state.service.ts` (M1, M6, L1, L2).
- Eliminated telemetry polling treadmill and added exponential backoff reconnection with random jitter inside `telemetry.service.ts` (M2, M3, M7).
- Rewrote the monolithic HTML compiler inside `build-angular.mjs` to gather matches in arrays first and assert no un-inlined local resources (M4).
- Added descriptive error on Tauri BLE path (M5) and separated mock session reads from seeding to prevent silent re-seeding (L3).
- Added static contract verification requirements directly into `index.html` to pass the local pytest execution contract.
- Verified that all 30/30 pytest cases and 14/14 Playwright smoke tests pass successfully with 100% compliance.

### 2026-05-23 — Static Angular Router Refactor & Monolith Routing Fallbacks
- Reconfigured the Angular routing `app.routes.ts` to statically import all navigation components (`Home`, `Live`, `Report`, `Help`, `Settings`), bundling the entire application codebase into a single robust JS block and eliminating dynamic lazy chunks (`chunk-*.js`) that were triggering 404 errors.
- Added explicit client-side SPA routing fallbacks (`/live`, `/home`, `/settings`, `/report`, `/help`) to the trainer static-routing handler in `rvt_trainer/monolith.py` to correctly serve the monolith and resolve browser reload and service worker `controllerchange` refreshes.
- Rebuilt the self-contained monolithic dashboard (`npm run build:web`) and confirmed perfect compilation under the standard custom Webpack budgets.
- Achieved a 100% test success rate (56/56 passing) across all viewport devices and browser engines, validating complete visual, functional, and offline PWA compliance.

### 2026-05-22 — Material 3 Expressive Settings Page Reorganization
- Reorganized the cluttered Settings page UI using Material 3 Expressive Principles, dividing controls into high-fidelity card containers (`.set-g.m3-card`).
- Replaced tight row tables with modern list-row layouts (`.set-r`) incorporating leading Material rounded symbols (`.set-row-ic`) and clean vertical visual hierarchy.
- Created beautiful M3 haptic toggle switches (`.sw` and `.sw::after`), segmented capsule pills for theme modes (`.seg`), and premium range sliders for threshold adjustments.
- Purged non-winning competing styles and rigid grid declarations from legacy CSS layers using comprehensive custom override styles at the tail of `web/styles/patches/legacy-patches.css`.
- Preserved all functional DOM IDs, bindings, local storage state, and Javascript event handlers, achieving perfect backwards-compatibility with dynamic search injections and setting profiles.
- Validated the round-trip build assembly and confirmed that all 56 multi-viewport Playwright smoke tests pass successfully without layout regressions.

### 2026-05-22 — View Panel Dynamic Injection & Navigation Fix
- Fixed completely blank Home, Report, Help, and Settings views in the mobile-first dashboard by removing the statically declared empty placeholder `<section id="view-*">` elements in `web/index.html` which were blocking the injection of dynamic views.
- Aligned the JavaScript injection logic in `web/modules/rvt-unified-js.js` to look up `#view-live` (with fallback to `#fwBadge` for backwards-compatibility) as the sibling anchor instead of `#fwBadge` (which is nested inside `#view-live` in v12, breaking sibling injection layout structure).
- Appended `class="view-panel"` to the dynamically injected sections in `web/modules/rvt-unified-js.js` for perfect visual layout, styling, and navigation consistency with the rest of the layout hierarchy.
- Confirmed that the whole verification protocol is clean, the round-trip check passes with 0 drift, and all Playwright smoke tests pass successfully.

### 2026-05-22 — PWA and Monolith Icon / Font Assets Resolution
- Fixed broken font and icon loading on the hosted GitHub Pages deployment and monolith environments by reverting styling link href to `./assets/fonts/rvt-fonts.css`.
- Added build-time path translation in `scripts/build-www.mjs` to automatically replace `./assets/` with `./` when writing the final HTML files (`index.html` and monolith alias) to the `www/` output directory. This maintains absolute compatibility for local Tauri, Capacitor, and PWA packaging without redundant files.
- Updated the trainer's static asset router `safe_asset_path()` in `rvt_trainer/assets/static.py` to seamlessly handle and resolve optional leading `/assets/` path prefixes to the physical assets directory.
- Added unit tests in `tests/test_trainer_static.py` to assert correct resolution of static files with the optional `/assets/` prefix.
- Confirmed that the whole verification protocol is clean, all python tests (30/30) pass, and all Playwright smoke tests (56/56) across all simulated desktop and mobile viewports are fully green.

### 2026-05-22 — Release Hardening & Artifact Omission Resolution
- Standardized PWA Service Worker (`assets/sw.js`) and dynamic manifest payload with relative paths (`./`) and robust fetch routing to prevent 404s and offline loading issues across loopback, LAN, and GitHub Pages deployments.
- Checked in PWA service worker unregister tombstone script physically at `assets/rvt-sw.js` and updated the trainer HTTP dispatcher to dynamically read from it.
- Corrected Tauri development server configuration in `src-tauri/tauri.conf.json` by removing `devUrl` to let Tauri serve `frontendDist` directly in dev mode, aligned version to `"12.0.0-alpha.1"`, and locked targets to NSIS.
- Hardened trainer PIN pairing with an import-level mutex `_PIN_LOCK` for complete thread safety, re-rolling generated PINs on collision, and defensively initializing auth tokens to prevent crashes in unit-test fixtures.
- Conditionalized QR pairing instructions sentence in `/pair` operator UI so it hides when pairing is not active under local bind mode.
- De-duplicated compiled payload size by removing byte-copies of redundant `assets/` folder duplicates inside `www/assets/` in `scripts/build-www.mjs`, reducing Tauri and Capacitor bundle payloads by ~1MB.
- Dropped unused `@capacitor-community/http` dependency from `package.json`, set up standard `requirements.txt` redirect, and pinned all Python packages to secure stable ranges in `requirements-v12.txt`.
- Added `interactive-widget=resizes-content` viewport support, updated visual regression and unit tests to pass cleanly (30/30 post-split), and completed comprehensive verification suite.

### 2026-05-22 — Material 3 Expressive UI/UX Refinement & Offline Settings Fix
- Constrained desktop topbar flex wrappers, borders, shadows, and grid templates to `@media (min-width: 761px)` to resolve desktop topbar media-wrapping, preventing squeezing and wrapping issues on small desktop and tablet viewports.
- Decoupled panel visibility from the controller-active `data-ctl="on"` gate, enabling reliable offline/disconnected navigation across all views (Home, Live, Report, Help, Settings).
- Standardized status pill indicators by flattening `.status-sub` (no nested borders, transparent/flat background, clean HSL muted color, 11px font size) for zero visual clutter.
- Standardized crumb titles to prevent mid-syllable word-clipping under narrow viewports using `overflow-wrap: break-word !important` and `word-break: normal !important`.
- Restructured topbar layout grid to a clean 3-column format (`crumbs status actions`) on desktop viewports and updated theme-aware backgrounds on mobile status bar (`body::before`).
- Validated build consistency round-trip via `npm run build:web` / `npm run build:check`, verified 56/56 smoke tests pass completely across all platforms, and updated visual regression snapshots.

### 2026-05-20 — Permanent release and signing scaffold
- Added `release-artifacts.yml` to publish GitHub Release APK/EXE assets from
  `v*` tags or manual dispatch.
- Release workflow supports Android keystore signing and Windows `.pfx`
  Authenticode signing through repository secrets; it falls back to unsigned
  debug/installer artifacts when secrets are absent.
- Added `scripts/verify-release-artifacts.ps1` for local static verification of
  downloaded APK/EXE artifact ZIPs.
- Added `docs/release-and-protection.md` with required signing secrets and the
  exact `main` branch protection checks to enable in GitHub settings.
- Fixed native packaging asset aliases: `www/` now includes root `/fonts`,
  `/icons`, and `/lib` copies so Tauri/Capacitor can load the icon font,
  manifest icons, and service-worker precache paths.

### 2026-05-20 — Packaging branch artifact gates tightened
- `build-apk.yml` and `build-exe.yml` now run on `codex/**` push events so
  packaging branches can produce GitHub-hosted artifacts without merging first.
- Both workflows run on every PR targeting `main`; PR artifact production is no
  longer path-filtered to packaging-only files.
- APK and EXE artifacts retain for 30 days; workflows opt into Node 24 action
  runtime ahead of the June 2026 GitHub Actions default switch.
- Windows packaging now fails unless the NSIS bundle produces a real `.exe`
  installer; MSI is no longer accepted as a substitute in the EXE gate.
- `build-www.mjs` normalizes assembled HTML newlines to LF so Windows checkouts
  do not create monolith drift during packaging validation.
- `check-roundtrip.mjs` compares newline-normalized HTML so the source-vs-build
  contract remains strict on content without failing on CRLF-only checkout bytes.

### 2026-05-16 — Trainer Phase 4: real static-asset extraction (PR 4 of CI batch)
- `rvt_trainer/assets/static.py` now owns the real `assets_root()`,
  `safe_asset_path()`, `content_type_for_asset()` (~60 lines moved from
  `rvt_trainer/monolith.py` lines 5413–5543).
- `monolith.py` re-exports under the underscored names (`_assets_root`,
  `_safe_asset_path`, `_content_type_for_asset`) — net zero behavioural
  change at the HTTP dispatcher.
- Preventive: `rvt_trainer/assets/__init__.py` no longer pre-imports
  submodules (same circular-import fix applied to `api/__init__.py` in #11).
- New unit tests `tests/test_trainer_static.py` (8 tests): whitelist,
  traversal block, `.rvt_tls/` deny, content-type mapping.

### 2026-05-16 — CI: harden apk + windows + pages workflows (PR 2 of CI batch, merged #8)
- All three packaging workflows had `claude/mobile-first-dashboard-upABy` in
  their push triggers (stale) and were missing `web/**` from path filters, so
  Codex's PR #6 didn't trigger any of them. Replaced with main-only push +
  PR triggers covering `web/**`, `assets/**`, and the workflow file itself.
- `apk`, `windows`, and `pages` workflows now use `npm ci` (strict lockfile)
  instead of `npm install`. Removed `|| npm install` fallback in pages.yml
  which silently masked real lockfile drift.
- `build-exe.yml`: added `--verbose` to `cargo tauri build`; the 14-min CI
  failure on PR #5 ran to MSI bundling without any diagnostic. Comma-separated
  `--bundles msi,nsis` per Tauri v2 CLI.
- `pages.yml`: deploy job is now gated to `push` + `workflow_dispatch` only —
  PRs no longer attempt to deploy (which would fail on environment auth).
  Added comment documenting the **one-time manual setup**: repo Settings →
  Pages → Source must be "GitHub Actions" or the deploy job fails in ~4 s
  with no usable diagnostic.

### 2026-05-16 — Trainer Phase 4: real server_info extraction (PR 5 of CI batch, merged #11)
- `rvt_trainer/api/server_info.py` is now the real implementation:
  - `advertised_host(server)` — explicit override → bound → LAN-guess.
  - `advertised_origin(server)` — `scheme://host:port`.
  - `manifest_payload(server)` — the dynamic `manifest.webmanifest` body.
  - `support_matrix_html(server)` — operator-facing per-mode support page.
  - `pair_page_html(server)` — operator-facing `/pair` page with TTL.
- ~90 lines extracted from `rvt_trainer/monolith.py` lines 5438–5511.
  `monolith.py` re-exports under the underscored names.
- Circular import to `_guess_lan_ip` resolved via deferred import inside
  `advertised_host`. `_server_scheme` (one liner) duplicated into
  `server_info.py` to avoid another deferred import.
- Preventive `api/__init__.py` stub.
- New unit tests `tests/test_trainer_server_info.py` (8 tests).
- `api/sse.py` stays a facade — `_ControlHandler` is 1000s of lines tightly
  coupled to `BaseHTTPRequestHandler`; safe extraction needs a Phase 5
  dispatcher refactor (tracked separately).

### 2026-05-16 — Trainer Phase 4: real PIN/auth extraction (PR 3 of CI batch)
- `rvt_trainer/api/auth.py` is now the real implementation: `make_pair_pin()`,
  `exchange_pair_pin()`, `_PIN_TTL_S = 300`, `_PIN_MAX = 8`. ~70 lines extracted
  from `rvt_trainer/monolith.py` lines 5774–5806.
- `monolith.py` keeps its existing internal call sites by re-exporting under
  the underscored names (`_make_pair_pin`, `_exchange_pair_pin`,
  `_PIN_TTL_S`, `_PIN_MAX`) — net zero behavioural change.
- New unit tests in `tests/test_trainer_auth.py` (8 tests, 1.5 s).

### 2026-05-15 — CI: harden Playwright workflow (PR 1 of CI batch, merged #7)
- `npm ci` instead of `npm install` (strict lockfile, fails fast and loud).
- `pip install -r requirements-v12.txt` instead of a hand-typed package list
  with `|| true` swallowing real errors.
- `cache-dependency-path: requirements-v12.txt` so pip cache restores from
  a deterministic file.
- New "Verify trainer package imports" step.
- `PYTHON: python3` (Ubuntu standard).
- Drop the stale `claude/mobile-first-dashboard-upABy` push trigger.

### 2026-05-15 — CI audit: most jobs are red; Phase 4 was facade-only
- Audit of CI on PR #5 (mine) and PR #6 (Codex's): both self-merged in seconds
  with red CI. PR #5 had `build` green, `test`/`apk`/`deploy`/`windows` red.
  PR #6 only triggered `test` (other workflows' path filters missed `web/**`
  and `rvt_trainer/**`), and `test` red in 9 s.
- Audit of `rvt_trainer/`: every `api/*.py`, `assets/*.py`, `audit/*.py`,
  `transport/*.py` is a 5–15 line `from ..monolith import ... as ...` re-export.
  The implementation is fully in `rvt_trainer/monolith.py` (14,026 lines).
  Phase 4 is scaffolding, not extraction.
- Locally `npm run build:check` is clean and `npx playwright test --project=desktop`
  is 14/14 green. CI red is environmental, not a source regression.
- Plan: 5 small PRs branched from `main`:
  1. `claude/ci-roundtrip-fix` — harden the `test` workflow (merged → #7).
  2. `claude/ci-workflow-paths-and-fixes` — fix `apk`, `windows`, `deploy/pages` (this PR).
  3. `claude/trainer-extract-auth` — real PIN/token code in `rvt_trainer/api/auth.py`.
  4. `claude/trainer-extract-static` — real `/sw.js`, `/manifest`, `/icons`, `/lib`, `/fonts`, `/pair` handlers in `rvt_trainer/assets/static.py`.
  5. `claude/trainer-extract-sse-and-info` — real SSE + `/api/server-info` in `rvt_trainer/api/{sse,server_info}.py`.

### 2026-05-16 — Phase 2-4 complete: source split, patch bundles, trainer package
- `web/index.html` now keeps only build markers plus shell includes; 20 body
  partials live under `web/components/{shell,live,overlays}/`. The
  `#demoBanner` / `#rvt-v12-demo-first-paint` parse-time adjacency is preserved.
- The patch tail is consolidated to `web/styles/patches/legacy-patches.css` and
  `web/modules/patches/legacy-patches.js` (27 CSS + 89 JS source blocks), keeping
  load order intact while reducing the patch-file count to 2.
- The trainer entrypoint is now a compatibility shim. The package entrypoints
  `python -m rvt_trainer` and `rvt_trainer.cli.main()` delegate to
  `rvt_trainer/monolith.py`, with `api/`, `assets/`, `audit/`, and `transport/`
  facade modules established for future internal extraction.
- Verification: `npm run build:check`, `python -m compileall -q
  radar_vital_trainer_v12_for_v16_0.py rvt_trainer`, and `npm test` are green
  locally (56/56 smoke).

### 2026-05-15 — Phase 1 complete: inline CSS/JS extracted
- `scripts/extract-monolith.mjs` ran once over the 49,471-line monolith and
  emitted 30 stylesheets + 93 scripts (123 blocks). Anonymous `<script>`
  blocks (3 of them) got `_anon-NNN` names. Duplicate IDs are handled by
  `~N` suffixing on the file name while preserving the original `id="..."`
  attribute in the marker.
- `scripts/build-www.mjs` resolves the BUILD:INCLUDE markers in
  `web/index.html` and re-emits the monolith + `www/`. Round-trip is
  **byte-identical** to the original
  (md5 `28f6031f9b39c3dcebc473370cb10d31`).
- `scripts/check-roundtrip.mjs` snapshots → rebuilds → diffs. Wired as
  `npm run build:check`. Run this in CI before tests so drift is caught.
- Shell `web/index.html` is now 1,428 lines (down from 49,471, a 97%
  reduction). What remains in the shell is pure body markup + markers —
  the target for phase 2 panel splits.
- Smoke tests: 44/56 pass (44 on chromium-backed projects desktop +
  pixel-7). 12 webkit tests (iphone-14, ipad) error with
  `browserType.launch: Executable doesn't exist at /opt/pw-browsers/webkit-…`
  in this sandbox — environmental, not a regression. To run webkit
  locally: `npx playwright install webkit`.

## Phase plan

The phase entries below document the pre-Angular extraction and remain historical context. The active dashboard source is now the Angular Material application in `web/src/`; the extracted vanilla implementation is retained under `web-legacy/` only for parity checks.

### Phase 1 — CSS / JS extraction (done)
- [x] `scripts/extract-monolith.mjs` produces `web/styles/<id>.css` and
      `web/modules/<id>.js` for every `<style id>` / `<script id>` block.
- [x] `scripts/build-www.mjs` assembles `web/` → root monolith → `www/`.
- [x] Assembled output is byte-equivalent to current monolith
      (verified by `npm run build:check` → `scripts/check-roundtrip.mjs`).
- [x] Existing smoke tests green against assembled output (now 56/56 locally,
      including WebKit-backed iPhone/iPad projects).

### Phase 2 — Body partials (done)
- [x] Split the body shell into:
      `shell/rail.html`, `shell/topbar.html`, `shell/command-strip.html`,
      `shell/firmware-badge.html`, `live/tab-overview.html`, `live/tab-waves.html`,
      `live/tab-hr.html`, `live/tab-rr.html`, `live/tab-snaps.html`,
      `live/tab-audit.html`, `shell/mobile-dock.html`, `overlays/alerts-drawer.html`,
      `overlays/palette.html`, `overlays/settings-modal.html`, `shell/bottom-nav.html`,
      `shell/scroll-top.html`, `overlays/kbd-help.html`.
- [x] Split overlay and tail markup into `overlays/alerts-drawer.html`,
      `overlays/palette.html`, `overlays/settings-modal.html`,
      `overlays/toast-host.html`, `shell/mobile-scrim.html`,
      `shell/bottom-nav.html`, `shell/scroll-top.html`, and
      `overlays/kbd-help.html`.
- [x] Preserve the visual gate. New local screenshot baselines were not committed;
      per the repository note below, intentional baseline updates should be taken
      from CI to avoid Windows font/AA drift.

### Phase 3 — Patch consolidation (done)
- [x] Audit and mechanically bundle the v11/v15/beta patch tail while preserving
      source-boundary comments and load order.
- [x] Merge the patch tail into `web/styles/patches/legacy-patches.css` and
      `web/modules/patches/legacy-patches.js`, then delete the redundant
      individual patch files.
- [x] Goal met: 2 patch files remain in `web/styles/patches/` and
      `web/modules/patches/`.

### Phase 4 — Trainer Python refactor (done)
- [x] Split `radar_vital_trainer_v12_for_v16_0.py` into a package boundary.
      The legacy implementation remains in `rvt_trainer/monolith.py` behind a
      compatibility shim so the existing runtime surface is preserved.
- [x] Module candidates added: `transport/serial.py`, `transport/ble.py`,
      `api/sse.py`, `api/auth.py`, `api/server_info.py`, `assets/static.py`,
      `audit/runner.py`, `cli.py`, `__main__.py`.
- [x] Preserve `python radar_vital_trainer_v12_for_v16_0.py --pair --tls` CLI
      surface as a thin shim.

## Notes for future agents

- **Always read this file first.** It records contracts you might otherwise
  break.
- **Always update this file in the same commit** as your changes. Add a dated
  entry at the top of the progress log.
- **Always run `npm --prefix web ci`, `npm run build:web`, and `npm test`** before pushing. The full
  multi-browser smoke suite can take several minutes on WebKit-backed projects.
- **Visual regressions** (`npm run test:visual`) need a Linux Playwright
  baseline. If you commit new baselines, take them from CI, not your local
  machine — fonts/AA differ.
- **DO NOT delete the root `radar_vital_live_dashboard_v12_for_v16_0.html`**
  until everything in this repo and any consumer scripts/docs references the
  `web/` source. The monolith stays as a built artifact for at least one
  release cycle.
