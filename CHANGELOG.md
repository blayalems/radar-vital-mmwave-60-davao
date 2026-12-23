# Changelog

All notable changes to Radar Vital are documented here. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/); versions follow the
product's semantic `MAJOR.MINOR.PATCH` scheme.

## [Unreleased]

### v16.10.2 Cross-surface 10x+ runtime performance optimization

- **Python Trainer & Feature Pipeline**: Removed eager top-level `numpy`/`pandas`/`matplotlib`/`scipy`/`sklearn`/`pyserial`/`ssl`/`urllib.request`/`subprocess` imports from CLI, `constants.py`, `api/common.py`, `api/server.py`, `session/live_dashboard.py`, `session/storage.py`, and `session/manifest.py` so `rvt_trainer.cli` and `rvt_trainer.api.server` boot with zero ML imports (`cli` + `server` + init `~137 ms`); lazily loaded the embedded HTML template; added stat-validated `_SESSION_SUMMARY_CACHE` with shallow copies; replaced `__import__` probing with `importlib.util.find_spec` + `importlib.metadata.version` in preflight; vectorized `engineer_temporal_features()`, `prepare_feature_matrix()`, and `transform_feature_matrix()` with single `pd.concat` passes to eliminate pandas fragmentation warnings; enabled `HTTP/1.1`, pre-warmed `compresslevel=1` gzip (`>= 1024 B`), `ETag`/`304 Not Modified`, immutable caching for hashed `www/` chunks, code-split `www/app.html` serving for online SPA routes (while preserving the self-contained monolith at `/index.html`, `/radar_vital_live_dashboard.html`, and offline SW precache), and clean `Vary` merging in `_ControlHandler`; and set `close_connection = True` on SSE streams while keeping `Connection: keep-alive` contract headers.
- **Tauri Desktop EXE & PWA Service Worker**: Pooled `reqwest::Client` instances with `OnceLock` across `wait_for_trainer_health` and `perform_request` in `src-tauri/src/main.rs` and shortened health/LAN-port retry sleeps (`400 ms -> 25 ms`, `200 ms -> 50 ms`). Moved canonical shell refresh inside `event.waitUntil(...)` in `assets/sw.js` when available so online app-shell navigations return immediately while preserving synchronous unit-test fallback behavior.
- **Angular Frontend & Asset Delivery**: Removed the artificial `800 ms` splash timeout wall and fake progress interval in `web/src/index.html` with `afterNextRender` `window.__rvtAppReady()` handoff in `App`; switched `provideAnimations()` to `provideAnimationsAsync()`; flattened the 2-hop `@import` waterfall in `assets/fonts/rvt-fonts.css` (keeping `rvt-runtime-accessibility.css` and `rvt-font-definitions.css` intact on disk) and injected woff2 `<link rel="preload">` tags in `scripts/build-angular.mjs`; pruned dead legacy v11 rules from `rvt-consolidated-css.css` (`-53.3%`, 1,923 rules) and `legacy-patches.css` (`-68.7%`, 910 rules); coalesced concurrent in-flight boot GETs in `ApiService` plus avoided redundant post-validate/refresh `/api/status` calls; and added `ThemeTokenCacheService` across canvas/chart components to avoid repeated forced style recalculations.
- **Coordinated v16.10.2 & QMS Bump**: Advanced version carriers (`16.10.1 -> 16.10.2`, `radar_vital.ino` `SKETCH_VERSION_MOD 2` only, `ota.spec.ts` newer fixture `16.10.3`), updated `docs/DESIGN.md`, `docs/system-feedback-loop.md`, `docs/physical-acceptance-checklist.md`, `README.md`, `CHANGELOG.md`, `HANDOFF.md`, and `quality/document-register.json` (`R26`, keeping `RVT-QMS-SCH-007` at `R01`), keeping `radar_vital.ino` unrefactored and wire protocol `v15.2` / 222 columns unchanged.

### v16.10.1 UI consistency, theme parity, and anti-slop cleanup

- **Global Tokens, Shell & Legacy Overrides**: Completed missing Night and High-Contrast (`hc`) tokens (including warm scotopic Night RR tones `#e0a96d` / `#3a2310`, `hc` `4px` `--rv-r1`/`--rv-r2` radii, and `#000`/`#fff` `surface-container-highest`/status tokens), expanded Material `mat.theme-overrides(...)`, fixed `.mat-tonal-button` and double-dimmed disabled buttons, stripped bare `input`/`textarea` border rules off `.mat-mdc-input-element`, tightened card-header avatar gaps to `12px`, flattened legacy `body`/`.op-avatar`/`.rail`/`.bottom-nav`/`.topbar` gradients and shadows, fixed `hc` `.threshold-field` white-on-white collision, restored `"Inter"`-first font stack and `--rvt-mono-font` `.nav-kbd`, capped shell transitions at `<= 180ms ease-out`, and kept `.rvt-palette-backdrop` blur intact.
- **Home, Study Setup & Sparklines**: Removed the duplicate mobile `.mobile-ready-stack` confidence card, wired `.home-ring` dynamically to `readinessPercentage()` with single-line `70%` readout, replaced glaring white/blue `.home-stat-ic` tiles and Night green `.sandbox-note` banners with M3 tonal containers, fixed the `70px` mobile banner indent and squished notice icons, flattened nested borders, fixed the Home trend chart HR/RR color-swap bug, made radar/sparkline canvases theme- and palette-reactive, and hardened `ParticipantStudySetupComponent` contrast, touch targets, and `.number-field` borders.
- **Live, Tabs, Charts & Dialogs**: Reduced empty Live simple-mode KPI voids and oversized slab dashes, softened pastel walls into stepped bordered cards, added `[hideSingleSelectionIndicator]="true"` on segmented toggles, fixed disabled `Stop` contrast and `VERDICT_LABELS` casing, fixed swapped `.spatial-kpis`/Waves HR/RR classes, unified Audit `--` percentages and `tab-content-grid` gaps, added `role="img"` and theme/palette reactivity to canvases, kept every `live/tabs/*.component.*` file well under `400` lines, and passed `panelClass: 'm3-dialog-panel'` on Live/dialog opens.
- **Settings, Help, Report, Overlays & Placeholders**: Added `subscriptSizing="dynamic"` to prevent Settings hint collisions, converted segmented toggles to responsive wrapping grids (fixing clipped `High contrast` and Idle Lock controls), fixed the `1.1:1` `ReportPreviewDialog` dark/night contrast bug, reorganized Help search/topic/category controls without duplicate `Recovery` or `Getting started` spotlight, fixed Report empty state, semantic verdict hero tokens, double-bordered textarea, and `.signoff-fields` width overflow, replaced cliché `"Dr. Sarah Connor"` / `"SC"` placeholders with `"Operator A"` / `"OA"` (updating 4 matching placeholder lookups), coordinated the `16.10.0 -> 16.10.1` bump, rebuilt `radar_vital_live_dashboard.html` and `www/`, regenerated feedback-loop exports, and advanced controlled documents in `quality/document-register.json` (`R25`).

### v16.10.0 Clinical anti-slop UI/UX system, screen polish, and full-stack feature reliability

- **Clinical UI/UX System & Design Governance**: Documented repository UI/UX rules in `AGENTS.md` and `docs/DESIGN.md` (`RVT-QMS-STD-002`), locked exact clinical surface and semantic tokens across `azure`, `bloom`, `mint`, `night`, and `hc`, enforced `tabular-nums` alignment on live vital readouts/tables and left-aligned `65ch` reading prose, capped motion at `180ms ease-out`, and eliminated `3px–4px` left-border stripes, decorative glows/pulses/lifts, unprompted violet gradients, wide-tracked uppercase eyebrow labels, and nested card chrome across global and component stylesheets.
- **Shell, Home, Setup & Dialog Fixes**: Fixed `SwitchOperatorDialogComponent` creation result checks, length bounds, and recovery-code handoff; preserved `OperatorHandoffDialogComponent` clipboard auto-clear timers across close; replaced missing audit JSON requests in `CommandPaletteComponent`, updated `222-column` labels, gated pinning to registered command IDs, and restored dialog label/outline clearance; deduplicated `#idleLockTitle` and hardened `PinKeyboardComponent` shortcut handling and error accessibility; guarded `HomeComponent` canvases, stale sparkline races, and error states while recovering initialization cleanly across connection/unlock/demo transitions; fixed `ParticipantStudySetupComponent` unauthorized mode handling and custom-duration minute/second bounds; scoped label-less `mat-form-field` overrides (`styles.scss`), kept mobile `TopbarComponent` single-row with left-aligned `#demoBanner` text, bounded `AlertsDialogComponent` mobile actions inside `100dvh`, and hardened `LayoutComponent`, `ConnectWizardComponent`, `OnboardingTutorialComponent`, `RecoveryCodeDialogComponent`, and `ConfirmDialogComponent`.
- **Live, Report, Settings, Help & Canvas Polish**: Decoupled Live payload sample ingestion from UI redraws, converted Bland–Altman pair collections to reactive signals, attached reactive `ResizeObserver` bindings on deferred Overview and Report canvases, prevented NaN/non-positive canvas draw glitches across all canvas renderers, formatted Unix epoch timestamps cleanly in `ChartDataTableComponent`, fixed `ReportComponent` objective loading, session-change state resets, adjudication prefill preservation, temperature reference payloads, signoff validation, and CSV export enablement, and hardened `SettingsComponent`, `HelpComponent`, `AboutCardComponent`, `ReportIssueCardComponent`, and English i18n copy.
- **Service, Auth, Sandbox Parity & Backend Reliability**: Fixed `AuthService.lock()` token revocation before clearing credentials, explicit `X-RVT-Auth` preservation in `rvtAuthInterceptor` and Capacitor requests, `429 LOCKOUT_ACTIVE` detection, and sandbox/live profile isolation; dropped CORS-disallowed Bearer headers on downloads with Capacitor blob support; cleared stale `Tauri` origin caches with realm-safe response conversions; reduced `ServerLifecycleService` QR polling to pin/origin changes with backend `@lru_cache`; cleared `sessionItems` across scope changes in `StateService`; synced `SandboxApiService` v12 schema identifiers and annotation persistence; deduplicated `TelemetryService` unlock reconnects, derived idle state cleanly, and hydrated the initial snapshot once on standby SSE `open`; removed unused exports from `rvt_trainer/api/sse.py`; and added Vitest + pytest regression coverage alongside the coordinated `v16.10.0` release bump.

### v16.9.0 UI/UX fixes across screens, FE-BE hardening, render performance, and thesis tools

- **Frontend–Backend Reliability & Sandbox Parity**: Added `"ok": True` on `Supervisor` `start()`/`stop()` responses, preserved Tauri loopback sidecar origins for `native_download`, hardened `SseDriverService` single-use token rotation and periodic `pollingOnly` recovery, tightened `401`/`403`/`429` auth/control detection and timeout/listener/haptic guards, populated session `tags` and aligned BLE reference columns in `storage.py`, and brought `SandboxApiService` into parity across auth, preflight, session files, and study endpoints.
- **Cross-Viewport UI/UX, Themes & CSS Hygiene**: Fixed mobile (`375–430px`) topbar stacking and `<16px` iOS input zoom, aligned tablet (`600–1023px`) and desktop (`1024–1920px`) side-rail layout and `MatSidenavContent` margin tracking, resolved High-Contrast (`hc`) invisible text/borders and `night` primary contrast collisions, bounded `ConsentDialog` and `IdleLockOverlay` on `375x667`, unified button icon gaps and `>=44px` mobile touch targets, standardized `bpm`/`br/min` units, balanced Settings/Report/Audit grids, removed fake client-side LAN PIN generation, and pruned dead legacy CSS.
- **Render Performance**: Converted remaining App/Home/Report/keypad surfaces to `OnPush` + `signal()`/`computed()`, stopped idle 1 Hz background interval churn, deduplicated Live KPI stylesheets, and routed Report trend charts through `ChartRenderSchedulerService` + `ResizeObserver`.
- **Thesis Bench Workflow Tools & PR #171–#175 Roadmap**: Added the schedule-ordered `10×3` confirmatory matrix with window/trial readiness cues, `300 s` `0.6 m` unobstructed MLX90614 acclimatization timer, and `72`-trial / `10,800 s` no-subject tracker in Home setup; activated the blinded dual-observer RR adjudication workflow and condition-stratified IEEE LaTeX/CSV export endpoint (`GET /api/study/objectives/<id>/export`) in Report; published `docs/v16-9-pr171-pr175-roadmap.md`; and coordinated the `v16.9.0` minor release bump across firmware identifiers, trainer, dashboard, visual snapshots, and QMS registers.

### v16.8.0 extract monolith submodules and retire rvt_trainer/monolith.py

- **Trainer Submodule Extraction**: Extracted the 16,464-line `rvt_trainer/monolith.py` body into cohesive domain modules (`constants.py`, `features.py`, `transport/serial.py`, `transport/ble.py`, `audit/verdict.py`, `audit/truthfulness.py`, `audit/runner.py`, `session/manifest.py`, `session/_legacy_dashboard_template.py`, `session/live_dashboard.py`, `session/storage.py`, `session/analysis_jobs.py`, `session/commands.py`, `api/server.py`, `cli.py`, and `modeling.py`), eliminated all package-internal deferred back-imports of `monolith`, and added `_compat.py` bidirectional monkeypatch resolution so overrides on either canonical modules or legacy aliases remain preserved.
- **Pure Compatibility Facade**: Replaced `rvt_trainer/monolith.py` with a 290-line pure re-export facade containing zero function or class definitions (`tests/test_monolith_retired_contract.py`), updated `scripts/check-version-contract.mjs`, `quality/requirements.json`, `AGENTS.md`, `README.md`, `tests/test_v12_static_contract.py`, and `tests/installed_wheel_probe.py` to target the extracted submodules, and maintained zero `ruff` and zero `mypy` errors across 53 Python source files.
- **Coordinated v16.8.0 Release**: Bumped all version carriers (`16.7.0` -> `16.8.0`), updated `radar_vital.ino` release identifiers (`SKETCH_VERSION_SUB 8`, `MOD 0`), rebuilt `www/` and `radar_vital_live_dashboard.html`, refreshed desktop `v16.8` visual snapshots, and incremented controlled-document revisions and `quality/document-register.json` (`R22`) / `quality/requirements.json` (`R19`).

### v16.7.0 shared contract, package-data, and root hygiene

- **Shared Wire Contract**: Added `config/protocol_contract.json` and `rvt_trainer/protocol_contract.py` as the single machine-readable source of truth for the frozen v15.2 222-column serial contract, removing runtime `.ino` regex grepping in normal trainer/preflight paths while keeping explicit `ino_search_paths` checks and strict static parity tests intact.
- **Wheel Packaging Migration**: Replaced deprecated `[tool.setuptools.data-files]` entries in `pyproject.toml` with a `setup.py` `build_py` staging hook targeting `rvt_trainer/assets/runtime/` via `[tool.setuptools.package-data]`, updated `runtime_paths.runtime_root()` and PyInstaller sidecar `ADD_DATA` to resolve `config/protocol_contract.json` without packaging `.ino` source in runtime wheels, and verified isolated wheel probes outside the checkout.
- **Canonical Root Filenames & Hygiene**: Standardized version-stamped root artefacts to `radar_vital.ino`, `radar_vital_trainer.py`, and `radar_vital_live_dashboard.html` (preserving backward-compatible `/radar_vital_live_dashboard_v12_for_v16_0.html` HTTP/SW aliases and sidecar CLI stripping), retired superseded `web-legacy/` (historical v8–v11 baseline preserved on `archive/legacy-v8-to-v11`), relocated internal agent/design notes under `.github/agents/` and `docs/audit/`, and coordinated the v16.7.0 minor release across firmware, trainer, dashboard, desktop visual snapshots, and QMS registers.

### v16.6.7 packaging and documentation cleanup

- Consolidated Python packaging metadata (`readme`, `license`, `authors`,
  `keywords`, `classifiers`, `[project.urls]`), `dev` optional dependencies, and
  tool configurations (`[tool.pytest.ini_options]`, `[tool.ruff]`,
  `[tool.ruff.lint]`, `[tool.mypy]`, `[[tool.mypy.overrides]]`) into
  `pyproject.toml`, removed the duplicate `[project.optional-dependencies].ble`
  extra while keeping `bleak` in `[project].dependencies`, and retired
  standalone `ruff.toml` and `mypy.ini`.
- Consolidated `requirements-v12.txt` directly into `requirements.txt`, updated
  `requirements-dev.txt`, CI workflows, sidecar packaging, `quality/requirements.json`,
  and contract tests to reference `requirements.txt`, and removed
  `requirements-v12.txt`.
- Moved point-in-time PR72/PR71 notes from `README.md` into `CHANGELOG.md`
  (`16.4.0`), preserved operational capture data-quality guidance in
  `README.md`, removed the deleted `rvt-trainer[ble]` install snippet,
  documented the Academic Evaluation License (`LICENSE`) in `README.md`, and
  clarified contribution/license boundaries plus current `radar_vital_v16_6_7.ino`
  and `requirements.txt` paths in `CONTRIBUTING.md`.
- Coordinated the v16.6.7 patch release across `radar_vital_v16_6_7.ino`, the
  trainer, Angular dashboard, Capacitor/Tauri manifests, tests, and QMS
  controlled-document registers.

### v16.6.6 CI stabilization and static-analysis gate

- Verified green `main` CI baseline (`4202492`), removed the stale PR #75 fallback
  string from `.github/workflows/visual-baseline-refresh.yml`, and confirmed that
  `codex-repair-pr76.yml` was never present on `main`.
- Added root `package.json` static-analysis and formatting scripts (`lint`,
  `lint:py`, `format`, `format:check`, `typecheck`, `typecheck:py`) backed by
  standalone `ruff.toml`, `mypy.ini`, `eslint.config.mjs`, `tsconfig.json`,
  `.prettierrc.json`, `.prettierignore`, and `requirements-dev.txt`.
- Added `.github/workflows/static-analysis.yml` running `ruff`, `mypy`,
  `tsc --noEmit`, and `eslint` with pinned action SHAs, read-only permissions, and
  explicit job timeouts, and updated `AGENTS.md` verification protocol item 7.
- Completed behavior-preserving static-analysis paydown across Python (`ruff` 85,
  `mypy` 332) and TypeScript/MJS (`tsc` 1, `eslint` 26), and bumped the
  coordinated product/QMS version to v16.6.6 across all carriers.
- Documented an explicit repository invariant in `AGENTS.md` and `README.md` that
  the single-file Arduino `.ino` firmware sketch must never be refactored or split.

### v16.6.5 approved September 2026 manuscript alignment (in progress)

- Updated `docs/manuscript/manuscript.tex` to the approved September 2026
  University of Mindanao IEEE conference manuscript source (reordered Section II-C
  Materials and Resources through II-F Methods and Procedures, three-stage
  build/integration procedure with >=30-minute isolated subsystem soaks and
  uninterrupted 8-hour burn-in, and Functionality testing framing).
- Updated `/api/study/objectives` (`rvt-study-objectives-v16.6.5`) to publish
  `manuscript` and `thesis_objectives` (1 design, 2 build, 3 integrate, 4 test)
  while preserving stable endpoint IDs mapped to `thesis_objective: 4` and
  `manuscript_section: "II-F"`, and relabeled dashboard chips (`O4 · E1`..`E4`).
- Updated `SandboxApiService` to enforce the 10 confirmatory conditions across
  `/api/study/protocol`, `/api/study/completion-matrix`, and `/api/study/objectives`.
- Refreshed `docs/system-feedback-loop.md`, `docs/precollection-readiness.md`, and
  `docs/physical-acceptance-checklist.md` (adding Phase J hardware/integration burn-in
  gates), updated `RVT-THESIS-001`..`004` in `quality/requirements.json` (R15),
  advanced `quality/document-register.json` to R18, and bumped coordinated
  product/QMS version to v16.6.5 across all carriers.

### v16.6.4 manuscript protocol alignment and QMS trace (in progress)

- Committed authentic IEEE conference paper source (`docs/manuscript/manuscript.tex`)
  for the University of Mindanao thesis, covering design, build, integrate, and test objectives.
- Aligned study protocol conditions across trainer, statistical analysis plan,
  precollection readiness manifest, and frontend UI to 10 configurations
  (0.6, 0.8, 1.0, 2.0, 3.0 m with/without single-wall corrugated kraft-fiberboard).
- Explicitly restricted temperature evaluation to 0.6 m unobstructed trials (`d060_none`)
  matching MLX90614 line-of-sight constraints.
- Updated protocol arithmetic to 10 conditions, 30 trials per complete participant,
  1,140 minimum protocol-complete captures, and 1,200 recruited capacity.
- Updated requirements register (R14) and document register (R17) adding RVT-THESIS-001
  through RVT-THESIS-004 tracing the 4 specific thesis objectives.
- Advanced coordinated product/QMS version to v16.6.4 across all version carriers.

### v16.6.3 single-pass CI and immutable release evidence (in progress)

- Stopped ordinary main updates from creating permanent diagnostic releases;
  releases now require an intentional tag or manual dispatch and reject an
  existing Release or different-source tag before native builds start.
- Replaced release-time reruns with exact-source evidence from the four
  protected workflows and bound those run URLs into the QMS release record.
- Built and round-trip-verified release web bytes once for Android, Windows,
  and authorized Pages assembly, and removed the duplicate Tauri web build.
- Added an installed-wheel operational server/resource probe and pinned
  default/BLE XIAO ESP32-C6 firmware compilation behind the unchanged
  aggregate `test` check; the BLE build pins NimBLE-Arduino 2.5.1 for ESP32
  core 3.3.11 C5/C6 compatibility and uses its 2.x callback API.
- Advanced coordinated product/QMS identity to v16.6.3 without changing the
  frozen v15.2/222-column serial or v16.5.9 study-session contracts.

### v16.6.2 fail-closed pre-collection readiness (in progress)

- Separated a configuration-locked study protocol from a dated, identity-bound
  collection authorization; the checked-in state remains blocked and returns
  `412 STUDY_COLLECTION_NOT_AUTHORIZED` before recruitment, confirmatory
  capture, no-subject evidence, or confirmatory-analysis mutation.
- Added a controlled readiness manifest with the 40 recruited, 38
  protocol-complete, at least 19 independent-primary-estimate, and 72 ×
  150-second no-subject workload, proposed dates, owners, and abort criteria.
- Made withdrawal audit metadata append-only while keeping participant-data
  disposition pending REC/privacy review; the plaintext system makes no
  crypto-shredding claim and reversal requires consent and authority evidence.
- Added explicit alignment method, numeric uncertainty, limitations, and a
  missing-physical-latency state without changing the frozen serial contract.
- Superseded the v16.5 roadmap with one controlled v16.6 thesis-readiness
  roadmap and advanced coordinated product/QMS identity to v16.6.2.

### v16.6.1 explicit research provenance identities (in progress)

- Separated run product, analysis-plan ID and canonical digest, study-protocol
  ID, and study-session schema identity across outer-OOF rows, confirmatory-run
  manifests, statistics provenance, and confirmatory reports.
- Removed the invalid requirement that a later software run claim the
  statistical plan's historical effective product version.
- Bound confirmatory validation to the exact parsed plan content and rejected
  swapped plan, protocol, or session-schema identities.
- Kept the statistical plan and `RVT-STA-001` in draft status; this release
  prepares fail-closed evidence plumbing but does not authorize recruitment,
  confirmatory collection, exclusions, or manuscript claims.
- Advanced coordinated product/QMS identity to v16.6.1 without changing the
  frozen v15.2 / 222-column serial or v16.5.9 study-session contracts.

### v16.6.0 fail-closed operator credential persistence (in progress)

- Replaced direct operator-profile writes with validated, flushed temporary
  files, atomic replacement, and a validated last-known-good backup.
- Made profile creation and PIN/recovery mutations return the stable
  `OPERATOR_STORE_UNAVAILABLE` response when durable storage fails, without
  reporting a credential change or invalidating existing sessions.
- Kept PIN and recovery lockout counters monotonic in process memory across
  repeated write failures, while allowing a correctly verified login to mint
  a session without weakening the retained failure state.
- Preserved already-issued, unexpired operator sessions during a later profile
  store outage and added dashboard guidance for the degraded-storage state.
- Advanced coordinated product and QMS identity to v16.6.0 without changing
  the frozen v15.2 / 222-column wire contract or existing study schemas.

### v16.5.12 production-signing authorization (in progress)

- Made production publication fail closed unless Android reports a signed
  release APK/AAB, Windows reports a valid Authenticode signature on the final
  installer, and that installer has a detached Tauri updater signature.
- Bound the signature proofs to the protected authorization step before the
  approval sentinel or named authorizer can be accepted, while retaining
  unsigned builds as diagnostic prereleases.
- Cryptographically verify the detached updater signature against the
  configured Tauri public key and staged final EXE before reporting it signed,
  rejecting mismatched key rotations or modified installer bytes.
- Added bounded NSIS build retries so transient upstream dependency-download
  disconnects do not discard a completed Windows compilation.
- Added automated release-workflow regression coverage and advanced the
  coordinated product/QMS identity to v16.5.12 without changing the frozen
  v15.2 / 222-column wire contract or existing study/statistical schemas.

### v16.5.11 evidence and CI hardening (in progress)

- Upgraded vulnerable Python, Angular, Capacitor, and Rust dependency
  resolutions and made Python, all three npm trees, and the Tauri Rust lockfile
  blocking audits instead of advisory-only checks.
- Reworked Objective 3 to qualify only non-overlapping, capture-backed
  no-subject trials under a locked 72 x 150-second protocol with corroborated
  firmware/rules/threshold identity, and to generate the observed false-alarm
  rate, two-sided 95% Clopper–Pearson interval, and one-sided exact binomial
  decision directly from exactly 72 unique trial-ledger records.
- Contained analysis-worker exceptions in durable failed job records rather
  than leaking unhandled daemon-thread errors.
- Split CI contracts from browser shards, added the stable aggregate `test`
  check, narrowed workflow permissions, preserved the complete Pages release
  evidence plus PWA/legal bundle, honored manual release tags on main, stopped
  swallowing Capacitor failures, transferred the verified `www/` bundle into
  isolated browser runners, and reduced transient artifact retention.
- Coordinated firmware, trainer, Angular/PWA, Capacitor, and Tauri carriers at
  v16.5.11 while preserving the v15.2/222-column serial contract and existing
  study-session/statistical-plan schema identities.

### v16.5.10 model-analysis readiness (in progress)

- Promoted the coordinated firmware, trainer, Angular, PWA, Capacitor, and
  Tauri carriers to v16.5.10 while keeping the v16.5.9 session/protocol schema
  identities stable for replay and migration.
- Added backend-authoritative study-analysis jobs with bounded admission,
  cancellation, durable status recovery, participant-cohort discovery, LOSO
  gating, artifact/hash checks, and a statistics phase that fails closed when
  the draft plan or optional dependencies are unavailable.
- Kept capture model-agnostic by default (`model_family: "none"`) and moved
  GBR/experimental 1-D CNN selection into Model Lab for same-cohort comparison;
  the frontend now exposes RR and HR objectives, progress, provenance state,
  and actionable worker evidence.
- Separated attempted from qualified no-subject controls and documented the
  hardware/software/statistics feedback loop for manuscript reproduction.

### v16.5.9 protocol-attempt provenance (in progress)

- Advance the coordinated firmware, trainer, dashboard, APK, and EXE release
  identity from v16.5.8 to v16.5.9.
- Begin the implementation-plan follow-up with immutable capture
  provenance, canonical protocol attempts, and participant completion evidence.
- Keep GBR as the default model family and 1-D CNN explicitly experimental;
  the confirmatory analysis plan remains draft until research/QMS approval.

### v16.5.8 statistical validation and OOF evidence

- Added a versioned statistical-analysis plan for the proposal's six confirmatory conditions, 30-second/5-second endpoint aggregation, primary 1.0 m/no-cardboard RR TOST, Holm-adjusted secondary tests, participant-balanced agreement, coverage, and exact false-alarm evidence.
- Added `rvt-statistics` JSON/CSV/LaTeX exports with report hashes and provenance hooks, while retaining GBR as the default and CNN as an explicit host-side experimental option.
- Persisted participant-held-out `outer_oof_predictions.csv` with raw and causal post-processed predictions so model comparisons and manuscript tables use the same evidence.
- Contained the QMS fixture base-ref environment leak and recorded that hardware completion remains pending controlled signoff evidence.

### Added
- Added release-aware, pseudonymous participant profiles and immutable trial assignment for confirmatory and exploratory study sessions.
- Added explicit confirmatory validation for the proposal's 0.6/0.8/1.0 m, no-barrier/cardboard, three-trial, 150-second protocol while retaining labelled exploratory captures from 0.5 to 1.0 m.
- Added a cross-stack compatibility handshake that records dashboard, trainer, firmware, serial protocol, API/schema, source, and model identity before capture.
- Added ISO 9001:2015-aligned controlled-document, requirement/test traceability, PR change-control, release authorization, checksum, and build-provenance records without claiming certification.

### Changed
- Promoted every shipped product-version carrier exactly one patch to v16.5.7, renamed the active firmware source accordingly, and advanced only the controlled-document revisions affected by the dual-model readiness release.
- Promoted the firmware, trainer, Angular dashboard, Capacitor package, Tauri package, and issue-report identity together to v16.5.5 while preserving the frozen v15.2 / 222-column serial contract and stable v12 compatibility entrypoints.
- Added an executable cross-language version contract so Python, TypeScript, Rust, C++, package locks, help text, and packaging metadata cannot drift silently.
- Added a canonical hardware–software feedback-loop and dual-model reproducibility figure contract for GBR, experimental 1-D CNN, shared statistical reporting, and direct manuscript integration.

### Fixed
- Made route wildcards segment-aware, blocked inherited `HEAD` filesystem probing, authenticated protected POSTs before body parsing, rejected invalid session-root aliases, and standardized unknown API errors.
- Invalidated cached participant consent identity when the current roster is unavailable, missing the participant, or marks them withdrawn; Start now remains blocked until an active roster selection is verified.
- Corrected adversarial session-state and onboarding truthfulness issues found with the real mock trainer on desktop and Pixel-sized viewports.
- Blocked known release/protocol/schema splits before capture and retained immutable study provenance plus failure evidence when session startup fails.
- Made session Start retry-safe so duplicate browser activation or response-loss retries cannot allocate multiple sessions for one participant/trial intent.

## [16.4.0] — 2026-07-05

### Added
- v15.2 / 222-column radar CSV contract with right-edge v16.4 audit fields while preserving the original 207-column prefix and 219-column v15.1 replay compatibility.
- PR72 session-data regression coverage for on-disk contract width, module firmware truthfulness, adaptive-correction shadow metrics, v15 PQI shadow checks, and BLE reference-quality calculations.
- Passive MR60BHA2 module firmware version polling during firmware boot and radar recovery.

### Fixed
- PR72 session-data audit fixes: trainer truthfulness now measures the on-disk CSV header width instead of loader-added feature columns (avoiding false firmware rejection on valid v16.4 sessions), accepts both canonical and raw module firmware field names (`module_fw_*` / `module_fw_valid` from passive MR60BHA2 polling immediately after `mmWave.begin()` and radar recovery), runs adaptive-correction shadow metrics on suffixed 1 Hz features, and runs v15 PQI shadow checks on raw radar rows.
- BLE reference quality now uses time-based coverage instead of treating AiLink protocol gaps as decode failures, and snapshots `ref_ble_summary.json` during capture so Windows child-process termination does not lose summary metrics.
- PR71 live-session and Home/Live UX recovery: creates standby/startup `live_dashboard.json`, waits longer for session start, avoids nested dashboard port conflicts, keeps radar-only sessions when BLE is absent instead of dropping the manifest, persists Home preflight rows with progress across refresh/navigation, keeps advisory hardware/package checks non-blocking for Start, infers legacy session dates/durations/subjects from session files, suppresses standby `0 bpm` alert spam, and bounds Live chart/Doppler growth.

## [16.3.0] — 2026-06-12

### Added
- One-tap GitHub issue reporting (`IssueReportService`, `ReportIssueCardComponent`):
  pre-fills all bug-form fields (version, platform, connection mode, de-identified
  diagnostics, log tail); diagnostics toggle defaults on and persists under
  `rvt-diagnostics-optin`; URL hard-capped at 7 500 chars with safe truncation order
  (log tail → alerts → none); Tauri opens via `plugin:shell|open`, PWA/APK via
  `window.open`. Card not yet mounted (Wave 2 task).
- Tauri `shell:allow-open` capability scoped to `https://github.com/*`.
- Terms & Conditions, Privacy Notice (RA 10173-framed drafts), LICENSE,
  CONTRIBUTING guide, issue templates, and wiki source pages.
- First-run consent gate: `FirstRunService` reads/writes localStorage under
  `CONSENT_KEY`/`TUTORIAL_DONE_KEY`; consent dialog (standalone, Material 3,
  `disableClose:true`) with RA 10173 summary, Decline → blocking panel with
  Back-to-Terms, Accept records consent; terms re-prompt on TERMS_VERSION bump.
- Onboarding tutorial: 6-step skippable coach-mark dialog (no MatStepper);
  platform-aware connect step (exe/native/pwa); arrow-key navigation;
  auto-triggered once after `rvt-operator-authenticated`; re-playable via
  `FirstRunService.replayTutorial()` (Wave 2 wires to command palette).
- `AboutCardComponent` (standalone, settings-card idiom): product name, version
  input, auto-year copyright, three authors, program/university, links to Terms,
  Privacy, License, and GitHub repo, stack acknowledgements. Ready for Wave 2
  insertion into settings.component after the "Update & Version Info" card.
- Trainer `/about` page (`support_matrix_html`) now includes a copyright footer
  with all three author names, program, university, and dynamically computed year.
- Google Play closed-testing groundwork: `patch-android-shell.mjs` pins
  `compileSdk`/`targetSdk` to 35 (fails loudly if gradle pattern is absent),
  installs adaptive launcher icon (mipmap-anydpi-v26 XMLs with monochrome layer,
  foreground vector drawable, `#0E5E63` background color resource);
  `docs/play/store-listing.md` and `docs/play/data-safety.md` covering app
  identity, descriptions, screenshot shot-list, content-rating answers, closed-
  testing constraints, and Play Data Safety form answers mirroring PRIVACY.md.
- PIN recovery codes: each operator profile now receives a one-time XXXX-XXXX-XXXX
  recovery code at creation (only the PBKDF2 hash is stored). `POST /api/auth/reset-pin`
  accepts `{operator_id, recovery_code, new_pin}`; on success the old code is consumed
  and a fresh code is returned (single-use rotation). A separate 5-attempt/30 s lockout
  tracks recovery attempts independently of the PIN lockout. Legacy profiles without a
  recovery code receive a clear error directing to host-reset.
- `POST /api/auth/host-reset`: loopback-only (`127.0.0.1`/`::1`) PIN reset; returns a
  new recovery code; 403 from any other IP even with a valid session token. Useful for
  local EXE operators who have lost their recovery code.
- Recovery-code dialog (`RecoveryCodeDialogComponent`): shown after profile creation and
  after any reset; large monospace display, one-click copy (clipboard API + fallback),
  "I saved my recovery code" required to dismiss (`disableClose: true`).
- "Forgot PIN?" link on the lock overlay → inline 3-step recovery flow (operator picker →
  recovery code → new PIN). EXE/Tauri hosts also show "Reset from this computer" →
  host-reset flow.

## [16.2.0] — 2026-06-12

### Added
- One-click "Phone access — share on local network" toggle in the Windows EXE
  with a scannable pairing QR served over a loopback-only channel.
- Live signal lock-state, HR confidence, motion, and readiness chips; SQI
  time-ribbons on the Waves tab; subject placement-zone guidance on Home.
- Report "Session Quality" scorecard and operator-selectable session
  comparison overlay with validity-aware delta table.
- Keyboard parity: Ctrl+Z undo, Ctrl+H handoff, Ctrl+L lock, D demo toggle.
- Firmware field-diagnostics CSV columns 208–219 (v15.1 contract) with legacy
  207/199-column tolerance; peripheral recovery backoff, reset-reason and NVS
  forensics; default-off presence-gated power management.
- Pip-installable trainer (`rvt-trainer` console script, `[ble]` extra),
  release artifact integrity verification, Windows visual-baseline refresh
  workflow, operator quickstart documentation.

### Fixed
- LAN pairing-gate lockout of the EXE's own WebView after share-mode restarts
  (loopback bypass + forced operator re-login).
- Public `/api/server-info` no longer exposes pairing PIN/QR material.
- Comparison means exclude invalid publishes; Live "holding" state shows the
  last accepted value instead of `--`.

## [16.1.0] — 2026-06-08

### Added
- Native OTA install integration: release manifests (`rvt-latest.json`,
  `rvt-latest-tauri.json`), Tauri updater wiring, Android APK download/install
  bridge; Settings "Update & Version Info" card.
- Operator profiles with PBKDF2 PINs, station lock overlay, and operator
  session tokens (merged to main alongside 16.2.0 work).

## [16.0.x] — 2026-05 → 2026-06

### Added
- Mobile-first Angular 21 + Material 3 dashboard (v12) replacing the legacy
  monolith; PWA install, Capacitor Android APK, Tauri Windows EXE with bundled
  Python trainer sidecar; PIN-paired LAN mode; demo sandbox; preflight and
  ML-readiness audit pipeline; Playwright smoke/visual CI across four
  viewports.

[Unreleased]: https://github.com/blayalems/radar-vital-mmwave-60-davao/compare/v16.4.0...HEAD
[16.4.0]: https://github.com/blayalems/radar-vital-mmwave-60-davao/compare/v16.3.0...v16.4.0
[16.3.0]: https://github.com/blayalems/radar-vital-mmwave-60-davao/compare/v16.2.0...v16.3.0
