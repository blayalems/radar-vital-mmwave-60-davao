# Radar Vital Design Specification (`v16.10.1`)

This document is the canonical positive and negative UI/UX design specification for the Radar Vital 60 GHz mmWave clinical monitoring dashboard (`web/src/`). All tokens, palettes, radii, typography rules, motion budgets, and anti-slop constraints defined here are backed by [`web/src/styles/rvt-redesign-tokens.css`](../web/src/styles/rvt-redesign-tokens.css), [`web/src/styles.scss`](../web/src/styles.scss), and [`scripts/check-contrast-tokens.mjs`](../scripts/check-contrast-tokens.mjs).

---

## 1. Design Philosophy & Structural Rules

Radar Vital is a continuous 1 Hz physiological telemetry, preflight diagnostics, and clinical study workbench. Every view prioritizes legibility, density without clutter, and deterministic state feedback across desktop (`>= 1280px`), tablet (`600px–1023.98px`), and mobile (`< 600px`) viewports.

### Positive Layout Contract
- **Product-first workspace framing:** Open directly into operational controls (`Session setup`, `Radar scope`, `System preflight`, `Recent sessions` on Home; KPI telemetry and waveforms on Live; adjudication and comparison tables on Report).
- **Asymmetric & structured grids:** Use multi-column workspace grids (`home-layout`, `live-container`, `report-container`) that collapse cleanly at tablet and phone breakpoints without horizontal overflow.
- **Flat surface separation:** Separate panels using `1px solid var(--md-sys-color-outline-variant)` borders and stepped Material 3 surface containers (`surface-container-lowest` cards over `background` canvas).
- **Consistent 3-tier navigation shell:** Bottom navigation bar `< 600px`, collapsed icon rail `600px–1023.98px`, and collapsible labeled rail `>= 1024px`.

### Negative Anti-Slop Bans (Forbidden Patterns)
- **No marketing hero templates:** Never ship centered landing heroes + 3 symmetrical feature cards, tilted device mockups, or disconnected decorative bento tiles.
- **No nested bordered cards:** Never stack bordered cards inside bordered cards; use flat tonal inner blocks (`surface-container-low` / `surface-container`) without duplicate outer chrome.
- **No thick colored left accent stripes:** Ban `3px–5px` colored `border-left` / `border-inline-start` callout stripes on cards, alert rows, or banners. Use tonal state fills (`--md-sys-color-*-container`) or subtle `1px` borders.
- **No uppercase wide-tracked eyebrows above headings:** Do not place `10px–11px` uppercase wide-tracked eyebrow pills or labels above card titles or section headers. Keep titles sentence-case and scannable.
- **No filler headings or gradient dividers:** Omit redundant filler subtitles and horizontal gradient divider rules.
- **No glassmorphism or glowing chrome:** Never apply decorative `backdrop-filter: blur(...)` to toolbars, headers, cards, or modal backdrops, and avoid diffuse glowing `box-shadow` halos. Modal scrims use clean tonal opacity (`color-mix` or solid high-contrast black).

---

## 2. Color System & Verified Palettes

All hex values below are verified against [`web/src/styles/rvt-redesign-tokens.css`](../web/src/styles/rvt-redesign-tokens.css), [`web/src/styles/rvt-v12-mobile-pwa-css.css`](../web/src/styles/rvt-v12-mobile-pwa-css.css), and WCAG 2.1 AA (`>= 4.5:1` for body text) via `npm run test:contrast`.

### Token Discipline
- Author new component styles exclusively against `--md-sys-color-*` and `--rv-*` roles.
- Legacy tokens (`--brand-500`, `--surface-1`, `--ink-800`, `--line`, `--ok-500`, `--warn-500`, `--bad-500`) remain mapped only for migrated v11/v12 stylesheet compatibility; **never introduce new faux-artisanal token names** (`paper`, `obsidian`, `ember`, or new `ink` variants).
- **Banned colors:** Never use default `#6366f1`, `#4f46e5`, `#8b5cf6`, or `#312e81` purple/indigo gradients, nor `background-clip: text` gradient headings.
- **Strict clinical state color reservation:** Green (`--md-sys-color-success`), amber (`--md-sys-color-warning`), and red (`--md-sys-color-error`) are reserved exclusively for live telemetry, preflight checks, threshold breaches, and operational status states.

### Palette 1: `azure` (Default Clinical Workspace — `data-palette="azure"`)

| Role Token | Light (`data-theme="light"`) | Dark (`data-theme="dark"`) | Usage |
|---|---|---|---|
| `--md-sys-color-primary` / `--rv-brand` | `#36618e` | `#a0cafd` | Primary actions, active selections, focus rings |
| `--md-sys-color-on-primary` | `#ffffff` | `#003258` | Foreground on primary buttons |
| `--md-sys-color-primary-container` | `#d3e4ff` | `#234866` | Active tab pills, tonal primary controls |
| `--md-sys-color-on-primary-container` | `#0c2d4d` | `#d3e4ff` | Foreground inside primary containers |
| `--md-sys-color-secondary` | `#50617b` | `#b9c8dc` | Secondary indicators and muted actions |
| `--md-sys-color-secondary-container` | `#e3edf8` | `#22303f` | Tonal buttons, icon chips |
| `--md-sys-color-on-secondary-container` | `#16212e` | `#e0e8f2` | Foreground on secondary containers |
| `--md-sys-color-tertiary` / `--rv-signal` | `#00697d` | `#54d7e6` | Signal path and stability cues |
| `--md-sys-color-tertiary-container` | `#b8eaf5` | `#004e5b` | Connected / live status pills |
| `--md-sys-color-on-tertiary-container` | `#001f28` | `#b8eaf5` | Foreground inside tertiary containers |
| `--md-sys-color-background` / `--rv-bg` | `#eaf1f9` | `#0c1218` | Main shell page canvas |
| `--md-sys-color-surface` | `#f4f8fd` | `#111923` | Form field surfaces, base surface |
| `--md-sys-color-surface-container-lowest` | `#ffffff` | `#070c12` | Primary cards (`--rv-panel` light) |
| `--md-sys-color-surface-container-low` | `#f4f8fd` | `#111923` | Secondary panels (`--rv-panel-2`) |
| `--md-sys-color-surface-container` | `#eaf1f9` | `#18222e` | Container surfaces (`--rv-panel` dark) |
| `--md-sys-color-surface-container-high` | `#e3edf8` | `#22303f` | Elevated controls (`--rv-surface`) |
| `--md-sys-color-surface-container-highest` | `#dce7f4` | `#2c3b4c` | Hover / active surface (`--rv-surface-hover`) |
| `--md-sys-color-on-surface` / `--rv-ink` | `#16212e` | `#e0e8f2` | Primary body and heading text |
| `--md-sys-color-on-surface-variant` / `--rv-muted` | `#4d5e74` | `#93a4b8` (`--rv-muted: #94a5b9`) | Secondary labels (worst AA `5.30:1` light, `4.54:1` dark) |
| `--rv-dim` | `#556578` | `#9fb0c4` | Captions, timestamps, metadata (worst AA `4.77:1` light, `5.16:1` dark) |
| `--md-sys-color-outline` | `#73839a` | `#5e6e80` | Control borders, focus contrast |
| `--md-sys-color-outline-variant` / `--rv-line` | `#d3dfec` | `#2b3a4b` | Card borders, row dividers |
| `--md-sys-color-success` / `--rv-ok` | `#256d3b` | `#8bd395` | Pass checks, valid lock |
| `--md-sys-color-success-container` | `#c6efc9` | `#143d22` | Pass banner/chip fill (`on`: `#00210c` / `#c6efc9`) |
| `--rv-warn` / `--md-sys-color-warning-container` | `#8a5a00` / `#ffe3b3` | `#efbe6b` / `#46350c` | Sandbox banner, advisory caution (`on`: `#2a1800` / `#ffe3b3`) |
| `--md-sys-color-error` / `--rv-bad` | `#ba1a1a` | `#ffb4ab` | Threshold breach, disconnected error |
| `--md-sys-color-error-container` | `#ffdad6` | `#5a1119` | Critical alert fill (`on`: `#410002` / `#ffdad6`) |
| `--rv-hr` / `--rv-hrc` | `#b62e63` / `#ffd9e4` | `#ff9fc0` / `#4a1029` | Heart rate (HR) trace & tint |
| `--rv-rr` / `--rv-rrc` | `#0e7c72` / `#bfefe6` | `#5cd6c8` / `#0a3e38` | Respiratory rate (RR) trace & tint |

### Palette 2: `bloom` (Opt-in Plum Alternate — `data-palette="bloom"`)

| Role Token | Light (`data-theme="light"`) | Dark (`data-theme="dark"`) |
|---|---|---|
| `--md-sys-color-primary` / `--rv-brand` | `#6750a4` | `#cfbdfe` |
| `--md-sys-color-on-primary` | `#ffffff` | `#352185` |
| `--md-sys-color-primary-container` / `on` | `#e9ddff` / `#2a1a5e` | `#4f3d8b` / `#e9ddff` |
| `--md-sys-color-secondary` / `on` | `#635b70` / `#ffffff` | `#cbc2db` / `#332d41` |
| `--md-sys-color-secondary-container` / `on` | `#e9e1f8` / `#1c1827` | `#2b2347` / `#e8e1f5` |
| `--md-sys-color-tertiary` (`--rv-signal`) / `on` | `#7d5260` / `#ffffff` | `#efb8c8` / `#4a2532` |
| `--md-sys-color-tertiary-container` / `on` | `#ffd8e4` / `#31101d` | `#633b48` / `#ffd8e4` |
| `--md-sys-color-background` / `--rv-bg` | `#f1edfa` | `#131020` |
| `--md-sys-color-surface` | `#f8f5ff` | `#181331` |
| Containers (`lowest` / `low` / `default` / `high` / `highest`) | `#ffffff` / `#f8f5ff` / `#f1edfa` / `#e9e1f8` / `#e3d9f5` | `#0d0a1a` / `#181331` / `#201a38` / `#2b2347` / `#362c54` |
| `--md-sys-color-on-surface` / `--rv-ink` | `#1c1827` | `#e8e1f5` |
| `--md-sys-color-on-surface-variant` / `--rv-muted` | `#554e6b` (AA `5.77:1`) | `#a398be` (AA `4.74:1`) |
| `--rv-dim` | `#5d566f` (AA `5.13:1`) | `#ada2c8` (AA `5.34:1`) |
| `--md-sys-color-outline` / `--md-sys-color-outline-variant` | `#7c7488` / `#dcd3ee` | `#6e6586` / `#3a3153` |
| `--md-sys-color-success` / `container` / `on` | `#2e6e3f` / `#cbefcb` / `#00210c` | `#8bd395` / `#16402a` / `#cbefcb` |
| `--rv-warn` / `--md-sys-color-warning-container` / `on` | `#8a5a00` / `#ffe3b3` / `#2a1800` | `#efbe6b` / `#46350c` / `#ffe3b3` |
| `--md-sys-color-error` / `container` / `on` | `#ba1a1a` / `#ffdad6` / `#410002` | `#ffb4ab` / `#5a1119` / `#ffdad6` |
| `--rv-hr` / `--rv-hrc` | `#c8424d` / `#ffdad8` | `#ffb2b8` / `#511a23` |
| `--rv-rr` / `--rv-rrc` | `#1d8a7a` / `#bff2e5` | `#66d9c5` / `#0b3f36` |

### Palette 3: `mint` (Dense Clinical Mint — `data-palette="mint"`)

| Role Token | Light (`data-theme="light"`) | Dark (`data-theme="dark"`) |
|---|---|---|
| `--md-sys-color-primary` / `--rv-brand` | `#1e6b52` | `#8ad7b2` |
| `--md-sys-color-on-primary` | `#ffffff` | `#003824` |
| `--md-sys-color-primary-container` / `on` | `#bfefd6` / `#053826` | `#14543f` / `#bfefd6` |
| `--md-sys-color-secondary` / `on` | `#4e6357` / `#ffffff` | `#b3ccbe` / `#1e352a` |
| `--md-sys-color-secondary-container` / `on` | `#dfeee5` / `#141d18` | `#1f2f27` / `#dee9e1` |
| `--md-sys-color-tertiary` (`--rv-signal`) / `on` | `#21698c` / `#ffffff` | `#8dcdf2` / `#00344c` |
| `--md-sys-color-tertiary-container` / `on` | `#c8e6f6` / `#001e2e` | `#064b6b` / `#c8e6f6` |
| `--md-sys-color-background` / `--rv-bg` | `#eaf3ee` | `#0b1410` |
| `--md-sys-color-surface` | `#f3f9f4` | `#101b15` |
| Containers (`lowest` / `low` / `default` / `high` / `highest`) | `#ffffff` / `#f3f9f4` / `#eaf3ee` / `#dfeee5` / `#d4e5db` | `#060d09` / `#101b15` / `#16231c` / `#1f2f27` / `#293a31` |
| `--md-sys-color-on-surface` / `--rv-ink` | `#141d18` | `#dee9e1` |
| `--md-sys-color-on-surface-variant` / `--rv-muted` | `#46584f` (AA `5.79:1`) | `#97ac9f` (AA `5.00:1`) |
| `--rv-dim` | `#4f6258` (AA `4.98:1`) | `#9bb0a3` (AA `5.24:1`) |
| `--md-sys-color-outline` / `--md-sys-color-outline-variant` | `#6c7c72` / `#cfe0d6` | `#5c7468` / `#2c4035` |
| `--md-sys-color-success` / `container` / `on` | `#256d3b` / `#c6efc9` / `#00210c` | `#8bd395` / `#143d22` / `#c6efc9` |
| `--rv-warn` / `--md-sys-color-warning-container` / `on` | `#8a5a00` / `#ffe3b3` / `#2a1800` | `#efbe6b` / `#46350c` / `#ffe3b3` |
| `--md-sys-color-error` / `container` / `on` | `#ba1a1a` / `#ffdad6` / `#410002` | `#ffb4ab` / `#5a1119` / `#ffdad6` |
| `--rv-hr` / `--rv-hrc` | `#b12f5d` / `#ffd9e4` | `#ff9fbe` / `#4a1227` |
| `--rv-rr` / `--rv-rrc` | `#21698c` / `#c8e6f6` | `#82ceea` / `#0d3d52` |

### Theme 4 & 5: `night` and `hc` (Palette-Independent Special Themes)

| Role Token | Night (`html[data-theme="night"]`) | High Contrast (`html[data-theme="hc"]`) |
|---|---|---|
| `--md-sys-color-background` / `--rv-bg` | `#0f0808` (base surface) | `#000000` |
| `--md-sys-color-surface` | `#0f0808` | `#000000` |
| Containers (`lowest` / `low` / `default` / `high` / `highest`) | `#140a0a` / `#1c0d0d` / `#251212` / `#331a1a` / `#3e2121` | `#000000` / `#000000` / `#000000` / `#000000` / `#000000` |
| `--md-sys-color-on-surface` | `#ffdad6` | `#ffffff` |
| `--md-sys-color-on-surface-variant` | `#f5c2bc` | `#ffffff` |
| `--rv-muted` / `--rv-dim` | `var(--md-sys-color-on-surface-variant, #c3cad6)` (`5.94:1` worst AA) | `var(--md-sys-color-on-surface, #ffffff)` (`21.00:1`) |
| `--md-sys-color-primary` / `on` | `#ffb4ab` / `#690005` | `#ffffff` / `#000000` |
| `--md-sys-color-primary-container` / `on` | `#93000a` / `#ffdad6` | `#000000` / `#ffffff` (inverse `#000` enforced in `styles.scss`) |
| `--md-sys-color-secondary-container` / `on` | `#1d0505` / `#ffc1c1` (`rvt-consolidated-css.css`) | `#ffffff` / `#000000` (`styles.scss` buttons use `#000` + `1px solid #fff`) |
| `--md-sys-color-outline` / `outline-variant` | `#a08c8a` / `#534341` | `#ffffff` / `#ffffff` |
| `--md-sys-color-success` / `on` / `container` / `on` | `#8fae93` / `#0a1a0e` / `#21301f` / `#b7d6ba` | `#00e676` / `#000000` / `#003d1c` / `#b7ffc6` |
| `--md-sys-color-warning` / `on` / `container` / `on` | `#c79a5a` / `#241500` / `#3a2a12` / `#e8c79a` | `#ffd54f` / `#000000` / `#3a2a00` / `#ffe9b3` |
| `--md-sys-color-error` / `container` / `on` | `#ffb4ab` / `#93000a` / `#ffdad6` | `#ffffff` / `#000000` / `#ffffff` |
| `--rv-hr` / `--rv-hrc` | `#ff9fc0` / `#4a1029` | `#ffffff` / `#000000` |
| `--rv-rr` / `--rv-rrc` | `#e0a96d` / `#3a2310` | `#ffffff` / `#000000` |

When Material You Dynamic Color is active (`data-dynamic-color="1"` on `light`, `dark`, or `night`), `assets/fonts/rvt-runtime-accessibility.css` pins `--rv-muted` and `--rv-dim` to `var(--md-sys-color-on-surface-variant, #c3c7d0)` so generated palettes retain >= 4.5:1 AA contrast.

---

## 3. Typography & Numeric Alignment

- **UI Sans Stack (`--rvt-ui-font`):** `"Inter", "Figtree", system-ui, -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif` (self-hosted `.woff2` assets under `assets/fonts/`). Do not split headings into unbundled font families such as `'Inter Tight'`.
- **Monospace Stack (`--rvt-mono-font`):** `"JetBrains Mono", "SFMono-Regular", Consolas, "Liberation Mono", monospace` for live vitals, session IDs, firmware/protocol versions, latency values, timestamps, and keyboard shortcut badges (`kbd`, `.nav-kbd`).
- **Tabular Numerals:** Apply `font-variant-numeric: tabular-nums` globally to all KPI values (`.k-val`, `.m-v`, `.home-stat-line`), timers (`.session-timer-group`), counts, badge readouts, and `table td` / `table th` cells so 1 Hz telemetry updates never jitter horizontally.
- **Measure & Alignment:** Left-align all multi-line prose, alert explanations, diagnostic guidance, and help copy, constrained to `max-width: 65ch` on reading blocks (`p`, `.cs`, `.pf-detail`, `.pf-rem`, `.confirm-body`, `.report-empty-copy`, `.help-card p`).
- **Heading Case & Scale:** Use sentence case without wide letter-spacing on section and card titles (`--md-sys-typescale-title-large-font-size: 1.35rem`, weight `600`, tight clinical line-height `1.3`). Avoid oversized display headlines on dense workspace tools.

---

## 4. Shape Scale & Clinical Density

Radar Vital uses crisp, dense clinical radii instead of uniform `16px–28px` rounding:

| Palette | `--rv-r1` (Cards, Dialogs, Primary Panels) | `--rv-r2` (Inner Tiles, Inputs, Chips Containers) | `--rv-r-pill` (Pills, Segmented Toggles, Badges) |
|---|---|---|---|
| `azure` (default) | `12px` | `8px` | `999px` |
| `bloom` | `14px` | `10px` | `999px` |
| `mint` | `8px` | `6px` | `999px` |
| `hc` (High Contrast) | `4px` (`--rv-r1`) | `4px` (`--rv-r2`) | `999px` / `0px` |

- `.m3-dialog-panel .mat-mdc-dialog-surface` defaults to `border-radius: 12px` (or `var(--rv-r1, 12px)`).
- Compact density (`html[data-density='compact']`) reduces container gaps to `8px`, card padding to `8px`–`12px`, and chart container heights to `140px`–`200px` for dense multi-pane monitoring.

---

## 5. Motion, Icons & Visual Chrome Budget

- **Transition Budget:** All interactive UI state transitions (color, background, border-color, opacity) are capped at **`<= 180ms ease-out`** (`--dur-s: 120ms`, `--dur-m: 180ms`, `--ease-out: cubic-bezier(0, 0, 0.2, 1)`).
- **Reduced Motion:** `@media (prefers-reduced-motion: reduce)` forces `animation-duration: 0.001ms !important` and `transition-duration: 0.001ms !important` across all components and global layers.
- **No Static-Card Hover Bounces:** Ban `transform: translateY(-...)` hover lifts and `scale(1.02+)` bounces on static cards, KPI tiles, and nav items. Hover feedback uses border-color and subtle tonal surface shifts (`--rv-surface-hover`). Functional layout positioning transforms (`.skip-link`, drawer slide, toast dock offsets) remain intact.
- **No Pulsing Dots or Glowing Orbs:** Ban infinite pulse/glow keyframes (`pulseDot`, `livePulse`, `heroGlow`, `rvtThresholdGlow`, `rvtPulse`, `rvtWavePulse`, `sesStopPulse`, `hxBeat`, `rxBreath`, `ctaShimmer`, `headerShimmer`). Live status is communicated through crisp solid state dots and 1 Hz numerical telemetry updates.
- **Icon Restraint:** Use self-hosted `Material Symbols Rounded` strictly for interactive controls, status disambiguation, and navigation. Never render raw Unicode emojis (`✎`, `✓`, etc.) in CSS `content:`, never use sparkle/rocket glyphs (`auto_awesome`), and omit redundant icon tiles when a clear text label suffices.

---

## 6. Component & Real-World State Patterns

- **Truncation & Narrow Viewports:** Flex and grid text containers must carry `min-width: 0` with `overflow-wrap: anywhere` or single-line `text-overflow: ellipsis` where appropriate; mobile inputs (`<= 760px` or `pointer: coarse`) enforce `font-size: 16px` to prevent WebKit auto-zoom and `>= 44px x 44px` interactive touch targets.
- **Empty, Loading & Error States:** Every asynchronous table, canvas, and session picker provides explicit empty-state messaging, static/low-motion skeleton placeholders (`.skel` / `.skeleton` without loud sweeping overlays), and inline actionable recovery errors without blocking `window.alert`/`confirm`/`prompt`.
- **Literal Clinical Copy:** Use direct operational labels (`Run hardware preflight`, `Export current payload`, `Operator A`, `No recorded sessions`) without AI-style hype words (`"Seamless"`, `"Elevate"`, `"Supercharge"`), stacked em-dashes, or invented placeholder personas.
