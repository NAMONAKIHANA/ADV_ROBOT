---
name: ADV_ROBOT Operator Digital Twin HMI
description: High-contrast daylight industrial teach-pendant workbench for HCR-3A collaborative robot digital twin operation.
colors:
  precision-blue: "#0369a1"
  precision-blue-deep: "#075985"
  precision-blue-soft: "#f0f9ff"
  focus-sky: "#0284c7"
  command-slate: "#0f172a"
  slate-secondary: "#475569"
  slate-muted: "#526071"
  stage-ground: "#f4f6f8"
  panel-white: "#ffffff"
  tray-surface: "#f8fafc"
  slate-mist: "#f1f5f9"
  bookmark-recessed: "#eef2f6"
  hairline-strong: "#cbd5e1"
  hairline: "#dce3eb"
  hairline-soft: "#e9eef4"
  signal-red: "#dc2626"
  signal-red-deep: "#b91c1c"
  signal-red-soft: "#fef2f2"
  safe-green: "#15803d"
  safe-green-action: "#16a34a"
  safe-green-soft: "#ecfdf3"
  caution-amber: "#b45309"
  caution-amber-action: "#eab308"
  caution-amber-soft: "#fffbeb"
typography:
  display:
    fontFamily: '"Cascadia Mono", "Consolas", ui-monospace, SFMono-Regular, monospace'
    fontSize: "1.65rem"
    fontWeight: 700
    lineHeight: 1.15
    letterSpacing: "0em"
    fontFeature: '"tnum"'
  headline:
    fontFamily: '"Pretendard", "Segoe UI", "Malgun Gothic", "Apple SD Gothic Neo", "Noto Sans KR", system-ui, sans-serif'
    fontSize: "1.05rem"
    fontWeight: 700
    lineHeight: 1.25
    letterSpacing: "-0.015em"
  title:
    fontFamily: '"Pretendard", "Segoe UI", "Malgun Gothic", "Apple SD Gothic Neo", "Noto Sans KR", system-ui, sans-serif'
    fontSize: "0.94rem"
    fontWeight: 700
    lineHeight: 1.25
    letterSpacing: "-0.015em"
  body:
    fontFamily: '"Pretendard", "Segoe UI", "Malgun Gothic", "Apple SD Gothic Neo", "Noto Sans KR", system-ui, sans-serif'
    fontSize: "1rem"
    fontWeight: 400
    lineHeight: 1.45
    letterSpacing: "0em"
  control:
    fontFamily: '"Pretendard", "Segoe UI", "Malgun Gothic", "Apple SD Gothic Neo", "Noto Sans KR", system-ui, sans-serif'
    fontSize: "0.86rem"
    fontWeight: 600
    lineHeight: 1.25
    letterSpacing: "0em"
  label:
    fontFamily: '"Pretendard", "Segoe UI", "Malgun Gothic", "Apple SD Gothic Neo", "Noto Sans KR", system-ui, sans-serif'
    fontSize: "0.78rem"
    fontWeight: 700
    lineHeight: 1.25
    letterSpacing: "0em"
  mono-readout:
    fontFamily: '"Cascadia Mono", "Consolas", ui-monospace, SFMono-Regular, monospace'
    fontSize: "0.81rem"
    fontWeight: 600
    lineHeight: 1.25
    letterSpacing: "0em"
    fontFeature: '"tnum"'
rounded:
  xs: "5px"
  sm: "6px"
  control: "7px"
  md: "8px"
  toolbar: "9px"
  bookmark: "10px 0 0 10px"
  lg: "12px"
  pill: "999px"
spacing:
  2xs: "0.18rem"
  xs: "0.35rem"
  sm: "0.55rem"
  md: "0.75rem"
  lg: "1rem"
  xl: "1.25rem"
  bar-height: "52px"
  sidebar-width: "392px"
components:
  button-primary:
    backgroundColor: "{colors.precision-blue}"
    textColor: "{colors.panel-white}"
    typography: "{typography.control}"
    rounded: "{rounded.control}"
    padding: "0.38rem 0.85rem"
    height: "2.35rem"
  button-primary-hover:
    backgroundColor: "{colors.precision-blue-deep}"
    textColor: "{colors.panel-white}"
  button-quiet:
    backgroundColor: "{colors.panel-white}"
    textColor: "{colors.command-slate}"
    typography: "{typography.control}"
    rounded: "{rounded.control}"
    padding: "0.38rem 0.85rem"
    height: "2.35rem"
  button-execute:
    backgroundColor: "{colors.signal-red}"
    textColor: "{colors.panel-white}"
    typography: "{typography.control}"
    rounded: "{rounded.control}"
    padding: "0.38rem 0.85rem"
    height: "2.65rem"
  button-execute-hover:
    backgroundColor: "{colors.signal-red-deep}"
    textColor: "{colors.panel-white}"
  button-disabled:
    backgroundColor: "{colors.slate-mist}"
    textColor: "{colors.slate-secondary}"
    rounded: "{rounded.control}"
  bookmark-tab:
    backgroundColor: "{colors.bookmark-recessed}"
    textColor: "{colors.slate-secondary}"
    typography: "{typography.label}"
    rounded: "{rounded.bookmark}"
    padding: "11px 4px"
    width: "40px"
  bookmark-tab-active:
    backgroundColor: "{colors.panel-white}"
    textColor: "{colors.precision-blue-deep}"
    width: "42px"
  axis-input:
    backgroundColor: "{colors.panel-white}"
    textColor: "{colors.command-slate}"
    typography: "{typography.mono-readout}"
    rounded: "{rounded.sm}"
    padding: "0 2.55rem 0 0.55rem"
    height: "2rem"
  jog-button:
    backgroundColor: "{colors.tray-surface}"
    textColor: "{colors.command-slate}"
    rounded: "{rounded.sm}"
    size: "2rem"
  segmented-track:
    backgroundColor: "{colors.slate-mist}"
    rounded: "{rounded.md}"
    padding: "0.2rem"
  segmented-button-active:
    backgroundColor: "{colors.panel-white}"
    textColor: "{colors.command-slate}"
    rounded: "{rounded.sm}"
    padding: "0.22rem 0.5rem"
    height: "1.95rem"
  stage-toolbar:
    backgroundColor: "{colors.panel-white}"
    rounded: "{rounded.toolbar}"
    padding: "0.2rem"
  safety-footer:
    backgroundColor: "{colors.tray-surface}"
    textColor: "{colors.command-slate}"
    padding: "0.75rem 1.05rem 0.88rem"
  ik-legend:
    backgroundColor: "{colors.panel-white}"
    textColor: "{colors.slate-secondary}"
    rounded: "{rounded.md}"
    padding: "0.34rem 0.65rem"
  alert-banner:
    backgroundColor: "{colors.signal-red-soft}"
    textColor: "{colors.signal-red-deep}"
    padding: "0.72rem 1.05rem"
---

# Design System: ADV_ROBOT Operator Digital Twin HMI

## Overview

**Creative North Star: "The Precision Teach Pendant"**

The ADV_ROBOT Operator Digital Twin HMI treats the browser viewport as a calibrated industrial teach pendant rather than a web document. Built for bright robotics laboratories and shop-floor lighting, the interface pairs a crisp cool-neutral daylight palette with a slim dark-slate command header so the live 3D workcell commands immediate attention. Every control surface is tuned for long-duration desktop and tablet operation: high-contrast typography, exact tabular coordinates, unified 1.75px linear SVG iconography, and unmistakable hardware-inspired safety gates.

Rather than burying operators in legacy multi-tier card stacks, decorative eyebrow badges, or explanatory paragraphs, the workbench isolates the active instrument behind three protruding physical index bookmarks (`로봇`, `장애물`, `작업`) docked along the left edge of the right-hand control panel. Simulation agility (`sim`) and physical robot safety (`real`) share the exact same spatial chassis—allowing operators to jog, edit obstacles, preview full-body collision and IK reachability, and confirm final `moveLinear` execution through a permanently anchored bottom interlock bar without hunting across screens.

**Key Characteristics:**
- Daylight-calibrated cool neutral light surfaces anchored by a slim `52px` Command Slate header (`#0f172a`) for zero glare in bright labs.
- 3D workcell dominance (`1fr`) paired with a disciplined `392px` right-hand control chassis and protruding left-edge index bookmarks (`로봇` / `장애물` / `작업`).
- Strict chromatic separation: Precision Blue (`#0369a1`) for interactive control and focus; Signal Red (`#dc2626`) reserved exclusively for motion execution, collisions, faults, and IK unreachable zones.
- Monospaced `tabular-nums` locking across every coordinate, joint angle, step size, playback speed, and metric counter so live telemetry never jitters.
- Dual-layer depth model: flat `1px` structural hairlines inside docked panels, paired with borderless shadow-only translucent overlays floating over the 3D stage.
- Unified `1.75px` stroke linear SVG icon system with `round` caps and joins, accessible keyboard navigation, and `prefers-reduced-motion` support.

## Colors

The palette balances glare-free cool neutral daylight surfaces against a single high-contrast Precision Blue interactive accent and strictly guarded industrial safety colors.

### Primary
- **Precision Blue** (`#0369a1`): Primary action fills (`입력값으로 이동`, `촬영`), active view toggles (`IK 한계`, `격자`), active bookmark count pills, active jog press fill, numeric input focus stroke, and checkbox accents. Chosen over lighter sky blues to guarantee AA contrast with white labels.
- **Precision Blue Deep** (`#075985`): Hover state for primary buttons, text ink for active left-edge bookmarks, active step-size pills, section metadata tags, and live execution progress readouts.
- **Precision Blue Soft** (`#f0f9ff`): Hover fill for outlined accent buttons, active step-size pill tint, simulation reset view button, run-progress badge fill, and informational callout backgrounds.
- **Focus Sky** (`#0284c7`): Dedicated `2.5px` keyboard `:focus-visible` ring across every interactive control for unmistakable focus tracking without muddying active fills.

### Neutral
- **Command Slate** (`#0f172a`): Top slim command header background, primary high-contrast ink on all light surfaces, active 3D tool pill background, primary camera scan trigger, and playback play button.
- **Slate Secondary** (`#475569`): Secondary labels, helper hints, inactive tab text, table column headers, and disabled button text (maintaining crisp legibility instead of fading via opacity).
- **Slate Muted** (`#526071`): Embedded input unit suffixes (`mm`, `°`) and compact axis/telemetry caption tags (`J1`–`J6`, `X`/`Y`/`Z`).
- **Stage Ground** (`#f4f6f8`): Application root background and 3D stage backdrop base beneath the subtle radial canvas gradient (`#fafbfc` to `#e7edf2`).
- **Panel White** (`#ffffff`): Right-hand workbench panel surface, active left-edge bookmark tab, active segmented pill, text inputs, engineer/manager cards, and translucent floating stage overlays (`rgba(255, 255, 255, 0.92–0.96)`).
- **Tray Surface** (`#f8fafc`): Recessed instrument trays including 6-joint telemetry grids, 3D cursor readout bars, jog stepper squares, draft task cards, table headers, and the resting safety interlock footer.
- **Slate Mist** (`#f1f5f9`): Primary light ink on the dark Command Slate header, recessed segmented control tracks, neutral status pills, stage tool hover fills, and disabled button fills.
- **Bookmark Recessed** (`#eef2f6`): Inactive vertical bookmark tab fill on desktop, mobile horizontal tab rail background, and camera preview placeholder surface.
- **Hairline Strong** (`#cbd5e1`): Primary vertical seam separating the 3D stage from the right workbench, active bookmark perimeter stroke, scrollbar thumb, and subdued header labels.
- **Hairline** (`#dce3eb`): Standard `1px` borders for buttons, numeric inputs, cards, panel dividers, toolbar separators, and footer top edges.
- **Hairline Soft** (`#e9eef4`): Subtle internal horizontal rules between sidebar sections, telemetry tray frames, and list row borders.

### Semantic
- **Signal Red** (`#dc2626`): Final robot motion execution CTA (`로봇 이동 실행`), fixed live-motion emergency banner, 3D projected path-reject orb, stop button stroke, emergency-stop checkbox accent, and 3D floor IK unreachable hatch swatch.
- **Signal Red Deep** (`#b91c1c`): Hover fill for the Signal Red execution CTA, collision banner headline, stop button text, destructive button/link ink, and failed readiness checks.
- **Signal Red Soft** (`#fef2f2`): Persistent collision alert banner fill, destructive button surface, failed readiness check background, and failure status pill fill.
- **Safe Green** (`#15803d`): Verified readiness check status, passed pipeline stage circles, and healthy status pill ink.
- **Safe Green Action** (`#16a34a`): 3D projected path-approval circular action orb floating beside candidate detour paths.
- **Safe Green Soft** (`#ecfdf3`): Passed status pill fill and success toast/notice surface.
- **Caution Amber** (`#b45309`): Reach-limit alert headline, caution status pill ink, gripper-action waypoint row tag, and warning readiness indicator.
- **Caution Amber Action** (`#eab308`): 3D projected via-point edit circular action orb paired with dark Command Slate stroke for high legibility.
- **Caution Amber Soft** (`#fffbeb`): Reach-limit banner fill, gripper waypoint table row highlight, and caution toast/notice surface.

### Named Rules
**The Signal Red Reserve Rule.** Signal Red (`#dc2626`) and Signal Red Deep (`#b91c1c`) are reserved exclusively for physical motion execution, emergency stop/moving alerts, collision faults, destructive deletions, and IK unreachable zones—never for routine navigation, selection, or decorative highlights.

**The Daylight Contrast Rule.** All light-mode surfaces remain anchored between `#ffffff` and `#f4f6f8` with Command Slate (`#0f172a`) text and AA-compliant Precision Blue (`#0369a1`) fills; disabled controls preserve readability with `#475569` ink on `#f1f5f9` rather than low-opacity fading.

**The Single-Accent Discipline Rule.** Precision Blue (`#0369a1`) carries all non-destructive interactive emphasis and active parameter state while surrounding chrome stays cool neutral slate, keeping visual noise away from the 3D workcell.

## Typography

**Display / Telemetry Font:** `"Cascadia Mono"`, `"Consolas"` (with `ui-monospace, SFMono-Regular, monospace` fallback)
**Body & UI Font:** `"Pretendard"`, `"Segoe UI"`, `"Malgun Gothic"` (with `"Apple SD Gothic Neo", "Noto Sans KR", system-ui, sans-serif` fallback)
**Label / Mono Readout Font:** `"Cascadia Mono"`, `"Consolas"` with `font-variant-numeric: tabular-nums`

**Character:** Clean geometric Korean and Latin sans-serif legibility built for high-density HMI labeling, paired with crisp monospaced tabular numerals so live millimeter coordinates, joint angles, and cycle timers align vertically without lateral jitter.

### Hierarchy
- **Display** (`700`, `1.65rem`, `1.15`, mono `tnum`): Manager KPI summary metrics and high-priority operational counts.
- **Headline** (`700`, `1.05rem`, `1.25`, `-0.015em`): Primary panel titles (`h2`), confirmation modal headings (`1.1rem`), and top-bar application identity (`0.98rem`).
- **Title** (`700`, `0.94rem`, `1.25`, `-0.015em`): Active sidebar pane title (`로봇 상태 · 직접 제어`) and diagnostic subsection headings (`h3`).
- **Body** (`400`, `1rem`, `1.45`): Base document scale for engineer diagnostics, modal explanations, and multi-line status notices; compact workbench summaries scale down cleanly to `0.8rem`–`0.88rem`.
- **Control** (`600`, `0.86rem`, `1.25`): Standard button text (`0.81rem` for compact sidebar buttons, `0.92rem` weight `700` for the final Signal Red execution CTA) and role navigation tabs (`0.84rem`).
- **Label** (`700`, `0.78rem`, `1.25`): Sidebar section headers, vertical bookmark titles (`0.8rem`), toolbar actions (`0.76rem`), mode/setup header pills (`0.74rem`), and status badges (`0.75rem`).
- **Mono Readout** (`600`, `0.81rem`, `1.25`, mono `tnum`): 6-axis flange/joint numeric inputs (`0.81rem`), obstacle dimensions (`0.78rem`), telemetry readouts (`0.79rem`), 3D cursor HUD (`0.75rem`), step-size pills (`0.72rem`), and bookmark count chips (`0.72rem`).

### Named Rules
**The Tabular Lock Rule.** Every live or editable numeric readout—Cartesian coordinates, joint angles, obstacle dimensions, step increments, playback speed, cursor HUD, queue counts, and KPI cards—must use monospaced `tabular-nums` so streaming values never shift layout width.

**The Action-Over-Prose Rule.** Keep control headers concise (`0.78rem` bold) and communicate units (`mm`, `°`) and live state through right-aligned suffixes and compact pills rather than multi-sentence helper copy.

## Layout

The operator workbench locks into a full-viewport desktop split grid (`grid-template-columns: minmax(0, 1fr) 392px`, `height: calc(100vh - 52px)`, `min-height: 520px`, `overflow: hidden`) directly beneath a slim `52px` (`min-height: 52px`) full-width Command Slate header. The header partitions cleanly into left product title plus mode/camera badges, centered three-role segmented switcher (`작업자` / `엔지니어` / `관리자`), and right equipment link LEDs plus live summary.

Inside the left `1fr` 3D stage, floating controls hug the perimeter while leaving the central workcell unobstructed: the top toolbar row reserves `right: 3.1rem` clearance so controls never collide with the protruding `-40px` left-edge bookmark rail; the IK reachability legend anchors bottom-left (`0.75rem`, `0.8rem`); the path playback capsule centers along the bottom edge (`width: min(calc(100% - 14rem), 36rem)`); and notifications float cleanly above playback (`bottom: 4.1rem`).

The right `392px` control sidebar enforces a strict three-band vertical flex architecture: a non-scrolling pane header (`flex: none`) and optional persistent collision/reach-limit alert banner (`flex: none`) at the top, an independently scrollable middle instrument body (`flex: 1 1 auto; min-height: 0; overflow-y: auto; overscroll-behavior: contain`) whose direct children all carry `flex-shrink: 0` to eliminate vertical flex compression, and a permanently pinned safety interlock footer (`flex: none`) at the bottom. Rhythm follows a compact `0.35rem`–`1rem` spacing cadence (`0.75rem 1rem` per sidebar section, `0.36rem` between 6-axis rows).

Secondary workspaces preserve the same palette and tokens within scrollable page layouts: the Engineer view uses a two-column diagnostic grid (`minmax(18rem, 23rem) 1fr` with a sticky readiness checklist, collapsing to `1fr` below `960px` and stacking inner capture/waypoint grids below `1200px` and action grids below `700px`), while the Manager view centers inside `max-width: 92rem` with responsive `repeat(auto-fit, minmax(14rem, 1fr))` KPI cards.

At tablet and mobile widths (`<= 960px`), the operator workbench transitions smoothly out of locked viewport height into vertical document flow:
- The split grid collapses to `1fr`, sizing the 3D canvas to `44vh` (`min-height: 300px`).
- The floating top toolbars dock statically above the canvas (`order: -1`) as flat, hairline-bordered, horizontally scrollable single-line strips (`flex-wrap: nowrap; overflow-x: auto`).
- The vertical left-edge bookmark rail converts into a full-width horizontal folder-tab bar (`flex-direction: row`, `writing-mode: horizontal-tb`) spanning the top of the control panel, while the sidebar releases internal overflow (`overflow-y: visible`).
- The playback capsule widens to `calc(100% - 1.2rem)`, lifting the IK legend (`bottom: 3.55rem`) and toast (`bottom: 5.75rem`) above it.
- Below `640px`, non-essential header metadata (camera setup badge and status summary text) hides so role tabs and live equipment LEDs stay legible on narrow screens.

### Named Rules
**The Stage-First Split Rule.** The 3D viewport owns all fluid horizontal space (`1fr`) while the right workbench stays locked at `392px` on desktop, guaranteeing that adding controller controls never crushes the workcell view.

**The Flex-Shrink Zero Scroll Rule.** Every direct child inside the sidebar scroll region must enforce `flex-shrink: 0` alongside `min-height: 0` on the scroll container so stacked axis rows, obstacle editors, and task queues always scroll cleanly instead of squashing vertically.

## Elevation & Depth

The interface uses a strict **Hybrid Hairline & Floating-Shadow** depth model. Stationary chrome—the `392px` right sidebar, internal sections, telemetry trays, engineer diagnostic panels, manager KPI cards, and docked mobile toolbars—is completely flat, relying solely on `1px` structural hairlines (`#cbd5e1`, `#dce3eb`, `#e9eef4`) and subtle tonal stepping (`#f4f6f8` → `#f8fafc` → `#ffffff`). Drop shadows are reserved exclusively for elements that physically float above the 3D workcell, protruding edge tabs, modal confirmation dialogs, and live emergency banners.

### Shadow Vocabulary
- **Floating Stage Chrome** (`box-shadow: 0 8px 24px rgba(15, 23, 42, 0.10), 0 2px 6px rgba(15, 23, 42, 0.05)`): Top 3D toolbars, bottom playback capsule, floor IK reachability legend, camera picture-in-picture preview, and borderless fit-content stage toasts on desktop.
- **Protruding Bookmark Resting** (`box-shadow: -3px 2px 8px rgba(15, 23, 42, 0.06)`): Directional leftward cast anchoring inactive vertical index tabs over the right edge of the 3D canvas.
- **Protruding Bookmark Active** (`box-shadow: -6px 4px 14px rgba(15, 23, 42, 0.09)`): Deeper directional lift marking the active index bookmark fused with the panel surface.
- **Segmented Active Lift** (`box-shadow: 0 1px 2px rgba(15, 23, 42, 0.08)`): Micro-elevation separating the active white segment button inside its `#f1f5f9` track.
- **3D Cursor Coordinate HUD** (`box-shadow: 0 6px 16px rgba(15, 23, 42, 0.24)`): Crisp dark-surface separation for the live cursor readout (`rgba(15, 23, 42, 0.90)`) floating near the pointer.
- **3D Projected Path Decision Cluster** (`box-shadow: 0 10px 28px rgba(15, 23, 42, 0.22)` capsule; `0 4px 10px rgba(15, 23, 42, 0.20)` per action orb): High-contrast depth separating approve/edit/reject floating buttons over 3D geometry.
- **Emergency Moving Banner** (`box-shadow: 0 8px 24px rgba(15, 23, 42, 0.28)`): Viewport-fixed Signal Red motion alert (`z-index: 40`).
- **Confirmation Dialog** (`box-shadow: 0 20px 54px rgba(15, 23, 42, 0.30)` with `rgba(15, 23, 42, 0.52)` / `blur(2px)` backdrop): Highest-elevation safety confirmation modal.

### Named Rules
**The Shadow-Only Overlay Rule.** Floating controls over the 3D viewport achieve separation through translucent white surfaces (`rgba(255, 255, 255, 0.92–0.96)`) and soft ambient shadows with zero perimeter border; stationary panels and docked mobile toolbars reverse this by using `1px` hairlines with zero shadow.

## Shapes

The form language is mechanical and disciplined, pairing tight `5px`–`12px` radii for rectilinear instruments with full `999px` capsules for playback controls, status pills, count badges, and 3D spatial action orbs:
- **Micro & Inset Controls (`5px`)**: Step-size selector pills, step index chips, cursor coordinate cells, tooltip flags, and keyboard focus outlines.
- **Compact Inputs & Tools (`6px`)**: Header mode badges, role switcher pills, 3D toolbar buttons, `2rem` square jog buttons, numeric axis/dimension inputs, segmented active buttons, and repeat chips.
- **Standard Interactive Controls (`7px`)**: Primary/quiet/execute buttons, preset `<select>` controls, via-point bars, and obstacle/task list rows.
- **Containers & Trays (`8px`)**: Telemetry grids, cursor readout trays, obstacle inspectors, task draft boxes, segmented tracks, IK legend badge, notices, and diagnostic/KPI cards.
- **Floating Toolbar Capsules (`9px`)**: Top-left tool group and top-right view group floating over the 3D canvas.
- **Physical Index Bookmark (`10px 0 0 10px`)**: Signature asymmetric silhouette protruding `40px` leftward (`42px` active) from the right panel seam with its right edge open so the active tab physically merges into the sidebar face; transforms into top-rounded folder tabs (`8px 8px 0 0`) when docked horizontally below `960px`.
- **Modal Dialogs (`12px`)**: Safety confirmation dialogs.
- **Full Capsules (`999px`)**: Path playback bar, play and speed buttons, status pills, bookmark count badges, and 3D path-decision clusters/orbs.

All vector icons share a `20×20` coordinate grid rendered at `0.85rem`–`1rem` with uniform `1.75px` stroke weight, `fill: none`, and `round` line caps and joins (`2.8px` stroke weight on the `42px` circular 3D path-decision orbs for distance legibility).

## Components

Every control communicates tactile precision and immediate state without decorative flourish, using crisp `100ms`–`140ms ease` transitions and a consistent `2.5px solid #0284c7` `:focus-visible` ring.

### Buttons
Tactile, unambiguous actions clearly tiered between routine configuration and irreversible robot motion.
- **Shape:** Gently rounded mechanical corners (`7px` radius), `2.35rem` standard height (`2.15rem` compact sidebar buttons, `1.9rem` micro inline buttons, `2.65rem` pinned execute CTA), `0.38rem 0.85rem` default padding.
- **Primary:** Precision Blue (`#0369a1`) fill and border with `#ffffff` text (`0.86rem`, weight `600`); deepens to `#075985` on hover (`130ms ease`).
- **Quiet / Outlined:** Quiet buttons use `#ffffff` fill, `1px solid #dce3eb` stroke, and `#0f172a` ink, shifting to `#f8fafc` fill and `#94a3b8` stroke on hover. Outlined accent buttons pair `#ffffff` fill with `#0369a1` stroke and ink, tinting to `#f0f9ff` on hover and `#e0f2fe` on active.
- **Signal-Red Execute CTA & Stop:** Final robot execution uses Signal Red (`#dc2626`) fill and border, `#ffffff` ink, `0.92rem` weight `700`, `min-width: 8rem`, and `2.65rem` height in the interlock footer, deepening to `#b91c1c` on hover. Loop Stop pairs `#ffffff` fill with a `1px solid #dc2626` border and `#b91c1c` bold ink, tinting to `#fef2f2` on hover. Danger delete actions use `#fef2f2` fill, `#fecaca` border, and `#b91c1c` text.
- **Legible Disabled State:** Disabled buttons switch explicitly to `#f1f5f9` background, `#dce3eb` border, and `#475569` ink (`cursor: not-allowed`) rather than applying low opacity, keeping unavailable actions clearly readable under bright lab lighting.

### Left-Edge Index Bookmarks
Physical binder-style tabs welded to the sidebar edge so operators switch controllers without leaving the 3D scene.
- **Structure & Silhouette:** Three vertical tabs (`로봇`, `장애물`, `작업`) positioned at `top: 16px; left: -40px` (`width: 40px`, `gap: 6px`) with `10px 0 0 10px` radius, `1px solid #dce3eb` stroke, and `border-right: 0`. Labels stack vertically (`writing-mode: vertical-rl; text-orientation: upright; letter-spacing: 0.08em`) beneath a `0.95rem` linear icon, with optional `999px` mono count pills (`#dde5ee` fill / `#0f172a` ink).
- **States:** Resting tabs sit recessed in `#eef2f6` with `#475569` ink and soft leftward shadow (`-3px 2px 8px rgba(15, 23, 42, 0.06)`), warming to `#f8fafc` and `#0f172a` on hover. The active tab expands to `42px` (`margin-left: -1px`), merges cleanly into `#ffffff` with `#075985` ink, `#cbd5e1` border, elevated leftward shadow (`-6px 4px 14px rgba(15, 23, 42, 0.09)`), and an inverted `#0369a1` / `#ffffff` count badge (`140ms ease`).
- **Mobile Conversion (`<= 960px`):** Flattens into a horizontal `flex-direction: row` rail (`#eef2f6` strip with top/bottom `#dce3eb` borders), turning tabs into equal-width horizontal folder tabs (`8px 8px 0 0`, shadowless, `margin-bottom: -1px` when active).

### 6-Axis Jog & Numeric Input
Direct teach-pendant stepping combined with exact decimal entry in a single aligned 4-column grid.
- **Header & Step Pills:** Pairs a concise section label with four `5px`-radius monospaced increment pills (`1`, `5`, `10`, `25`; `height: 1.55rem`, `0.72rem` bold); the selected step highlights with `#0369a1` border, `#f0f9ff` fill, and `#075985` ink.
- **Axis Row Geometry:** `grid-template-columns: 2rem 2rem minmax(0, 1fr) 2rem` (`gap: 0.3rem`), placing a bold mono axis identifier (`X`–`Rz` or `J1`–`J6`), tactile minus square, numeric field, and tactile plus square on one scanline.
- **Jog Steppers:** `2rem × 2rem` (`6px` radius) `#f8fafc` buttons with `1px solid #dce3eb` border; hover shifts to `#e2e8f0` / `#94a3b8`, active press flashes `#0369a1` fill with `#ffffff` icon (`100ms ease`), and disabled dims cleanly (`opacity: 0.45`).
- **Numeric Input:** `2rem` height (`6px` radius), `#ffffff` surface, `1px solid #dce3eb` stroke, right-aligned `0.81rem` `tabular-nums` mono numerals with native browser spinners suppressed and an absolute right-aligned unit label (`mm` or `°` in `#526071`). Focus shifts border to `#0369a1` with a `0 0 0 3px rgba(3, 105, 161, 0.14)` halo.

### Segmented Switch
Compact equal-width mode selector for binary and ternary operating states (`플랜지 좌표 (mm)` / `관절각 (deg)`, `유지` / `열기` / `닫기`, `순서 작업` / `자동 수거`).
- **Track & Pill:** Equal-column grid (`grid-auto-columns: 1fr`, `gap: 0.18rem`, `padding: 0.2rem`) inside a `#f1f5f9` container (`8px` radius).
- **States:** Inactive options sit transparent with `#475569` ink (`0.8rem`, weight `600`, `min-height: 1.95rem`), darkening to `#0f172a` on hover. Selected options lift into a `#ffffff` `6px`-radius pill with `#0f172a` weight-`700` ink and subtle `0 1px 2px rgba(15, 23, 42, 0.08)` shadow (`120ms ease`).

### Floating Stage Toolbars & Borderless Fit-Content Toast
Shadow-only chrome suspended over the 3D canvas for instant tool switching, view presets, playback scrubbing, and non-blocking feedback.
- **Top Toolbars:** Left 3D interaction tools and right camera/display presets sit in `rgba(255, 255, 255, 0.94)` `9px`-radius containers (`padding: 0.2rem`) carrying Floating Stage Chrome shadow and no border, with `1px × 1.15rem` `#dce3eb` dividers between tool groups. Active 3D tools (`물체 옮기기`, `직접 이동`, etc.) invert to Command Slate (`#0f172a`) with `#ffffff` text; active display toggles (`IK 한계`, `격자`) activate in Precision Blue (`#0369a1` → `#075985` hover); simulation reset uses `#f0f9ff` / `#075985`.
- **Borderless Fit-Content Toast:** Anchored bottom-center above the playback bar (`bottom: 4.1rem`, `width: fit-content`, `max-width: min(calc(100% - 2rem), 36rem)`), stripping the default notice border (`border: 0`) in favor of Floating Stage Chrome shadow, `0.45rem 0.9rem` padding, `0.83rem` text, and semantic fills (`#ecfdf3` / `#14532d`, `#fffbeb` / `#78350f`, `#fef2f2` / `#7f1d1d`, `#f0f9ff` / `#0c4a6e`).
- **Playback Bar & Spatial Overlays:** Bottom-centered `999px` capsule (`rgba(255, 255, 255, 0.94)`) housing a `#0f172a` pill play trigger, `#0369a1`-accented range scrubber, monospaced speed toggle (`1x`), and semantic status pill; complemented on demand by the dark translucent cursor HUD (`rgba(15, 23, 42, 0.90)`) and `180ms` spring-pop (`cubic-bezier(0.2, 0.9, 0.3, 1.1)`) 3-orb path approval capsule (`#16a34a`, `#eab308`, `#dc2626`).

### Safety Interlock Footer Bar
Permanently anchored final execution gate at the bottom of the right sidebar so safety confirmation never scrolls out of reach.
- **Resting & Armed States:** Rests on Tray Surface (`#f8fafc`) beneath a `1px solid #dce3eb` top border (`padding: 0.75rem 1.05rem 0.88rem`). Once a valid path is planned and armed, shifts to a subtle warning wash (`#fff9f9`) with a `#fca5a5` top border to signal live readiness.
- **Anatomy:** Optional `#f0f9ff` / `#075985` tabular loop-progress bar, `1.1rem` Signal Red accented safety confirmation checkbox (`비상정지 준비 및 안전 경로 확인 완료`), full-width `2.65rem` Signal Red execute button (`로봇 이동 실행`), and contextual outline Stop button (`정지`) during continuous loop execution.

### Floor IK Reachability Legend
Always-legible map key explaining the backend-cached unreachable floor hatching inside the 3D viewport.
- **Style:** Non-interactive (`pointer-events: none`) badge anchored at `left: 0.75rem; bottom: 0.8rem` (`bottom: 3.55rem` on mobile), `rgba(255, 255, 255, 0.92)` surface, `8px` radius, `0.34rem 0.65rem` padding, and Floating Stage Chrome shadow.
- **Anatomy:** Pairs a `0.78rem × 0.78rem` (`3px` radius) translucent Signal Red swatch (`rgba(220, 38, 38, 0.24)` fill with `1.5px solid rgba(220, 38, 38, 0.72)` stroke) beside `0.75rem` weight-`600` Slate Secondary text (`빨간 구역: IK 도달 불가`).

### Persistent Collision & Reach-Limit Alert Banner
Shared top-of-sidebar alert strip pinned directly below the pane header so active hazards remain visible across all three bookmark tabs.
- **Collision Variant:** Signal Red Soft (`#fef2f2`) fill, `1px solid #fecaca` bottom border, `#b91c1c` icon/title row, and `#7f1d1d` body copy (`padding: 0.72rem 1.05rem`).
- **Reach-Limit Variant:** Caution Amber Soft (`#fffbeb`) fill, `1px solid #fde68a` bottom border, `#b45309` icon/title row, and `#78350f` body copy.

## Do's and Don'ts

### Do:
- **Do** enforce monospaced `tabular-nums` (`Cascadia Mono` / `Consolas`) on every numeric coordinate, joint angle, step increment, playback speed, queue count, and KPI metric.
- **Do** reserve Signal Red (`#dc2626`) and Signal Red Deep (`#b91c1c`) strictly for robot motion execution, emergency stop/moving alerts, collision faults, destructive deletion, and floor IK unreachable zones.
- **Do** preserve high-contrast legibility on disabled controls (`#475569` text on `#f1f5f9` surface with `#dce3eb` border) and maintain crisp `2.5px solid #0284c7` `:focus-visible` rings across every interactive element.
- **Do** keep desktop floating 3D stage overlays borderless with ambient shadow while styling stationary sidebar sections and docked mobile (`<= 960px`) toolbars flat with `1px` hairlines.
- **Do** enforce `flex-shrink: 0` on direct children of the sidebar scroll region and keep the safety interlock footer pinned (`flex: none`) so execution controls never scroll out of view or compress.
- **Do** respect `prefers-reduced-motion` by disabling pulsing stage rings and 3D path-action pop-in animations when reduced motion is active.

### Don't:
- **Don't** stack multi-tier card boxes, decorative eyebrow tags, or lengthy instructional paragraphs inside the operator workbench—prioritize live numbers and 1-click actions.
- **Don't** add perimeter borders to desktop floating 3D toolbars or fit-content stage toasts, and don't add drop shadows to stationary sidebar sections or telemetry trays.
- **Don't** apply Precision Blue (`#0369a1`) to motion execution or emergency stop triggers, or use Signal Red (`#dc2626`) on passive tabs or routine selection controls.
- **Don't** allow floating top stage toolbars to intrude into the `3.1rem` right clearance reserved for the protruding left-edge index bookmarks on desktop.
- **Don't** expose native browser number-input spinner arrows inside 6-axis jog or obstacle dimension fields; use the dedicated `2rem` tactile jog buttons or direct keyboard entry.
