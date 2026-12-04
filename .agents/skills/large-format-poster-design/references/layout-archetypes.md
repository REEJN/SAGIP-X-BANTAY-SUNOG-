# Flexible Layout Archetypes & Print Math

Choose an archetype based on the user's content hierarchy, asset inventory, and desired reading flow—never force every project into one template.

---

## Layout Archetypes

### Archetype A — Symmetrical Hero Grid
Best for: Structured research exhibits, single-product hardware overviews, educational checklists.
- **Flow**: Full-bleed institutional masthead -> Illustrated hero title banner -> Centered hero subject (photo/cutout/3D render) flanked symmetrically by `4–6` short pointer callouts -> Multi-column horizontal bands (`2-col`, `4-col`, `6-step` strips) -> Highlighted showcase gallery -> Dark or high-contrast footer with QR + refs.
- **Pros**: Balanced, classic academic credibility, easy left/right subsystem labeling around a central subject.

### Archetype B — Asymmetric Split-Dispatch & Rail Spine
Best for: High-contrast booth comparison, problem -> process -> proof stories, industrial/emergency/engineering themes.
- **Flow**: Thin institutional top rule -> Split hero (`40–45%` solid color-blocked editorial column with giant title + key KPIs alongside `55–60%` clean drafting/photo stage with numbered pins `1–6` and compact bottom key) -> Two-column asymmetric mid-body (left dark rail for mission/goals + vertical connected timeline spine; right column for wide horizontal step strips + unified bridge diagram) -> Bright spotlight showcase row over diagrams -> Bold accent footer.
- **Pros**: Strongest focal punch from across a room; prevents "all-white boxed grid" monotony.

### Archetype C — Modular Bento / Technical Blueprint Matrix
Best for: Multi-feature engineering systems, CAD comparisons, architecture showcases, product specs.
- **Flow**: Compact top typographic bar -> Variable-span Bento grid mixing `2×2` spotlight renders/photos with `1×2` stat tiles, crisp white schematic panes, and thin rule dividers -> Minimalist colophon footer.
- **Pros**: Ideal when visual diagrams, CAD cutaways, or hardware proof carry the story cleanly without heavy prose.

### Archetype D — Editorial Narrative BandPoster (Zigzag Story)
Best for: Impact campaigns, civic outreach, event schedules, consumer launches, case studies.
- **Flow**: Oversized display masthead -> Alternating left-image/right-copy and right-image/left-copy horizontal bands anchored by giant numeral markers (`01`..`05`) and large pull-quotes -> Clean action/QR bar at bottom.
- **Pros**: Effortless sequential reading and ultra-large typography (`28–40 pt` equivalent body copy).

---

## Anti-Slop Visual Guardrails

1. **Minimalist Means Disciplined Contrast, Not Plain/Boring**: Use purposeful accent colors, ruled typography, crisp badges, and custom vector PNG drawings—avoid muddy 3D bevels, neon glow blurs, rainbow gradients, and floating shadows.
2. **Never Overlay Low-Contrast Text Over Busy Art**: If a header banner or background has diagonal stripes, illustrations, or color wedges on one side, restrict `.header-inner` widths or place solid/high-opacity backing mats behind text.
3. **Eliminate Unwanted Flex/Grid Slivers**: When two full-bleed header bars must touch edge-to-edge on a `justify-content: space-between` flex canvas, wrap both inside a single container (`margin: 0 -pad;`) with `0` gap between them.
4. **Prevent Redundancy to Enlarge Fonts**: Never repeat an already-annotated hardware callout list as a full BOM/Qty table unless explicitly requested. Cut repetitive bullets so every remaining headline and line grows larger.

---

## Exact Print Scaling Math

Given physical size `(W_in, H_in)` inches and logical CSS width `W_css` px:

| Parameter | Formula | Example (`24 × 60 in`, `W_css=1200`) | Example (`36 × 48 in`, `W_css=1440`) |
|---|---|---|---|
| Logical height `H_css` | `round(W_css * H_in / W_in)` | `3000 px` | `1920 px` |
| CSS PPI `ppi_css` | `W_css / W_in` | `50 px/in` | `40 px/in` |
| Chromium PDF zoom | `(W_in * 96) / W_css` | `1.92` | `2.40` |
| PNG device scale factor | `ceil(DPI * W_in / W_css)` | `3` (`@150 DPI` -> `3600×9000`) | `4` (`@160 DPI` -> `5760×7680`) |
| PDF MediaBox points | `W_in * 72` × `H_in * 72` | `1728 × 4320 pts` | `2592 × 3456 pts` |
