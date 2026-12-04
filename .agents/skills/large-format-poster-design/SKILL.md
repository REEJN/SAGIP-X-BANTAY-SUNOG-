---
name: large-format-poster-design
description: >-
  Flexible end-to-end workflow for designing, illustrating, and exporting print-ready
  large-format posters, booth tarpaulins, research banners, and infographics in any
  size or visual style. Use when a user asks to create or redesign a poster,
  tarpaulin, roll-up banner, or exhibit board; guides structured user intake before
  designing, adapts layout flow and styling dynamically, prepares clean transparent
  PNG assets, and exports verified single-page print PDFs and high-DPI PNGs.
---

# Large-Format Poster & Tarpaulin Design Workflow

A flexible, agent-agnostic procedure for turning a user's topic, source documents, and photos into print-ready large-format posters or tarpaulins. **Never lock into a single visual style, color scheme, or fixed layout**—always run discovery first and tailor the aesthetic and reading flow to the user's goals.

---

## Step 1: Discovery Intake (Always Ask Before Designing)

Before sketching or coding a layout, gather missing specifics from the user. If the user already supplied inspiration images, briefs, URLs, or drafts, extract what is present and ask only the remaining questions from [intake-questionnaire.md](./references/intake-questionnaire.md):

1. **Physical Dimensions & Orientation**: Exact size (`2×5 ft`, `24×36 in`, `3×6 ft`, `A0`, custom width × height) and intended viewing distance (close tabletop `2–4 ft`, exhibit booth `5–10 ft`, hallway/outdoor `12+ ft`).
2. **Purpose, Audience & Tone**: Research exhibit, commercial promo, community event, technical showcase, minimalist editorial, bold industrial, civic/emergency, etc.
3. **Source Material & Grounding**: Papers, briefs, links, product sheets, specs, and photos to inspect directly.
4. **Hard Constraints (Must Include vs. Strict Exclusions)**: Required callouts, names/logos, QR destination URLs—and **forbidden terms, omitted features, removed authors, or clutter to drop**.
5. **Visual Aesthetic & Layout Style**: Ask for palette preferences, mood keywords, reference images, or offer distinct structural options from [layout-archetypes.md](./references/layout-archetypes.md). Never default to generic dark glowing gradient cards.
6. **Output Preference**: Single refined poster vs. two contrasting layout variants for side-by-side comparison; print PDF, 150–300 DPI PNG, or editable vector/external-tool handoff.

---

## Step 2: Content Editing & Viewing-Distance Type Budget

1. **Ground Every Claim**: Read supplied files/URLs completely before writing copy. Extract verified metrics and exact labels into a workspace note and maintain a **Forbidden Terms Blocklist** from the user's exclusions.
2. **Write for Distance Scannability**: Booth visitors ignore dense paragraphs. Condense explanations into punchy titles (`2–5 words`) + crisp single-sentence summaries (`8–15 words`) so font sizes can be pushed way up.
3. **Compute Print-Accurate CSS Sizing**:
   - Pick logical canvas width `W_css` (typically `1200` for tall portrait banners or `1440–1800` for landscape) and compute proportional logical height:
     ```text
     H_css = round(W_css * H_in / W_in)
     ppi_css = W_css / W_in
     print_zoom = (W_in * 96) / W_css
     ```
   - Target real physical print sizes (`font_px / ppi_css`):
     - **Hero Title**: `1.8–3.5 in` (`>= 90–180 px` at `50 px/in`)
     - **Section Headings**: `0.45–0.75 in` (`>= 24–38 px` at `50 px/in`)
     - **Card Headings**: `0.34–0.50 in` (`>= 18–26 px` at `50 px/in`)
     - **Body / Bullets**: `0.26–0.38 in` (`>= 14–19 px` at `50 px/in`)
     - **Fine Metadata / Refs**: `>= 0.20 in` (`>= 11–13 px` at `50 px/in`)

---

## Step 3: Select Layout Flow & Theme (Flexible — No One-Size Template)

Pick—or offer the user—a structure matched to their content density and viewing flow (details in [layout-archetypes.md](./references/layout-archetypes.md)):

- **Archetype A — Symmetrical Hero Grid**: Masthead + bold full-width header + centered hero graphic with flanking callouts + uniform horizontal grid sections.
- **Archetype B — Asymmetric Split-Dispatch**: Color-blocked split hero with numbered target pins + vertical spine/rail beside wide horizontal action strips + magazine spotlight gallery.
- **Archetype C — Bento / Blueprint Matrix**: Modular multi-span grid mixing large CAD/photo hero tiles, metric blocks, and schematic sheets.
- **Archetype D — Zigzag Editorial Story**: Alternates wide left/right illustrated story bands down the canvas for narrative exhibits and event timelines.

**Core Minimalist Print Rules**:
- High figure-ground contrast on every element (never let body text cross striped/bright artwork).
- Reserve strong accent colors for focal hierarchy; avoid fake 3D glossy orbs, muddy drop shadows, and heavy rainbow gradients.
- Highlight sections the user explicitly favors (`FEATURED` badge, elevated framing, or larger scale).

---

## Step 4: Prepare Clean PNG Visuals, Backgrounds & QR Codes

Keep visual richness high without messy cutouts or unreadable stock clutter:

1. **Clean Cutouts (Avoid Checkerboard & White Halos)**:
   - Run [`clean_cutout.py`](./scripts/clean_cutout.py) on photos or renders that have fake transparency checkerboards (`--mode checkerboard`) or solid paper backgrounds (`--mode solid`).
   - Flood-fill strictly from the **outer image border** so interior white details (labels, white stripes, reflective hardware) stay intact.
   - Visually inspect the generated light-vs-dark verification contact sheet before placing in HTML.
2. **Custom Backgrounds, Headers & Vector Drawings**:
   - Use image generation tools if available **or** synthesize razor-sharp bespoke vector graphics as SVG rasterized to high-DPI PNG via headless Chromium / Cairo / Pillow (`2x`–`3x` scale).
   - Keep central canvas backgrounds low-contrast/open so typography stays effortlessly legible.
3. **Real Hardware / 3D / Diagrams**:
   - If the user has 3D models (`.glb`, `.obj`, `.stl`), render multiple clean camera angles (exterior, internal cutaway) matched to real hardware colors.
   - If an existing schematic contains excluded jargon, patch labels cleanly over matched fills rather than keeping stale terminology.
4. **Verified QR Codes**:
   - Generate QR codes with generous quiet-zone borders (`>= 4` modules) and decode-verify the saved PNG programmatically (e.g., `cv2.QRCodeDetector`) before embedding.

---

## Step 5: HTML/CSS Assembly & Print Export (`@page` + Scale)

Structure the canvas around fixed physical print math:

```css
@page { size: <W_in>in <H_in>in; margin: 0; }
@media print { html { zoom: <print_zoom>; } }

html, body {
  width: <W_css>px;
  height: <H_css>px;
  overflow: hidden;
  -webkit-print-color-adjust: exact !important;
  print-color-adjust: exact !important;
}
```

Use [`export_and_verify.sh`](./scripts/export_and_verify.sh) (or equivalent Playwright/Chromium/WeasyPrint runner) to:
1. Audit the HTML against the user's **Forbidden Terms Blocklist**.
2. Export high-DPI PNG (`--window-size=<W_css>,<H_css> --force-device-scale-factor=<scale>`) and print PDF (`--print-to-pdf`).
3. Verify exact single-page output (`Pages: 1`) and exact `MediaBox` (`W_in * 72` × `H_in * 72` pts) via `pdfinfo`/`gs`.
4. Rasterize the PDF (`pdftoppm`) and slice the full PNG into overlapping inspection tiles (`top`, `mid`, `bot`).

---

## Step 6: Mandatory Visual Inspection Before Delivery

Inspect **every** slice (`top`, `mid`, `bot`, and rasterized PDF page) directly with an image viewer tool before reporting done:
- [ ] **Zero text clipping or overlap** at card borders, headers, or beside pills.
- [ ] **Zero unwanted flex gaps** between adjoining full-bleed header bands (group touching edge-to-edge bands inside one wrapper).
- [ ] **Readable contrast everywhere** (subtitles never drift over busy high-chroma stripes or light accent wedges).
- [ ] **Exact crop & framing** on all cutout PNGs, photos, and diagrams (`object-fit: contain`, zero stretching, zero checkerboard/white fringe).
- [ ] **Every user rule verified** (correct footer credit, target QR decoded, featured sections prominent, zero forbidden words).

If the user asks for another design for comparison, **preserve the original files intact** and build a distinct archetype under new filenames (e.g., `variant_b.html`).
