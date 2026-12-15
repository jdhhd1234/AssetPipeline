---
name: game-asset-pipeline
description: End-to-end game asset pipeline for Blender that chains art direction, GameAssetTools recipes, the blender-lpm-skill low-poly library, headless Blender, the blender-modeler visual feedback loop, blender-image-to-3d quality gates and EL4CTEO optimization/export skills. Use when the user asks for a game asset, prop, weapon, building or character "through the pipeline", wants several assets in one consistent style, or asks to take an asset from brief to engine-ready export in Blender.
---

# Game asset pipeline

This skill is the conductor. Each stage below belongs to another installed skill: load that skill
(read its SKILL.md) when you reach the stage, and follow its own commands. Do not skip a stage's gate.

Paths on this machine:

- Pipeline root: `C:\Users\kym10\blender-pipeline`
- GameAssetTools project: `C:\Users\kym10\blender-pipeline\repos\GameAssetTools`
  (not installed as a global skill; its own instructions are at
  `repos\GameAssetTools\.agents\skills\game-asset-tools\SKILL.md` and `repos\GameAssetTools\codex\workflows\`)
- Blender: `C:\Program Files\Blender Foundation\Blender 5.2\blender.exe` (found automatically by every tool)

## Stage 0: Art direction

Source of truth for style, palette and proportions:

1. `game_style.json` in the user's current project, if it exists.
2. Otherwise `repos\GameAssetTools\game_style.json` (low_poly, flat shading, metre units, material palette,
   bevel, target engine, export format).

Write a one-line brief before building: *asset, real size in metres, triangle budget, palette roles,
target engine*. Budgets follow `blender-lpm-skill/references/budgets-and-style.md`. When the brief and the
art direction disagree, ask the user; do not silently override the style file.

Target engine decides export: Unity uses FBX (-Z forward, Y up), Godot/web uses GLB.

## Stage 1: Asset recipe framework (GameAssetTools)

Use GameAssetTools when the asset should live as a parametric, staged asset
(BLOCKOUT → REFINE → DETAIL → FINALIZE) with config, approvals and rebuilds. Run its CLI from the project
directory: `cd C:\Users\kym10\blender-pipeline\repos\GameAssetTools` then
`python -m game_asset_tools list|create|build|validate|save|export ...`. Read the workflow file for the
current step (`codex/workflows/create_asset.md`, `refine_asset.md`, `export_asset.md`).

For a one-off asset with no need for staged rebuilds, skip to Stage 2 and use an LPM recipe directly.

## Stage 2: Low-poly modeling library (blender-lpm-skill)

Geometry comes from `blender-lpm-skill` primitives (`box`, `prism`, `lathe`, `sweep`, `plate`, kit builders)
and its style rules: flat shading, facet counts from the skill, silhouette before surface, one palette
material. Standalone run: `python <lpm>/scripts/bl.py --script recipe.py -- --out _work/<asset>/<Name>`.

Inside a GameAssetTools recipe, `lpm` functions return plain `bpy` objects, so they can be registered with
`ctx.add(lpm.box(...), name)` after adding `<lpm>/scripts` to `sys.path`.
shortcut: this bridge is untested; build one small asset end-to-end with it before relying on it for a set.

## Stage 3: Blender Python / headless

All builds run headless through the wrappers (`bl.py`, `bmod.py`, `run_in_blender.py`,
`python -m game_asset_tools`). Use the Blender MCP only for live inspection; keep the build reproducible from
the recipe script.

Geometry math: use a geometry library before hand-writing it. Do not write your own ray casts, convex hulls,
boolean checks, intersections, volumes, bounds or closest-point code.

- Inside Blender: `bmesh`, `mathutils` (`geometry`, `bvhtree.BVHTree`, `kdtree`) and `numpy`.
- Outside Blender (system Python, which has `trimesh` installed): load the exported GLB/OBJ/STL with `trimesh`
  for watertightness, volume, convex hull, ray tests, collision (`trimesh.collision`, needs `python-fcl`), section cuts and
  bounds checks. Blender's bundled Python has no `trimesh`: do not import it in a Blender script.
- Which algorithm for which situation (closest point, ray casts, hulls, colliders, sections, curves, LODs, UVs,
  asset checks), with tolerances and what is installed: read `vector_algo_skill.md` in this folder; start
  from its section 31 quick lookup.

## Stage 4: Visual feedback loop (blender-modeler)

Apply blender-modeler's rules to every iteration: edit the recipe, never regenerate it; numbers beat eyes.
Run its `check_geometry` (floating parts, gaps, contacts) and `render_views` (8 fixed views, clay or
shaded). Both are modules imported inside Blender (`check_geometry.run(...)`, `render_views.run(...)`): use
`bmod.py --model ... --spec ...` for a modelkit build, or a small script through
`bmod.py --script <script.py> --blend <file>` for a .blend built elsewhere. Fix specific defects, re-run, compare. More than five
iterations means the part list is wrong: go back to Stage 0's brief.

## Stage 5: Quality gates (blender-image-to-3d)

- With a reference image: follow blender-image-to-3d's gated phases; pass `world_gate.py` silhouette IoU
  against the orthographic reference before adding detail.
- Always: run its `validate.py --blend <file> --budget-tris <n> --require-uv` (topology, transforms, UVs,
  naming, colliders, budget; exit 1 on FAIL). It checks the collections `LOW,COLLISION,SOCKETS` by default:
  pass `--collections` with the asset's real collection names for LPM or GameAssetTools files. Also run LPM's `inspect_scene.py` + `gate_report.py`.
- Record every dimension or side the reference did not show as inferred.

Do not continue to Stage 6 while any gate reports FAIL.

## Stage 6: Optimization and export (EL4CTEO skills)

Load `blender-core` first, then the specialist:

- `blender-game-optimization`: `mesh_stats --budget <mobile|web|desktop>`, `make_lods`.
- `blender-retopology-uv`: only when UVs or texel density fail a gate.
- `blender-export-pipelines`: `export_asset --preset <unity|godot|unreal>`.
- `blender-interchange-qa`: `check_export --require-pass` on the exported file (dimensions, tris, UVs,
  materials) in a clean Blender process.

All run as `python <blender-core>/scripts/run_in_blender.py --blend <file> --tool <tool> -- <args>`.

## Delivery

Report: file paths (.blend, .fbx/.glb, textures, view sheet), triangles vs budget, dimensions, every gate
result with PASS/FAIL as actually run, and any deviation from the art direction. Do not claim engine import
testing unless it was done.
