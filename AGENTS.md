# Agent instructions (nest)

Standing rules for coding agents. Prefer this file over chat memory for repo conventions.
Human docs: [README.md](README.md). Deeper domain archive (not always-on): [docs/agent-domain-notes.md](docs/agent-domain-notes.md).

## Commands

```bash
# Python deps / rebuild native after C++ edits
uv pip install -e .

# Or targeted native rebuild
cmake --build build --target geometry graph

# Python tests
uv run pytest tests/ -q

# Primary hard gate (cli_hard): 12×12 rect/tri/strip ×20 — matches ad-hoc:
#   uv pip install -e . && OMP_NUM_THREADS=1 uv run python -m nest_graph.build_graph \
#     --board rect:12x12 --parts rect:1,tri:1,strip:1 --iters 20
# Early dual (cold start). Prefer multiple seeds when gating letters (noise):
#   --seeds 0 1 2
OMP_NUM_THREADS=1 uv run python scripts/benchmark_pipeline.py \
  --tags cli_hard --seeds 0 1 2 --propose shipped --gate
# Other tags (e.g. void_fill) remain regression-only when a letter touches void_seek.

# Late dual (continue from frozen NestState ckpt of THIS fixture).
# Same-code late Δ spans a noise band; gate on median/min of N repeats, not one run.
# Do not reuse void_fill_seed0_iter20.npz for cli_hard.
OMP_NUM_THREADS=1 uv run python -m nest_graph.build_graph \
  --board rect:12x12 --parts rect:1,tri:1,strip:1 \
  --resume-checkpoint artifacts/checkpoints/cli_hard_seed0_iter10.npz \
  --extra-iters 8
# Freeze once (rebuild only if fixture/seed changes):
# NEST_BUILD_GRAPH_ITERS=10 NEST_CHECKPOINT_ITER=10 NEST_SEED=0 \
#   uv run python -m nest_graph.build_graph --board rect:12x12 --parts rect:1,tri:1,strip:1 \
#   --checkpoint-iter 10 --checkpoint-path artifacts/checkpoints/cli_hard_seed0_iter10.npz
# Legacy void_fill late (regression):
#   --resume-checkpoint artifacts/checkpoints/void_fill_seed0_iter20.npz --extra-iters 8

# Densify decision matrix (Phase A; needs: uv sync --extra tune)
# uv run python scripts/tune/tune_factor_sweep.py --jsonl artifacts/tune/decision_matrix.jsonl
# uv run python scripts/tune/analyze_decision_matrix.py --jsonl artifacts/tune/decision_matrix.jsonl
# Late-only row: uv run python scripts/benchmark_late_checkpoint.py --jsonl artifacts/tune/decision_matrix.jsonl

# Type check (needs: uv sync --extra test)
uv run mypy

# C++ tests (configure once with -DNEST_GRAPH_BUILD_TESTS=ON)
cmake -S . -B build -DNEST_GRAPH_BUILD_TESTS=ON
cmake --build build --target geometry_cpp_tests graph_cpp_tests

# C++ warnings: -Wall -Wextra -Wpedantic on first-party targets (default).
# Strict: cmake -S . -B build -DNEST_GRAPH_WERROR=ON
```

Native sources are listed in `tool.uv.cache-keys`.

## Code style

### Python

- Python 3.12+: **never** add `from __future__ import …` (including `annotations`).
- Prefer `X | None`; quote forward refs only when required.
- Imports **only** at module top. No mid-function / mid-branch `import` / `from … import`
  (including inside `run_build_graph`). Exception: true circular-import break with a one-line
  comment naming the cycle — prefer restructuring over lazy import.
- **No nested `def`** unless there is a concrete reason (closure over locals that cannot be
  args, or a one-shot callback required by an API). Prefer module-level / file-scope helpers.
  Do not nest helpers inside `run_build_graph` / propose hot paths for “locality.”

### C++

- No custom namespaces (no anonymous `namespace {…}`, no helper namespaces). Helpers at file scope in `.cc` or `inline` in headers.
- Namespace aliases for third-party APIs are fine (`namespace nb = nanobind;`).
- Avoid `static` on functions unless needed for linkage; prefer shared `inline` helpers in `internal/internal.h`.

### Git

- Do not commit unless the user asks.
- **Isolate with stash, not checkout.** To temporarily drop WIP for a baseline/ablation bench, use
  `git stash push -m '<label>' -- <paths>` (then `git stash pop` / `apply`), **not**
  `git checkout HEAD -- <paths>` or `git checkout -- .`. Checkout discards uncommitted work;
  stash keeps it recoverable. Never path-checkout dirty propose/pack/geometry files “just to
  compare.”
- **Inspect before revert.** Before `git checkout HEAD -- <path>`, `git restore`, or any wholesale
  discard of a dirty file: run `git diff HEAD -- <path>` (and skim `git status`) and confirm the
  uncommitted delta is **only this letter / this session’s edits**. If the file also carries
  pre-existing WIP (prior letter, H2e/AMAF, unrelated stash residue), do **not** path-checkout —
  reverse or edit out only your hunks, or `git stash push -m '<label>' -- <path>` first. Mixing
  “letter skip revert” with a full checkout silently deletes earlier uncommitted work.

## Planning

Do this **before locking a plan and before each implementation stage**. Not a finishing checklist.

- **Wise-model + web before locking a plan.** Before locking a plan or a high-stakes letter design, spawn a Task subagent for advice only: start with **Grok** using the **newest listed slug** in that family (e.g. `grok-4.7-high`, not older `cursor-grok-4.6-high` / grok-4.6). If the hint is thin, wrong vs telem, or the design is high-stakes, escalate to other listed stronger models — also at each family’s **newest listed** slug. **Gemini:** always the newest listed Gemini slug (currently a `gemini-4-*` such as `gemini-4-carbon-medium`); never pin older `gemini-3.1-pro` while a gemini-4 slug is listed. Mine web / literature for transferable ideas and map them onto **existing named helpers** (one-gate); do not invent a third path from a paper. Auto keeps authorship of the plan and all impl/duals.
- **Research banned-looking ideas before parking them.** Do **not** fast-ban a literature approach (Wang IP / aperiodic sets / edge-in-AMAF / full clique / mid-epoch realize / second archive / CSP / grid SE2 / …) on name alone. First: web + code research → extract the **intent** (max-adjacency cover, corner continuity, feature AMAF, temperature-2 glue, …) → map onto a **named in-tree helper** if one exists → only then park or ban the literal mechanism if it duplicates a one-gate, breaks an invariant (Q95/Q241/Q172/…), or invents a parallel ledger. Plans must include a short **“banned → researched → mapped”** table (or say none applied). Parking without that research step is a plan defect — rewrite before implementing.
- **Plans must spell dual-gate + miss/degradation research loop.** Every staged plan’s letters include: (1) dual gate after impl (early always; late when a frozen ckpt applies); (2) on gate miss **or** any degradation vs open snapshot → same-letter **improvement research loop** — conclude from telem → research named hot path → one unify patch → re-dual — until ≥ both open snapshots or the user redirects; (3) do not advance letters while looping. Cite the Improvement loop section below. Do not treat this as optional agent folklore — if the plan omits it, rewrite the plan before implementing.
- **Dedup / one gate.** Grep for the predicate you are about to add (lex hold, round-4 keys, prepend/union, zone skip, gravity vector, mix niches, rim restore). The plan must cite the existing function. Do not add a second helper, skip site, or restore path. Permission (`ZONE_PROPOSERS`) stays distinct from staging (`packed_n` / void / `use_*` flags). One truncation/cut per pipeline.
- **Validate vs code.** Check comments that already claim the behavior against the actual condition. Check plan claims against live helpers (`transform_row_key`, `lex_count_area_better`, `part_extents`, `placement_obstacles`, …). Prefer extending a named path over a parallel RCL/beam/hold.
- **Stage + bench.** Split the plan into letters. After each: smallest relevant `pytest`; **early dual** (`benchmark_pipeline.py --tags <case> --seeds 0 1 2 --propose shipped --gate` when gating quality; seed `0` alone is fine for smoke); **late dual** when a frozen NestState checkpoint exists (see Commands / checkpoint below); if propose/mix/nest changed, `NEST_BUILD_GRAPH_ITERS=2 uv run python -m nest_graph.build_graph`. Snapshot early (+ late Δ) baselines before the first letter that needs them.
- **Early + late dual.** Early = cold `benchmark_pipeline` gate. Late = continue from a frozen iter-N NestState ckpt via `nest_graph.pack.checkpoint` / `build_graph --resume-checkpoint PATH --extra-iters K` (default K=8). Compare **Δarea/Δparts vs checkpoint baseline**, same miss/degrade loop as early. Path/Motif/hollow/densify letters must show required telem on **both** early and late when a ckpt is in play. Rebuild the frozen ckpt **only** if fixture/seed changes — not every letter.
- **Noise band, not bit-identity.** Same binary + same command (incl. `OMP_NUM_THREADS=1`, `PYTHONHASHSEED=0`, fixed `NEST_SEED`) still spans a wide early area / late Δ band (void_fill late same-code ~+0.057–+0.081; early ~0.54–0.56). Nesting is chaotic: MIS ↔ colonize ↔ refine amplify tiny order/ulp differences into different `sel_kept` within a few iters. **Do not** treat bit-identical replay of one trajectory as a quality gate, and **do not** spend a letter seeding Welzl / `lns_accept` / global `np.random` solely to freeze that trajectory — a one-line candidate reorder still jumps attractors inside the same band. Gate letters on a **distribution**: early multi-seed (e.g. `0 1 2`) and late **N≥3** repeats; pass on **median ≥ open snapshot** (and min not below open min beyond documented same-code width). Historical single-run peaks (prefer +0.0890, etc.) are best-so-far references, not single-run SoT. Keep `OMP=1` / hash seed as hygiene only.
- **Every letter: bench → conclude → research → improve-or-lock.** After each letter’s implementation, run the dual gate(s) before anything else (early always; late once the series has a frozen ckpt). Read letter telem + area/parts/time (and late Δ median/min) and write one conclusion (what bottleneck moved / what did not). **Before the next letter:** research from that conclusion only (named hot path + letter telem → one hypothesis). If degraded, indep fail, or letter telem absent: stay on the letter — research → one unify patch → re-bench until quality ≥ **both open snapshots** (early and late when both apply) or the user redirects. If green but telem still shows the bottleneck this letter was meant to move: one evidence-driven improvement patch on the same helper, then re-dual, before locking (prefer gain, not floor-only). Green + expected telem moved + ≥ snapshots → lock and carry the conclusion into the next letter’s hypothesis (downstream consumes upstream). Do not start the next letter while the current letter’s expected telem is absent or quality is below snapshot.
- **Bench conclusions drive the patch.** The dual’s letter telem (and any branch table) names the next hypothesis; implement that one; re-bench. Opportunistic extras from a green dual are OK only when they extend the same named helper and keep indep + ≥ snapshot — never a parallel mechanism “while we’re here.”
- **Plan follow-up research folds into the plan.** When validating or revising a plan against live code / dual telem, rewrite the affected letters and root causes in place. Do **not** keep a separate “review / consistency findings” section in the plan file.
- **Bench the letter's component.** Gate tags/cases must actually run the helper you changed (letter telem present, e.g. `niche_pos` / `contact_grg_upserts` / `pin_added` / `dfs_passes` / `refine_ms` / `history_expand` / `cluster_copy` / `free_space_cloud`). Do not declare pass from a tag that never hit that path. To isolate vs other stages, mute unrelated existing `use_*` / `enable_*` flags — `uv run python scripts/benchmark_pipeline.py --tags <case> --seeds 0 --propose shipped --cfg enable_lns_rebuild=false enable_cluster_repack=false enable_gravity_compaction=false` — and compare muted vs shipped on the **same** fixture. Prefix `selection.` for SelectionConfig (e.g. `--cfg selection.dfs_passes=1`). Do not add a second pack/credit/pin just to turn something off. Muted runs are compare-only; letter pass is still shipped vs snapshot (early + late Δ when ckpt applies).
- **Miss → improvement loop (same letter).** Hard stop only if `independent_ok=false`. Miss if quality < 0.9× best-so-far this run (and not below 0.9× last shipped bench for that tag), or time >1.5× with no quality gain, or the letter’s expected telem is absent. On miss: **loop** — research → patch → re-gate (early and late) — until the letter passes or the user redirects. Do **not** start the next letter or pile a new parallel mechanism while looping.
- **Degradation → research loop (same letter).** Any drop vs the letter’s early **or** late snapshot / best-so-far (area, parts, or indep; for noisy gates use median/min vs open distribution) is a **fail to improve**, not a soft OK. Even if still ≥0.9× the floor or “inside the historical noise band,” **do not lock the letter or move on** while degraded vs the open snapshot: research (telem + named hot path) → one unify patch → re-bench until quality is **≥ both open snapshots** (or the user redirects). Reverting a harmful patch counts as a loop step; “within noise / gate still green / bit-identical to a lucky peak” does **not** excuse stopping below baseline when the task is to improve.
- Historical Qs stay in [docs/agent-domain-notes.md](docs/agent-domain-notes.md). Do not lock one-off Q-numbers in this file.
- **Optimization model-usage (perf plans).** (1) Profile first: Auto runs cProfile and/or letter telem on the gate tag (`OMP_NUM_THREADS=1`, seed 0) and attaches top cumulative and own-time entries (nanobind C++ time appears as the Python caller tottime). (2) Grok first for code analysis: Task on the newest listed Grok slug (e.g. `grok-4.7-high`), advice only — map hot spots to named helpers; prefer same-result rewrites. (3) Opus + Gemini for research and decision review: newest listed slug per family (e.g. `claude-opus-5-5-xhigh`, newest listed `gemini-4-*` such as `gemini-4-carbon-medium` — never `gemini-3.1-pro` while gemini-4 is listed), advice only — rank against the measured profile, fill banned-researched-mapped, map literature onto in-tree helpers; do not invent a third path. (4) Auto implements and duals: letters ordered by measured share × ease × dual risk; each names the telem key that must move. Same-result letters need parity pytest plus early/late dual. Predicate-changing opts follow the full Improvement loop. Sub-1% items are parked, not shipped while-here. Advisory models never take over implementation.

### Improvement loop (research + unify)

During each miss cycle, **degradation cycle**, and while a letter is still open:

- **Stuck → research, then unify.** Do not stack another special case. Read telem + the named hot-path functions; look for a better existing lever or a **hybrid** of two winners (shared helper, lex pick, soft scale). Optimize / simplify the current path before inventing a third.
- **Stuck after local research → escalate for a hint, then return to Auto.** When the miss/degradation loop is opaque (telem does not name a clear lever, two unify attempts failed, baseline/ablation is ambiguous, or design choice is high-stakes), **do not keep spinning the same dual/ablation loop** — escalate for ideas, then come back to Auto to implement one unify patch. Spawn a **Task** subagent with a **stronger listed model** for advice only: one focused question with letter telem + named hot-path files + what already failed + open-vs-letter med/min. **Start with Grok at the newest listed slug** (e.g. `grok-4.7-high`, not older grok-4.6 / `cursor-grok-4.6-high`) — cheaper first pass, often enough. Escalate to Opus / GPT / **Gemini** if Grok’s hint is thin, wrong vs telem, or the design choice is high-stakes — also at each family’s **newest listed** slug (**Gemini** = newest listed `gemini-4-*` / live kb-cli Neon when using the gemini-kb skill; never older `gemini-3.1-pro` while gemini-4 is listed). Take the hint/knowledge back into **this** Auto chat; Auto keeps implementing, dual-gating, and locking letters. Do **not** hand the whole letter or series to the wise model, and do **not** stay on that model for routine patches. Prefer escalate before inventing a third parallel path.
- **Stuck → Gemini with nesting images (when available).** If the letter is still open after local research + a Grok pass, use the **gemini-kb** skill (`kb-cli query`) for a second opinion: Grok-prepared front-loaded brief (paths, telem, failed patches, open snapshot numbers), then one Neon query. **Attach nesting result images** when they exist (`--image PATH`, repeatable) — pack plots / board snapshots / void overlays beat prose for diagnosing swiss/donut/void miss modes. Ask for **one** mapped lever onto an in-tree named helper (no Clipper/NFP/third archive). Then Auto implements and re-duals; do not leave the loop parked on Gemini.
- **Do not alter the problem.** Never make a gate easier by changing the fixture: no larger/smaller board, no catalog/demand/mix/iters retune, no lowered floors. Restore any such edits. Work the algorithm on the original case.
- **Simplify while looping.** Complex, duplicated, or deeply nested logic makes the next optimization impossible. If the path is getting hard to follow, **stop adding features** and unify/flatten first (one gate, one helper, delete dead flags).
- **Validate logic as you go.** Periodically check that comments, conditions, and call sites still match (hold vs override, colonize vs pin, floor vs actual predicate). Catch contradictions early — do not wait for the letter to finish.
- **Research for improvements.** Read telem + named functions on the hot path; form one hypothesis; one patch; re-bench. Prefer levers already in-tree (flags, seeds, budgets, existing helpers) before inventing a third path.
- **Hybrid unify.** If two solutions each win on different axes (density vs speed, swap-on vs swap-off, cascade vs free emit, …), do **not** keep both forever and do **not** pick one blindly. Look for a **combined / unified** form that keeps each advantage to the extent possible (lex pick, shared helper with both predicates, soft scale instead of hard skip, …). Cite both winners in the patch rationale.
- **Unsure what hurts → telemetry first.** If the failure mode is opaque, add the smallest bench/telem that names the stage (void props/graph/nest/refine, cascade stop, pin add, rim drop, …), re-run, then patch from evidence — not from guess stacks.
- **Unify as you iterate.** Every loop is also a cleanup pass: fold duplicates into one gate, flatten nested branches, delete dead flags.
- **Keep logic clean and consistent.** Same predicate → same helper; same SoT → same call site family; comments must match code. Prefer one readable path over clever special cases.
- **Improve is the bar.** Letter success is indep OK **and** quality ≥ early snapshot (and late Δ ≥ late snapshot when a frozen ckpt applies; prefer gain). Telem-only / structural ships that leave area below the letter baseline stay in the degradation loop.
- **Bench conclusions drive the next patch** (see Planning). While a letter is open, and again after locking before the next letter, the dual’s letter telem names the hypothesis — not a guess stack or a parallel mechanism.

### Cross-track synergy

When a plan spans propose, post-pack, compose, DecisionGraph, and MCTS, **tracks should complement through existing one-gates** — not parallel stores, beams, or credit ledgers.

- **One SoT per concern.** Motif cross-iter → MotifBase pairs (`pattern_archive`, `upsert_from_contacts`); same-iter N-way → `ClusterPattern` + `merge_cluster_patterns`; compose locks → `sequential_accept_motif_cohorts` → `_nest_with_locks`; refine restore → `apply_refine_with_restore`; MCTS cache → `cheap_pack_cache_key`. Extend the named path; grep before adding a second.
- **Downstream consumes upstream.** Example chain: stamp/repack accept → pair upsert → next-iter `motif_patterns_for_inject` → `cluster_copy` / repair patterns → cohort beam → `bind_epoch` MotifJoin → refine fracture. A later letter should not invent storage the earlier letter was meant to feed.
- **Hybrid over either-or when predicates differ.** Clearance-valid stamp poses may fail contact upsert; archive pair relatives from the accepted pattern **and** masked contact upsert. Leader-star MotifJoin (k−1 edges) over full clique when refine budget matters. Score-sum tie in restore over count-only when C++ lex already uses score.
- **Wire prerequisites before dependents.** Extend cache keys before enabling new AMAF dimensions (`rule_id`, `cohort_sig`). Prove M2 `member_hits` / compose telem before N-way MCTS macros. Conditional letters stay gated on telem from the prior letter — do not ship both blindly.
- **Orthogonal layers stack; duplicate gates don't.** `pose_kind` spatial bias and `rule_id` preset selection are separate — OK to combine with telem. Two merge helpers, two motif archives, or two refine restore predicates are not.
- **Cross-track regressions need cross-track telem.** Handoff keys include `repack_motif_upserts`, `motif_clique_*`, `motif_compose_*`, `member_hits`, `refine_score_accept`, `mcts_rule_id`. A miss in track B after track A shipped often means A's output never reached B's gate — research the named hot path, don't add track C.

Open Q-table for multi-track work: [docs/agent-domain-notes.md](docs/agent-domain-notes.md) (net-only Q&A).

## Nesting invariants

- **Output** must be collision-free (independent set). Transient DFS overlaps OK; `refine_selection` / `finalize_selection` must not return overlaps to Python.
- Default pipeline: `compose_and_nest_selection` → `nest_by_scores` → **3a** (`block_replace` lock-swap, mid-pack) → `refine_selection` (unlocked) → `finalize_selection` → **3b** (contact-CC re-emit) → stamp fallback → post-pack gravity. Attract is finalize/tie-break only. Cheap expand: `local_swap=False` unless **large_void** (then dual lex on/off). Heavy leaf always dual (**Q105**: dual = heavy OR large_void). Natives reuse `make_polygon_graph` / `NestState.native_geoms`. DFS locks stay unset (finalize re-inserts clear locks). `nest_by_graph` remains for `score_rules` / tests only.
- Do not add `NEST_DFS_MIN_COLLISIONS_*` env vars; caps live in `refine_dfs.cc`.
- **Board membership** = locked void solids (pad complement + exterior slabs + sheet holes) ∪ packed parts — **not** `fully_inside` / `footprint_inside` (oracle/tests only).
- One obstacle assembler: `placement_obstacles(voids, packed)`.
- Clearance SoT (same obstacles, different margins):
  - emit → `emit_packing_clear` (Penetrating, margin 0)
  - selection/polish → `is_pose_clear` (Scene margin)
  - guidance → `valid_at` / `PlacementScene.is_valid` (`min_dist+ε`)
- Packing collide = `Geometry.intersects` / Penetrating only. Do not soft-filter in Python.
- Contact: use `distance() <= threshold`, never `.buffer(gap).intersects()`. Cluster: `≤ 2·gap`. Board adj: standoff `≤ min_dist + 2·gap`.

## Propose / post-pack

- **`ProposeContext`** is propose-only (emit/rank). Do **not** widen it or import it from `build_graph` / `graph`. Post-pack edits use **`SelectionEditCtx`**.
- Emit order is static (not a registry). Poles → `pocket_fit` → `cluster_copy` precede sweepers. Funnel keys: `round(x,y,θ, 4)` = `propose/void_selection.transform_row_key`.
- Mid-pack rim: `board_edge` reserve before `side_pack` key claims; late kiss in `local_se2` (cached exterior ring).
- **`enable_gravity_compaction`** gates `local_se2` floater pole SE(2) toward an explicit void pole (default on). Ban corner / min-x+y sheet gravity (`compact_selection` deleted). Distinct from propose `border_focus`.
- `cluster_relocate` = rigid island ΔT (keep). `local_se2` = per-part SE(2).

### Module map (propose)

| Module | Owns |
|--------|------|
| `propose/types.py` | `ProposeContext`, extras, `make_propose_context` |
| `propose/pipeline.py` | staged `_collect_candidates`, ranking handoff |
| `propose/transform_batch.py` | mix / window / angle project / graph-valid carry |
| `propose/heavy_polish.py` | polish budget + DFS dispatcher (`apply_dfs_refinement`) |
| `propose/telem.py` | void_leak assembly (`assemble_void_leak`) |
| `propose/selection_edit.py` | `SelectionEditCtx` for `local_se2` / repack / relocate |
| `propose/post_pack.py` | repack → relocate → local_se2; `prepare_post_pack` / `apply_post_pack_and_telem` |
| `propose/block_replace.py` | 3a cohort lock-swap; 3b hole re-nest (`maybe_block_hole_renest`) |
| `placement/common.py` | `placement_obstacles`, `is_pose_clear`, independence helper |
| `pack/ctx.py` | `PackIterCtx`, `RefinePackBox`, stage result types |
| `pack/stages.py` | compose/refine, mid_pack, first_pass, post_pack, rim_before |
| `pack/credit.py` | `run_void_leak_and_niche_credit`, `finalize_iter_mcts` |
| `pack/cheap.py` | `pack_execute_snapshot`, cheap cache key + compose/refine adapters |
| `pack/execute.py` | `record_outer_iter_expand`, `execute_pack`, MCTS multi-sim |
| `rules/evolve.py` | `improve_rules`, `dedupe_rule_sets`, demo/seed rule factories |
| `pack/` | Macro-MCTS orchestration (cheap expand vs best-leaf polish) |
| `graph/pose/pose_graph.h` | Pose MIS (replaces ElemGraph) |
| `graph/decision_arena.h` / `motif_base.h` / `se2.h` / `contact_relation.h` | C++ arena + `BoardSnapshot` + `MacroNicheArchive`, motifs, SE2, ContactGRG+GCI |
| `graph/decision/mcts_agent.h` | `MctsAgent`, `leaf_reward`, `path_reward_beats` (UCB1/PW/AMAF) |
| `graph/decision/action_gen.h` | `generate_macros`, `region_to_zone` / `zone_to_region` |
| `geometry/common/nfp_lite.h` | Motif inject polish (`nfp_lite_relative`); not a MotifBase miner |

`build_graph` owns graph/selection + Macro-MCTS outer loop (cheap expand vs best-leaf polish). Do not re-export moved names from `build_graph`.

## Hard bans

- No Python grids / Shapely fallbacks when C++ polish or Scene fails — fix the C++.
- Hot paths: `nest_graph.geometry.Geometry` + `NestState.native_geoms`. Do not loop `Geometry.from_shapely()` in propose emit / tightness / coverage.
- Prefer raw ring samples + batch `valid_at`; do not `buffer(-min_dist)` seed erosion. Ribbon annuli OK for frontier focus.
- Do not add Clipper2, libnest2d, GEOS-linked Voronoi, or Boost.Polygon Voronoi.
  In-tree Delaunay-dual finite vertices (`geometry.voronoi_vertices` / delaunator)
  are allowed; keep region filter on `contains_point` (no parallel free-space SoT).
- Do not OR guidance `valid_at` with packing independence.
- Void-fill last resorts: no corner gravity; PSO only if `props_pole≈0` after OOS-1+4. B2: no void-aware nest/refine MIS until B0/B1 exhausted; rim drop >2% = fail.

## Glossary (confusion traps)

| Term | Meaning |
|------|---------|
| `border_focus` | Propose rim/kiss zone — **not** post-refine gravity |
| `void_seek` | Large free void path; may override `packed_near_border` |
| `emit_packing_clear` | Emit packing SoT (Penetrating); allows rim Touch |
| `is_pose_clear` | Selection/polish Scene clearance |
| `valid_at` | Guidance clearance only |
| `board_edge` reserve | Claims rim keys before `side_pack` / explorers |

## Verify before finishing

- Run the smallest relevant `pytest` for touched code.
- After C++ edits: rebuild (`uv pip install -e .` or cmake targets above), then run matching C++ or binding tests.
- Confirm selection outputs stay pairwise independent when changing pack/polish paths.
- Staged impl follows Planning (gate after each letter; on miss run the improvement loop, including unify/telem before the next letter).
