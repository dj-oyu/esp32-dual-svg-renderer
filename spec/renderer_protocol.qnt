// -*- mode: Bluespec; -*-
/**
 * Renderer-side protocol state machine, protocol v6
 * (renderer/renderer.c: svg_renderer_apply_packet / svg_renderer_render_active).
 *
 * Design under verification ("frame-boundary swap"):
 *  - SCENE_FULL writes the back slot, resets that slot's node-override table,
 *    sets `pending`, and cancels an un-applied COMMIT (the committed frame was
 *    superseded before it was ever shown: frame drop, latest wins).
 *  - FRAME_COMMIT only sets `requested`; the actual A/B swap happens at the
 *    start of the next render (vsync-style), under the caller's lock.
 *  - NODE_XFORM/STYLE/PATH are addressed to the interpreter's newest scene, so they
 *    go to the back slot's table while a scene is pending, else to the active one.
 *    All three are the single `nodeUpdate` action here: they differ only in which
 *    column of the per-slot table they write.
 *  - Overrides are per slot, so node_ids (restarting at 1 per compile) never
 *    leak across scenes.
 *
 * Concurrency model: every packet application is one atomic step (apply_packet
 * runs under the optional lock); render_active and begin_changes take the lock
 * only for renderBegin (swap + snapshot) and then read their slot without the
 * lock, so packets interleave freely between renderBegin and renderEnd.
 * renderBegin also copies the slot's override table (ctx->frame_nodes): the
 * parts of one frame, drawn by any number of cores, all read that copy, and an
 * update that arrives meanwhile stays marked for the next frame.
 *
 * Abstractions: IR payloads are scene ids (0 = empty). CRC/COBS corruption is
 * the `corrupt` step, which must not change state; the byte-level guarantee is
 * checked by tests/test_properties.c (P3).
 */
module renderer_protocol {
  pure val MAX_SCENES = 3
  pure val NODES = Set(1, 2)
  pure val SLOTS = Set(0, 1)
  pure val MAX_UPDATES = 3

  // ---- concrete state mirrored from svg_renderer_ctx_t ----
  var active: int                    // ctx->active_slot
  var pending: bool                  // ctx->pending_swap   (back slot holds a newer scene)
  var requested: bool                // ctx->commit_requested
  var slots: int -> int              // ctx->ir_slots[i] content (scene id)
  var ovr: int -> (int -> int)       // slot -> node_id -> scene the override was addressed to (0 = none)

  var rev: int -> (int -> int)       // slot -> node_id -> number of the update held there (0 = none)
  var dirty: int -> Set[int]         // ctx->node_dirty[slot]: nodes to repaint in the next frame
  var drawRev: int -> int            // ctx->frame_nodes: the copy the frame in progress reads

  // ---- environment / ghost state ----
  var updates: int                   // updates sent so far
  var shownRev: int -> int           // what the last completed frame showed
  var sent: int                      // last scene id sent by the interpreter
  var committed: Set[int]            // scenes the interpreter has COMMITted
  var rendering: bool
  var renderSlot: int
  var renderScene: int               // slot content snapshot at renderBegin
  var tornRead: bool                 // a slot was overwritten while the renderer read it
  var hasRendered: bool              // Issue #10: at least one frame has been rendered
  var prevRenderedScene: int         // Issue #10: scene id of the previous completed render
  var renderIsFull: bool             // Issue #10: whether the current render is a full-screen redraw

  def back = 1 - active
  def displayed = slots.get(active)
  def noOverrides = NODES.mapBy(_ => 0)

  action init = all {
    active' = 0,
    pending' = false,
    requested' = false,
    slots' = SLOTS.mapBy(_ => 0),
    ovr' = SLOTS.mapBy(_ => noOverrides),
    rev' = SLOTS.mapBy(_ => noOverrides),
    dirty' = SLOTS.mapBy(_ => Set()),
    drawRev' = noOverrides,
    shownRev' = noOverrides,
    updates' = 0,
    sent' = 0,
    committed' = Set(0),
    rendering' = false,
    renderSlot' = 0,
    renderScene' = 0,
    tornRead' = false,
    hasRendered' = false,
    prevRenderedScene' = 0,
    renderIsFull' = true,
  }

  action keepRender = all {
    rendering' = rendering, renderSlot' = renderSlot, renderScene' = renderScene,
    hasRendered' = hasRendered, prevRenderedScene' = prevRenderedScene, renderIsFull' = renderIsFull,
    drawRev' = drawRev, shownRev' = shownRev,
  }

  action keepNodes = all { ovr' = ovr, rev' = rev, dirty' = dirty, updates' = updates }

  // ---------------- packets (each atomic under the lock) ----------------

  action sceneFull = all {
    sent < MAX_SCENES,
    val s = sent + 1
    all {
      slots' = slots.set(back, s),
      ovr' = ovr.set(back, noOverrides),
      rev' = rev.set(back, noOverrides),
      dirty' = dirty.set(back, Set()),
      updates' = updates,
      pending' = true,
      requested' = false,
      sent' = s,
      tornRead' = if (rendering and renderSlot == back) true else tornRead,
      active' = active, committed' = committed,
      keepRender,
    }
  }

  action nodeUpdate(n: int): bool = all {
    sent > 0,
    updates < MAX_UPDATES,
    val target = if (pending) back else active
    all {
      ovr' = ovr.set(target, ovr.get(target).set(n, sent)),
      rev' = rev.set(target, rev.get(target).set(n, updates + 1)),
      dirty' = dirty.set(target, dirty.get(target).union(Set(n))),
    },
    updates' = updates + 1,
    active' = active, pending' = pending, requested' = requested, slots' = slots,
    sent' = sent, committed' = committed, tornRead' = tornRead,
    keepRender,
  }

  action commit = all {
    requested' = pending,
    committed' = committed.union(Set(sent)),
    active' = active, pending' = pending, slots' = slots,
    sent' = sent, tornRead' = tornRead,
    keepRender, keepNodes,
  }

  action corrupt = all {
    active' = active, pending' = pending, requested' = requested, slots' = slots,
    sent' = sent, committed' = committed, tornRead' = tornRead,
    keepRender, keepNodes,
  }

  // ---------------- render_active ----------------

  // Under the lock: frame-boundary swap, then snapshot the slot and its overrides.
  action renderBegin = all {
    not(rendering),
    val a = if (requested) back else active
    all {
      active' = a,
      pending' = if (requested) false else pending,
      requested' = false,
      rendering' = true,
      renderSlot' = a,
      renderScene' = slots.get(a),
      renderIsFull' = (not(hasRendered) or slots.get(a) != prevRenderedScene),
      hasRendered' = hasRendered,
      prevRenderedScene' = prevRenderedScene,
      drawRev' = rev.get(a),
      dirty' = dirty.set(a, Set()),
    },
    shownRev' = shownRev, ovr' = ovr, rev' = rev, updates' = updates,
    slots' = slots, sent' = sent, committed' = committed, tornRead' = tornRead,
  }

  // Lock-free drawing ends. Everything drawn came from drawRev.
  action renderEnd = all {
    rendering,
    rendering' = false,
    renderSlot' = renderSlot, renderScene' = renderScene,
    hasRendered' = true, prevRenderedScene' = renderScene, renderIsFull' = renderIsFull,
    drawRev' = drawRev, shownRev' = drawRev, keepNodes,
    active' = active, pending' = pending, requested' = requested, slots' = slots,
    sent' = sent, committed' = committed, tornRead' = tornRead,
  }

  action step = any {
    sceneFull, commit, corrupt,
    nondet n = NODES.oneOf()
    nodeUpdate(n),
    renderBegin,
    renderEnd,
  }

  // ================= Invariants =================

  /// Axiom 4: the active slot only ever holds a COMMITted scene.
  val displayedIsCommitted = committed.contains(displayed)

  /// Axiom 4: pending_swap implies the back slot holds the interpreter's newest scene.
  val pendingHoldsLatest = pending implies slots.get(back) == sent

  /// A swap is only ever requested for a staged scene.
  val requestedImpliesPending = requested implies pending

  /// With nothing staged, the active slot is the newest scene.
  val idleShowsLatest = not(pending) implies displayed == sent

  /// Concurrency: no slot is overwritten while the renderer is reading it.
  val noTornRead = not(tornRead)

  /// Axiom 3: every override visible to an in-progress render was addressed to
  /// the scene being rendered (no cross-scene node_id leakage).
  val renderOverridesMatch = rendering implies
    NODES.forall(n => val o = ovr.get(renderSlot).get(n)  o == 0 or o == renderScene)

  /// Each slot's override table only refers to the scene stored in that slot.
  val slotOverridesMatch = SLOTS.forall(s =>
    NODES.forall(n => val o = ovr.get(s).get(n)  o == 0 or o == slots.get(s)))

  /// Issue #10: right after a scene switch (or on the very first frame),
  /// render_changes MUST perform a full-screen redraw.
  val sceneSwitchIsFullRedraw = rendering implies
    ((not(hasRendered) or renderScene != prevRenderedScene) implies renderIsFull)

  /// Issue #33: a node that differs from what the last frame showed is marked
  /// for repainting, also when its update arrived while that frame was drawn.
  val noLostUpdate = (not(rendering) and hasRendered and prevRenderedScene == displayed) implies
    NODES.forall(n => rev.get(active).get(n) != shownRev.get(n) implies dirty.get(active).contains(n))

  val safety = displayedIsCommitted and pendingHoldsLatest and requestedImpliesPending
    and idleShowsLatest and noTornRead and renderOverridesMatch and slotOverridesMatch
    and sceneSwitchIsFullRedraw and noLostUpdate

  // ================= Witnesses (expected to be violated: proves reachability) =================

  /// Some scene other than the initial empty one gets displayed.
  val witnessNoSceneShown = displayed == 0 or sent < 2
  /// An update arrives while the frame it belongs to is being drawn.
  val witnessNoUpdateWhileDrawing = not(rendering and drawRev != rev.get(renderSlot) and renderSlot == active)
  /// A frame is dropped: a COMMIT is cancelled by a newer SCENE_FULL.
  val witnessNoTornCandidate = not(rendering and pending and requested)
}
