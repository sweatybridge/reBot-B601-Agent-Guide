#!/usr/bin/env node
/**
 * Unit tests for examples/host/web/chat-context.js (4-tier token-budget compaction
 * and failure-resetting progress digest).
 */
import assert from "node:assert/strict";
import { createRequire } from "node:module";

const require = createRequire(import.meta.url);
const ctx = require("../web/chat-context.js");

function makeFrameMsg(label) {
  return {
    role: "user",
    content: [
      { type: "text", text: "A fresh camera frame, taken just now." },
      { type: "image_url", image_url: { url: "data:image/jpeg;base64," + label } },
    ],
  };
}

function makeToolPair(id, name, resultObj) {
  return [
    {
      role: "assistant",
      content: "",
      tool_calls: [{ id, type: "function", function: { name, arguments: "{}" } }],
    },
    {
      role: "tool",
      tool_call_id: id,
      content: JSON.stringify(resultObj),
    },
  ];
}

// 1. Tier 1 strips stale frames first while keeping the newest dual-camera views.
{
  const history = [
    { role: "user", content: "Pick up the red fish" },
    ...makeToolPair("c1", "capture_view", { ok: true }),
    makeFrameMsg("f1"),
    ...makeToolPair("c2", "capture_view", { ok: true }),
    makeFrameMsg("f2"),
    ...makeToolPair("c3", "capture_view", { ok: true }),
    makeFrameMsg("f3"),
    ...makeToolPair("c4", "capture_view", { ok: true }),
    makeFrameMsg("f4"),
  ];
  // 4 frames ~= 4800+ tokens; target 3000 should strip 2 oldest frames in Tier 1 alone
  const res = ctx.compactHistory(history, {
    targetTokens: 3000,
    overheadChars: 400,
    keepRecentFrames: 2,
  });
  assert.equal(res.tier, 1);
  assert.equal(res.droppedFrames, 2);
  assert.equal(res.droppedMessages, 0);
  assert.equal(ctx.countFrames(history), 2);
  assert.equal(history[0].content, "Pick up the red fish");
}

// 2. Tier 2 shrinks verbose older tool results without dropping messages.
{
  const bigPayload = { ok: true, plan_id: "p1", duration_s: 12.4, debug: "x".repeat(4000) };
  const history = [
    { role: "user", content: "Sort all objects" },
    ...makeToolPair("c1", "move_arm", bigPayload),
    ...makeToolPair("c2", "move_arm", bigPayload),
    ...makeToolPair("c3", "move_arm", { ok: true, small: 1 }),
    ...makeToolPair("c4", "move_arm", { ok: true, small: 2 }),
  ];
  const res = ctx.compactHistory(history, {
    targetTokens: 1200,
    overheadChars: 200,
    keepRecentToolTurns: 2,
  });
  assert.equal(res.tier, 2);
  assert.equal(res.shrunkTools, 2);
  assert.equal(res.droppedMessages, 0);
  const shrunk = JSON.parse(history[2].content);
  assert.equal(shrunk.compacted, true);
  assert.equal(shrunk.ok, true);
}

// 3. Tier 3 drops whole completed earlier user tasks without breaking synthetic frames.
{
  const history = [
    { role: "user", content: "First task: " + "a".repeat(3000) },
    ...makeToolPair("c1", "move_arm", { ok: true, executed: true, effect: { status: "supported" } }),
    makeFrameMsg("old_frame"),
    { role: "assistant", content: "Done with first task." },
    { role: "user", content: "Second task: move the green duck" },
    ...makeToolPair("c2", "pixel_to_arm", { ok: true }),
  ];
  const progress = ctx.createProgressState();
  const res = ctx.compactHistory(history, {
    targetTokens: 1024,
    overheadChars: 200,
    progressState: progress,
  });
  assert.equal(res.tier, 3);
  assert.equal(history[0].content, "Second task: move the green duck");
  assert.equal(progress.unresolvedFailures.length, 0);
  assert.ok(progress.completed.length >= 1, "completed task outcome should be recorded");
}

// 4a. Tier 4 pins the active user prompt AND clears folded failures when a later
//     turn still in live history already succeeded!
{
  const progress = ctx.createProgressState();
  const history = [
    { role: "user", content: "Pick up all 4 toys on the table" },
    ...makeToolPair("c1", "move_arm", { ok: false, grasp_missed: true, error: "air grasp #1 " + "e".repeat(900) }),
    ...makeToolPair("c2", "move_arm", { ok: false, grasp_missed: true, error: "air grasp #2 " + "e".repeat(900) }),
    ...makeToolPair("c3", "move_arm", { ok: true, executed: true, effect: { status: "supported" }, note: "s".repeat(900) }),
    ...makeToolPair("c4", "pixel_to_arm", { ok: true, note: "p".repeat(600) }),
    ...makeToolPair("c5", "add_marker", { ok: true, note: "m".repeat(600) }),
  ];
  const res = ctx.compactHistory(history, {
    targetTokens: 1024,
    overheadChars: 200,
    keepRecentToolTurns: 4,
    progressState: progress,
  });
  assert.equal(res.tier, 4);
  assert.equal(history[0].content, "Pick up all 4 toys on the table");
  assert.equal(progress.unresolvedFailures.length, 0);
  assert.ok(!res.contextNote.includes("unresolved failures"));
}

// 4b. Tier 4 folding BOTH failed attempts AND the subsequent winning execution
//     records the completed milestone and clears the prior failures.
{
  const progress = ctx.createProgressState();
  const history = [
    { role: "user", content: "Pick up all 4 toys on the table" },
    ...makeToolPair("c1", "move_arm", { ok: false, grasp_missed: true, error: "air grasp #1 " + "e".repeat(1200) }),
    ...makeToolPair("c2", "move_arm", { ok: true, executed: true, effect: { status: "supported" }, note: "s".repeat(1200) }),
    ...makeToolPair("c3", "pixel_to_arm", { ok: true, note: "p".repeat(1800) }),
    ...makeToolPair("c4", "add_marker", { ok: true, note: "m".repeat(1800) }),
  ];
  const res = ctx.compactHistory(history, {
    targetTokens: 1024,
    overheadChars: 200,
    keepRecentToolTurns: 4,
    progressState: progress,
  });
  assert.equal(res.tier, 4);
  assert.equal(history[0].content, "Pick up all 4 toys on the table");
  assert.equal(progress.unresolvedFailures.length, 0);
  assert.ok(!res.contextNote.includes("unresolved failures"));
  assert.ok(res.contextNote.includes("Completed earlier:"));
}

// 5. Unresolved failures AFTER the last success ARE preserved until a later success clears them.
{
  const progress = ctx.createProgressState();
  ctx.recordProgressStep(progress, { ok: false, failure: "move_arm -> grasp missed #1" });
  ctx.recordProgressStep(progress, { ok: false, failure: "move_arm -> grasp missed #2" });
  assert.equal(progress.unresolvedFailures.length, 2);
  let note = ctx.formatProgressNote(progress, true);
  assert.ok(note.includes("unresolved failures since last success (2)"));

  // Next attempt succeeds -> clears all prior unresolved failures!
  ctx.recordProgressStep(progress, { ok: true, milestone: "move_arm -> executed (effect: supported)" });
  assert.equal(progress.unresolvedFailures.length, 0);
  note = ctx.formatProgressNote(progress, true);
  assert.ok(!note.includes("unresolved failures"));
  assert.ok(note.includes("executed (effect: supported)"));
}

console.log("chat-context tests OK (5/5)");
