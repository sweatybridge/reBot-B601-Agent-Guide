/* Budget-driven, 4-tier chat context compaction for live.html.
 *
 * Replaces arbitrary fixed message-count trimming with resource-aware
 * compaction that preserves task continuity across arbitrarily long
 * conversations and multi-object runs:
 *
 *   Tier 1: Strip stale camera frames (newest 1-2 views kept).
 *   Tier 2: Collapse verbose old tool-result JSON blobs into 1-line summaries.
 *   Tier 3: Drop completed earlier user tasks along real-user boundaries.
 *   Tier 4: Intra-task folding — pin the active user prompt, fold oldest middle
 *           tool turns into a deterministic progress digest.
 *
 * Resolved failures are NEVER carried forward as an active failure streak:
 * once a subsequent attempt succeeds, prior failures are cleared so past
 * retries never contribute to circuit breaking or confuse the model.
 */
(function (root, factory) {
  const api = factory();
  if (typeof module === "object" && module.exports) {
    module.exports = api;
  }
  if (root) {
    root.RebotChatContext = api;
  }
})(typeof window !== "undefined" ? window : globalThis, function () {
  "use strict";

  const SYNTHETIC_FRAME_TEXT = "A fresh camera frame, taken just now.";
  const DEFAULT_TOOL_SHRINK_CHARS = 220;
  const MAX_COMPLETED_ITEMS = 8;
  const MAX_UNRESOLVED_ITEMS = 5;

  function isRealUserTurn(message) {
    if (!message || message.role !== "user") return false;
    if (Array.isArray(message.content)) {
      const firstText = message.content.find((p) => p && p.type === "text");
      if (firstText && firstText.text === SYNTHETIC_FRAME_TEXT) return false;
    }
    return true;
  }

  function countFrames(messages) {
    let frames = 0;
    for (const message of messages || []) {
      if (!message || !Array.isArray(message.content)) continue;
      for (const part of message.content) {
        if (part && part.type === "image_url") frames += 1;
      }
    }
    return frames;
  }

  function pruneFrames(history, maxFrames) {
    const max = Math.max(0, Number.isFinite(maxFrames) ? maxFrames : 6);
    const frames = [];
    (history || []).forEach((message, index) => {
      if (!message || !Array.isArray(message.content)) return;
      message.content.forEach((part, at) => {
        if (part && part.type === "image_url") frames.push({ index: index, at: at });
      });
    });
    let removed = 0;
    while (frames.length > max) {
      const old = frames.shift();
      history[old.index].content[old.at] = { type: "text", text: "(older frame dropped)" };
      removed += 1;
    }
    return removed;
  }

  function estimateTokens(messages, overheadChars) {
    let chars = Math.max(0, Number(overheadChars) || 0);
    let images = 0;
    for (const message of messages || []) {
      if (!message) continue;
      if (typeof message.content === "string") {
        chars += message.content.length;
      } else if (Array.isArray(message.content)) {
        for (const part of message.content) {
          if (!part) continue;
          if (part.type === "text") chars += String(part.text || "").length;
          else if (part.type === "image_url") images += 1;
        }
      }
      if (Array.isArray(message.tool_calls)) {
        chars += JSON.stringify(message.tool_calls).length;
      }
    }
    return Math.ceil(chars / 3.5) + images * 1200;
  }

  function safeParseJson(text) {
    if (typeof text !== "string") return null;
    try {
      const parsed = JSON.parse(text);
      return parsed && typeof parsed === "object" ? parsed : null;
    } catch (_error) {
      return null;
    }
  }

  function classifyToolOutcome(toolName, parsed, rawArgs) {
    const name = String(toolName || "");
    const parsedArgs = typeof rawArgs === "string"
      ? safeParseJson(rawArgs)
      : (rawArgs && typeof rawArgs === "object" ? rawArgs : null);
    const isPhysTool = name === "move_arm" || name === "run_library_item";
    if (!parsed || typeof parsed !== "object") {
      const requestedExec = isPhysTool && Boolean(parsedArgs && parsedArgs.execute === true);
      return { ok: true, isExecution: requestedExec, label: name || "tool", effectStatus: "" };
    }
    const effectStatus = parsed.effect && typeof parsed.effect === "object"
      ? String(parsed.effect.status || "") : "";
    // A physical turn is strictly a move_arm(execute=true) or run_library_item(..., execute=true)
    // execution (not planning, not read-only localization/capture, and not a pre-motion `adjusted: true`).
    const isExecution = isPhysTool && parsed.adjusted !== true && (
      Boolean(parsedArgs && parsedArgs.execute === true)
      || Boolean(parsed.executed || parsed.grasp_missed || parsed.stopped || effectStatus)
    );
    const failed = parsed.ok === false
      || parsed.grasp_missed === true
      || (isExecution && effectStatus === "contradicted");
    return {
      ok: !failed,
      isExecution: isExecution,
      label: name || "tool",
      effectStatus: effectStatus,
    };
  }

  function defaultSummariseResult(result) {
    if (!result || typeof result !== "object") return "ok";
    if (result.ok === false) return "error: " + String(result.error || "failed").slice(0, 100);
    if (result.grasp_missed) return "grasp missed";
    if (result.executed) {
      const eff = result.effect && result.effect.status ? " (effect: " + result.effect.status + ")" : "";
      return "executed" + eff;
    }
    if (result.plan_id || result.duration_s) {
      return "planned" + (result.duration_s ? " " + Number(result.duration_s).toFixed(1) + "s" : "");
    }
    return "ok";
  }

  function createProgressState() {
    return {
      completed: [],
      unresolvedFailures: [],
    };
  }

  /**
   * Record one step into progressState.
   *
   * Critical invariant: whenever an attempt succeeds (ok === true), past
   * failures in `unresolvedFailures` are cleared so resolved retries never
   * carry forward into circuit breaking or look like an ongoing failure streak.
   */
  function recordProgressStep(progressState, entry) {
    if (!progressState || !entry) return;
    if (entry.ok) {
      progressState.unresolvedFailures = [];
      if (entry.milestone) {
        progressState.completed.push(String(entry.milestone).slice(0, 140));
        if (progressState.completed.length > MAX_COMPLETED_ITEMS) {
          progressState.completed.splice(0, progressState.completed.length - MAX_COMPLETED_ITEMS);
        }
      }
    } else if (entry.failure) {
      progressState.unresolvedFailures.push(String(entry.failure).slice(0, 140));
      if (progressState.unresolvedFailures.length > MAX_UNRESOLVED_ITEMS) {
        progressState.unresolvedFailures.splice(
          0,
          progressState.unresolvedFailures.length - MAX_UNRESOLVED_ITEMS
        );
      }
    }
  }

  function formatProgressNote(progressState, hadCompaction) {
    const parts = [];
    if (hadCompaction) {
      parts.push(
        "Earlier turns were compacted to fit the model context; continue from the latest messages and current frame."
      );
    }
    if (progressState && progressState.completed && progressState.completed.length) {
      parts.push("Completed earlier: " + progressState.completed.join("; ") + ".");
    }
    if (progressState && progressState.unresolvedFailures && progressState.unresolvedFailures.length) {
      parts.push(
        "Recent unresolved physical move failures since last successful move ("
        + progressState.unresolvedFailures.length + "): "
        + progressState.unresolvedFailures.join("; ") + "."
      );
    }
    return parts.join("\n");
  }

  // Group history[startIdx..] into atomic turn units so folding never splits
  // an assistant tool_calls message from its tool results or capture_view frame.
  function groupAtomicUnits(history, startIdx) {
    const units = [];
    let i = startIdx;
    while (i < history.length) {
      const msg = history[i];
      const start = i;
      i += 1;
      if (msg && msg.role === "assistant" && Array.isArray(msg.tool_calls) && msg.tool_calls.length) {
        while (i < history.length && history[i] && history[i].role === "tool") {
          i += 1;
        }
        while (i < history.length && history[i] && history[i].role === "user" && !isRealUserTurn(history[i])) {
          i += 1;
        }
      }
      units.push({ start: start, end: i });
    }
    return units;
  }

  function summariseUnitIntoProgress(history, start, end, progressState, summariseResult) {
    const callById = new Map();
    const summariser = typeof summariseResult === "function" ? summariseResult : defaultSummariseResult;
    let sawTool = false;
    for (let i = start; i < end; i += 1) {
      const msg = history[i];
      if (!msg) continue;
      if (msg.role === "assistant" && Array.isArray(msg.tool_calls)) {
        for (const call of msg.tool_calls) {
          if (call && call.id && call.function && call.function.name) {
            callById.set(call.id, {
              name: String(call.function.name),
              arguments: call.function.arguments,
            });
          }
        }
      } else if (msg.role === "tool") {
        sawTool = true;
        const callInfo = callById.get(msg.tool_call_id) || { name: "tool", arguments: null };
        const toolName = callInfo.name;
        const parsed = safeParseJson(msg.content);
        const outcome = classifyToolOutcome(toolName, parsed, callInfo.arguments);
        // Failure/success streak tracking applies strictly to physical turns
        // (move_arm(execute=true)); read-only & planning calls neither trigger
        // nor prematurely clear an active physical failure streak.
        if (!outcome.isExecution) continue;
        const text = parsed ? summariser(parsed) : String(msg.content || "").slice(0, 80);
        if (outcome.ok) {
          recordProgressStep(progressState, {
            ok: true,
            milestone: toolName + " -> " + text,
          });
        } else {
          recordProgressStep(progressState, {
            ok: false,
            failure: toolName + " -> " + text,
          });
        }
      }
    }
    if (!sawTool) {
      // Completed prior user task with no tools (or final assistant summary)
      for (let i = end - 1; i >= start; i -= 1) {
        const msg = history[i];
        if (msg && msg.role === "assistant" && typeof msg.content === "string" && msg.content.trim()) {
          recordProgressStep(progressState, {
            ok: true,
            milestone: "reply: " + msg.content.trim().slice(0, 90),
          });
          break;
        }
      }
    }
  }

  function shrinkOldToolResults(history, keepRecentUnits, summariseResult) {
    const units = groupAtomicUnits(history, 0);
    const cutoffUnit = Math.max(0, units.length - Math.max(1, keepRecentUnits));
    const cutoffIndex = cutoffUnit < units.length ? units[cutoffUnit].start : history.length;
    const summariser = typeof summariseResult === "function" ? summariseResult : defaultSummariseResult;
    let shrunk = 0;
    for (let i = 0; i < cutoffIndex; i += 1) {
      const msg = history[i];
      if (!msg || msg.role !== "tool" || typeof msg.content !== "string") continue;
      if (msg.content.length <= DEFAULT_TOOL_SHRINK_CHARS) continue;
      const parsed = safeParseJson(msg.content);
      if (!parsed || parsed.compacted) continue;
      const compact = {
        ok: parsed.ok !== false,
        compacted: true,
        summary: String(summariser(parsed) || "").slice(0, 140),
      };
      if (parsed.executed !== undefined) compact.executed = Boolean(parsed.executed);
      if (parsed.grasp_missed) compact.grasp_missed = true;
      if (parsed.effect && parsed.effect.status) compact.effect = { status: parsed.effect.status };
      const encoded = JSON.stringify(compact);
      if (encoded.length < msg.content.length) {
        msg.content = encoded;
        shrunk += 1;
      }
    }
    return shrunk;
  }

  function historyHasSuccessfulPhysicalMove(history) {
    const callById = new Map();
    for (const msg of history || []) {
      if (!msg) continue;
      if (msg.role === "assistant") {
        if (Array.isArray(msg.tool_calls) && msg.tool_calls.length) {
          for (const call of msg.tool_calls) {
            if (call && call.id && call.function && call.function.name) {
              callById.set(call.id, {
                name: String(call.function.name),
                arguments: call.function.arguments,
              });
            }
          }
        } else if (typeof msg.content === "string" && msg.content.trim()) {
          // A completed assistant reply (no further tool calls) ends the prior attempt.
          return true;
        }
      } else if (msg.role === "tool") {
        const callInfo = callById.get(msg.tool_call_id) || { name: "tool", arguments: null };
        const parsed = safeParseJson(msg.content);
        const outcome = classifyToolOutcome(callInfo.name, parsed, callInfo.arguments);
        if (outcome.isExecution && outcome.ok) {
          return true;
        }
      }
    }
    return false;
  }

  function compactHistory(history, options) {
    const opts = options || {};
    const targetTokens = Math.max(1024, Number(opts.targetTokens) || 12000);
    const overheadChars = Math.max(0, Number(opts.overheadChars) || 0);
    const maxMessages = Math.max(16, Number(opts.maxMessages) || 200);
    const keepRecentFrames = Number.isFinite(opts.keepRecentFrames) ? opts.keepRecentFrames : 2;
    const keepRecentToolTurns = Number.isFinite(opts.keepRecentToolTurns) ? opts.keepRecentToolTurns : 4;
    const progressState = opts.progressState || createProgressState();
    const summariseResult = opts.summariseResult;

    const framesBefore = countFrames(history);
    let droppedMessages = 0;
    let shrunkTools = 0;
    let foldedUnits = 0;
    let highestTier = 0;

    function overBudget() {
      return estimateTokens(history, overheadChars) > targetTokens || history.length > maxMessages;
    }

    // Tier 1: Strip stale camera frames (newest 2 first, then newest 1 if still over).
    if (overBudget() && countFrames(history) > keepRecentFrames) {
      if (pruneFrames(history, keepRecentFrames) > 0) highestTier = 1;
    }
    if (overBudget() && countFrames(history) > 1) {
      if (pruneFrames(history, 1) > 0) highestTier = 1;
    }

    // Tier 2: Collapse verbose old tool payloads to concise 1-line summaries.
    if (overBudget()) {
      const s = shrinkOldToolResults(history, keepRecentToolTurns, summariseResult);
      if (s > 0) {
        shrunkTools += s;
        highestTier = 2;
      }
    }

    // Tier 3: Drop whole completed earlier user tasks along isRealUserTurn boundaries.
    while (overBudget()) {
      const nextUser = history.findIndex((msg, idx) => idx > 0 && isRealUserTurn(msg));
      if (nextUser <= 0) break;
      summariseUnitIntoProgress(history, 0, nextUser, progressState, summariseResult);
      history.splice(0, nextUser);
      droppedMessages += nextUser;
      highestTier = 3;
    }

    // Tier 4: Intra-task sliding fold — pin history[0] (the active real user prompt)
    // and fold the oldest middle atomic tool units into the progress digest.
    if (overBudget() && history.length > 2) {
      const pinStart = isRealUserTurn(history[0]) ? 1 : 0;
      const keepTail = 2;
      while (overBudget()) {
        const units = groupAtomicUnits(history, pinStart);
        if (units.length <= keepTail) break;
        const oldest = units[0];
        summariseUnitIntoProgress(history, oldest.start, oldest.end, progressState, summariseResult);
        const count = oldest.end - oldest.start;
        history.splice(oldest.start, count);
        droppedMessages += count;
        foldedUnits += 1;
        highestTier = 4;
      }
      // Last-resort: if still over budget with 2 units left, fold down to 1 tail unit.
      while (overBudget()) {
        const units = groupAtomicUnits(history, pinStart);
        if (units.length <= 1) break;
        const oldest = units[0];
        summariseUnitIntoProgress(history, oldest.start, oldest.end, progressState, summariseResult);
        const count = oldest.end - oldest.start;
        history.splice(oldest.start, count);
        droppedMessages += count;
        foldedUnits += 1;
        highestTier = 4;
      }
    }

    // If any turn still remaining in live `history` (which comes strictly AFTER
    // any folded/dropped prefix) is a successful physical move (or completed task
    // reply), every folded physical failure before it is already resolved and
    // must not remain in `unresolvedFailures`. Read-only/planning calls in live
    // history do NOT clear unresolved physical failures.
    if (progressState.unresolvedFailures.length > 0 && historyHasSuccessfulPhysicalMove(history)) {
      progressState.unresolvedFailures = [];
    }

    const droppedFrames = framesBefore - countFrames(history);
    const changed = droppedMessages > 0 || droppedFrames > 0 || shrunkTools > 0;
    const contextNote = (droppedMessages > 0 || foldedUnits > 0)
      ? formatProgressNote(progressState, true)
      : formatProgressNote(progressState, false);

    return {
      changed: changed,
      droppedMessages: droppedMessages,
      droppedFrames: droppedFrames,
      shrunkTools: shrunkTools,
      foldedUnits: foldedUnits,
      tier: highestTier,
      contextNote: contextNote,
      progressState: progressState,
    };
  }

  return {
    isRealUserTurn: isRealUserTurn,
    countFrames: countFrames,
    pruneFrames: pruneFrames,
    estimateTokens: estimateTokens,
    classifyToolOutcome: classifyToolOutcome,
    createProgressState: createProgressState,
    recordProgressStep: recordProgressStep,
    formatProgressNote: formatProgressNote,
    shrinkOldToolResults: shrinkOldToolResults,
    compactHistory: compactHistory,
  };
});
