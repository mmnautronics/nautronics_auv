import type { Immutable, MessageEvent, PanelExtensionContext } from "@foxglove/extension";
import { useEffect, useLayoutEffect, useRef, useState } from "react";

export type Latest = Record<string, { message: unknown; receivedAt: number } | undefined>;

/**
 * Subscribes to topics and keeps the newest message of each, stamped with the
 * local time it arrived (used for "no data" warnings). Only real messages from
 * the data source are ever stored here.
 */
export function useLatestMessages(
  context: PanelExtensionContext,
  topics: readonly string[],
): { latest: Latest; topicNames: Set<string> } {
  const latestRef = useRef<Latest>({});
  const [, setVersion] = useState(0);
  const [topicNames, setTopicNames] = useState<Set<string>>(new Set());
  const [renderDone, setRenderDone] = useState<(() => void) | undefined>();
  const key = topics.join("|");

  useLayoutEffect(() => {
    context.onRender = (renderState, done) => {
      setRenderDone(() => done);
      const frame = renderState.currentFrame as Immutable<MessageEvent[]> | undefined;
      if (frame && frame.length > 0) {
        const now = Date.now();
        for (const ev of frame) {
          latestRef.current[ev.topic] = { message: ev.message, receivedAt: now };
        }
        setVersion((v) => v + 1);
      }
      if (renderState.topics) {
        setTopicNames(new Set(renderState.topics.map((t) => t.name)));
      }
    };
    context.watch("currentFrame");
    context.watch("topics");
  }, [context]);

  useEffect(() => {
    context.subscribe(key.split("|").filter(Boolean).map((topic) => ({ topic })));
  }, [context, key]);

  useEffect(() => {
    renderDone?.();
  }, [renderDone]);

  return { latest: latestRef.current, topicNames };
}

/** Re-render every periodMs (for clocks and staleness indicators). */
export function useTicker(periodMs: number): number {
  const [now, setNow] = useState(Date.now());
  useEffect(() => {
    const id = setInterval(() => {
      setNow(Date.now());
    }, periodMs);
    return () => {
      clearInterval(id);
    };
  }, [periodMs]);
  return now;
}

export function msg<T>(latest: Latest, topic: string): T | undefined {
  return latest[topic]?.message as T | undefined;
}
