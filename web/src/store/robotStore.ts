import { useCallback, useEffect, useRef, useState } from "react";
import type {
  ActionLogEntry,
  ActionReceipt,
  DepthQueryResponse,
  OccupancyMapMeta,
  SavedMapSummary,
  SemanticLandmark,
  TelemetryFrame,
} from "../types";

export interface RobotConsoleClient {
  wsConnected: boolean;
  telemetry: TelemetryFrame | null;
  landmarks: SemanticLandmark[];
  history: ActionLogEntry[];
  mapMeta: OccupancyMapMeta | null;
  mapReloadKey: number;
  sendCommand: (payload: Record<string, unknown>) => Promise<ActionReceipt>;
  sendStream: (payload: Record<string, unknown>) => void;
  engageEStop: (reason?: string) => Promise<void>;
  releaseEStop: () => Promise<void>;
  annotateSemantic: (body: Record<string, unknown>) => Promise<SemanticLandmark>;
  deleteSemantic: (id: string) => Promise<void>;
  queryDepth: (cameraId: string, u: number, v: number) => Promise<DepthQueryResponse>;
  refreshMap: () => Promise<void>;
  listSavedMaps: () => Promise<SavedMapSummary[]>;
  saveMapBundle: (name: string) => Promise<SavedMapSummary>;
  loadMapBundle: (name: string) => Promise<SavedMapSummary>;
  useLiveMap: () => Promise<void>;
}

export function useRobotConsole(): RobotConsoleClient {
  const [wsConnected, setWsConnected] = useState(false);
  const [telemetry, setTelemetry] = useState<TelemetryFrame | null>(null);
  const [landmarks, setLandmarks] = useState<SemanticLandmark[]>([]);
  const [history, setHistory] = useState<ActionLogEntry[]>([]);
  const [mapMeta, setMapMeta] = useState<OccupancyMapMeta | null>(null);
  const [mapReloadKey, setMapReloadKey] = useState(1);
  const wsRef = useRef<WebSocket | null>(null);
  const lastMapVersionRef = useRef<number>(0);

  const refreshMap = useCallback(async () => {
    try {
      const resp = await fetch("/api/map/meta");
      if (resp.ok) {
        const meta: OccupancyMapMeta = await resp.json();
        lastMapVersionRef.current = meta.version;
        setMapMeta(meta);
        setMapReloadKey((k) => k + 1);
      }
    } catch {
      // ignore transient network errors during startup
    }
  }, []);

  useEffect(() => {
    refreshMap();
  }, [refreshMap]);

  useEffect(() => {
    let alive = true;
    let retryTimer: number | undefined;

    const connect = () => {
      const proto = window.location.protocol === "https:" ? "wss" : "ws";
      const ws = new WebSocket(`${proto}://${window.location.host}/ws/console`);
      wsRef.current = ws;

      ws.onopen = () => {
        if (alive) setWsConnected(true);
      };
      ws.onmessage = (ev) => {
        if (!alive) return;
        try {
          const msg = JSON.parse(ev.data);
          if (msg.type === "console_state") {
            const t: TelemetryFrame = msg.telemetry;
            setTelemetry(t);
            setLandmarks(msg.landmarks || []);
            setHistory(msg.history || []);
            if (lastMapVersionRef.current > 0 && t.map_version !== lastMapVersionRef.current) {
              lastMapVersionRef.current = t.map_version;
              refreshMap();
            }
          }
        } catch {
          // ignore malformed frames
        }
      };
      ws.onclose = () => {
        if (!alive) return;
        setWsConnected(false);
        wsRef.current = null;
        retryTimer = window.setTimeout(connect, 1000);
      };
      ws.onerror = () => {
        ws.close();
      };
    };

    connect();
    return () => {
      alive = false;
      if (retryTimer) window.clearTimeout(retryTimer);
      wsRef.current?.close();
    };
  }, [refreshMap]);

  const sendCommand = useCallback(async (payload: Record<string, unknown>): Promise<ActionReceipt> => {
    const resp = await fetch("/api/command", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ request_id: "ui_" + Date.now().toString(36), payload }),
    });
    return resp.json();
  }, []);

  const sendStream = useCallback(
    (payload: Record<string, unknown>) => {
      const ws = wsRef.current;
      if (ws && ws.readyState === WebSocket.OPEN) {
        ws.send(JSON.stringify({ request_id: "stream", payload }));
      } else {
        void sendCommand(payload);
      }
    },
    [sendCommand]
  );

  const engageEStop = useCallback(async (reason = "operator_ui") => {
    await fetch(`/api/estop?reason=${encodeURIComponent(reason)}`, { method: "POST" });
  }, []);

  const releaseEStop = useCallback(async () => {
    await fetch("/api/estop/release", { method: "POST" });
  }, []);

  const annotateSemantic = useCallback(async (body: Record<string, unknown>): Promise<SemanticLandmark> => {
    const resp = await fetch("/api/semantics/annotate", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(body),
    });
    if (!resp.ok) throw new Error(await resp.text());
    return resp.json();
  }, []);

  const deleteSemantic = useCallback(async (id: string) => {
    await fetch(`/api/semantics/${encodeURIComponent(id)}`, { method: "DELETE" });
  }, []);

  const queryDepth = useCallback(async (cameraId: string, u: number, v: number): Promise<DepthQueryResponse> => {
    const resp = await fetch(`/api/cameras/${cameraId}/depth_at?u=${u.toFixed(4)}&v=${v.toFixed(4)}`);
    return resp.json();
  }, []);

  const listSavedMaps = useCallback(async (): Promise<SavedMapSummary[]> => {
    const resp = await fetch("/api/maps");
    return resp.ok ? resp.json() : [];
  }, []);

  const saveMapBundle = useCallback(async (name: string): Promise<SavedMapSummary> => {
    const resp = await fetch("/api/maps/save", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ name }),
    });
    if (!resp.ok) throw new Error(await resp.text());
    return resp.json();
  }, []);

  const loadMapBundle = useCallback(
    async (name: string): Promise<SavedMapSummary> => {
      const resp = await fetch(`/api/maps/load/${encodeURIComponent(name)}`, { method: "POST" });
      if (!resp.ok) throw new Error(await resp.text());
      const res = await resp.json();
      await refreshMap();
      return res;
    },
    [refreshMap]
  );

  const useLiveMap = useCallback(async () => {
    await fetch("/api/maps/live", { method: "POST" });
    await refreshMap();
  }, [refreshMap]);

  return {
    wsConnected,
    telemetry,
    landmarks,
    history,
    mapMeta,
    mapReloadKey,
    sendCommand,
    sendStream,
    engageEStop,
    releaseEStop,
    annotateSemantic,
    deleteSemantic,
    queryDepth,
    refreshMap,
    listSavedMaps,
    saveMapBundle,
    loadMapBundle,
    useLiveMap,
  };
}
