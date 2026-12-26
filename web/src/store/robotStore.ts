import { useCallback, useEffect, useRef, useState } from "react";
import type {
  ActionLogEntry,
  ActionReceipt,
  DepthQueryResponse,
  OccupancyMapMeta,
  RemoteMapInfo,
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
  estopAlert: string | null;
  clearEStopAlert: () => void;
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
  listRemoteMaps: () => Promise<RemoteMapInfo[]>;
  selectRemoteMap: (mapName: string, startNav?: boolean) => Promise<{ ok: boolean; message?: string }>;
  finishMapping: (mapName: string) => Promise<{ ok: boolean; message?: string; loaded_remote?: boolean }>;
  resetLiveMap: () => Promise<{ ok: boolean; message?: string }>;
  setInitialPose: (x: number, y: number, yaw?: number) => Promise<ActionReceipt>;
}

export function useRobotConsole(): RobotConsoleClient {
  const [wsConnected, setWsConnected] = useState(false);
  const [telemetry, setTelemetry] = useState<TelemetryFrame | null>(null);
  const [landmarks, setLandmarks] = useState<SemanticLandmark[]>([]);
  const [history, setHistory] = useState<ActionLogEntry[]>([]);
  const [mapMeta, setMapMeta] = useState<OccupancyMapMeta | null>(null);
  const [mapReloadKey, setMapReloadKey] = useState(1);
  const [estopAlert, setEstopAlert] = useState<string | null>(null);
  const wsRef = useRef<WebSocket | null>(null);
  const lastMapVersionRef = useRef<number>(-1);
  const lastAutoMapRefreshRef = useRef<number>(0);
  const reqSeqRef = useRef<number>(0);
  const pendingCmdsRef = useRef<
    Map<
      string,
      {
        resolve: (receipt: ActionReceipt) => void;
        timer: number;
        cmd: string;
      }
    >
  >(new Map());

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
          if (msg.type === "receipt" && typeof msg.request_id === "string") {
            const entry = pendingCmdsRef.current.get(msg.request_id);
            if (entry) {
              window.clearTimeout(entry.timer);
              pendingCmdsRef.current.delete(msg.request_id);
              entry.resolve(msg as ActionReceipt);
            }
          } else if (msg.type === "console_state") {
            const t: TelemetryFrame = msg.telemetry;
            setTelemetry(t);
            setLandmarks(msg.landmarks || []);
            setHistory(msg.history || []);
            if (lastMapVersionRef.current >= 0 && t.map_version !== lastMapVersionRef.current) {
              const nowMs = Date.now();
              if (nowMs - lastAutoMapRefreshRef.current >= 1500) {
                lastAutoMapRefreshRef.current = nowMs;
                lastMapVersionRef.current = t.map_version;
                void refreshMap();
              }
            } else if (lastMapVersionRef.current < 0) {
              lastMapVersionRef.current = t.map_version;
              lastAutoMapRefreshRef.current = Date.now();
            }
          }
        } catch {
          // ignore malformed frames
        }
      };
      ws.onclose = () => {
        for (const [reqId, entry] of pendingCmdsRef.current.entries()) {
          window.clearTimeout(entry.timer);
          entry.resolve({
            type: "receipt",
            request_id: reqId,
            ok: false,
            cmd: entry.cmd,
            message: "控制连接已断开，请重试",
            clamped: false,
            details: {},
          });
        }
        pendingCmdsRef.current.clear();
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

  const sendCommand = useCallback(async (payload: Record<string, unknown>, timeoutMs = 8000): Promise<ActionReceipt> => {
    reqSeqRef.current += 1;
    const requestId = `ui_${Date.now().toString(36)}_${reqSeqRef.current.toString(36)}`;
    const cmd = typeof payload.cmd === "string" ? payload.cmd : "unknown";
    const ws = wsRef.current;

    // Prefer already-open WebSocket so discrete commands & E-Stop are immune to HTTP/1.1 MJPEG pool exhaustion.
    if (ws && ws.readyState === WebSocket.OPEN) {
      return new Promise<ActionReceipt>((resolve) => {
        const timer = window.setTimeout(() => {
          pendingCmdsRef.current.delete(requestId);
          resolve({
            type: "receipt",
            request_id: requestId,
            ok: false,
            cmd,
            message: "指令响应超时，请检查后端连接",
            clamped: false,
            details: { timeout: true },
          });
        }, timeoutMs);
        pendingCmdsRef.current.set(requestId, { resolve, timer, cmd });
        try {
          ws.send(JSON.stringify({ request_id: requestId, payload }));
        } catch (err) {
          window.clearTimeout(timer);
          pendingCmdsRef.current.delete(requestId);
          resolve({
            type: "receipt",
            request_id: requestId,
            ok: false,
            cmd,
            message: `控制通道发送失败: ${err instanceof Error ? err.message : String(err)}`,
            clamped: false,
            details: {},
          });
        }
      });
    }

    // Fallback to HTTP when WS is not connected, bounded with an explicit abort timeout.
    const controller = new AbortController();
    const timer = window.setTimeout(() => controller.abort(), timeoutMs);
    try {
      const resp = await fetch("/api/command", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ request_id: requestId, payload }),
        signal: controller.signal,
      });
      return await resp.json();
    } catch (err) {
      const isAbort = err instanceof DOMException && err.name === "AbortError";
      return {
        type: "receipt",
        request_id: requestId,
        ok: false,
        cmd,
        message: isAbort
          ? "指令响应超时（HTTP 通道拥塞或未连通）"
          : `指令发送失败: ${err instanceof Error ? err.message : String(err)}`,
        clamped: false,
        details: { timeout: isAbort },
      };
    } finally {
      window.clearTimeout(timer);
    }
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

  const clearEStopAlert = useCallback(() => {
    setEstopAlert(null);
  }, []);

  const engageEStop = useCallback(
    async (reason = "operator_ui") => {
      const parseEStopErrors = (data: {
        errors?: unknown;
        stop_results?: Record<string, unknown>;
      } | null): string[] => {
        const errorsList: string[] = [];
        if (data && Array.isArray(data.errors) && data.errors.length > 0) {
          for (const item of data.errors) {
            if (typeof item === "string" && item.trim()) {
              errorsList.push(item.trim());
            } else if (item && typeof item === "object") {
              errorsList.push(JSON.stringify(item));
            }
          }
        }
        if (errorsList.length === 0 && data?.stop_results && typeof data.stop_results === "object") {
          for (const [actuator, result] of Object.entries(data.stop_results)) {
            if (result === false) {
              errorsList.push(actuator);
            } else if (result && typeof result === "object" && (result as { ok?: boolean }).ok === false) {
              const errDetail =
                (result as { error?: string; message?: string }).error ||
                (result as { error?: string; message?: string }).message;
              errorsList.push(errDetail ? `${actuator}（${errDetail}）` : actuator);
            }
          }
        }
        return errorsList;
      };

      const ws = wsRef.current;
      if (ws && ws.readyState === WebSocket.OPEN) {
        const rec = await sendCommand({ cmd: "estop", engage: true, reason }, 6000);
        const details = (rec.details || null) as {
          ok?: boolean;
          errors?: unknown;
          stop_results?: Record<string, unknown>;
        } | null;
        const errorsList = parseEStopErrors(details);
        if (!rec.ok || details?.ok === false || errorsList.length > 0) {
          if (errorsList.length > 0) {
            setEstopAlert(`急停部分机构未确认停机：${errorsList.join("；")}`);
          } else {
            setEstopAlert(`急停执行异常：${rec.message || "未知错误"}`);
          }
        } else {
          setEstopAlert(null);
        }
        return;
      }

      try {
        const resp = await fetch(`/api/estop?reason=${encodeURIComponent(reason)}`, { method: "POST" });
        let data: {
          ok?: boolean;
          errors?: unknown;
          stop_results?: Record<string, unknown>;
          message?: string;
          detail?: string;
        } | null = null;
        try {
          data = await resp.json();
        } catch {
          data = null;
        }
        const errorsList = parseEStopErrors(data);
        const failed = !resp.ok || data?.ok === false || errorsList.length > 0;
        if (failed) {
          if (errorsList.length > 0) {
            setEstopAlert(`急停部分机构未确认停机：${errorsList.join("；")}`);
          } else {
            const detail = data?.message || data?.detail || `HTTP ${resp.status}`;
            setEstopAlert(`急停执行异常：${detail}`);
          }
        } else {
          setEstopAlert(null);
        }
      } catch (err) {
        const detail = err instanceof Error ? err.message : String(err);
        setEstopAlert(`急停请求发送失败（请检查网络连接或手动拍下急停）：${detail}`);
      }
    },
    [sendCommand]
  );

  const releaseEStop = useCallback(async () => {
    const ws = wsRef.current;
    if (ws && ws.readyState === WebSocket.OPEN) {
      const rec = await sendCommand({ cmd: "estop", engage: false }, 6000);
      if (!rec.ok) {
        setEstopAlert(rec.message || "无法解除急停（请检查后端故障状态）");
      } else {
        setEstopAlert(null);
      }
      return;
    }

    try {
      const resp = await fetch("/api/estop/release", { method: "POST" });
      let data: { ok?: boolean; message?: string; detail?: string } | null = null;
      try {
        data = await resp.json();
      } catch {
        data = null;
      }
      if (!resp.ok || data?.ok === false) {
        setEstopAlert(data?.message || data?.detail || "无法解除急停（请检查后端故障状态）");
      } else {
        setEstopAlert(null);
      }
    } catch (err) {
      const detail = err instanceof Error ? err.message : String(err);
      setEstopAlert(`无法解除急停（请求失败）：${detail}`);
    }
  }, [sendCommand]);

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

  const listRemoteMaps = useCallback(async (): Promise<RemoteMapInfo[]> => {
    try {
      const resp = await fetch("/api/maps/remote");
      return resp.ok ? resp.json() : [];
    } catch {
      return [];
    }
  }, []);

  const selectRemoteMap = useCallback(
    async (mapName: string, startNav = false): Promise<{ ok: boolean; message?: string }> => {
      const resp = await fetch("/api/maps/remote/select", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ map_name: mapName, start_nav: startNav }),
      });
      const res = await resp.json();
      if (res.ok) {
        await refreshMap();
      }
      return res;
    },
    [refreshMap]
  );

  const finishMapping = useCallback(
    async (mapName: string): Promise<{ ok: boolean; message?: string; loaded_remote?: boolean }> => {
      const resp = await fetch("/api/mapping/finish", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ map_name: mapName }),
      });
      const res = await resp.json();
      if (res.ok) {
        await refreshMap();
      }
      return res;
    },
    [refreshMap]
  );

  const resetLiveMap = useCallback(async (): Promise<{ ok: boolean; message?: string }> => {
    const resp = await fetch("/api/mapping/reset", { method: "POST" });
    const res = await resp.json();
    if (res.ok) {
      await refreshMap();
    }
    return res;
  }, [refreshMap]);

  const setInitialPose = useCallback(
    async (x: number, y: number, yaw = 0): Promise<ActionReceipt> => {
      return sendCommand({ cmd: "nav_initial_pose", x, y, yaw });
    },
    [sendCommand]
  );

  return {
    wsConnected,
    telemetry,
    landmarks,
    history,
    mapMeta,
    mapReloadKey,
    estopAlert,
    clearEStopAlert,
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
    listRemoteMaps,
    selectRemoteMap,
    finishMapping,
    resetLiveMap,
    setInitialPose,
  };
}
