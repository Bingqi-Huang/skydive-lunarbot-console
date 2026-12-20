import React, { useEffect, useRef, useState } from "react";
import type { CameraId, DepthQueryResponse } from "../types";

interface CameraPanelProps {
  cameraId: CameraId;
  title: string;
  subtitle?: string;
  armed?: boolean;
  showDepthToggle?: boolean;
  onImageClick?: (u: number, v: number) => void;
  onQueryDepth?: (cameraId: CameraId, u: number, v: number) => Promise<DepthQueryResponse>;
  className?: string;
}

interface Marker {
  x: number;
  y: number;
  text: string | null;
}

let streamMountSeq = 0;

export const CameraPanel: React.FC<CameraPanelProps> = ({
  cameraId,
  title,
  subtitle,
  armed = false,
  showDepthToggle = false,
  onImageClick,
  onQueryDepth,
  className = "",
}) => {
  const [depthMode, setDepthMode] = useState(false);
  const [showReticle, setShowReticle] = useState(true);
  const [expanded, setExpanded] = useState(false);
  const [streamRev, setStreamRev] = useState(0);
  const [marker, setMarker] = useState<Marker | null>(null);
  const viewRef = useRef<HTMLDivElement | null>(null);
  const imgRef = useRef<HTMLImageElement | null>(null);
  const retryTimerRef = useRef<number | null>(null);

  const baseSrc = depthMode ? `/streams/${cameraId}/depth` : `/streams/${cameraId}/rgb`;

  // Explicitly manage MJPEG <img> src with a unique per-mount cache-buster so Chromium:
  // 1) never coalesces an unmounting stream with a newly mounted panel for the same camera (e.g. Explore -> Manipulate),
  // 2) immediately aborts the underlying HTTP/1.1 multipart stream on unmount, and
  // 3) auto-retries if the console proxy or network drops.
  useEffect(() => {
    const img = imgRef.current;
    if (!img) return;
    streamMountSeq += 1;
    const uniqueSrc = `${baseSrc}?t=${Date.now()}_${streamMountSeq}_${streamRev}`;
    img.src = uniqueSrc;
    return () => {
      if (retryTimerRef.current !== null) {
        window.clearTimeout(retryTimerRef.current);
        retryTimerRef.current = null;
      }
      img.src = "";
      img.removeAttribute("src");
    };
  }, [baseSrc, streamRev]);

  const handleImgError = () => {
    if (retryTimerRef.current !== null) return;
    retryTimerRef.current = window.setTimeout(() => {
      retryTimerRef.current = null;
      setStreamRev((r) => r + 1);
    }, 800);
  };

  useEffect(() => {
    if (!marker) return;
    const t = window.setTimeout(() => setMarker(null), 4000);
    return () => window.clearTimeout(t);
  }, [marker]);

  useEffect(() => {
    setMarker(null);
  }, [expanded, depthMode]);

  useEffect(() => {
    if (!expanded) return;
    const onKey = (e: KeyboardEvent) => {
      if (e.key === "Escape") setExpanded(false);
    };
    window.addEventListener("keydown", onKey);
    return () => window.removeEventListener("keydown", onKey);
  }, [expanded]);

  const handleClick = async (e: React.MouseEvent<HTMLDivElement>) => {
    const view = viewRef.current;
    const img = imgRef.current;
    if (!view || !img) return;

    // Map the click onto the letterboxed image content (object-fit: contain).
    const rect = view.getBoundingClientRect();
    const nw = img.naturalWidth || 640;
    const nh = img.naturalHeight || 480;
    const scale = Math.min(rect.width / nw, rect.height / nh);
    const dw = nw * scale;
    const dh = nh * scale;
    const ox = (rect.width - dw) / 2;
    const oy = (rect.height - dh) / 2;
    const lx = e.clientX - rect.left;
    const ly = e.clientY - rect.top;
    const u = (lx - ox) / dw;
    const v = (ly - oy) / dh;
    if (u < 0 || u > 1 || v < 0 || v > 1) return;

    setMarker({ x: lx, y: ly, text: null });
    onImageClick?.(u, v);

    if (onQueryDepth && (depthMode || !onImageClick)) {
      try {
        const res = await onQueryDepth(cameraId, u, v);
        if (res.valid && res.depth_m !== null) {
          setMarker({ x: lx, y: ly, text: `${res.depth_m.toFixed(2)} m` });
        }
      } catch {
        // depth probe is best-effort
      }
    }
  };

  return (
    <>
      {expanded && <div className="cam-backdrop" onClick={() => setExpanded(false)} />}
      <section className={`cam ${expanded ? "expanded" : ""} ${className}`}>
        <header className="cam-head">
          <div className="cam-title">
            <span className="cam-title-main">{title}</span>
            {subtitle ? <span className={`cam-sub ${armed ? "armed" : ""}`}>{subtitle}</span> : null}
          </div>
          <div className="cam-tools">
            {showDepthToggle && (
              <button
                type="button"
                className={`tool tool-depth ${depthMode ? "on" : ""}`}
                aria-pressed={depthMode}
                title={depthMode ? "当前为深度图，点击切回彩色画面" : "切换到深度图视角"}
                onClick={() => setDepthMode((d) => !d)}
              >
                深度
              </button>
            )}
            <button
              type="button"
              className={`tool ${showReticle ? "on" : ""}`}
              aria-pressed={showReticle}
              title={showReticle ? "隐藏中心准星" : "显示中心准星"}
              onClick={() => setShowReticle((r) => !r)}
            >
              准星
            </button>
            <button
              type="button"
              className={`tool ${expanded ? "on" : ""}`}
              aria-pressed={expanded}
              title={expanded ? "退出全屏放大 (Esc)" : "放大查看画面"}
              onClick={() => setExpanded((x) => !x)}
            >
              {expanded ? "收起" : "放大"}
            </button>
          </div>
        </header>

        <div className="cam-view" ref={viewRef} onClick={handleClick}>
          <img ref={imgRef} alt={title} className="cam-img" draggable={false} onError={handleImgError} />
          {showReticle && <div className="reticle" aria-hidden="true" />}
          {marker && (
            <>
              <div className="probe-dot" style={{ left: marker.x, top: marker.y }} />
              {marker.text && (
                <div className="probe-tag" style={{ left: marker.x, top: marker.y }}>
                  {marker.text}
                </div>
              )}
            </>
          )}
        </div>
      </section>
    </>
  );
};
