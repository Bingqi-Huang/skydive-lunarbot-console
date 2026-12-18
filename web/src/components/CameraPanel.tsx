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
  const [marker, setMarker] = useState<Marker | null>(null);
  const viewRef = useRef<HTMLDivElement | null>(null);
  const imgRef = useRef<HTMLImageElement | null>(null);

  const src = depthMode ? `/streams/${cameraId}/depth` : `/streams/${cameraId}/rgb`;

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
            {title}
            {subtitle ? <span className={`cam-sub ${armed ? "armed" : ""}`}>{subtitle}</span> : null}
          </div>
          <div className="cam-tools">
            {showDepthToggle && (
              <button type="button" className={`tool ${depthMode ? "on" : ""}`} onClick={() => setDepthMode((d) => !d)}>
                深度
              </button>
            )}
            <button type="button" className={`tool ${showReticle ? "on" : ""}`} onClick={() => setShowReticle((r) => !r)}>
              准星
            </button>
            <button type="button" className="tool" onClick={() => setExpanded((x) => !x)}>
              {expanded ? "收起" : "放大"}
            </button>
          </div>
        </header>

        <div className="cam-view" ref={viewRef} onClick={handleClick}>
          <img ref={imgRef} src={src} alt={title} className="cam-img" draggable={false} />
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
