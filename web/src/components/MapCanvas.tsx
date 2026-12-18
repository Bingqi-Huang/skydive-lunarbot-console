import React, { useEffect, useRef, useState } from "react";
import type { OccupancyMapMeta, Pose2D, SemanticLandmark } from "../types";

interface MapCanvasProps {
  meta: OccupancyMapMeta | null;
  reloadKey: number;
  robotPose: Pose2D | null;
  scanPoints: [number, number][];
  pathPoints: [number, number][];
  goalPose: Pose2D | null;
  landmarks: SemanticLandmark[];
  interactive?: boolean;
  onClickWorld?: (x: number, y: number) => void;
  pendingPoint?: { x: number; y: number } | null;
  showLabels?: boolean;
}

const PAD = 10;
const ROBOT_RADIUS_M = 0.35;

// Recolor ROS occupancy grid (0 = occupied, 205 = unknown, 254 = free) into a soft neutral palette.
function recolorOccupancy(img: HTMLImageElement): HTMLCanvasElement {
  const off = document.createElement("canvas");
  off.width = img.naturalWidth;
  off.height = img.naturalHeight;
  const ctx = off.getContext("2d");
  if (!ctx) return off;
  ctx.drawImage(img, 0, 0);
  const data = ctx.getImageData(0, 0, off.width, off.height);
  const px = data.data;
  for (let i = 0; i < px.length; i += 4) {
    const v = px[i];
    let c: [number, number, number];
    if (v < 50) c = [201, 192, 178];
    else if (v < 230) c = [238, 234, 226];
    else c = [253, 252, 249];
    px[i] = c[0];
    px[i + 1] = c[1];
    px[i + 2] = c[2];
    px[i + 3] = 255;
  }
  ctx.putImageData(data, 0, 0);
  return off;
}

function layoutFor(meta: OccupancyMapMeta, cw: number, ch: number) {
  const scale = Math.min((cw - PAD * 2) / meta.width, (ch - PAD * 2) / meta.height);
  const ox = (cw - meta.width * scale) / 2;
  const oy = (ch - meta.height * scale) / 2;
  return { scale, ox, oy };
}

export const MapCanvas: React.FC<MapCanvasProps> = ({
  meta,
  reloadKey,
  robotPose,
  scanPoints,
  pathPoints,
  goalPose,
  landmarks,
  interactive = false,
  onClickWorld,
  pendingPoint,
  showLabels = true,
}) => {
  const wrapRef = useRef<HTMLDivElement | null>(null);
  const canvasRef = useRef<HTMLCanvasElement | null>(null);
  const [mapLayer, setMapLayer] = useState<HTMLCanvasElement | null>(null);
  const [size, setSize] = useState({ w: 0, h: 0 });

  useEffect(() => {
    const img = new Image();
    img.onload = () => setMapLayer(recolorOccupancy(img));
    img.src = `/api/map/image?v=${reloadKey}`;
  }, [reloadKey]);

  useEffect(() => {
    const el = wrapRef.current;
    if (!el) return;
    const ro = new ResizeObserver((entries) => {
      const r = entries[0].contentRect;
      setSize({ w: Math.floor(r.width), h: Math.floor(r.height) });
    });
    ro.observe(el);
    return () => ro.disconnect();
  }, []);

  useEffect(() => {
    const canvas = canvasRef.current;
    if (!canvas || !meta || size.w < 10 || size.h < 10) return;
    const ctx = canvas.getContext("2d");
    if (!ctx) return;

    const dpr = window.devicePixelRatio || 1;
    const cw = size.w;
    const ch = size.h;
    if (canvas.width !== Math.round(cw * dpr) || canvas.height !== Math.round(ch * dpr)) {
      canvas.width = Math.round(cw * dpr);
      canvas.height = Math.round(ch * dpr);
    }
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, cw, ch);

    const { scale, ox, oy } = layoutFor(meta, cw, ch);
    const mw = meta.width * scale;
    const mh = meta.height * scale;
    const toCanvas = (wx: number, wy: number): [number, number] => {
      const px = (wx - meta.origin_x) / meta.resolution;
      const py = meta.height - 1 - (wy - meta.origin_y) / meta.resolution;
      return [ox + px * scale, oy + py * scale];
    };

    // Base occupancy layer
    if (mapLayer) {
      ctx.imageSmoothingEnabled = false;
      ctx.drawImage(mapLayer, ox, oy, mw, mh);
    } else {
      ctx.fillStyle = "#fdfcf9";
      ctx.fillRect(ox, oy, mw, mh);
    }

    // 1 m reference grid
    const cellPx = scale / meta.resolution;
    if (cellPx >= 8) {
      ctx.strokeStyle = "rgba(120,96,64,0.07)";
      ctx.lineWidth = 1;
      ctx.beginPath();
      const x0 = Math.ceil(meta.origin_x);
      const x1 = Math.floor(meta.origin_x + meta.width * meta.resolution);
      for (let gx = x0; gx <= x1; gx++) {
        const [cx] = toCanvas(gx, 0);
        ctx.moveTo(Math.round(cx) + 0.5, oy);
        ctx.lineTo(Math.round(cx) + 0.5, oy + mh);
      }
      const y0 = Math.ceil(meta.origin_y);
      const y1 = Math.floor(meta.origin_y + meta.height * meta.resolution);
      for (let gy = y0; gy <= y1; gy++) {
        const [, cy] = toCanvas(0, gy);
        ctx.moveTo(ox, Math.round(cy) + 0.5);
        ctx.lineTo(ox + mw, Math.round(cy) + 0.5);
      }
      ctx.stroke();
    }

    ctx.strokeStyle = "#e2dbcf";
    ctx.lineWidth = 1;
    ctx.strokeRect(Math.round(ox) + 0.5, Math.round(oy) + 0.5, Math.round(mw), Math.round(mh));

    // Live LiDAR returns
    ctx.fillStyle = "rgba(200, 119, 90, 0.6)";
    for (const [sx, sy] of scanPoints) {
      const [cx, cy] = toCanvas(sx, sy);
      ctx.beginPath();
      ctx.arc(cx, cy, 1.4, 0, Math.PI * 2);
      ctx.fill();
    }

    // Planned path
    if (pathPoints.length >= 2) {
      ctx.strokeStyle = "#c8775a";
      ctx.lineWidth = 2;
      ctx.lineJoin = "round";
      ctx.lineCap = "round";
      ctx.setLineDash([5, 4]);
      ctx.beginPath();
      pathPoints.forEach(([x, y], i) => {
        const [cx, cy] = toCanvas(x, y);
        if (i === 0) ctx.moveTo(cx, cy);
        else ctx.lineTo(cx, cy);
      });
      ctx.stroke();
      ctx.setLineDash([]);
    }

    // Goal / pending target
    const target = pendingPoint ?? goalPose;
    if (target) {
      const [gx, gy] = toCanvas(target.x, target.y);
      ctx.strokeStyle = "#9c5236";
      ctx.lineWidth = 1.75;
      if (pendingPoint) ctx.setLineDash([3, 3]);
      ctx.beginPath();
      ctx.arc(gx, gy, 8, 0, Math.PI * 2);
      ctx.stroke();
      ctx.setLineDash([]);
      ctx.beginPath();
      ctx.moveTo(gx - 3, gy);
      ctx.lineTo(gx + 3, gy);
      ctx.moveTo(gx, gy - 3);
      ctx.lineTo(gx, gy + 3);
      ctx.stroke();
    }

    // Semantic landmarks
    ctx.font = "500 11px -apple-system, BlinkMacSystemFont, 'PingFang SC', sans-serif";
    ctx.textBaseline = "middle";
    landmarks.forEach((lm, idx) => {
      const [cx, cy] = toCanvas(lm.x, lm.y);
      ctx.fillStyle = "#c8775a";
      ctx.strokeStyle = "#ffffff";
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.arc(cx, cy, 4.5, 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();

      if (!showLabels) return;
      const idxText = `${idx + 1}`;
      const label = lm.name;
      const idxW = ctx.measureText(idxText).width;
      const labelW = ctx.measureText(label).width;
      const w = idxW + labelW + 18;
      const h = 20;
      const lx = cx + 8;
      const ly = cy - h / 2;
      ctx.fillStyle = "rgba(253,252,249,0.97)";
      ctx.strokeStyle = "#e6c9b8";
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.roundRect(lx, ly, w, h, 6);
      ctx.fill();
      ctx.stroke();
      ctx.fillStyle = "#9c5236";
      ctx.fillText(idxText, lx + 6, cy + 0.5);
      ctx.fillStyle = "#2f2b26";
      ctx.fillText(label, lx + 12 + idxW, cy + 0.5);
    });

    // Robot
    if (robotPose) {
      const [rx, ry] = toCanvas(robotPose.x, robotPose.y);
      const footprint = Math.max(6, (ROBOT_RADIUS_M / meta.resolution) * scale);
      ctx.fillStyle = "rgba(200,119,90,0.14)";
      ctx.beginPath();
      ctx.arc(rx, ry, footprint, 0, Math.PI * 2);
      ctx.fill();

      ctx.save();
      ctx.translate(rx, ry);
      ctx.rotate(-robotPose.yaw);
      ctx.fillStyle = "#2f2b26";
      ctx.strokeStyle = "#ffffff";
      ctx.lineWidth = 1.5;
      ctx.lineJoin = "round";
      ctx.beginPath();
      ctx.moveTo(10, 0);
      ctx.lineTo(-6, -6.5);
      ctx.lineTo(-3, 0);
      ctx.lineTo(-6, 6.5);
      ctx.closePath();
      ctx.fill();
      ctx.stroke();
      ctx.restore();
    }
  }, [mapLayer, meta, size, robotPose, scanPoints, pathPoints, goalPose, landmarks, pendingPoint, showLabels]);

  const handleClick = (e: React.MouseEvent<HTMLCanvasElement>) => {
    if (!interactive || !onClickWorld || !meta || !canvasRef.current) return;
    const rect = canvasRef.current.getBoundingClientRect();
    const { scale, ox, oy } = layoutFor(meta, rect.width, rect.height);
    const px = (e.clientX - rect.left - ox) / scale;
    const py = (e.clientY - rect.top - oy) / scale;
    if (px < 0 || px >= meta.width || py < 0 || py >= meta.height) return;
    const wx = meta.origin_x + px * meta.resolution;
    const wy = meta.origin_y + (meta.height - 1 - py) * meta.resolution;
    onClickWorld(Number(wx.toFixed(3)), Number(wy.toFixed(3)));
  };

  return (
    <div className="map-wrap" ref={wrapRef}>
      <canvas
        ref={canvasRef}
        className={`map-canvas ${interactive ? "clickable" : ""}`}
        onClick={handleClick}
      />
    </div>
  );
};
