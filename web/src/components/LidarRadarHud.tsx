import React from "react";

interface LidarRadarHudProps {
  sectorsM: number[];
  stopM?: number;
  warnM?: number;
}

// Order matches backend SECTOR_LABELS: F, FL, L, BL, B, BR, R, FR.
// SVG angles: 0° = screen right, -90° = screen up (robot forward).
const SECTORS = [
  { label: "前", deg: -90 },
  { label: "左前", deg: -135 },
  { label: "左", deg: 180 },
  { label: "左后", deg: 135 },
  { label: "后", deg: 90 },
  { label: "右后", deg: 45 },
  { label: "右", deg: 0 },
  { label: "右前", deg: -45 },
];

const MAX_M = 4;
const R_IN = 16;
const R_OUT = 60;
const R_LABEL = 82;

const radiusFor = (d: number) => R_IN + (Math.min(d, MAX_M) / MAX_M) * (R_OUT - R_IN);

export const LidarRadarHud: React.FC<LidarRadarHudProps> = ({ sectorsM, stopM = 0.45, warnM = 1.2 }) => {
  const toneOf = (d: number) => (d < stopM ? "#bd5340" : d < warnM ? "#a8802f" : "#2f2b26");

  const points = SECTORS.map((s, i) => {
    const d = sectorsM[i] ?? MAX_M;
    const rad = (s.deg * Math.PI) / 180;
    const r = radiusFor(d);
    return { ...s, d, rad, x: Math.cos(rad) * r, y: Math.sin(rad) * r };
  });

  return (
    <div className="radar">
      <svg viewBox="-104 -100 208 200" role="img" aria-label="八方向障碍物距离">
        {[1, 2, 3, 4].map((m) => (
          <circle
            key={m}
            r={radiusFor(m)}
            fill="none"
            stroke={m === 4 ? "#e2dbcf" : "#efebe3"}
            strokeWidth={1}
          />
        ))}

        <polygon
          points={points.map((p) => `${p.x.toFixed(1)},${p.y.toFixed(1)}`).join(" ")}
          fill="rgba(200,119,90,0.10)"
          stroke="#e3c4b2"
          strokeWidth={1}
          strokeLinejoin="round"
        />

        {points.map((p) => (
          <line
            key={`ray-${p.label}`}
            x1={Math.cos(p.rad) * R_IN}
            y1={Math.sin(p.rad) * R_IN}
            x2={p.x}
            y2={p.y}
            stroke={p.d < warnM ? toneOf(p.d) : "#e3c4b2"}
            strokeWidth={1}
          />
        ))}

        {points.map((p) => (
          <circle key={`pt-${p.label}`} cx={p.x} cy={p.y} r={2.6} fill={toneOf(p.d)} />
        ))}

        {/* Robot footprint, forward = up */}
        <rect x={-7} y={-9} width={14} height={18} rx={3.5} fill="#c8775a" />
        <path d="M0 -6 L3.2 -1.5 L-3.2 -1.5 Z" fill="#ffffff" />

        {points.map((p) => {
          const lx = Math.cos(p.rad) * R_LABEL;
          const ly = Math.sin(p.rad) * R_LABEL;
          return (
            <g key={`lb-${p.label}`}>
              <text x={lx} y={ly - 3} textAnchor="middle" fontSize={8.5} fill="#a39a8c">
                {p.label}
              </text>
              <text
                x={lx}
                y={ly + 9}
                textAnchor="middle"
                fontSize={10}
                fontWeight={500}
                fill={toneOf(p.d)}
                style={{ fontFamily: "var(--mono)", fontVariantNumeric: "tabular-nums" }}
              >
                {p.d.toFixed(2)}
              </text>
            </g>
          );
        })}
      </svg>
    </div>
  );
};
