import React, { useEffect, useRef, useState } from "react";
import * as THREE from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";
import { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";
import type { TelemetryFrame } from "../types";

export type CameraPresetId = "overview" | "wheels" | "arms" | "top";

interface JointMeta {
  nodeName: string;
  linkName: string;
  type: "revolute" | "continuous" | "prismatic";
  axis: [number, number, number];
  lower: number;
  upper: number;
}

interface JointsManifest {
  joints: Record<string, JointMeta>;
}

interface RobotViewport3DProps {
  telemetry: TelemetryFrame | null;
  title?: string;
  subtitle?: string;
  defaultPreset?: CameraPresetId;
  className?: string;
}

const CAMERA_PRESETS: Record<
  CameraPresetId,
  { label: string; pos: [number, number, number]; target: [number, number, number] }
> = {
  overview: { label: "整机", pos: [1.65, -1.35, 1.32], target: [0.12, 0.0, 0.52] },
  wheels: { label: "轮组", pos: [0.98, -0.88, 0.42], target: [0.0, 0.0, 0.14] },
  arms: { label: "双臂", pos: [1.32, -0.92, 1.18], target: [0.44, 0.0, 0.72] },
  top: { label: "俯视", pos: [0.22, -0.06, 2.25], target: [0.18, 0.0, 0.44] },
};

const WHEEL_CORNERS = ["fl", "fr", "rl", "rr"] as const;

// Cache the raw GLB buffer + joint manifest across page switches so re-mounting is instant.
let cachedAssetsPromise: Promise<{ glbBuffer: ArrayBuffer; manifest: JointsManifest }> | null = null;

function loadRobotAssets(): Promise<{ glbBuffer: ArrayBuffer; manifest: JointsManifest }> {
  if (!cachedAssetsPromise) {
    cachedAssetsPromise = Promise.all([
      fetch("/models/lunarbot.glb").then((r) => {
        if (!r.ok) throw new Error(`HTTP ${r.status} loading lunarbot.glb`);
        return r.arrayBuffer();
      }),
      fetch("/models/lunarbot_joints.json").then((r) => {
        if (!r.ok) throw new Error(`HTTP ${r.status} loading lunarbot_joints.json`);
        return r.json() as Promise<JointsManifest>;
      }),
    ]).then(([glbBuffer, manifest]) => ({ glbBuffer, manifest }));
  }
  return cachedAssetsPromise;
}

export const RobotViewport3D: React.FC<RobotViewport3DProps> = ({
  telemetry,
  title = "三维数字孪生",
  subtitle = "真实 CAD 模型 · 拖拽旋转",
  defaultPreset = "overview",
  className = "",
}) => {
  const containerRef = useRef<HTMLDivElement | null>(null);
  const telemetryRef = useRef<TelemetryFrame | null>(telemetry);
  telemetryRef.current = telemetry;

  const cameraRef = useRef<THREE.PerspectiveCamera | null>(null);
  const controlsRef = useRef<OrbitControls | null>(null);

  const [preset, setPreset] = useState<CameraPresetId>(defaultPreset);
  const [expanded, setExpanded] = useState(false);
  const [loadError, setLoadError] = useState<string | null>(null);
  const [loaded, setLoaded] = useState(false);

  const applyPreset = (id: CameraPresetId) => {
    setPreset(id);
    const cam = cameraRef.current;
    const ctrl = controlsRef.current;
    if (!cam || !ctrl) return;
    const p = CAMERA_PRESETS[id];
    cam.position.set(p.pos[0], p.pos[1], p.pos[2]);
    ctrl.target.set(p.target[0], p.target[1], p.target[2]);
    ctrl.update();
  };

  useEffect(() => {
    if (!expanded) return;
    const onKey = (e: KeyboardEvent) => {
      if (e.key === "Escape") setExpanded(false);
    };
    window.addEventListener("keydown", onKey);
    return () => window.removeEventListener("keydown", onKey);
  }, [expanded]);

  useEffect(() => {
    const container = containerRef.current;
    if (!container) return;

    let disposed = false;
    let rafId = 0;

    // Scene setup in ROS Z-up convention (+X forward, +Y left, +Z up)
    const scene = new THREE.Scene();
    scene.background = new THREE.Color(0xf0ece4);

    const w0 = Math.max(1, container.clientWidth);
    const h0 = Math.max(1, container.clientHeight);
    const camera = new THREE.PerspectiveCamera(42, w0 / h0, 0.03, 40);
    camera.up.set(0, 0, 1);
    const initP = CAMERA_PRESETS[defaultPreset];
    camera.position.set(initP.pos[0], initP.pos[1], initP.pos[2]);
    cameraRef.current = camera;

    const renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: "high-performance" });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    renderer.setSize(w0, h0);
    renderer.outputColorSpace = THREE.SRGBColorSpace;
    renderer.toneMapping = THREE.ACESFilmicToneMapping;
    renderer.toneMappingExposure = 1.05;
    renderer.shadowMap.enabled = true;
    renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    container.appendChild(renderer.domElement);

    const controls = new OrbitControls(camera, renderer.domElement);
    controls.enableDamping = true;
    controls.dampingFactor = 0.08;
    controls.minDistance = 0.45;
    controls.maxDistance = 6.0;
    controls.maxPolarAngle = Math.PI * 0.49;
    controls.target.set(initP.target[0], initP.target[1], initP.target[2]);
    controls.update();
    controlsRef.current = controls;

    // Warm studio lighting matching the console palette
    const hemi = new THREE.HemisphereLight(0xfffaf2, 0xcac3b6, 0.95);
    hemi.position.set(0, 0, 4);
    scene.add(hemi);

    const key = new THREE.DirectionalLight(0xfffdf8, 1.35);
    key.position.set(2.4, -2.0, 3.6);
    key.castShadow = true;
    key.shadow.mapSize.set(1024, 1024);
    key.shadow.camera.near = 0.5;
    key.shadow.camera.far = 10;
    key.shadow.camera.left = -1.6;
    key.shadow.camera.right = 1.6;
    key.shadow.camera.top = 1.6;
    key.shadow.camera.bottom = -1.6;
    key.shadow.bias = -0.0005;
    scene.add(key);

    const fill = new THREE.DirectionalLight(0xeef4ff, 0.55);
    fill.position.set(-2.5, 2.2, 2.2);
    scene.add(fill);

    // Ground plane + subtle grid (XY plane at z = 0)
    const floor = new THREE.Mesh(
      new THREE.PlaneGeometry(14, 14),
      new THREE.MeshStandardMaterial({ color: 0xebe6dc, roughness: 0.92, metalness: 0.0 })
    );
    floor.receiveShadow = true;
    scene.add(floor);

    const grid = new THREE.GridHelper(6, 24, 0xc8bfb0, 0xdcd5c8);
    grid.rotation.x = Math.PI / 2;
    grid.position.z = 0.001;
    scene.add(grid);

    // Subtle ground motion arrow showing live (vx, vy) body velocity vector
    const velArrow = new THREE.ArrowHelper(
      new THREE.Vector3(1, 0, 0),
      new THREE.Vector3(0, 0, 0.015),
      0.01,
      0xc8775a,
      0.11,
      0.07
    );
    velArrow.visible = false;
    scene.add(velArrow);

    // Joint bindings populated once GLB finishes loading
    const jointNodes = new Map<
      string,
      { obj: THREE.Object3D; meta: JointMeta; axisVec: THREE.Vector3; currentVal: number }
    >();
    const sideArmMaterials: Record<"left" | "right", THREE.MeshStandardMaterial[]> = {
      left: [],
      right: [],
    };
    const tmpQuat = new THREE.Quaternion();
    const tmpVec = new THREE.Vector3();

    const addWheelSpokeMarker = (wheelObj: THREE.Object3D, isLeftSide: boolean) => {
      // Subtle brushed metallic cross-bar on the outer wheel hub so tire spin is unmistakable
      const barGeo = new THREE.BoxGeometry(0.145, 0.006, 0.014);
      const barMat = new THREE.MeshStandardMaterial({
        color: 0xc8775a,
        roughness: 0.35,
        metalness: 0.4,
      });
      const yOut = isLeftSide ? 0.052 : -0.052;
      const bar1 = new THREE.Mesh(barGeo, barMat);
      bar1.position.set(0, yOut, 0);
      wheelObj.add(bar1);
      const bar2 = new THREE.Mesh(barGeo, barMat);
      bar2.rotation.y = Math.PI / 2;
      bar2.position.set(0, yOut, 0);
      wheelObj.add(bar2);
    };

    loadRobotAssets()
      .then(({ glbBuffer, manifest }) => {
        if (disposed) return;
        const loader = new GLTFLoader();
        // Clone buffer because GLTFLoader.parse may detach/consume internal slices
        const copy = glbBuffer.slice(0);
        loader.parse(
          copy,
          "",
          (gltf) => {
            if (disposed) return;
            const root = gltf.scene;
            root.traverse((obj) => {
              if ((obj as THREE.Mesh).isMesh) {
                const mesh = obj as THREE.Mesh;
                mesh.castShadow = true;
                mesh.receiveShadow = true;
                const linkTag = (mesh.userData?.link as string | undefined) || "";
                if (linkTag.startsWith("left_arm_") || linkTag.startsWith("left_gripper")) {
                  if (mesh.material instanceof THREE.MeshStandardMaterial) {
                    const cloned = mesh.material.clone();
                    mesh.material = cloned;
                    sideArmMaterials.left.push(cloned);
                  }
                } else if (linkTag.startsWith("right_arm_") || linkTag.startsWith("right_gripper")) {
                  if (mesh.material instanceof THREE.MeshStandardMaterial) {
                    const cloned = mesh.material.clone();
                    mesh.material = cloned;
                    sideArmMaterials.right.push(cloned);
                  }
                }
              }
            });

            for (const [jname, meta] of Object.entries(manifest.joints)) {
              const node = root.getObjectByName(meta.nodeName);
              if (node) {
                jointNodes.set(jname, {
                  obj: node,
                  meta,
                  axisVec: new THREE.Vector3(meta.axis[0], meta.axis[1], meta.axis[2]).normalize(),
                  currentVal: 0,
                });
                if (jname.endsWith("_wheel_joint")) {
                  const isLeft = jname.startsWith("fl_") || jname.startsWith("rl_");
                  addWheelSpokeMarker(node, isLeft);
                }
              }
            }

            scene.add(root);
            setLoaded(true);
            setLoadError(null);
          },
          (err) => {
            if (!disposed) setLoadError(`GLB 解析失败: ${String(err)}`);
          }
        );
      })
      .catch((err) => {
        if (!disposed) setLoadError(`模型加载失败: ${String(err)}`);
      });

    const setJoint = (jname: string, target: number, immediate = false) => {
      const entry = jointNodes.get(jname);
      if (!entry) return;
      const alpha = immediate ? 1.0 : 0.35;
      entry.currentVal = entry.currentVal + (target - entry.currentVal) * alpha;
      if (entry.meta.type === "prismatic") {
        entry.obj.position.copy(entry.axisVec).multiplyScalar(entry.currentVal);
      } else {
        tmpQuat.setFromAxisAngle(entry.axisVec, entry.currentVal);
        entry.obj.quaternion.copy(tmpQuat);
      }
    };

    const resize = () => {
      if (!container) return;
      const w = Math.max(1, container.clientWidth);
      const h = Math.max(1, container.clientHeight);
      camera.aspect = w / h;
      camera.updateProjectionMatrix();
      renderer.setSize(w, h);
    };

    const ro = new ResizeObserver(resize);
    ro.observe(container);

    const animate = () => {
      if (disposed) return;
      rafId = window.requestAnimationFrame(animate);

      const t = telemetryRef.current;
      if (t && jointNodes.size > 0) {
        const steer = t.base.wheel_steering_rad ?? [0, 0, 0, 0];
        const spin = t.base.wheel_spin_rad ?? [0, 0, 0, 0];
        for (let i = 0; i < WHEEL_CORNERS.length; i++) {
          const c = WHEEL_CORNERS[i];
          setJoint(`${c}_steering_joint`, steer[i] ?? 0);
          setJoint(`${c}_wheel_joint`, spin[i] ?? 0, true);
        }

        const liftH = Math.max(0, Math.min(0.69, t.lift.height_m));
        setJoint("left_lift_joint", liftH);
        setJoint("right_lift_joint", liftH);

        for (let i = 0; i < 6; i++) {
          setJoint(`left_arm_joint${i + 1}`, t.left_arm.joints_rad[i] ?? 0);
          setJoint(`right_arm_joint${i + 1}`, t.right_arm.joints_rad[i] ?? 0);
        }

        const lg = Math.max(0, Math.min(0.05, (t.left_arm.gripper_width_m ?? 0.07) * 0.5));
        const rg = Math.max(0, Math.min(0.05, (t.right_arm.gripper_width_m ?? 0.07) * 0.5));
        setJoint("left_gripper_joint1", lg);
        setJoint("left_gripper_joint2", -lg);
        setJoint("right_gripper_joint1", rg);
        setJoint("right_gripper_joint2", -rg);

        // Update velocity vector arrow on the ground plane
        const speed = Math.hypot(t.base.vx, t.base.vy);
        if (speed > 0.01) {
          tmpVec.set(t.base.vx / speed, t.base.vy / speed, 0);
          velArrow.setDirection(tmpVec);
          velArrow.setLength(Math.min(0.85, 0.35 + speed * 0.9), 0.12, 0.07);
          velArrow.visible = true;
        } else {
          velArrow.visible = false;
        }

        // Subtle red emissive tint on colliding arm
        const pulse = 0.22 + 0.14 * Math.sin(performance.now() * 0.008);
        const leftCol = t.left_arm.ik_status === "rejected_collision";
        const rightCol = t.right_arm.ik_status === "rejected_collision";
        for (const mat of sideArmMaterials.left) {
          mat.emissive.setHex(leftCol ? 0xbd3a2a : 0x000000);
          mat.emissiveIntensity = leftCol ? pulse : 0;
        }
        for (const mat of sideArmMaterials.right) {
          mat.emissive.setHex(rightCol ? 0xbd3a2a : 0x000000);
          mat.emissiveIntensity = rightCol ? pulse : 0;
        }
      }

      controls.update();
      renderer.render(scene, camera);
    };

    animate();

    return () => {
      disposed = true;
      window.cancelAnimationFrame(rafId);
      ro.disconnect();
      controls.dispose();
      renderer.dispose();
      if (renderer.domElement.parentElement === container) {
        container.removeChild(renderer.domElement);
      }
      cameraRef.current = null;
      controlsRef.current = null;
    };
  }, [defaultPreset]);

  const colPairs = telemetry?.safety.collision_pairs ?? [];
  const hasCollision = Boolean(telemetry?.safety.self_collision_active && colPairs.length > 0);
  const hasIkErr = Boolean(telemetry?.safety.ik_error_active);
  const steer = telemetry?.base.wheel_steering_rad;

  return (
    <>
      {expanded && <div className="cam-backdrop" onClick={() => setExpanded(false)} />}
      <section className={`cam viewport-3d ${expanded ? "expanded" : ""} ${className}`}>
        <header className="cam-head">
          <div className="cam-title">
            {title}
            {subtitle ? <span className="cam-sub">{subtitle}</span> : null}
          </div>
          <div className="cam-tools">
            {(Object.keys(CAMERA_PRESETS) as CameraPresetId[]).map((id) => (
              <button
                key={id}
                type="button"
                className={`tool ${preset === id ? "on" : ""}`}
                onClick={() => applyPreset(id)}
              >
                {CAMERA_PRESETS[id].label}
              </button>
            ))}
            <button type="button" className="tool" onClick={() => setExpanded((x) => !x)}>
              {expanded ? "收起" : "放大"}
            </button>
          </div>
        </header>

        <div className="viewport-stage" ref={containerRef}>
          {!loaded && !loadError && <div className="viewport-overlay">正在加载真实机器人三维模型…</div>}
          {loadError && <div className="viewport-overlay tone-danger">{loadError}</div>}

          {(hasCollision || hasIkErr) && (
            <div className="viewport-alert">
              {hasCollision ? `整机自碰撞已拦截：${colPairs.join(" · ")}` : "机械臂 IK 求解失败/超限，已拒绝运动"}
            </div>
          )}

          {steer && steer.length === 4 && (
            <div className="viewport-hud mono">
              四轮转角 FL {((steer[0] * 180) / Math.PI).toFixed(0)}° · FR {((steer[1] * 180) / Math.PI).toFixed(0)}° ·
              RL {((steer[2] * 180) / Math.PI).toFixed(0)}° · RR {((steer[3] * 180) / Math.PI).toFixed(0)}°
            </div>
          )}
        </div>
      </section>
    </>
  );
};
