import React, { useEffect, useRef, useState } from "react";
import * as THREE from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";
import { RoomEnvironment } from "three/examples/jsm/environments/RoomEnvironment.js";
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

function getVisualTag(obj: THREE.Object3D): string {
  let cur: THREE.Object3D | null = obj;
  while (cur) {
    if (cur.name && cur.name.startsWith("vis_")) return cur.name;
    cur = cur.parent;
  }
  return obj.name || "";
}

/**
 * Override placeholder CAD export colors (yellow-green Ranger shell & neon-green lift columns)
 * with authentic LunarBot materials: satin white + matte black chassis and brushed silver metal lift.
 */
function applyAuthenticMaterials(mesh: THREE.Mesh): void {
  const mat = mesh.material;
  if (!(mat instanceof THREE.MeshStandardMaterial) || mat.map) return;

  const visTag = getVisualTag(mesh);
  const linkTag = (mesh.userData?.link as string | undefined) || "";
  const { r, g, b } = mat.color;

  // 1. Ranger Mini 3.0 chassis: replace lime yellow-green shell with crisp satin white; keep matte black & red accents
  if (visTag.includes("ranger_chassis_vis")) {
    const cloned = mat.clone();
    if (r > 0.55 && g > 0.65 && b < 0.65) {
      cloned.color.setHex(0xf1f3f6);
      cloned.metalness = 0.08;
      cloned.roughness = 0.36;
    } else if (r < 0.12 && g < 0.12 && b < 0.12) {
      cloned.color.setHex(0x1e2126);
      cloned.metalness = 0.2;
      cloned.roughness = 0.58;
    } else if (r > 0.35 && g < 0.12 && b < 0.12) {
      cloned.color.setHex(0xb82424);
      cloned.metalness = 0.15;
      cloned.roughness = 0.35;
    }
    mesh.material = cloned;
    return;
  }

  // 2. Four steering housings / knuckles: replace yellow-green with matte black/charcoal matching the chassis trim
  if (visTag.includes("_steering_vis") || linkTag.endsWith("_steering_link")) {
    const cloned = mat.clone();
    cloned.color.setHex(0x23272e);
    cloned.metalness = 0.28;
    cloned.roughness = 0.52;
    mesh.material = cloned;
    return;
  }

  // 3. Vertical IDS850PRO dual lift columns: replace neon green with brushed silver aluminum metal
  if (visTag.includes("lift_structure_vis")) {
    const cloned = mat.clone();
    cloned.color.setHex(0xd2d8e0);
    cloned.metalness = 0.82;
    cloned.roughness = 0.26;
    mesh.material = cloned;
    return;
  }

  // 4. Left & right sliding lift carriages: brushed silver metal body + dark gunmetal slide accent
  if (visTag.includes("lift_carriage_vis") || linkTag.includes("lift_carriage_link")) {
    const cloned = mat.clone();
    if (g > 0.65 && r < 0.55) {
      // Main carriage body (was neon green)
      cloned.color.setHex(0xc8cfd8);
      cloned.metalness = 0.8;
      cloned.roughness = 0.28;
    } else if (r > 0.3 && g > 0.3 && b < 0.15) {
      // Accent bracket (was olive yellow)
      cloned.color.setHex(0x474d56);
      cloned.metalness = 0.68;
      cloned.roughness = 0.36;
    } else {
      // Top mounting plate
      cloned.color.setHex(0xdce1e8);
      cloned.metalness = 0.72;
      cloned.roughness = 0.28;
    }
    mesh.material = cloned;
    return;
  }

  // 5. Center camera pillar: matching brushed silver aluminum
  if (visTag.includes("camera_pillar_vis")) {
    const cloned = mat.clone();
    cloned.color.setHex(0xcbd2db);
    cloned.metalness = 0.75;
    cloned.roughness = 0.28;
    mesh.material = cloned;
  }
}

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
    let needsRender = true;
    let lastRenderMs = 0;
    let loadedRoot: THREE.Object3D | null = null;
    const MIN_FRAME_MS = 33; // ~30 FPS cap during active motion/orbit; 0 FPS when idle

    const disposeObject3D = (rootObj: THREE.Object3D | null) => {
      if (!rootObj) return;
      rootObj.traverse((node) => {
        const mesh = node as THREE.Mesh;
        if (mesh.geometry) {
          mesh.geometry.dispose();
        }
        const mats = Array.isArray(mesh.material) ? mesh.material : mesh.material ? [mesh.material] : [];
        for (const m of mats) {
          const std = m as THREE.MeshStandardMaterial;
          if (std.map) std.map.dispose();
          if (std.normalMap) std.normalMap.dispose();
          if (std.roughnessMap) std.roughnessMap.dispose();
          if (std.metalnessMap) std.metalnessMap.dispose();
          if (std.emissiveMap) std.emissiveMap.dispose();
          m.dispose();
        }
      });
    };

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
    const onControlsChange = () => {
      needsRender = true;
    };
    controls.addEventListener("change", onControlsChange);
    controlsRef.current = controls;

    // Procedural studio environment so brushed silver aluminum reflects cleanly
    const pmrem = new THREE.PMREMGenerator(renderer);
    const envScene = new RoomEnvironment();
    const envRT = pmrem.fromScene(envScene, 0.04);
    envScene.dispose();
    scene.environment = envRT.texture;
    if ("environmentIntensity" in scene) {
      (scene as THREE.Scene & { environmentIntensity: number }).environmentIntensity = 0.65;
    }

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
                applyAuthenticMaterials(mesh);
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
              }
            }

            loadedRoot = root;
            scene.add(root);
            needsRender = true;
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

    const setJoint = (jname: string, target: number, immediate = false): boolean => {
      const entry = jointNodes.get(jname);
      if (!entry) return false;
      const diff = target - entry.currentVal;
      if (Math.abs(diff) < 1e-4) {
        if (entry.currentVal === target) return false;
        entry.currentVal = target;
      } else {
        const alpha = immediate ? 1.0 : 0.42;
        entry.currentVal = Math.abs(diff) < 8e-4 ? target : entry.currentVal + diff * alpha;
      }
      if (entry.meta.type === "prismatic") {
        entry.obj.position.copy(entry.axisVec).multiplyScalar(entry.currentVal);
      } else {
        tmpQuat.setFromAxisAngle(entry.axisVec, entry.currentVal);
        entry.obj.quaternion.copy(tmpQuat);
      }
      return true;
    };

    const resize = () => {
      if (!container) return;
      const w = Math.max(1, container.clientWidth);
      const h = Math.max(1, container.clientHeight);
      camera.aspect = w / h;
      camera.updateProjectionMatrix();
      renderer.setSize(w, h);
      needsRender = true;
    };

    const ro = new ResizeObserver(resize);
    ro.observe(container);

    const prevCamPos = camera.position.clone();
    const prevCamQuat = camera.quaternion.clone();
    let prevLeftCol = false;
    let prevRightCol = false;
    let prevVelVisible = false;

    const animate = (nowMs: number) => {
      if (disposed) return;
      rafId = window.requestAnimationFrame(animate);

      // Throttle active frame rate to ~30 FPS so 900k-tri CAD twin stays light on CPU/GPU
      if (nowMs - lastRenderMs < MIN_FRAME_MS) {
        return;
      }

      let dirty = needsRender;
      const t = telemetryRef.current;
      if (t && jointNodes.size > 0) {
        const steer = t.base.wheel_steering_rad ?? [0, 0, 0, 0];
        const spin = t.base.wheel_spin_rad ?? [0, 0, 0, 0];
        for (let i = 0; i < WHEEL_CORNERS.length; i++) {
          const c = WHEEL_CORNERS[i];
          if (setJoint(`${c}_steering_joint`, steer[i] ?? 0)) dirty = true;
          if (setJoint(`${c}_wheel_joint`, spin[i] ?? 0, true)) dirty = true;
        }

        // Independent dual IDS850PRO lift column heights
        const leftLiftH = Math.max(0, Math.min(0.69, t.lift.left?.height_m ?? t.lift.height_m));
        const rightLiftH = Math.max(0, Math.min(0.69, t.lift.right?.height_m ?? t.lift.height_m));
        if (setJoint("left_lift_joint", leftLiftH)) dirty = true;
        if (setJoint("right_lift_joint", rightLiftH)) dirty = true;

        for (let i = 0; i < 6; i++) {
          if (setJoint(`left_arm_joint${i + 1}`, t.left_arm.joints_rad[i] ?? 0)) dirty = true;
          if (setJoint(`right_arm_joint${i + 1}`, t.right_arm.joints_rad[i] ?? 0)) dirty = true;
        }

        const lg = Math.max(0, Math.min(0.05, (t.left_arm.gripper_width_m ?? 0.0) * 0.5));
        const rg = Math.max(0, Math.min(0.05, (t.right_arm.gripper_width_m ?? 0.0) * 0.5));
        if (setJoint("left_gripper_joint1", lg)) dirty = true;
        if (setJoint("left_gripper_joint2", -lg)) dirty = true;
        if (setJoint("right_gripper_joint1", rg)) dirty = true;
        if (setJoint("right_gripper_joint2", -rg)) dirty = true;

        // Update velocity vector arrow on the ground plane
        const speed = Math.hypot(t.base.vx, t.base.vy);
        if (speed > 0.01) {
          tmpVec.set(t.base.vx / speed, t.base.vy / speed, 0);
          velArrow.setDirection(tmpVec);
          velArrow.setLength(Math.min(0.85, 0.35 + speed * 0.9), 0.12, 0.07);
          velArrow.visible = true;
          prevVelVisible = true;
          dirty = true;
        } else if (prevVelVisible) {
          velArrow.visible = false;
          prevVelVisible = false;
          dirty = true;
        }

        // Subtle red emissive tint on colliding arm
        const leftCol =
          t.left_arm.ik_status === "rejected_collision" || Boolean(t.left_arm.collision_blocked);
        const rightCol =
          t.right_arm.ik_status === "rejected_collision" || Boolean(t.right_arm.collision_blocked);
        if (leftCol || rightCol || prevLeftCol || prevRightCol) {
          const pulse = 0.22 + 0.14 * Math.sin(nowMs * 0.008);
          for (const mat of sideArmMaterials.left) {
            mat.emissive.setHex(leftCol ? 0xbd3a2a : 0x000000);
            mat.emissiveIntensity = leftCol ? pulse : 0;
          }
          for (const mat of sideArmMaterials.right) {
            mat.emissive.setHex(rightCol ? 0xbd3a2a : 0x000000);
            mat.emissiveIntensity = rightCol ? pulse : 0;
          }
          prevLeftCol = leftCol;
          prevRightCol = rightCol;
          dirty = true;
        }
      }

      controls.update();
      if (
        camera.position.distanceToSquared(prevCamPos) > 1e-8 ||
        camera.quaternion.angleTo(prevCamQuat) > 1e-5
      ) {
        prevCamPos.copy(camera.position);
        prevCamQuat.copy(camera.quaternion);
        dirty = true;
      }

      if (!dirty) return;

      needsRender = false;
      lastRenderMs = nowMs;
      renderer.render(scene, camera);
    };

    rafId = window.requestAnimationFrame(animate);

    return () => {
      disposed = true;
      window.cancelAnimationFrame(rafId);
      ro.disconnect();
      controls.removeEventListener("change", onControlsChange);
      controls.dispose();
      disposeObject3D(loadedRoot);
      floor.geometry.dispose();
      (floor.material as THREE.Material).dispose();
      grid.geometry.dispose();
      const gm = Array.isArray(grid.material) ? grid.material : [grid.material];
      gm.forEach((m) => m.dispose());
      envRT.dispose();
      pmrem.dispose();
      renderer.dispose();
      if (renderer.domElement.parentElement === container) {
        container.removeChild(renderer.domElement);
      }
      cameraRef.current = null;
      controlsRef.current = null;
    };
  }, [defaultPreset]);

  const colPairs = telemetry?.safety.collision_pairs ?? [];
  const hasCollision = Boolean(
    telemetry?.safety.self_collision_active &&
      (colPairs.length > 0 || telemetry?.left_arm.collision_blocked || telemetry?.right_arm.collision_blocked)
  );
  const hasIkErr = Boolean(telemetry?.safety.ik_error_active);
  const steer = telemetry?.base.wheel_steering_rad;

  return (
    <>
      {expanded && <div className="cam-backdrop" onClick={() => setExpanded(false)} />}
      <section className={`cam viewport-3d ${expanded ? "expanded" : ""} ${className}`}>
        <header className="cam-head">
          <div className="cam-title">
            <span className="cam-title-main">{title}</span>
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
              {hasCollision
                ? `整机自碰撞已拦截${colPairs.length > 0 ? `：${colPairs.join(" · ")}` : ""}`
                : "机械臂 IK 求解失败/超限，已拒绝运动"}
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
