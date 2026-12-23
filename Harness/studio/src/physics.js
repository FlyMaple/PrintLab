import * as THREE from 'three';

const MAX_HULL_VERTICES = 12000;
const PLA_DENSITY = 1240; // kg/m^3
const MAX_TILT_DEG = 45;
const AUTO_TILT_SPEED_DEG_S = 6;
const TIP_THRESHOLD_DEG = 20;

let rapierPromise = null;

export async function loadRapier() {
  if (!rapierPromise) {
    rapierPromise = import('@dimforge/rapier3d-compat').then(async (mod) => {
      const RAPIER = mod.default ?? mod;
      await RAPIER.init();
      return RAPIER;
    });
  }
  return rapierPromise;
}

function hasMesh(obj) {
  let found = false;
  obj.traverse((child) => {
    if (child.isMesh) found = true;
  });
  return found;
}

function collectPartVertices(partObj) {
  partObj.updateWorldMatrix(true, true);
  const invPart = new THREE.Matrix4().copy(partObj.matrixWorld).invert();
  const relMat = new THREE.Matrix4();
  const tmp = new THREE.Vector3();

  let totalVerts = 0;
  const meshes = [];
  partObj.traverse((child) => {
    if (child.isMesh && child.geometry?.attributes?.position) {
      meshes.push(child);
      totalVerts += child.geometry.attributes.position.count;
    }
  });
  if (totalVerts === 0) return null;

  const stride = Math.max(1, Math.ceil(totalVerts / MAX_HULL_VERTICES));
  const out = [];
  const box = new THREE.Box3();

  for (const mesh of meshes) {
    const pos = mesh.geometry.attributes.position;
    relMat.multiplyMatrices(invPart, mesh.matrixWorld);
    for (let i = 0; i < pos.count; i += stride) {
      tmp.fromBufferAttribute(pos, i).applyMatrix4(relMat);
      if (Number.isFinite(tmp.x) && Number.isFinite(tmp.y) && Number.isFinite(tmp.z)) {
        out.push(tmp.x, tmp.y, tmp.z);
        box.expandByPoint(tmp);
      }
    }
  }
  if (out.length < 12 || box.isEmpty()) return null;
  return { vertices: new Float32Array(out), localBox: box };
}

function disposeThreeObject(obj) {
  obj.traverse((child) => {
    child.geometry?.dispose();
    if (child.material) {
      (Array.isArray(child.material) ? child.material : [child.material]).forEach((m) => m.dispose());
    }
  });
}

export async function createPhysicsSession(modelRoot, scene) {
  const RAPIER = await loadRapier();
  modelRoot.updateWorldMatrix(true, true);

  const rootBox = new THREE.Box3().setFromObject(modelRoot);
  if (rootBox.isEmpty()) {
    throw new Error('模型包围盒为空，无法初始化物理场景');
  }
  const rootSize = rootBox.getSize(new THREE.Vector3());
  const maxExtent = Math.max(rootSize.x, rootSize.y, rootSize.z, 0.02);
  const groundY = rootBox.min.y;

  // Treat multiple mesh-bearing direct children as independent rigid bodies; otherwise one body.
  const meshChildren = modelRoot.children.filter(hasMesh);
  const partNodes = meshChildren.length > 1 ? meshChildren : [modelRoot];

  const world = new RAPIER.World({ x: 0.0, y: -9.81, z: 0.0 });
  world.timestep = 1 / 60;
  // Scale solver tolerances to match 20-150mm printed parts instead of 1m default (fixes resting jitter).
  world.lengthUnit = Math.max(maxExtent * 0.5, 0.02);
  world.numSolverIterations = 10;
  world.integrationParameters.numInternalPgsIterations = 2;

  // Kinematic tilt table pivoted precisely at model contact height (0, groundY, 0).
  const floorHalfThickness = 0.05;
  const floorBody = world.createRigidBody(
    RAPIER.RigidBodyDesc.kinematicPositionBased().setTranslation(0, groundY, 0)
  );
  const floorCollider = RAPIER.ColliderDesc.cuboid(2.5, floorHalfThickness, 2.5)
    .setTranslation(0, -floorHalfThickness, 0)
    .setFriction(0.75)
    .setRestitution(0.02);
  world.createCollider(floorCollider, floorBody);

  // Visual tilt table group.
  const floorSize = Math.max(maxExtent * 6, 0.45);
  const floorPivot = new THREE.Group();
  floorPivot.position.set(0, groundY, 0);

  const grid = new THREE.GridHelper(floorSize, 16, 0x5c6e53, 0xb6beb0);
  grid.position.set(0, 0.0002, 0);
  if (Array.isArray(grid.material)) {
    grid.material.forEach((m) => {
      m.transparent = true;
      m.opacity = 0.6;
    });
  } else {
    grid.material.transparent = true;
    grid.material.opacity = 0.6;
  }
  const floorGeo = new THREE.PlaneGeometry(floorSize, floorSize);
  const floorMat = new THREE.MeshBasicMaterial({
    color: 0x7e877a,
    transparent: true,
    opacity: 0.1,
    side: THREE.DoubleSide,
    depthWrite: false,
  });
  const floorMesh = new THREE.Mesh(floorGeo, floorMat);
  floorMesh.rotation.x = -Math.PI / 2;
  floorPivot.add(grid);
  floorPivot.add(floorMesh);
  scene.add(floorPivot);

  // Center of Mass (CoM) marker, vertical plumb line, and floor projection ring.
  const comRadius = Math.max(maxExtent * 0.03, 0.0025);
  const comGroup = new THREE.Group();
  const comSphere = new THREE.Mesh(
    new THREE.SphereGeometry(comRadius, 16, 12),
    new THREE.MeshBasicMaterial({ color: 0xdc2626, depthTest: false })
  );
  comSphere.renderOrder = 999;

  const comRing = new THREE.Mesh(
    new THREE.RingGeometry(comRadius * 0.7, comRadius * 1.15, 24),
    new THREE.MeshBasicMaterial({ color: 0xdc2626, side: THREE.DoubleSide, transparent: true, opacity: 0.85, depthTest: false })
  );
  comRing.rotation.x = -Math.PI / 2;
  comRing.renderOrder = 998;

  const plumbGeo = new THREE.BufferGeometry().setFromPoints([
    new THREE.Vector3(0, groundY, 0),
    new THREE.Vector3(0, groundY + 0.05, 0),
  ]);
  const plumbLine = new THREE.Line(
    plumbGeo,
    new THREE.LineBasicMaterial({ color: 0xdc2626, transparent: true, opacity: 0.8, depthTest: false })
  );
  plumbLine.renderOrder = 997;

  comGroup.add(comSphere, comRing, plumbLine);
  scene.add(comGroup);

  const bodies = [];
  const weights = []; // { body, mesh }
  const invParentMat = new THREE.Matrix4();
  const invParentQuat = new THREE.Quaternion();
  const worldPos = new THREE.Vector3();
  const worldQuat = new THREE.Quaternion();
  const tmpEuler = new THREE.Euler();
  const tmpQuat = new THREE.Quaternion();
  const modelUp = new THREE.Vector3();
  const floorUp = new THREE.Vector3();

  for (const node of partNodes) {
    const geomData = collectPartVertices(node);
    if (!geomData) continue;

    const origPos = node.position.clone();
    const origQuat = node.quaternion.clone();
    node.getWorldPosition(worldPos);
    node.getWorldQuaternion(worldQuat);

    const bodyDesc = RAPIER.RigidBodyDesc.dynamic()
      .setTranslation(worldPos.x, worldPos.y, worldPos.z)
      .setRotation({ x: worldQuat.x, y: worldQuat.y, z: worldQuat.z, w: worldQuat.w })
      .setLinearDamping(0.35)
      .setAngularDamping(0.55)
      .setCanSleep(true)
      .setCcdEnabled(true);
    const body = world.createRigidBody(bodyDesc);

    let collider = null;
    try {
      const hullDesc = RAPIER.ColliderDesc.convexHull(geomData.vertices);
      if (hullDesc) {
        hullDesc.setDensity(PLA_DENSITY).setFriction(0.6).setRestitution(0.02);
        collider = world.createCollider(hullDesc, body);
      }
    } catch {
      collider = null;
    }
    if (!collider) {
      // Fallback to axis-aligned cuboid when WASM convexHull rejects degenerate/flat geometry.
      const boxSize = geomData.localBox.getSize(new THREE.Vector3());
      const boxCenter = geomData.localBox.getCenter(new THREE.Vector3());
      const boxDesc = RAPIER.ColliderDesc.cuboid(
        Math.max(boxSize.x / 2, 0.001),
        Math.max(boxSize.y / 2, 0.001),
        Math.max(boxSize.z / 2, 0.001)
      )
        .setTranslation(boxCenter.x, boxCenter.y, boxCenter.z)
        .setDensity(PLA_DENSITY)
        .setFriction(0.6)
        .setRestitution(0.02);
      world.createCollider(boxDesc, body);
    }

    const localSize = geomData.localBox.getSize(new THREE.Vector3());
    bodies.push({
      node,
      body,
      origPos,
      origQuat,
      initWorldPos: worldPos.clone(),
      initWorldQuat: worldQuat.clone(),
      heightM: Math.max(localSize.y, 0.005),
    });
  }

  let accumulator = 0;
  let disposed = false;
  let tiltDeg = 0;
  let autoTiltState = null; // { onUpdate }

  const updateComMarker = () => {
    let totalMass = 0;
    let cx = 0;
    let cy = 0;
    let cz = 0;
    for (const item of bodies) {
      const m = Math.max(item.body.mass(), 0);
      const c = item.body.worldCom();
      cx += c.x * m;
      cy += c.y * m;
      cz += c.z * m;
      totalMass += m;
    }
    if (totalMass <= 0) {
      comGroup.visible = false;
      return;
    }
    comGroup.visible = true;
    cx /= totalMass;
    cy /= totalMass;
    cz /= totalMass;
    comSphere.position.set(cx, cy, cz);

    // Project plumb line vertically straight onto the tilted floor plane.
    const rad = THREE.MathUtils.degToRad(tiltDeg);
    const floorYAtX = groundY + Math.tan(rad) * cx;
    const hitY = Math.min(cy, Math.max(floorYAtX, groundY - maxExtent * 2));
    comRing.position.set(cx, hitY + 0.0005, cz);
    comRing.rotation.set(-Math.PI / 2, 0, 0);
    comRing.rotateY(-rad); // keep subtle orientation aligned visually

    const posAttr = plumbLine.geometry.attributes.position;
    posAttr.setXYZ(0, cx, cy, cz);
    posAttr.setXYZ(1, cx, hitY, cz);
    posAttr.needsUpdate = true;
  };

  const applyTilt = (deg) => {
    const clamped = Math.max(0, Math.min(MAX_TILT_DEG, Number(deg) || 0));
    tiltDeg = clamped;
    const rad = THREE.MathUtils.degToRad(clamped);
    tmpEuler.set(0, 0, rad);
    tmpQuat.setFromEuler(tmpEuler);
    floorPivot.rotation.set(0, 0, rad);
    floorBody.setNextKinematicRotation({ x: tmpQuat.x, y: tmpQuat.y, z: tmpQuat.z, w: tmpQuat.w });
    for (const item of bodies) item.body.wakeUp();
    for (const w of weights) w.body.wakeUp();
  };

  const syncToThree = () => {
    for (const item of bodies) {
      const t = item.body.translation();
      const r = item.body.rotation();
      const parent = item.node.parent;
      if (parent && item.node !== modelRoot) {
        parent.updateWorldMatrix(true, false);
        invParentMat.copy(parent.matrixWorld).invert();
        worldPos.set(t.x, t.y, t.z).applyMatrix4(invParentMat);
        parent.getWorldQuaternion(invParentQuat).invert();
        worldQuat.set(r.x, r.y, r.z, r.w).premultiply(invParentQuat);
        item.node.position.copy(worldPos);
        item.node.quaternion.copy(worldQuat);
      } else {
        item.node.position.set(t.x, t.y, t.z);
        item.node.quaternion.set(r.x, r.y, r.z, r.w);
      }
    }
    for (const w of weights) {
      const t = w.body.translation();
      const r = w.body.rotation();
      w.mesh.position.set(t.x, t.y, t.z);
      w.mesh.quaternion.set(r.x, r.y, r.z, r.w);
    }
    updateComMarker();
  };

  const clearWeightsInternal = () => {
    while (weights.length > 0) {
      const w = weights.pop();
      world.removeRigidBody(w.body);
      scene.remove(w.mesh);
      disposeThreeObject(w.mesh);
    }
  };

  const checkAutoTip = () => {
    if (!autoTiltState || bodies.length === 0) return;
    const rad = THREE.MathUtils.degToRad(tiltDeg);
    floorUp.set(-Math.sin(rad), Math.cos(rad), 0).normalize();
    let tipped = false;
    for (const item of bodies) {
      const r = item.body.rotation();
      tmpQuat.set(r.x, r.y, r.z, r.w);
      modelUp.set(0, 1, 0).applyQuaternion(tmpQuat).normalize();
      const angleDiffDeg = THREE.MathUtils.radToDeg(Math.acos(THREE.MathUtils.clamp(modelUp.dot(floorUp), -1, 1)));
      const t = item.body.translation();
      const slidFar = Math.hypot(t.x - item.initWorldPos.x, t.z - item.initWorldPos.z) > maxExtent * 1.8;
      if (angleDiffDeg >= TIP_THRESHOLD_DEG || slidFar) {
        tipped = true;
        break;
      }
    }
    if (tipped) {
      const cb = autoTiltState.onUpdate;
      const critical = +tiltDeg.toFixed(1);
      autoTiltState = null;
      cb?.({ running: false, done: true, tipped: true, tiltDeg: critical, criticalAngleDeg: critical });
    } else if (tiltDeg >= MAX_TILT_DEG) {
      const cb = autoTiltState.onUpdate;
      autoTiltState = null;
      cb?.({ running: false, done: true, tipped: false, tiltDeg: MAX_TILT_DEG, criticalAngleDeg: MAX_TILT_DEG });
    }
  };

  // Initialize CoM marker right away.
  updateComMarker();

  return {
    partCount: bodies.length,
    getWeightCount: () => weights.length,
    step(dt) {
      if (disposed) return;
      const clamped = Math.min(Math.max(dt, 0), 0.05);
      if (autoTiltState) {
        const nextDeg = Math.min(MAX_TILT_DEG, tiltDeg + AUTO_TILT_SPEED_DEG_S * clamped);
        applyTilt(nextDeg);
        autoTiltState.onUpdate?.({ running: true, done: false, tipped: false, tiltDeg: +nextDeg.toFixed(1), criticalAngleDeg: null });
      }
      accumulator += clamped;
      const fixed = world.timestep;
      let steps = 0;
      while (accumulator >= fixed && steps < 4) {
        world.step();
        accumulator -= fixed;
        steps += 1;
      }
      if (steps > 0) {
        syncToThree();
        checkAutoTip();
      }
    },
    setTiltDeg(deg) {
      if (disposed) return;
      autoTiltState = null;
      applyTilt(deg);
      updateComMarker();
    },
    stopAutoTilt() {
      autoTiltState = null;
    },
    startAutoTilt(onUpdate) {
      if (disposed) return;
      this.reset(0, false);
      autoTiltState = { onUpdate };
      onUpdate?.({ running: true, done: false, tipped: false, tiltDeg: 0, criticalAngleDeg: null });
    },
    dropWeightAt(hitPoint, massGrams = 150) {
      if (disposed) return 0;
      const massKg = Math.max(0.01, massGrams / 1000);
      const sizeM = massGrams <= 50 ? 0.016 : massGrams <= 150 ? 0.022 : 0.028;
      const half = sizeM / 2;
      const spawnY = hitPoint.y + half + 0.015;

      const bodyDesc = RAPIER.RigidBodyDesc.dynamic()
        .setTranslation(hitPoint.x, spawnY, hitPoint.z)
        .setLinearDamping(0.25)
        .setAngularDamping(0.45)
        .setCcdEnabled(true);
      const body = world.createRigidBody(bodyDesc);
      const density = massKg / Math.pow(sizeM, 3);
      const colliderDesc = RAPIER.ColliderDesc.cuboid(half, half, half)
        .setDensity(density)
        .setFriction(0.65)
        .setRestitution(0.02);
      world.createCollider(colliderDesc, body);

      const color = massGrams <= 50 ? 0x64748b : massGrams <= 150 ? 0x334155 : 0x0f172a;
      const mesh = new THREE.Mesh(
        new THREE.BoxGeometry(sizeM, sizeM, sizeM),
        new THREE.MeshStandardMaterial({ color, roughness: 0.45, metalness: 0.35 })
      );
      mesh.position.set(hitPoint.x, spawnY, hitPoint.z);
      scene.add(mesh);
      weights.push({ body, mesh });
      for (const item of bodies) item.body.wakeUp();
      return weights.length;
    },
    clearWeights() {
      clearWeightsInternal();
      return 0;
    },
    reset(dropOffsetM = 0, clearAllWeights = true) {
      if (disposed) return;
      autoTiltState = null;
      accumulator = 0;
      if (clearAllWeights) clearWeightsInternal();
      applyTilt(0);
      for (const item of bodies) {
        item.body.setTranslation(
          { x: item.initWorldPos.x, y: item.initWorldPos.y + dropOffsetM, z: item.initWorldPos.z },
          true
        );
        item.body.setRotation(
          { x: item.initWorldQuat.x, y: item.initWorldQuat.y, z: item.initWorldQuat.z, w: item.initWorldQuat.w },
          true
        );
        item.body.setLinvel({ x: 0, y: 0, z: 0 }, true);
        item.body.setAngvel({ x: 0, y: 0, z: 0 }, true);
        item.body.wakeUp();
      }
      syncToThree();
    },
    pushAtHit(hitObject, hitPoint, rayDir) {
      if (disposed) return false;
      const target =
        bodies.find((item) => {
          let cur = hitObject;
          while (cur) {
            if (cur === item.node) return true;
            cur = cur.parent;
          }
          return false;
        }) || bodies[0];
      if (!target) return false;
      const mass = Math.max(target.body.mass(), 0.005);
      const dir = rayDir.clone().normalize();
      const impulseMag = mass * 1.4;
      target.body.wakeUp();
      target.body.applyImpulseAtPoint(
        { x: dir.x * impulseMag, y: dir.y * impulseMag, z: dir.z * impulseMag },
        { x: hitPoint.x, y: hitPoint.y, z: hitPoint.z },
        true
      );
      return true;
    },
    dispose() {
      if (disposed) return;
      disposed = true;
      autoTiltState = null;
      clearWeightsInternal();
      for (const item of bodies) {
        item.node.position.copy(item.origPos);
        item.node.quaternion.copy(item.origQuat);
      }
      scene.remove(floorPivot);
      disposeThreeObject(floorPivot);
      scene.remove(comGroup);
      disposeThreeObject(comGroup);
      world.free();
    },
  };
}
