import * as THREE from 'three';

const MAX_HULL_VERTICES = 12000;
// Rapier packs memberships and filters into the upper and lower 16 bits.
// Assembly proxies can ignore one another while still contacting the floor and added weights.
const ASSEMBLY_COLLISION_GROUPS = (0x0002 << 16) | 0xFFFD;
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

function collectPartVertices(partObj, refFrameObj = partObj) {
  partObj.updateWorldMatrix(true, true);
  refFrameObj.updateWorldMatrix(true, false);
  const invRef = new THREE.Matrix4().copy(refFrameObj.matrixWorld).invert();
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
    relMat.multiplyMatrices(invRef, mesh.matrixWorld);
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

function attachColliderWithFallback(RAPIER, world, body, geomData, friction = 0.6, restitution = 0.02) {
  let collider = null;
  try {
    const hullDesc = RAPIER.ColliderDesc.convexHull(geomData.vertices);
    if (hullDesc) {
      hullDesc.setDensity(PLA_DENSITY).setFriction(friction).setRestitution(restitution);
      collider = world.createCollider(hullDesc, body);
    }
  } catch {
    collider = null;
  }
  if (!collider) {
    const boxSize = geomData.localBox.getSize(new THREE.Vector3());
    const boxCenter = geomData.localBox.getCenter(new THREE.Vector3());
    const boxDesc = RAPIER.ColliderDesc.cuboid(
      Math.max(boxSize.x / 2, 0.001),
      Math.max(boxSize.y / 2, 0.001),
      Math.max(boxSize.z / 2, 0.001)
    )
      .setTranslation(boxCenter.x, boxCenter.y, boxCenter.z)
      .setDensity(PLA_DENSITY)
      .setFriction(friction)
      .setRestitution(restitution);
    collider = world.createCollider(boxDesc, body);
  }
  return collider;
}

function disposeThreeObject(obj) {
  obj.traverse((child) => {
    child.geometry?.dispose();
    if (child.material) {
      (Array.isArray(child.material) ? child.material : [child.material]).forEach((m) => m.dispose());
    }
  });
}

function cadPointToWorld(pt, centerOffset) {
  const v = new THREE.Vector3((Number(pt?.[0]) || 0) / 1000, (Number(pt?.[2]) || 0) / 1000, -(Number(pt?.[1]) || 0) / 1000);
  if (centerOffset) v.sub(centerOffset);
  return v;
}

function cadAxisToWorld(axis) {
  const v = new THREE.Vector3(Number(axis?.[0]) || 0, Number(axis?.[2]) || 0, -(Number(axis?.[1]) || 0));
  if (v.lengthSq() < 1e-10) return new THREE.Vector3(0, 1, 0);
  return v.normalize();
}

export async function createPhysicsSession(modelRoot, scene, options = {}) {
  const RAPIER = await loadRapier();
  modelRoot.updateWorldMatrix(true, true);

  const rootBox = new THREE.Box3().setFromObject(modelRoot);
  if (rootBox.isEmpty()) {
    throw new Error('模型包圍盒為空，無法初始化物理場景');
  }
  const rootSize = rootBox.getSize(new THREE.Vector3());
  const maxExtent = Math.max(rootSize.x, rootSize.y, rootSize.z, 0.02);
  const groundY = rootBox.min.y;

  const meshChildren = modelRoot.children.filter(hasMesh);
  const multiPartCapable = meshChildren.length > 1;
  const lockCompound = Boolean(options.lockCompound) && multiPartCapable;
  const physicsSpec = options.physicsSpec?.available ? options.physicsSpec : null;
  const fixedPartNames = new Set(!lockCompound && physicsSpec ? physicsSpec.fixed_parts || [] : []);
  const assemblyPartNames = new Set(fixedPartNames);
  if (!lockCompound && physicsSpec?.disable_internal_contacts) {
    for (const joint of physicsSpec.joints || []) {
      assemblyPartNames.add(joint.parent);
      assemblyPartNames.add(joint.child);
    }
  }
  const modelCenterOffset = options.modelCenterOffset || null;

  const world = new RAPIER.World({ x: 0.0, y: -9.81, z: 0.0 });
  world.timestep = 1 / 60;
  world.lengthUnit = Math.max(maxExtent * 0.5, 0.02);
  world.numSolverIterations = 10;
  world.integrationParameters.numInternalPgsIterations = 2;

  const floorHalfThickness = 0.05;
  const floorBody = world.createRigidBody(
    RAPIER.RigidBodyDesc.kinematicPositionBased().setTranslation(0, groundY, 0)
  );
  const floorCollider = RAPIER.ColliderDesc.cuboid(2.5, floorHalfThickness, 2.5)
    .setTranslation(0, -floorHalfThickness, 0)
    .setFriction(0.75)
    .setRestitution(0.02);
  world.createCollider(floorCollider, floorBody);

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
  const bodiesByName = new Map();
  const weights = [];
  const jointMap = new Map(); // id -> { joint, meta, itemA, itemB }
  const jointsMeta = [];

  const invParentMat = new THREE.Matrix4();
  const invParentQuat = new THREE.Quaternion();
  const worldPos = new THREE.Vector3();
  const worldQuat = new THREE.Quaternion();
  const tmpEuler = new THREE.Euler();
  const tmpQuat = new THREE.Quaternion();
  const tmpVecA = new THREE.Vector3();
  const tmpVecB = new THREE.Vector3();
  const modelUp = new THREE.Vector3();
  const floorUp = new THREE.Vector3();

  if (lockCompound || !multiPartCapable) {
    const origPos = modelRoot.position.clone();
    const origQuat = modelRoot.quaternion.clone();
    modelRoot.getWorldPosition(worldPos);
    modelRoot.getWorldQuaternion(worldQuat);

    const bodyDesc = RAPIER.RigidBodyDesc.dynamic()
      .setTranslation(worldPos.x, worldPos.y, worldPos.z)
      .setRotation({ x: worldQuat.x, y: worldQuat.y, z: worldQuat.z, w: worldQuat.w })
      .setLinearDamping(0.35)
      .setAngularDamping(0.55)
      .setCanSleep(true)
      .setCcdEnabled(true);
    const body = world.createRigidBody(bodyDesc);

    const subNodes = multiPartCapable ? meshChildren : [modelRoot];
    let attached = 0;
    for (const sub of subNodes) {
      const geomData = collectPartVertices(sub, modelRoot);
      if (!geomData) continue;
      const collider = attachColliderWithFallback(RAPIER, world, body, geomData, 0.6, 0.02);
      if (physicsSpec?.disable_internal_contacts && assemblyPartNames.has(partName)) {
        collider.setCollisionGroups(ASSEMBLY_COLLISION_GROUPS);
      }
      attached += 1;
    }
    if (attached > 0) {
      const item = {
        name: modelRoot.name || 'model',
        node: modelRoot,
        body,
        isFixed: false,
        origPos,
        origQuat,
        initWorldPos: worldPos.clone(),
        initWorldQuat: worldQuat.clone(),
        heightM: Math.max(rootSize.y, 0.005),
      };
      bodies.push(item);
      if (item.name) bodiesByName.set(item.name, item);
    }
  } else {
    for (const node of meshChildren) {
      const geomData = collectPartVertices(node, node);
      if (!geomData) continue;

      const origPos = node.position.clone();
      const origQuat = node.quaternion.clone();
      node.getWorldPosition(worldPos);
      node.getWorldQuaternion(worldQuat);

      const partName = node.name || '';
      const isFixed = fixedPartNames.has(partName);
      const bodyDesc = (isFixed ? RAPIER.RigidBodyDesc.fixed() : RAPIER.RigidBodyDesc.dynamic())
        .setTranslation(worldPos.x, worldPos.y, worldPos.z)
        .setRotation({ x: worldQuat.x, y: worldQuat.y, z: worldQuat.z, w: worldQuat.w });
      if (!isFixed) {
        const isJointed = Boolean(
          physicsSpec &&
          Array.isArray(physicsSpec.joints) &&
          physicsSpec.joints.some((js) => js.parent === partName || js.child === partName)
        );
        bodyDesc.setLinearDamping(0.35).setAngularDamping(0.55).setCanSleep(!isJointed).setCcdEnabled(true);
      }
      const body = world.createRigidBody(bodyDesc);
      const collider = attachColliderWithFallback(RAPIER, world, body, geomData, 0.6, 0.02);
      if (physicsSpec?.disable_internal_contacts && assemblyPartNames.has(partName)) {
        collider.setCollisionGroups(ASSEMBLY_COLLISION_GROUPS);
      }

      const localSize = geomData.localBox.getSize(new THREE.Vector3());
      const item = {
        name: partName,
        node,
        body,
        isFixed,
        origPos,
        origQuat,
        initWorldPos: worldPos.clone(),
        initWorldQuat: worldQuat.clone(),
        heightM: Math.max(localSize.y, 0.005),
      };
      bodies.push(item);
      if (partName) bodiesByName.set(partName, item);
    }

    // Build declared revolute/prismatic impulse joints from Sources/physics.json.
    if (physicsSpec && Array.isArray(physicsSpec.joints)) {
      for (const spec of physicsSpec.joints) {
        const jType = spec.type;
        if (jType !== 'revolute' && jType !== 'prismatic') continue;
        const itemA = bodiesByName.get(spec.parent);
        const itemB = bodiesByName.get(spec.child);
        if (!itemA || !itemB || itemA === itemB) continue;

        const wAnchor = cadPointToWorld(spec.anchor_mm, modelCenterOffset);
        const wAxis = cadAxisToWorld(spec.axis);

        const invRotA = itemA.initWorldQuat.clone().invert();
        const invRotB = itemB.initWorldQuat.clone().invert();
        const anchorA = wAnchor.clone().sub(itemA.initWorldPos).applyQuaternion(invRotA);
        const anchorB = wAnchor.clone().sub(itemB.initWorldPos).applyQuaternion(invRotB);
        const axisLocal = wAxis.clone().applyQuaternion(invRotA).normalize();

        const jData =
          jType === 'revolute'
            ? RAPIER.JointData.revolute(
                { x: anchorA.x, y: anchorA.y, z: anchorA.z },
                { x: anchorB.x, y: anchorB.y, z: anchorB.z },
                { x: axisLocal.x, y: axisLocal.y, z: axisLocal.z }
              )
            : RAPIER.JointData.prismatic(
                { x: anchorA.x, y: anchorA.y, z: anchorA.z },
                { x: anchorB.x, y: anchorB.y, z: anchorB.z },
                { x: axisLocal.x, y: axisLocal.y, z: axisLocal.z }
              );

        const joint = world.createImpulseJoint(jData, itemA.body, itemB.body, true);
        joint.setContactsEnabled(false);

        const rawLimits = Array.isArray(spec.limits) && spec.limits.length === 2 ? spec.limits : null;
        if (rawLimits) {
          const minNative =
            jType === 'revolute'
              ? THREE.MathUtils.degToRad(Number(rawLimits[0]))
              : Number(rawLimits[0]) / 1000;
          const maxNative =
            jType === 'revolute'
              ? THREE.MathUtils.degToRad(Number(rawLimits[1]))
              : Number(rawLimits[1]) / 1000;
          // In Rapier 0.21, limits must be applied via joint.setLimits after creation.
          joint.setLimits(minNative, maxNative);
        }
        // Hold initial pose against gravity using a firm position motor (ForceBased works reliably in 0.21).
        joint.configureMotorPosition(0, 2000.0, 120.0);

        const id = String(spec.id || `${spec.parent}_${spec.child}`);
        const meta = {
          id,
          label: String(spec.label || id),
          type: jType,
          limits: rawLimits ? [Number(rawLimits[0]), Number(rawLimits[1])] : null,
          unit: jType === 'revolute' ? '°' : 'mm',
          motorSpeed: Number(spec.motor_speed) || (jType === 'revolute' ? 90 : 25),
        };
        jointMap.set(id, { joint, meta, itemA, itemB, currentTarget: 0, motorDir: 0 });
        jointsMeta.push(meta);
      }
    }
  }

  let accumulator = 0;
  let disposed = false;
  let tiltDeg = 0;
  let autoTiltState = null;
  let grabState = null;

  const updateComMarker = () => {
    const dynBodies = bodies.filter((b) => !b.isFixed);
    const list = dynBodies.length > 0 ? dynBodies : bodies;
    let totalMass = 0;
    let cx = 0;
    let cy = 0;
    let cz = 0;
    for (const item of list) {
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

    const rad = THREE.MathUtils.degToRad(tiltDeg);
    const floorYAtX = groundY + Math.tan(rad) * cx;
    const hitY = Math.min(cy, Math.max(floorYAtX, groundY - maxExtent * 2));
    comRing.position.set(cx, hitY + 0.0005, cz);
    comRing.rotation.set(-Math.PI / 2, 0, 0);
    comRing.rotateY(-rad);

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
    for (const item of bodies) {
      if (!item.isFixed) item.body.wakeUp();
    }
    for (const w of weights) w.body.wakeUp();
  };

  const syncToThree = () => {
    for (const item of bodies) {
      if (item.isFixed) continue;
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

  const applyGrabForce = (dtStep) => {
    if (!grabState) return;
    const { item, localAnchor, targetWorld } = grabState;
    if (item.isFixed) return;
    const b = item.body;
    const t = b.translation();
    const r = b.rotation();
    tmpQuat.set(r.x, r.y, r.z, r.w);
    tmpVecA.copy(localAnchor).applyQuaternion(tmpQuat).add(tmpVecB.set(t.x, t.y, t.z));

    const targetY = Math.max(groundY + 0.002, targetWorld.y);
    const dx = targetWorld.x - tmpVecA.x;
    const dy = targetY - tmpVecA.y;
    const dz = targetWorld.z - tmpVecA.z;

    const lv = b.linvel();
    const av = b.angvel();
    const mass = Math.max(b.mass(), 0.005);
    const stiffness = 220.0;
    const damping = 24.0;
    let ix = mass * (dx * stiffness - lv.x * damping) * dtStep;
    let iy = mass * (dy * stiffness - lv.y * damping + 9.81) * dtStep;
    let iz = mass * (dz * stiffness - lv.z * damping) * dtStep;
    const maxImpulse = mass * 2.5;
    const mag = Math.hypot(ix, iy, iz);
    if (mag > maxImpulse) {
      const s = maxImpulse / mag;
      ix *= s;
      iy *= s;
      iz *= s;
    }
    b.wakeUp();
    b.setAngvel({ x: av.x * 0.92, y: av.y * 0.92, z: av.z * 0.92 }, true);
    b.applyImpulseAtPoint(
      { x: ix, y: iy, z: iz },
      { x: tmpVecA.x, y: tmpVecA.y, z: tmpVecA.z },
      true
    );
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
      if (item.isFixed) continue;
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

  const findBodyForHit = (hitObject) =>
    bodies.find((item) => {
      let cur = hitObject;
      while (cur) {
        if (cur === item.node) return true;
        cur = cur.parent;
      }
      return false;
    }) || bodies[0] || null;

  updateComMarker();

  return {
    partCount: bodies.length,
    multiPartCapable,
    lockCompound,
    joints: jointsMeta,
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
        for (const entry of jointMap.values()) {
          if (entry.motorDir !== 0) {
            let nextVal = entry.currentTarget + entry.motorDir * entry.meta.motorSpeed * fixed;
            if (entry.meta.limits) {
              nextVal = Math.max(entry.meta.limits[0], Math.min(entry.meta.limits[1], nextVal));
            }
            entry.currentTarget = nextVal;
            const targetNative =
              entry.meta.type === 'revolute' ? THREE.MathUtils.degToRad(nextVal) : nextVal / 1000;
            entry.joint.configureMotorPosition(targetNative, 2000.0, 120.0);
            if (!entry.itemA.isFixed) entry.itemA.body.wakeUp();
            if (!entry.itemB.isFixed) entry.itemB.body.wakeUp();
          }
        }
        applyGrabForce(fixed);
        world.step();
        accumulator -= fixed;
        steps += 1;
      }
      if (steps > 0) {
        syncToThree();
        checkAutoTip();
      }
    },
    setJointMotor(jointId, dir) {
      if (disposed) return;
      const entry = jointMap.get(jointId);
      if (!entry) return;
      entry.motorDir = dir;
      if (dir === 0) {
        const targetNative =
          entry.meta.type === 'revolute'
            ? THREE.MathUtils.degToRad(entry.currentTarget)
            : entry.currentTarget / 1000;
        entry.joint.configureMotorPosition(targetNative, 2000.0, 120.0);
      }
      if (!entry.itemA.isFixed) entry.itemA.body.wakeUp();
      if (!entry.itemB.isFixed) entry.itemB.body.wakeUp();
    },
    setJointTarget(jointId, value) {
      if (disposed) return;
      const entry = jointMap.get(jointId);
      if (!entry) return;
      let val = Number(value) || 0;
      if (entry.meta.limits) {
        val = Math.max(entry.meta.limits[0], Math.min(entry.meta.limits[1], val));
      }
      entry.motorDir = 0;
      entry.currentTarget = val;
      const targetNative =
        entry.meta.type === 'revolute' ? THREE.MathUtils.degToRad(val) : val / 1000;
      entry.joint.configureMotorPosition(targetNative, 2000.0, 120.0);
      if (!entry.itemA.isFixed) entry.itemA.body.wakeUp();
      if (!entry.itemB.isFixed) entry.itemB.body.wakeUp();
    },
    startGrab(hitObject, hitPoint) {
      if (disposed) return false;
      const item = findBodyForHit(hitObject);
      if (!item || item.isFixed) return false;
      const t = item.body.translation();
      const r = item.body.rotation();
      const invRot = new THREE.Quaternion(r.x, r.y, r.z, r.w).invert();
      const localAnchor = hitPoint.clone().sub(new THREE.Vector3(t.x, t.y, t.z)).applyQuaternion(invRot);
      grabState = { item, localAnchor, targetWorld: hitPoint.clone() };
      item.body.wakeUp();
      return true;
    },
    moveGrab(worldTargetPoint) {
      if (!grabState || disposed) return;
      grabState.targetWorld.copy(worldTargetPoint);
    },
    endGrab() {
      grabState = null;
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
      for (const item of bodies) {
        if (!item.isFixed) item.body.wakeUp();
      }
      return weights.length;
    },
    clearWeights() {
      clearWeightsInternal();
      return 0;
    },
    reset(dropOffsetM = 0, clearAllWeights = true) {
      if (disposed) return;
      autoTiltState = null;
      grabState = null;
      accumulator = 0;
      if (clearAllWeights) clearWeightsInternal();
      applyTilt(0);
      for (const entry of jointMap.values()) {
        entry.motorDir = 0;
        entry.currentTarget = 0;
        entry.joint.configureMotorPosition(0, 2000.0, 120.0);
      }
      for (const item of bodies) {
        if (item.isFixed) continue;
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
      const target = findBodyForHit(hitObject);
      if (!target || target.isFixed) return false;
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
      grabState = null;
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
