//tracks leg motions using MediaPipe

import * as THREE from 'three';

// MediaPipe pose landmark indices (subject's own left/right).
const IDX = {
  left:  { hip: 24, knee: 26, ankle: 28 },
  right: { hip: 23, knee: 25, ankle: 27},
};
const DOWN = new THREE.Vector3(0, -1, 0);
const FORWARD = new THREE.Vector3(0, 0, 1);   // front of the arm block / knuckle line of a resting hand
const Y_AXIS = new THREE.Vector3(0, 1, 0);

const H = new THREE.Vector3(), K = new THREE.Vector3(), A = new THREE.Vector3();
const _u = new THREE.Vector3(), _f = new THREE.Vector3(), _a = new THREE.Vector3(), _b = new THREE.Vector3(), _c = new THREE.Vector3();
const _x = new THREE.Vector3(), _y = new THREE.Vector3(), _z = new THREE.Vector3(), _h = new THREE.Vector3();
const _m = new THREE.Matrix4();
const _qU = new THREE.Quaternion(), _qK = new THREE.Quaternion(), _qT = new THREE.Quaternion(), _qW = new THREE.Quaternion();

/** Signed angle from a to b around axis (a and b unit, perpendicular to axis). */
const signedAngle = (a, b, axis) => Math.atan2(_c.crossVectors(a, b).dot(axis), a.dot(b));
const smoothstep = (e0, e1, x) => { const t = Math.max(0, Math.min(1, (x - e0) / (e1 - e0))); return t * t * (3 - 2 * t); };
/** v with its component along unit axis removed, normalised; false if too small. */
const perpTo = (v, axis, out) => { out.copy(v).addScaledVector(axis, -v.dot(axis)); const l = out.length(); if (l < 1e-4) return false; out.divideScalar(l); return true; };


export class LegFilter {
  constructor() {
    const leg = () => ({
      q: new THREE.Quaternion(),
      qk: new THREE.Quaternion(),
      w: 0,
      seen: false,
      bendDir: new THREE.Vector3(0, 0, 1),
    });

    this.legs = {
      left: leg(),
      right: leg(),
    };
  }

  reset() {
    for (const leg of Object.values(this.legs)) {
      leg.w = 0;
      leg.seen = false;
      leg.q.identity();
      leg.qk.identity();
      leg.bendDir.set(0, 0, 1);
    }
  }

  update(image, world, settings, dt) {
    const s = settings.legs;
    const mirror = settings.tracking.mirror;

    const alpha =
      1 - Math.pow(
        Math.min(0.97, s.smoothing),
        dt * 60 * 0.5 + 1e-4
      );

    const vec = (lm, out) =>
      out.set(
        lm.x * (mirror ? -1 : 1),
        -lm.y,
        -lm.z * s.depth
      );

    const vis = (i) => image?.[i]?.visibility ?? 0;

    const inFrame = (i) => {
      const p = image?.[i];
      return !!(
        p &&
        p.x > -0.05 && p.x < 1.05 &&
        p.y > -0.05 && p.y < 1.05
      );
    };

    for (const side of ['left', 'right']) {
      const leg = this.legs[side];

      const src = IDX[
        mirror
          ? (side === 'left' ? 'right' : 'left')
          : side
      ];

      leg.seen = !!(
        world &&
        image &&
        s.enabled &&
        Math.min(
          vis(src.hip),
          vis(src.knee),
          vis(src.ankle)
        ) >= s.minVisibility &&
        inFrame(src.ankle)
      );

      if (leg.seen) {
        vec(world[src.hip], H);
        vec(world[src.knee], K);
        vec(world[src.ankle], A);

        // Thigh direction.
        _u.subVectors(K, H);

        // Shin direction.
        _f.subVectors(A, K);

        if (
          _u.lengthSq() < 1e-6 ||
          _f.lengthSq() < 1e-6
        ) {
          leg.seen = false;
        } else {
          _u.normalize();
          _f.normalize();

          // Knee bend plane.
          _z.copy(_f).addScaledVector(
            _u,
            -_f.dot(_u)
          );

          if (_z.lengthSq() > 1e-6) {
            _z.normalize();
            leg.bendDir.copy(_z);
          } else if (!perpTo(leg.bendDir, _u, _z)) {
            _z.set(0, 0, 1);
          }

          // Thigh coordinate frame.
          _y.copy(_u).negate();
          _x.crossVectors(_y, _z).normalize();
          _z.crossVectors(_x, _y).normalize();

          _qU.setFromRotationMatrix(
            _m.makeBasis(_x, _y, _z)
          );

          // Shin direction relative to thigh.
          _b.copy(_f).applyQuaternion(
            _qK.copy(_qU).invert()
          );

          // Knee rotation.
          _qK.setFromUnitVectors(DOWN, _b);

          if (leg.w < 0.01) {
            leg.q.copy(_qU);
            leg.qk.copy(_qK);
          }

          leg.q.slerp(_qU, alpha);
          leg.qk.slerp(_qK, alpha);
        }
      }

      // Tracking fade.
      const target = leg.seen ? 1 : 0;

      leg.w +=
        (target - leg.w) *
        Math.min(1, dt * (leg.seen ? 8 : 3));
    }

    return this.legs;
  }
}
