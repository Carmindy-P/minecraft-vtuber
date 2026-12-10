
import * as THREE from 'three';

//tracks leg motions using MediaPipe

// MediaPipe pose landmark indices (subject's own left/right).
const IDX = {
  left:  { hip: 23, knee: 25, ankle: 27 },
  right: { hip: 24, knee: 26, ankle: 28 },
};

const DOWN = new THREE.Vector3(0, -1, 0);

const H = new THREE.Vector3(), K = new THREE.Vector3(), A = new THREE.Vector3();
const _u = new THREE.Vector3(), _f = new THREE.Vector3(), _b = new THREE.Vector3();
const _qU = new THREE.Quaternion(), _qK = new THREE.Quaternion(), _qT = new THREE.Quaternion();

export class LegFilter {
  constructor() {
    const leg = () => ({
      q: new THREE.Quaternion(),
      qk: new THREE.Quaternion(),
      w: 0,
      seen: false,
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
    }
  }

  update(image, world, settings, dt) {
    const s = settings.legs;
    const mirror = settings.tracking.mirror;

    const alpha =
      1 - Math.pow(
        Math.min(0.97, s.smoothing ?? 0.55),
        Math.max(0, dt) * 60 * 0.5 + 1e-4
      );

    const vec = (lm, out) =>
      out.set(
        lm.x * (mirror ? -1 : 1),
        -lm.y,
        -lm.z * (s.depth ?? 1)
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
        ) >= (s.minVisibility ?? 0.6) &&
        inFrame(src.hip) &&
        inFrame(src.knee) &&
        inFrame(src.ankle)
      );

      if (leg.seen) {
        vec(world[src.hip], H);
        vec(world[src.knee], K);
        vec(world[src.ankle], A);

        _u.subVectors(K, H);
        _f.subVectors(A, K);

        if (
          _u.lengthSq() < 1e-6 ||
          _f.lengthSq() < 1e-6
        ) {
          leg.seen = false;
        } else {
          _u.normalize();
          _f.normalize();

          _qU.setFromUnitVectors(DOWN, _u);

          _b.copy(_f).applyQuaternion(
            _qT.copy(_qU).invert()
          );

          _qK.setFromUnitVectors(DOWN, _b);

          if (leg.w < 0.01) {
            leg.q.copy(_qU);
            leg.qk.copy(_qK);
          } else {
            leg.q.slerp(_qU, alpha);
            leg.qk.slerp(_qK, alpha);
          }
        }
      }

      const target = leg.seen ? 1 : 0;

      leg.w +=
        (target - leg.w) *
        Math.min(1, dt * (leg.seen ? 8 : 3));
    }

    return this.legs;
  }
}
