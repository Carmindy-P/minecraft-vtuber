
import * as THREE from 'three';

const IDX = {
  leftShoulder: 11,
  rightShoulder: 12,
  leftHip: 23,
  rightHip: 24,
};

const L = new THREE.Vector3();
const R = new THREE.Vector3();
const HL = new THREE.Vector3();
const HR = new THREE.Vector3();
const _up = new THREE.Vector3();
const _x = new THREE.Vector3();
const _z = new THREE.Vector3();
const _midShoulder = new THREE.Vector3();
const _midHip = new THREE.Vector3();
const _matrix = new THREE.Matrix4();
const _target = new THREE.Quaternion();
const _relative = new THREE.Quaternion();

export class TorsoFilter {
  constructor() {
    this.torso = {
      q: new THREE.Quaternion(),
      w: 0,
      seen: false,
    };
    this.reference = null;
  }

  reset() {
    this.torso.q.identity();
    this.torso.w = 0;
    this.torso.seen = false;
    this.reference = null;
  }

  update(image, world, settings, dt) {
    const result = this.torso;
    const mirror = settings.tracking.mirror;

    const indices = mirror
      ? {
          leftShoulder: IDX.rightShoulder,
          rightShoulder: IDX.leftShoulder,
          leftHip: IDX.rightHip,
          rightHip: IDX.leftHip,
        }
      : IDX;

    const vis = (i) => image?.[i]?.visibility ?? 0;
    const inFrame = (i) => {
      const p = image?.[i];
      return !!(
        p &&
        p.x > -0.05 && p.x < 1.05 &&
        p.y > -0.05 && p.y < 1.05
      );
    };

    const minVisibility =
      settings.arms?.minVisibility ??
      settings.legs?.minVisibility ??
      0.6;

    result.seen = !!(
      image &&
      world &&
      Math.min(
        vis(indices.leftShoulder),
        vis(indices.rightShoulder),
        vis(indices.leftHip),
        vis(indices.rightHip)
      ) >= minVisibility &&
      inFrame(indices.leftShoulder) &&
      inFrame(indices.rightShoulder) &&
      inFrame(indices.leftHip) &&
      inFrame(indices.rightHip)
    );

    if (result.seen) {
      const vec = (i, out) => {
        const p = world[i];
        return out.set(
          p.x * (mirror ? -1 : 1),
          -p.y,
          -p.z
        );
      };

      vec(indices.leftShoulder, L);
      vec(indices.rightShoulder, R);
      vec(indices.leftHip, HL);
      vec(indices.rightHip, HR);

      _midShoulder.addVectors(L, R).multiplyScalar(0.5);
      _midHip.addVectors(HL, HR).multiplyScalar(0.5);

    _up.subVectors(_midShoulder, _midHip);
    _x.subVectors(L, R);
      if (_up.lengthSq() < 1e-6 || _x.lengthSq() < 1e-6) {
        result.seen = false;
      } else {
        _up.normalize();
        _x.addScaledVector(_up, -_x.dot(_up));

        if (_x.lengthSq() < 1e-6) {
          result.seen = false;
        } else {
          _x.normalize();
          _z.crossVectors(_x, _up).normalize();
          _x.crossVectors(_up, _z).normalize();

          _matrix.makeBasis(_x, _up, _z);
          _target.setFromRotationMatrix(_matrix);

          if (!this.reference) {
            this.reference = _target.clone().invert();
            result.q.identity();
          }

          _relative
            .copy(_target)
            .multiply(this.reference);

          const smoothing =
            settings.legs?.smoothing ??
            settings.arms?.smoothing ??
            0.55;

          const alpha = 1 - Math.pow(
            Math.min(0.97, smoothing),
            Math.max(0, dt) * 60 * 0.5 + 1e-4
          );

          if (result.w < 0.01) result.q.copy(_relative);
          else result.q.slerp(_relative, alpha);
        }
      }
    }

    result.w += (
      (result.seen ? 1 : 0) - result.w
    ) * Math.min(1, dt * (result.seen ? 8 : 3));

    return result;
  }
}
