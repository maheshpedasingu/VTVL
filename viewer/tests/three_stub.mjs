// three_stub.mjs - a stand-in for Three.js for smoke.mjs: every class returns an object
// that accepts any property access and call. It checks nothing about drawing; it lets
// viewer.js run without a browser so errors in its own code show up.
function anything() {
  const target = function () {};
  return new Proxy(target, {
    get(t, k) {
      if (k === Symbol.toPrimitive) return () => 0;
      if (k === "then") return undefined;
      if (!(k in t) || k === "length" || k === "name") t[k] = anything();
      return t[k];
    },
    set(t, k, v) { t[k] = v; return true; },
    apply() { return anything(); },
    construct() { return anything(); },
  });
}
const cls = () => class { constructor() { return anything(); } };
export const WebGLRenderer = class {
  constructor() { const r = anything(); r.setAnimationLoop = (f) => { globalThis.__vtvl_loop = f; }; return r; }
};
export const Scene = cls(), Color = cls(), PerspectiveCamera = cls(), HemisphereLight = cls(), DirectionalLight = cls(),
  Mesh = cls(), PlaneGeometry = cls(), MeshLambertMaterial = cls(), GridHelper = cls(), CircleGeometry = cls(),
  RingGeometry = cls(), MeshBasicMaterial = cls(), ArrowHelper = cls(), Vector3 = cls(), Group = cls(),
  CylinderGeometry = cls(), MeshStandardMaterial = cls(), BufferGeometry = cls(), BufferAttribute = cls(),
  LineSegments = cls(), LineBasicMaterial = cls(), SphereGeometry = cls(), Line = cls(), Quaternion = cls();
export const DoubleSide = 2, AdditiveBlending = 2;
