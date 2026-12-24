// Draws the SLAM map, the enhanced map and the flight with plain WebGL.
// The data comes from scripts/build_map_data.py.

const vertexShader = `
attribute vec3 position;
attribute float time;
attribute float kind;
uniform mat4 camera;
uniform vec4 place;      // x, y, z in m and heading, for the UAV
uniform float flown;     // share of the flight that has been flown
uniform float filled;    // share of the flight up to which surfaces are filled in
uniform float unit;      // pixels per metre at a distance of 1 m
varying vec3 colour;

void main() {
  vec3 p = position * 0.001;
  float c = cos(place.w), s = sin(place.w);
  p = vec3(c * p.x - s * p.y, s * p.x + c * p.y, p.z) + place.xyz;
  float size = 0.05;
  bool visible = time <= flown;
  if (kind < 3.5) {                                  // enhanced map
    visible = time < filled;
    size = 0.085;
    if (kind < 1.0) colour = vec3(0.24, 0.39, 0.80);
    else if (kind < 2.5) colour = mix(vec3(0.52, 0.64, 0.96), vec3(1.0), clamp(p.z / 3.0, 0.0, 1.0));
    else colour = vec3(1.0, 0.58, 0.28);
  } else if (kind < 4.5) {                           // SLAM map
    float fresh = smoothstep(0.05, 0.0, flown - time);
    visible = visible && time >= filled;
    colour = mix(vec3(0.86, 0.90, 1.0), vec3(1.0, 0.77, 0.15), fresh);
    size = 0.06 + 0.05 * fresh;
  } else {                                           // flight path and UAV
    colour = vec3(1.0, 0.77, 0.15);
    size = kind < 5.5 ? 0.075 : 0.10;
    if (kind > 6.5) colour = vec3(1.0);
  }
  gl_Position = visible ? camera * vec4(p, 1.0) : vec4(0.0, 0.0, 2.0, 1.0);
  gl_PointSize = max(1.0, size * unit / gl_Position.w);
}`

const fragmentShader = `
precision mediump float;
varying vec3 colour;
void main() {
  if (distance(gl_PointCoord, vec2(0.5)) > 0.5) discard;
  gl_FragColor = vec4(colour, 1.0);
}`

const CENTRE = [4.3, 3.6, 0.6]
const RADIUS = 11.8
const FIELD_OF_VIEW = 0.5
const RECORD = 8 // bytes per point

function pack(points) {
  const data = new DataView(new ArrayBuffer(points.length * RECORD))
  points.forEach(([x, y, z, time, kind], i) => {
    ;[x, y, z].forEach((v, k) => data.setInt16(i * RECORD + 2 * k, v * 1000, true))
    data.setUint8(i * RECORD + 6, Math.round(time * 255))
    data.setUint8(i * RECORD + 7, kind)
  })
  return data.buffer
}

function pathPoints(poses, duration) {
  const points = []
  for (let i = 1; i < poses.length; i++) {
    const [a, b] = [poses[i - 1], poses[i]]
    const steps = Math.max(1, Math.ceil(Math.hypot(b[1] - a[1], b[2] - a[2], b[3] - a[3]) / 0.04))
    for (let k = 0; k < steps; k++) {
      const [t, x, y, z] = a.map((v, j) => v + (b[j] - v) * k / steps)
      points.push([x, y, z, t / duration, 5])
    }
  }
  return points
}

/** A quadcopter in points, drawn larger than it is so that it can be seen. */
function uavPoints() {
  const points = []
  for (const [sx, sy] of [[1, 1], [1, -1], [-1, 1], [-1, -1]]) {
    for (let r = 0; r <= 0.5; r += 0.05) points.push([sx * r, sy * r, 0, 0, 6])
    for (let a = 0; a < 6.28; a += 0.26) points.push([sx * 0.5 + 0.32 * Math.cos(a), sy * 0.5 + 0.32 * Math.sin(a), 0.06, 0, 7])
  }
  return points
}

function cameraMatrix(yaw, pitch, aspect) {
  const distance = RADIUS / Math.sin(FIELD_OF_VIEW / 2) / Math.min(1, aspect * 0.92)
  const [cy, sy, cp, sp] = [Math.cos(yaw), Math.sin(yaw), Math.cos(pitch), Math.sin(pitch)]
  const right = [cy, sy, 0]
  const up = [-sy * sp, cy * sp, cp]
  const back = [sy * cp, -cy * cp, sp]
  const f = 1 / Math.tan(FIELD_OF_VIEW / 2)
  const [near, far] = [distance - 20, distance + 20]
  const a = (far + near) / (near - far)
  const b = (2 * far * near) / (near - far)
  const move = (v) => -(v[0] * CENTRE[0] + v[1] * CENTRE[1] + v[2] * CENTRE[2])
  const [mx, my, mz] = [move(right), move(up), move(back) - distance]
  return {
    f,
    matrix: [
      (f / aspect) * right[0], f * up[0], a * back[0], -back[0],
      (f / aspect) * right[1], f * up[1], a * back[1], -back[1],
      (f / aspect) * right[2], f * up[2], a * back[2], -back[2],
      (f / aspect) * mx, f * my, a * mz + b, -mz,
    ],
  }
}

export function createScene(canvas, buffer) {
  const gl = canvas.getContext('webgl', { alpha: true, antialias: false })
  if (!gl) return null

  const program = gl.createProgram()
  for (const [type, source] of [[gl.VERTEX_SHADER, vertexShader], [gl.FRAGMENT_SHADER, fragmentShader]]) {
    const shader = gl.createShader(type)
    gl.shaderSource(shader, source)
    gl.compileShader(shader)
    gl.attachShader(program, shader)
  }
  gl.linkProgram(program)
  if (!gl.getProgramParameter(program, gl.LINK_STATUS)) return null
  gl.useProgram(program)
  gl.enable(gl.DEPTH_TEST)

  const [slam, enhanced, poseCount] = new Uint32Array(buffer, 0, 3)
  const mapBytes = (slam + enhanced) * RECORD
  const numbers = new Float32Array(buffer.slice(12 + mapBytes))
  const poses = Array.from({ length: poseCount }, (_, i) => [...numbers.subarray(4 * i, 4 * i + 4)])
  const duration = poses[poseCount - 1][0]

  const load = (data, count) => {
    const id = gl.createBuffer()
    gl.bindBuffer(gl.ARRAY_BUFFER, id)
    gl.bufferData(gl.ARRAY_BUFFER, data, gl.STATIC_DRAW)
    return { id, count }
  }
  const path = pathPoints(poses, duration)
  const uav = uavPoints()
  const clouds = [load(buffer.slice(12, 12 + mapBytes), slam + enhanced), load(pack(path), path.length)]
  const drone = load(pack(uav), uav.length)

  const uniform = Object.fromEntries(['camera', 'place', 'flown', 'filled', 'unit'].map((n) => [n, gl.getUniformLocation(program, n)]))
  const attribute = ['position', 'time', 'kind'].map((n) => gl.getAttribLocation(program, n))
  attribute.forEach((a) => gl.enableVertexAttribArray(a))

  const draw = ({ id, count }) => {
    gl.bindBuffer(gl.ARRAY_BUFFER, id)
    gl.vertexAttribPointer(attribute[0], 3, gl.SHORT, false, RECORD, 0)
    gl.vertexAttribPointer(attribute[1], 1, gl.UNSIGNED_BYTE, true, RECORD, 6)
    gl.vertexAttribPointer(attribute[2], 1, gl.UNSIGNED_BYTE, false, RECORD, 7)
    gl.drawArrays(gl.POINTS, 0, count)
  }

  const poseAt = (seconds) => {
    const i = Math.max(1, poses.findIndex((p) => p[0] >= seconds))
    const [a, b] = [poses[i - 1], poses[i]]
    const k = Math.min(1, Math.max(0, (seconds - a[0]) / (b[0] - a[0] || 1)))
    return [1, 2, 3].map((j) => a[j] + (b[j] - a[j]) * k)
  }

  return {
    duration,
    render({ yaw, pitch, flown, filled }) {
      const ratio = Math.min(2, window.devicePixelRatio || 1)
      const [w, h] = [Math.round(canvas.clientWidth * ratio), Math.round(canvas.clientHeight * ratio)]
      if (!w || !h) return
      if (canvas.width !== w || canvas.height !== h) [canvas.width, canvas.height] = [w, h]
      gl.viewport(0, 0, w, h)
      gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT)
      const { matrix, f } = cameraMatrix(yaw, pitch, w / h)
      gl.uniformMatrix4fv(uniform.camera, false, matrix)
      gl.uniform1f(uniform.unit, (f * h) / 2)
      gl.uniform1f(uniform.flown, flown)
      gl.uniform1f(uniform.filled, filled)
      gl.uniform4f(uniform.place, 0, 0, 0, 0)
      clouds.forEach(draw)
      gl.uniform4f(uniform.place, ...poseAt(flown * duration), 0)
      draw(drone)
    },
    dispose: () => gl.getExtension('WEBGL_lose_context')?.loseContext(),
  }
}
