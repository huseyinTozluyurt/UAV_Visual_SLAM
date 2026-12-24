const boxes = [
  [10, 20, 'PX4 SITL', 'stabilises the UAV'],
  [290, 20, 'flight_commander', 'takeoff, pose, velocity, land'],
  [570, 20, 'Route scripts', 'fly_route, map_route'],
  [10, 130, 'Gazebo Harmonic', 'physics, cameras, IMU'],
  [290, 130, 'ros_gz_bridge', 'images, calibration, clock'],
  [570, 130, 'ORB-SLAM3 node', 'pose, map, loop closure'],
  [10, 240, 'Map enhancement', 'learned filter, surfaces'],
  [290, 240, 'Map diagnostics', 'density, geometry, motion'],
  [570, 240, 'Saved map', 'points.pcd, trajectory.tum'],
]
const arrows = [
  ['M212 48H286', 'both', 249, 38, 'XRCE-DDS'],
  ['M570 48H496', 'end', 531, 38, 'ROS 2'],
  ['M110 78V126', 'both', 120, 106, 'motor speeds, sensors', 'start'],
  ['M212 158H286', 'end', 249, 148, 'gz topics'],
  ['M492 158H566', 'end', 529, 148, 'stereo'],
  ['M670 188V236', 'end', 660, 216, 'save_map', 'end'],
  ['M570 268H496', 'end'],
  ['M290 268H216', 'end'],
]

export default function Architecture() {
  return (
    <div className="scroll" tabIndex={0} role="group" aria-label="System diagram">
      <svg className="diagram" viewBox="0 0 780 310" role="img" aria-label="Gazebo exchanges motor speeds and sensor data with PX4. The bridge carries stereo images to ORB-SLAM3, which saves a map that is diagnosed and enhanced offline.">
        <defs>
          <marker id="tip" viewBox="0 0 8 8" refX="7" refY="4" markerWidth="7" markerHeight="7" orient="auto-start-reverse">
            <path d="M0 0L8 4L0 8z" />
          </marker>
        </defs>
        {arrows.map(([d, ends, x, y, label, align = 'middle']) => (
          <g key={d}>
            <path d={d} className="arrow" markerEnd="url(#tip)" markerStart={ends === 'both' ? 'url(#tip)' : undefined} />
            {label && <text x={x} y={y} textAnchor={align} className="label">{label}</text>}
          </g>
        ))}
        {boxes.map(([x, y, name, detail]) => (
          <g key={name}>
            <rect x={x} y={y} width="200" height="56" />
            <text x={x + 100} y={y + 24} textAnchor="middle" className="name">{name}</text>
            <text x={x + 100} y={y + 43} textAnchor="middle" className="label">{detail}</text>
          </g>
        ))}
      </svg>
    </div>
  )
}
