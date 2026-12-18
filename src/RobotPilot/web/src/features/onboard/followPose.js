const frameName = (name) => (name || "").replace(/^\/+/, "");

// /odom is LIORF's fused rear_axle_link pose, in the registered cloud's odom frame.
export function followPose(message, cloudFrame) {
  if (
    !message ||
    !cloudFrame ||
    frameName(message.header?.frame_id) !== frameName(cloudFrame) ||
    frameName(message.child_frame_id) !== "rear_axle_link"
  )
    return null;
  const p = message.pose?.pose?.position,
    q = message.pose?.pose?.orientation;
  if (!p || !q || ![p.x, p.y, p.z, q.x, q.y, q.z, q.w].every(Number.isFinite))
    return null;
  const norm = Math.hypot(q.x, q.y, q.z, q.w);
  if (norm < 1e-6) return null;
  const [x, y, z, w] = [q.x, q.y, q.z, q.w].map((v) => v / norm);
  return {
    position: [p.x, p.y, p.z],
    orientation: [x, y, z, w],
    yaw: Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)),
  };
}
