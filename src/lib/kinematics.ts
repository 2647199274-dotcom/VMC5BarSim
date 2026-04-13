/**
 * Kinematics for a 5-bar linkage mechanism.
 * 
 * J0: (0, 0) - Fixed base left
 * J1: (d, 0) - Fixed base right
 * J2: (x2, y2) - Elbow left (connected to J0)
 * J3: (x3, y3) - Elbow right (connected to J1)
 * J4: (x4, y4) - End effector (connected to J2 and J3)
 */

export interface Point {
  x: number;
  y: number;
}

export interface LinkageState {
  j0: Point;
  j1: Point;
  j2: Point;
  j3: Point;
  j4: Point;
  theta1: number; // Angle of L1 (radians)
  theta2: number; // Angle of L2 (radians)
  valid: boolean;
}

export interface LinkageParams {
  d: number;  // Distance between base joints
  l1: number; // Length of link 1 (active left)
  l2: number; // Length of link 2 (active right)
  l3: number; // Length of link 3 (passive left)
  l4: number; // Length of link 4 (passive right)
}

/**
 * Forward Kinematics: Calculate joint positions from motor angles.
 */
export function forwardKinematics(
  theta1: number,
  theta2: number,
  params: LinkageParams,
  flip: boolean = false // Choose which intersection point for J4
): LinkageState {
  const { d, l1, l2, l3, l4 } = params;

  const j0: Point = { x: 0, y: 0 };
  const j1: Point = { x: d, y: 0 };

  const j2: Point = {
    x: l1 * Math.cos(theta1),
    y: l1 * Math.sin(theta1),
  };

  const j3: Point = {
    x: d + l2 * Math.cos(theta2),
    y: l2 * Math.sin(theta2),
  };

  // Find intersection of circle (j2, l3) and circle (j3, l4)
  const dx = j3.x - j2.x;
  const dy = j3.y - j2.y;
  const distSq = dx * dx + dy * dy;
  const dist = Math.sqrt(distSq);

  if (dist > l3 + l4 || dist < Math.abs(l3 - l4) || dist === 0) {
    return { j0, j1, j2, j3, j4: { x: 0, y: 0 }, theta1, theta2, valid: false };
  }

  const a = (l3 * l3 - l4 * l4 + distSq) / (2 * dist);
  const h = Math.sqrt(Math.max(0, l3 * l3 - a * a));

  const x0 = j2.x + (a * dx) / dist;
  const y0 = j2.y + (a * dy) / dist;

  const rx = -(dy * h) / dist;
  const ry = (dx * h) / dist;

  // Flipped: Use the intersection point with larger Y (bottom)
  const j4: Point = flip 
    ? { x: x0 + rx, y: y0 + ry } 
    : { x: x0 - rx, y: y0 - ry };

  return { j0, j1, j2, j3, j4, theta1, theta2, valid: true };
}

/**
 * Inverse Kinematics: Calculate motor angles from end effector position.
 * If target is unreachable, it attempts to find the closest reachable point.
 */
export function inverseKinematics(
  target: Point,
  params: LinkageParams,
  flipLeft: boolean = false,
  flipRight: boolean = true
): LinkageState {
  const { d, l1, l2, l3, l4 } = params;

  const j0: Point = { x: 0, y: 0 };
  const j1: Point = { x: d, y: 0 };
  
  // Clamp target to reachable workspace roughly
  // The workspace is approximately the intersection of two annuli
  // Left annulus: [abs(l1-l3), l1+l3]
  // Right annulus: [abs(l2-l4), l2+l4]
  
  let currentTarget = { ...target };
  
  // Solve for j2 (intersection of circle (j0, l1) and circle (j4, l3))
  let resLeft = intersectCircles(j0, l1, currentTarget, l3, !flipLeft);
  
  // Solve for j3 (intersection of circle (j1, l2) and circle (j4, l4))
  let resRight = intersectCircles(j1, l2, currentTarget, l4, !flipRight);

  // If unreachable, attempt to project target onto the workspace boundary
  if (!resLeft || !resRight) {
    // Constraint 1 & 2: Left leg reach
    const d0 = Math.sqrt((currentTarget.x - j0.x) ** 2 + (currentTarget.y - j0.y) ** 2);
    const max0 = l1 + l3;
    const min0 = Math.abs(l1 - l3);
    if (d0 > max0) {
      currentTarget.x = j0.x + (currentTarget.x - j0.x) * (max0 / d0);
      currentTarget.y = j0.y + (currentTarget.y - j0.y) * (max0 / d0);
    } else if (d0 < min0 && d0 > 0) {
      currentTarget.x = j0.x + (currentTarget.x - j0.x) * (min0 / d0);
      currentTarget.y = j0.y + (currentTarget.y - j0.y) * (min0 / d0);
    }

    // Constraint 3 & 4: Right leg reach
    const d1 = Math.sqrt((currentTarget.x - j1.x) ** 2 + (currentTarget.y - j1.y) ** 2);
    const max1 = l2 + l4;
    const min1 = Math.abs(l2 - l4);
    if (d1 > max1) {
      currentTarget.x = j1.x + (currentTarget.x - j1.x) * (max1 / d1);
      currentTarget.y = j1.y + (currentTarget.y - j1.y) * (max1 / d1);
    } else if (d1 < min1 && d1 > 0) {
      currentTarget.x = j1.x + (currentTarget.x - j1.x) * (min1 / d1);
      currentTarget.y = j1.y + (currentTarget.y - j1.y) * (min1 / d1);
    }

    // Re-solve with projected target
    resLeft = intersectCircles(j0, l1, currentTarget, l3, !flipLeft);
    resRight = intersectCircles(j1, l2, currentTarget, l4, !flipRight);
  }

  // Final fallback: if still unreachable, try a small search towards the base midpoint
  if (!resLeft || !resRight) {
    const midX = d / 2;
    const midY = (l1 + l3) * 0.5; 
    for (let i = 1; i <= 5; i++) {
      const alpha = i / 5;
      const testTarget = {
        x: currentTarget.x * (1 - alpha) + midX * alpha,
        y: currentTarget.y * (1 - alpha) + midY * alpha,
      };
      const tLeft = intersectCircles(j0, l1, testTarget, l3, !flipLeft);
      const tRight = intersectCircles(j1, l2, testTarget, l4, !flipRight);
      if (tLeft && tRight) {
        currentTarget = testTarget;
        resLeft = tLeft;
        resRight = tRight;
        break;
      }
    }
  }

  if (!resLeft || !resRight) {
    return { j0, j1, j2: { x: 0, y: 0 }, j3: { x: 0, y: 0 }, j4: target, theta1: 0, theta2: 0, valid: false };
  }

  const theta1 = Math.atan2(resLeft.y - j0.y, resLeft.x - j0.x);
  const theta2 = Math.atan2(resRight.y - j1.y, resRight.x - j1.x);

  return {
    j0, j1,
    j2: resLeft,
    j3: resRight,
    j4: currentTarget,
    theta1,
    theta2,
    valid: true
  };
}

function intersectCircles(c1: Point, r1: number, c2: Point, r2: number, flip: boolean): Point | null {
  const dx = c2.x - c1.x;
  const dy = c2.y - c1.y;
  const distSq = dx * dx + dy * dy;
  const dist = Math.sqrt(distSq);

  if (dist > r1 + r2 || dist < Math.abs(r1 - r2) || dist === 0) {
    return null;
  }

  const a = (r1 * r1 - r2 * r2 + distSq) / (2 * dist);
  const h = Math.sqrt(Math.max(0, r1 * r1 - a * a));

  const x0 = c1.x + (a * dx) / dist;
  const y0 = c1.y + (a * dy) / dist;

  const rx = -(dy * h) / dist;
  const ry = (dx * h) / dist;

  return flip 
    ? { x: x0 - rx, y: y0 - ry } 
    : { x: x0 + rx, y: y0 + ry };
}
